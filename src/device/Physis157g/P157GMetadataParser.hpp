// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "IDevice.hpp"
#include "frame/Frame.hpp"
#include "metadata/FrameMedatadaParser.hpp"
#include "metadata/FrameMedatadaTypes.hpp"
#include "P157GMetadataTypes.hpp"
#include "sensor/video/VideoSensor.hpp"
#include "logger/LoggerInterval.hpp"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <memory>
#include <mutex>

namespace libobsensor {

class P157GMetadataTimestampParser : public IFrameMetadataParser {
public:
    int64_t getValue(const uint8_t *metadata, size_t dataSize) override {
        if(!isSupported(metadata, dataSize)) {
            LOG_WARN_INTVL("Timestamp metadata missing.");
            return -1;
        }
        const auto md = reinterpret_cast<const P157GColorUvcMetadata *>(metadata);
        return static_cast<int64_t>(md->timestamp_sof_sec) * 1000000 + md->timestamp_sof_nsec / 1000 - md->timestamp_offset_usec;
    }

    bool isSupported(const uint8_t *metadata, size_t dataSize) override {
        (void)metadata;
        return dataSize >= sizeof(P157GColorUvcMetadata);
    }
};

class P157GColorMetadataSensorTimestampParser : public P157GMetadataTimestampParser {
public:
    int64_t getValue(const uint8_t *metadata, size_t dataSize) override {
        if(!isSupported(metadata, dataSize)) {
            LOG_WARN_INTVL("Timestamp metadata missing.");
            return -1;
        }
        const auto md = reinterpret_cast<const P157GColorUvcMetadata *>(metadata);
        return P157GMetadataTimestampParser::getValue(metadata, dataSize) + md->sensor_timestamp_offset_usec;
    }
};

// Settings metadata reports current property values, matching G330/G305.
// The property server is initialized lazily because sensors are registered first.
class P157GPropertyMetadataParser : public IFrameMetadataParser, public std::enable_shared_from_this<P157GPropertyMetadataParser> {
public:
    P157GPropertyMetadataParser(IDevice *device, OBFrameMetadataType type) : device_(device), metadataType_(type), propertyId_(static_cast<OBPropertyID>(0)) {
        for(const auto &item: initMetadataTypeIdMap(OB_SENSOR_COLOR)) {
            const auto &types = item.second;
            if(std::find(types.begin(), types.end(), type) != types.end()) {
                propertyId_ = item.first;
                break;
            }
        }
    }

    virtual ~P157GPropertyMetadataParser() noexcept override = default;

    int64_t getValue(const uint8_t *, size_t) override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensurePropertyServer();
        if(!propertyServer_->isPropertySupported(propertyId_, PROP_OP_READ, PROP_ACCESS_USER)) {
            return -1;
        }
        if(initPropertyValue_.exchange(false)) {
            try {
                if(isRoi()) {
                    auto data = propertyServer_->getStructureData(propertyId_, PROP_ACCESS_USER);
                    if(data.size() < sizeof(OBRegionOfInterest)) {
                        LOG_WARN_INTVL("Incomplete AE ROI metadata.");
                        initPropertyValue_ = true;
                        return -1;
                    }
                    data_ = parseStructurePropertyValue(data.data());
                }
                else {
                    OBPropertyValue data = {};
                    propertyServer_->getPropertyValue(propertyId_, &data, PROP_ACCESS_USER);
                    data_ = parsePropertyValue(reinterpret_cast<const uint8_t *>(&data));
                }
            }
            catch(...) {
                initPropertyValue_ = true;
                throw;
            }
        }
        return data_.load();
    }

    bool isSupported(const uint8_t *, size_t) override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensurePropertyServer();
        return propertyServer_->isPropertySupported(propertyId_, PROP_OP_READ, PROP_ACCESS_USER);
    }

private:
    bool isRoi() const {
        return propertyId_ == OB_STRUCT_COLOR_AE_ROI;
    }

    int64_t parsePropertyValue(const uint8_t *data) {
        OBPropertyValue value = {};
        std::memcpy(&value, data, sizeof(value));
        return value.intValue;
    }

    int64_t parseStructurePropertyValue(const uint8_t *data) {
        OBRegionOfInterest roi = {};
        std::memcpy(&roi, data, sizeof(roi));
        switch(metadataType_) {
        case OB_FRAME_METADATA_TYPE_AE_ROI_LEFT:
            return roi.x0_left;
        case OB_FRAME_METADATA_TYPE_AE_ROI_TOP:
            return roi.y0_top;
        case OB_FRAME_METADATA_TYPE_AE_ROI_RIGHT:
            return roi.x1_right;
        case OB_FRAME_METADATA_TYPE_AE_ROI_BOTTOM:
            return roi.y1_bottom;
        default:
            return 0;
        }
    }

    void ensurePropertyServer() {
        if(propertyServer_) {
            return;
        }
        auto propertyServer = device_->getPropertyServer();
        if(propertyServer->isPropertySupported(propertyId_, PROP_OP_READ, PROP_ACCESS_USER)) {
            registerSensorStateCallback(propertyServer.get());
        }
        // PropertyServer can outlive individual parsers.
        auto weakSelf = std::weak_ptr<P157GPropertyMetadataParser>(shared_from_this());
        if(propertyServer->isPropertySupported(propertyId_, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            propertyServer->registerAccessCallback(propertyId_, [weakSelf](uint32_t, const uint8_t *data, size_t size, PropertyOperationType) {
                if(auto self = weakSelf.lock()) {
                    const bool roi = self->isRoi();
                    if(data && size >= (roi ? sizeof(OBRegionOfInterest) : sizeof(OBPropertyValue))) {
                        self->data_ = roi ? self->parseStructurePropertyValue(data) : self->parsePropertyValue(data);
                    }
                }
            });
        }
        propertyServer_ = propertyServer.get();
    }

    void registerSensorStateCallback(const std::shared_ptr<IPropertyServer> &propertyServer) {
        if(!isRoi() || metadataType_ != OB_FRAME_METADATA_TYPE_AE_ROI_LEFT) {
            return;
        }
        auto sensor     = device_->getComponentT<VideoSensor>(OB_DEV_COMPONENT_COLOR_SENSOR);
        auto weakServer = std::weak_ptr<IPropertyServer>(propertyServer);
        sensor->registerStreamStateChangedCallback([weakServer](OBStreamState state, const std::shared_ptr<const StreamProfile> &) {
            if(state == STREAM_STATE_STREAMING) {
                if(auto server = weakServer.lock()) {
                    server->getStructureDataT<OBRegionOfInterest>(OB_STRUCT_COLOR_AE_ROI);
                }
            }
        });
    }

    IDevice                         *device_;
    OBFrameMetadataType              metadataType_;
    OBPropertyID                     propertyId_;
    std::atomic<int64_t>             data_{ 0 };
    std::atomic<bool>                initPropertyValue_{ true };
    std::shared_ptr<IPropertyServer> propertyServer_;
    std::mutex                       mutex_;
};

class P157GFrameRateMetadataParser : public IFrameMetadataParser {
public:
    explicit P157GFrameRateMetadataParser(bool preferRecordedFps) : preferRecordedFps_(preferRecordedFps) {}

    int64_t getValue(const uint8_t *metadata, size_t dataSize) override {
        if(preferRecordedFps_ && metadata && dataSize >= sizeof(P157GColorUvcMetadata)) {
            return reinterpret_cast<const P157GColorUvcMetadata *>(metadata)->actual_fps;
        }
        return 0;
    }

    int64_t getValue(const Frame &frame) override {
        const auto recordedFps = getValue(frame.getMetadata(), frame.getMetadataSize());
        if(recordedFps > 0) {
            return recordedFps;
        }

        return frame.is<VideoFrame>() && frame.getStreamProfile() ? frame.as<VideoFrame>()->getFps() : 0;
    }

    bool isSupported(const uint8_t *, size_t) override {
        // The frame profile also supplies FPS when recorded metadata is missing.
        return true;
    }

private:
    const bool preferRecordedFps_;
};

}  // namespace libobsensor
