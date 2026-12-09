// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "metadata/FrameMedatadaParser.hpp"
#include "metadata/FrameMedatadaTypes.hpp"
#include "P257GMetadataTypes.hpp"
#include "IDevice.hpp"
#include "frame/Frame.hpp"
#include "logger/LoggerInterval.hpp"
#include "sensor/video/VideoSensor.hpp"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

namespace libobsensor {

template <typename T> class P257GMetadataTimestampParser : public IFrameMetadataParser {
public:
    P257GMetadataTimestampParser() {}
    virtual ~P257GMetadataTimestampParser() noexcept override = default;

    int64_t getValue(const uint8_t *metadata, size_t dataSize) override {
        if(!isSupported(metadata, dataSize)) {
            LOG_WARN_INTVL("Timestamp metadata missing.");
            return -1;
        }
        const auto md = reinterpret_cast<const T *>(metadata);
        return static_cast<int64_t>(md->timestamp_sof_sec) * 1000000 + md->timestamp_sof_nsec / 1000 - md->timestamp_offset_usec;
    }

    bool isSupported(const uint8_t *metadata, size_t dataSize) override {
        (void)metadata;
        return dataSize >= sizeof(T);
    }
};

class P257GColorMetadataSensorTimestampParser : public IFrameMetadataParser {
public:
    P257GColorMetadataSensorTimestampParser() {}
    virtual ~P257GColorMetadataSensorTimestampParser() noexcept override = default;

    int64_t getValue(const uint8_t *metadata, size_t dataSize) override {
        if(!isSupported(metadata, dataSize)) {
            LOG_WARN_INTVL("Timestamp metadata missing.");
            return -1;
        }
        const auto md = reinterpret_cast<const P257GColorUvcMetadata *>(metadata);
        return static_cast<int64_t>(md->timestamp_sof_sec) * 1000000 + md->timestamp_sof_nsec / 1000 - md->timestamp_offset_usec
               + md->sensor_timestamp_offset_usec;
    }

    bool isSupported(const uint8_t *metadata, size_t dataSize) override {
        (void)metadata;
        return dataSize >= sizeof(P257GColorUvcMetadata);
    }
};

template <typename Metadata> class P257GFrameRateMetadataParser : public IFrameMetadataParser {
public:
    explicit P257GFrameRateMetadataParser(bool preferRecordedFps) : preferRecordedFps_(preferRecordedFps) {}

    int64_t getValue(const uint8_t *metadata, size_t dataSize) override {
        if(preferRecordedFps_ && metadata && dataSize >= sizeof(Metadata)) {
            return reinterpret_cast<const Metadata *>(metadata)->actual_fps;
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

// Like G330, settings metadata reports the current property cache, not a per-frame measurement.
// Initialize lazily because the container can be created before initProperties().
class P257GMetadataParserBase : public IFrameMetadataParser, public std::enable_shared_from_this<P257GMetadataParserBase> {
public:
    P257GMetadataParserBase(IDevice *device, OBFrameMetadataType type, const std::multimap<OBPropertyID, std::vector<OBFrameMetadataType>> metadataTypeIdMap,
                            OBSensorType sensorType)
        : device_(device),
          metadataType_(type),
          propertyId_(static_cast<OBPropertyID>(0)),
          sensorId_(sensorType == OB_SENSOR_COLOR_RIGHT ? OB_DEV_COMPONENT_RIGHT_COLOR_SENSOR
                    : sensorType == OB_SENSOR_COLOR     ? OB_DEV_COMPONENT_COLOR_SENSOR
                                                        : OB_DEV_COMPONENT_LEFT_COLOR_SENSOR) {
        for(const auto &item: metadataTypeIdMap) {
            const auto &types = item.second;
            if(std::find(types.begin(), types.end(), type) != types.end()) {
                propertyId_ = item.first;
                break;
            }
        }
    }

    virtual ~P257GMetadataParserBase() noexcept override = default;

    int64_t getValue(const uint8_t *, size_t) override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensurePropertyServer();
        const auto propertyId = getPropertyId();
        if(!propertyServer_->isPropertySupported(propertyId, PROP_OP_READ, PROP_ACCESS_USER)) {
            return -1;
        }
        if(initPropertyValue_.exchange(false)) {
            try {
                if(isRoi()) {
                    auto data = propertyServer_->getStructureData(propertyId, PROP_ACCESS_USER);
                    if(data.size() < sizeof(OBRegionOfInterest)) {
                        LOG_WARN_INTVL("Incomplete AE ROI metadata.");
                        initPropertyValue_ = true;
                        return -1;
                    }
                    data_ = parseStructurePropertyValue(data.data());
                }
                else {
                    OBPropertyValue data = {};
                    propertyServer_->getPropertyValue(propertyId, &data, PROP_ACCESS_USER);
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
        // Failed reads do not change the device's advertised metadata support.
        return propertyServer_->isPropertySupported(getPropertyId(), PROP_OP_READ, PROP_ACCESS_USER);
    }

private:
    OBPropertyID getPropertyId() const {
        if(sensorId_ != OB_DEV_COMPONENT_RIGHT_COLOR_SENSOR) {
            return propertyId_;
        }
        switch(propertyId_) {
        case OB_PROP_COLOR_AUTO_EXPOSURE_BOOL:
            return OB_PROP_COLOR_RIGHT_AUTO_EXPOSURE_BOOL;
        case OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL:
            return OB_PROP_COLOR_RIGHT_AUTO_WHITE_BALANCE_BOOL;
        case OB_PROP_COLOR_WHITE_BALANCE_INT:
            return OB_PROP_COLOR_RIGHT_WHITE_BALANCE_INT;
        case OB_PROP_COLOR_BRIGHTNESS_INT:
            return OB_PROP_COLOR_RIGHT_BRIGHTNESS_INT;
        case OB_PROP_COLOR_CONTRAST_INT:
            return OB_PROP_COLOR_RIGHT_CONTRAST_INT;
        case OB_PROP_COLOR_SATURATION_INT:
            return OB_PROP_COLOR_RIGHT_SATURATION_INT;
        case OB_PROP_COLOR_SHARPNESS_INT:
            return OB_PROP_COLOR_RIGHT_SHARPNESS_INT;
        case OB_PROP_COLOR_BACKLIGHT_COMPENSATION_INT:
            return OB_PROP_COLOR_RIGHT_BACKLIGHT_COMPENSATION_INT;
        case OB_PROP_COLOR_POWER_LINE_FREQUENCY_INT:
            return OB_PROP_COLOR_RIGHT_POWER_LINE_FREQUENCY_INT;
        case OB_STRUCT_COLOR_AE_ROI:
            return OB_STRUCT_COLOR_RIGHT_AE_ROI;
        default:
            return propertyId_;
        }
    }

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
        auto       propertyServer = device_->getPropertyServer();
        const auto propertyId     = getPropertyId();
        if(propertyServer->isPropertySupported(propertyId, PROP_OP_READ, PROP_ACCESS_USER)) {
            registerSensorStateCallback(propertyServer.get());
        }
        // PropertyServer retains callbacks after individual parsers can be released.
        auto weakSelf = std::weak_ptr<P257GMetadataParserBase>(shared_from_this());
        if(propertyServer->isPropertySupported(propertyId, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            propertyServer->registerAccessCallback(propertyId, [weakSelf](uint32_t, const uint8_t *data, size_t size, PropertyOperationType) {
                if(auto self = weakSelf.lock()) {
                    const bool roi = self->isRoi();
                    if(data && size >= (roi ? sizeof(OBRegionOfInterest) : sizeof(OBPropertyValue))) {
                        self->data_ = roi ? self->parseStructurePropertyValue(data) : self->parsePropertyValue(data);
                    }
                }
            });
        }
        // Firmware may synchronize a left write to the right without a right-property callback.
        // Invalidate the right cache and read the actual right property on the next query.
        if(propertyId != propertyId_ && propertyServer->isPropertySupported(propertyId_, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            propertyServer->registerAccessCallback(propertyId_, [weakSelf](uint32_t, const uint8_t *, size_t, PropertyOperationType operation) {
                if(operation == PROP_OP_WRITE) {
                    if(auto self = weakSelf.lock()) {
                        self->initPropertyValue_ = true;
                    }
                }
            });
        }
        if(propertyServer->isPropertySupported(OB_PROP_COLOR_SETTINGS_SYNC_BOOL, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            propertyServer->registerAccessCallback(OB_PROP_COLOR_SETTINGS_SYNC_BOOL,
                                                   [weakSelf](uint32_t, const uint8_t *data, size_t size, PropertyOperationType) {
                                                       if(data && size >= sizeof(OBPropertyValue)) {
                                                           if(auto self = weakSelf.lock()) {
                                                               self->initPropertyValue_ = true;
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
        // Same ROI refresh as G330, bound to this color sensor's own ROI property.
        auto       sensor     = device_->getComponentT<VideoSensor>(sensorId_);
        auto       weakServer = std::weak_ptr<IPropertyServer>(propertyServer);
        const auto propertyId = getPropertyId();
        sensor->registerStreamStateChangedCallback([weakServer, propertyId](OBStreamState state, const std::shared_ptr<const StreamProfile> &) {
            if(state == STREAM_STATE_STREAMING) {
                if(auto server = weakServer.lock()) {
                    server->getStructureDataT<OBRegionOfInterest>(propertyId);
                }
            }
        });
    }

    IDevice            *device_;
    OBFrameMetadataType metadataType_;
    // Canonical left-color property; getPropertyId() resolves the right-color mapping.
    OBPropertyID                     propertyId_;
    DeviceComponentId                sensorId_;
    std::shared_ptr<IPropertyServer> propertyServer_;
    std::mutex                       mutex_;
    std::atomic<int64_t>             data_{ 0 };
    std::atomic<bool>                initPropertyValue_{ true };
};

class P257GColorMetadataParser : public P257GMetadataParserBase {
public:
    P257GColorMetadataParser(IDevice *device, OBFrameMetadataType type, OBSensorType sensorType)
        : P257GMetadataParserBase(device, type, initMetadataTypeIdMap(OB_SENSOR_COLOR), sensorType) {}
    virtual ~P257GColorMetadataParser() override = default;
};

}  // namespace libobsensor
