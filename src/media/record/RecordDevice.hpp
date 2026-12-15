// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "IDevice.hpp"
#include "frame/FrameQueue.hpp"
#include "ros/RosbagWriter.hpp"
#include "ros/OpenNIRecordingState.hpp"
#include <array>
#include "component/property/PropertyHelper.hpp"

#include <queue>
#include <mutex>
#include <memory>
#include <string>
#include <map>
#include <atomic>

namespace libobsensor {

class OpenNIDisparitySensor;

class RecordDevice : public std::enable_shared_from_this<RecordDevice> {
public:
    RecordDevice(std::shared_ptr<IDevice> device, const std::string &filePath, bool compressionsEnabled = true);
    virtual ~RecordDevice() noexcept;

    // Registers the per-sensor recording callbacks. Must be called after the RecordDevice is owned
    // by a std::shared_ptr (it relies on shared_from_this), i.e. right after make_shared.
    void init();

    void pause();
    void resume();

private:
    template <typename T> void writePropertyT(uint32_t id) {
        auto server = device_->getPropertyServer();
        if(!server->isPropertySupported(id, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            LOG_DEBUG("Property {} is not supported by device, skipping recording value", id);
            return;
        }

        try {
            T                    value = server->getPropertyValueT<T>(id);
            std::vector<uint8_t> data(sizeof(T));
            data.assign(reinterpret_cast<uint8_t *>(&value), reinterpret_cast<uint8_t *>(&value) + sizeof(T));
            writer_->writeProperty(id, data.data(), static_cast<uint32_t>(data.size()));
            writeProperyRangeT<T>(id);
        }
        catch(const std::exception &e) {
            LOG_WARN("Failed to record property: {}, message: {}", id, e.what());
        }
    }

    // Records the given value instead of the live one, for properties whose effect is already applied to the recorded pixels.
    // The range is still taken from the device so that playback keeps the property writable.
    template <typename T> void writePropertyT(uint32_t id, const T &value) {
        auto server = device_->getPropertyServer();
        if(!server->isPropertySupported(id, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            LOG_DEBUG("Property {} is not supported by device, skipping recording value", id);
            return;
        }

        try {
            std::vector<uint8_t> data(sizeof(T));
            data.assign(reinterpret_cast<const uint8_t *>(&value), reinterpret_cast<const uint8_t *>(&value) + sizeof(T));
            writer_->writeProperty(id, data.data(), static_cast<uint32_t>(data.size()));
            writeProperyRangeT<T>(id);
        }
        catch(const std::exception &e) {
            LOG_WARN("Failed to record property: {}, message: {}", id, e.what());
        }
    }

    template <typename T> void writeProperyRangeT(uint32_t id) {
        auto server = device_->getPropertyServer();
        if(!server->isPropertySupported(id, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            LOG_DEBUG("Property {} is not supported by device, skipping recording range", id);
            return;
        }

        try {
            auto                 range = server->getPropertyRangeT<T>(id);
            std::vector<uint8_t> data(sizeof(range));
            data.assign(reinterpret_cast<uint8_t *>(&range), reinterpret_cast<uint8_t *>(&range) + sizeof(range));
            writer_->writeProperty(id + rangeOffset_, data.data(), static_cast<uint32_t>(data.size()));
        }
        catch(const std::exception &e) {
            LOG_WARN("Failed to record property range: {}, message: {}", id, e.what());
        }
    }
    void writeVersionProperty();
    void writeFilterProperty();
    void writeFrameGeometryProperty();
    void writeMetadataProperty();
    void writeExposureAndGainProperty();
    void writeCalibrationParamProperty();
    void writeDepthWorkModeProperty();
    void writeDepthPostFilterParamProperty();
    void writeMultiDeviceSyncConfigProperty();
    void writeOpenNIDepthProcessorParams();
    void writeAllProperties();

    template <typename T> void writePropertyValue(uint32_t id, const T &value) {
        writer_->writeProperty(id, reinterpret_cast<const uint8_t *>(&value), sizeof(value));
    }

    void initOpenNIRecordingProperties();
    void endOpenNIRecording();
    void onFrameRecordingCallback(std::shared_ptr<const Frame>);
    bool captureOpenNIStreamState(OBSensorType sensor, const std::shared_ptr<const VideoFrame> &frame);

    struct RecordingProfile {
        std::shared_ptr<const VideoStreamProfile> profile;
        OpenNIRecordingState                      state;
        float                                     depthUnit;
        std::array<uint8_t, 11>                   d2cProfile;
    };
    struct OpenNIRecordingProperty {
        int  value       = 0;
        bool initialized = false;
        bool recorded    = false;
    };
    struct OpenNIRecordingProperties {
        std::mutex                                  mutex;
        std::map<uint32_t, OpenNIRecordingProperty> values;
        std::atomic<bool>                           changed{ false };
    };
    std::shared_ptr<OpenNIRecordingProperties> openNIRecordingProperties_;
    std::weak_ptr<OpenNIDisparitySensor>       openNIDepthSensor_;
    std::vector<std::weak_ptr<ISensor>>        openNIRecordingSensors_;
    uint64_t                                   openNIPropertyCallbackToken_ = 0;
    std::map<OBSensorType, RecordingProfile>   openNIProfiles_;
    bool                                       openNIRecording_ = false;
    std::atomic<bool>                          recordingConfigurationChanged_{ false };

    void initializeSensorOnce(OBSensorType sensorType);
    void initializeFrameQueueOnce(OBSensorType sensorType, std::shared_ptr<const Frame> frame);

    void stopRecord();

private:
    std::shared_ptr<IDevice> device_;
    std::string              filePath_;
    bool                     isCompressionsEnabled_;
    size_t                   maxFrameQueueSize_;
    std::atomic<bool>        isPaused_;
    std::shared_ptr<IWriter> writer_;
    std::mutex               frameCallbackMutex_;
    std::mutex               frameQueueInitMutex_;

    std::map<OBSensorType, std::shared_ptr<FrameQueue<const Frame>>> frameQueueMap_;
    std::map<OBSensorType, std::unique_ptr<std::once_flag>>          sensorOnceFlags_;

    const uint32_t rangeOffset_       = UINT16_MAX;  // used to record property range
    const uint32_t versionPropertyId_ = 0;           // used to record version of recording file
};
}  // namespace libobsensor

#ifdef __cplusplus
extern "C" {
#endif

struct ob_record_device_t {
    std::shared_ptr<libobsensor::RecordDevice> recorder;
};

#ifdef __cplusplus
}  // extern "C"
#endif
