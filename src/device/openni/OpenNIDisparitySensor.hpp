// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "sensor/video/VideoSensor.hpp"
#include "component/frameprocessor/FrameProcessor.hpp"
#include "utils/AtomicSharedPtr.hpp"
#include <mutex>
#include <vector>

namespace libobsensor {
struct OpenNIDepthRecordingConfig {
    OpenNIFrameProcessParam processParam;
    OBD2CProfile            d2cProfile;
    bool                    matchD2CTargetResolution;
};

// Applies the device profile before D2C and hands the result to the recorder before geometric transforms.
class OpenNIStageCallback {
public:
    void configure(std::shared_ptr<const StreamProfile> outputProfile, bool hardwareD2CEnabled);
    void setRecordingCallback(FrameCallback callback);
    bool process(const std::shared_ptr<Frame> &frame, FrameProcessorStage stage, bool hardwareD2CApplied);

private:
    std::shared_ptr<const StreamProfile> outputProfile_;
    std::shared_ptr<const StreamProfile> d2cSourceProfile_;
    std::shared_ptr<const StreamProfile> d2cInputProfile_;
    bool                                 hardwareD2CEnabled_ = false;
    std::mutex                           recordingCallbackMutex_;
    FrameCallback                        recordingCallback_;
};

class OpenNIDisparitySensor : public VideoSensor {
public:
    OpenNIDisparitySensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend);
    ~OpenNIDisparitySensor() noexcept override;

    void start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) override;

    void updateFormatFilterConfig(const std::vector<FormatFilterConfig> &configs) override;

    void markOutputDisparityFrame(bool enable);

    void setDepthUnit(float unit);

    void setFrameProcessor(std::shared_ptr<FrameProcessor> frameProcessor);

    OpenNIFrameProcessParam getCurrentFrameProcessParam() {
        return currentProcessParam_;
    }

    std::shared_ptr<const OpenNIDepthRecordingConfig> getDepthRecordingConfig() const;

    void setFrameProcessParam(OpenNIFrameProcessParam currentProcessParam) {
        playbackProcessParam_.clear();
        playbackProcessParam_.push_back(currentProcessParam);
    }

protected:
    void outputFrame(std::shared_ptr<Frame> frame) override;

    void convertProfileAsDisparityBasedProfile();
    void setDepthRecordingConfig(const DepthFrameProcessor &processor, bool hardwareD2CEnabled);

protected:
    bool outputDisparityFrame_ = false;

    float depthUnit_ = 1.0f;

    OpenNIFrameProcessParam              currentProcessParam_ = { 1, 0, 0, 0, 0, 0, 0 };
    std::vector<OpenNIFrameProcessParam> playbackProcessParam_;

private:
    AtomicSharedPtr<const OpenNIDepthRecordingConfig> depthRecordingConfig_;
};
}  // namespace libobsensor
