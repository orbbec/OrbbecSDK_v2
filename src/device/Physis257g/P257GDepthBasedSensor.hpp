// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "sensor/video/VideoSensor.hpp"

namespace libobsensor {
class P257GDepthBasedSensor : public VideoSensor {
public:
    P257GDepthBasedSensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend);
    virtual ~P257GDepthBasedSensor() noexcept override;

    void  updateFormatFilterConfig(const std::vector<FormatFilterConfig> &configs) override;
    void  setStreamProfileList(const StreamProfileList &profileList) override;
    void  setFrameProcessor(std::shared_ptr<FrameProcessor> frameProcessor);
    void  setDepthUnit(float unit);
    float getDepthUnit() const;

protected:
    void outputFrame(std::shared_ptr<Frame> frame) override;

private:
    void initializeStreamProfiles();
    void convertDepthProfilesToDisparityProfiles();
    void bindProfileParams();
    void bindActiveProfileParams();
    void syncActiveCalibrationFromFrame(const std::shared_ptr<Frame> &frame);
    void outputDisparityFrame(std::shared_ptr<Frame> frame);

private:
    float    depthUnit_       = 1.0f;
    uint64_t boundProfileId_  = 0;
    uint64_t warnedProfileId_ = 0;
};

}  // namespace libobsensor
