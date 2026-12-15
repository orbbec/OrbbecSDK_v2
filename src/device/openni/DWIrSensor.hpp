#pragma once

#include "sensor/video/VideoSensor.hpp"
#include "OpenNIDisparitySensor.hpp"

#include <map>
#include <memory>

namespace libobsensor {

class DWIrSensor : public VideoSensor {
public:
    DWIrSensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend);
    ~DWIrSensor() noexcept override;

    void start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) override;
    void stop() override;

    void setFrameRecordingCallback(FrameCallback callback) override;

    void initProfileVirtualRealMap();

protected:
    std::shared_ptr<const StreamProfile> getRestartStreamProfile() const override;

private:
    std::shared_ptr<const StreamProfile>                                                 requestedProfile_;
    std::map<std::shared_ptr<const StreamProfile>, std::shared_ptr<const StreamProfile>> profileVirtualRealMap_;

    std::shared_ptr<OpenNIStageCallback> stageCallback_;
};
}  // namespace libobsensor
