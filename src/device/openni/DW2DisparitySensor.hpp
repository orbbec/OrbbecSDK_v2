
#pragma once

#include "OpenNIDisparitySensor.hpp"
#include "InternalTypes.hpp"

#include <map>

namespace libobsensor {

class DW2DisparitySensor : public OpenNIDisparitySensor {
public:
    DW2DisparitySensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend);
    ~DW2DisparitySensor() noexcept override;

    void start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) override;
    void stop() override;
    void setFrameRecordingCallback(FrameCallback callback) override;
    void initProfileVirtualRealMap();

protected:
    std::shared_ptr<const StreamProfile> getRestartStreamProfile() const override;

private:
    std::shared_ptr<const StreamProfile>                                                 requestedProfile_;
    std::map<std::shared_ptr<const StreamProfile>, std::shared_ptr<const StreamProfile>> profileVirtualRealMap_;
    std::map<std::shared_ptr<const StreamProfile>, OpenNIFrameProcessParam>              profileProcessParamMap_;

    std::shared_ptr<OpenNIStageCallback> stageCallback_;
};
}  // namespace libobsensor