#pragma once

#include "OpenNIDisparitySensor.hpp"
#include "InternalTypes.hpp"

#include <map>
#include <mutex>

namespace libobsensor {

class DWDisparitySensor : public OpenNIDisparitySensor {
public:
    DWDisparitySensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend);
    ~DWDisparitySensor() noexcept override;

    void start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) override;
    void setFrameRecordingCallback(FrameCallback callback) override;
    void initProfileProcessParam();

private:
    std::map<std::shared_ptr<const StreamProfile>, std::shared_ptr<const StreamProfile>> profileVirtualRealMap_;
    std::map<std::shared_ptr<const StreamProfile>, OpenNIFrameProcessParam>              profileProcessParamMap_;

    FrameCallback processedFrameRecordingCallback_;
    std::mutex    processedFrameRecordingCallbackMutex_;
};
}  // namespace libobsensor
