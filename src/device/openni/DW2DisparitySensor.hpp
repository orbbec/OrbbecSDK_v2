
#pragma once

#include "OpenNIDisparitySensor.hpp"
#include "InternalTypes.hpp"

#include <map>
#include <mutex>

namespace libobsensor {

class DW2DisparitySensor : public OpenNIDisparitySensor {
public:
    DW2DisparitySensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend);
    ~DW2DisparitySensor() noexcept override;

    void start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) override;
    void setFrameRecordingCallback(FrameCallback callback) override;
    void initProfileVirtualRealMap();

private:
    std::map<std::shared_ptr<const StreamProfile>, std::shared_ptr<const StreamProfile>> profileVirtualRealMap_;
    std::map<std::shared_ptr<const StreamProfile>, OpenNIFrameProcessParam>              profileProcessParamMap_;

    FrameCallback processedFrameRecordingCallback_;
    std::mutex    processedFrameRecordingCallbackMutex_;
};
}  // namespace libobsensor