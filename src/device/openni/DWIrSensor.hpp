#pragma once

#include "sensor/video/VideoSensor.hpp"

#include <map>
#include <memory>
#include <mutex>

namespace libobsensor {

class DWIrSensor : public VideoSensor {
public:
    DWIrSensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend);
    ~DWIrSensor() noexcept override;

    void start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) override;

    void setFrameRecordingCallback(FrameCallback callback) override;

    void initProfileVirtualRealMap();

private:
    std::map<std::shared_ptr<const StreamProfile>, std::shared_ptr<const StreamProfile>> profileVirtualRealMap_;

    FrameCallback processedFrameRecordingCallback_;
    std::mutex    processedFrameRecordingCallbackMutex_;
};
}  // namespace libobsensor
