// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once
#include "DeviceBase.hpp"
#include "IDeviceManager.hpp"
#include "IFrameTimestamp.hpp"

#include <functional>
#include <map>
#include <memory>

namespace libobsensor {

class P257GDevice : public DeviceBase {
public:
    P257GDevice(const std::shared_ptr<const IDeviceEnumInfo> &info);
    virtual ~P257GDevice() noexcept override;

    std::vector<std::shared_ptr<IFilter>> createRecommendedPostProcessingFilters(OBSensorType type) override;

    // Override sensor access methods to support OB_SENSOR_COLOR alias
    DeviceComponentPtr<ISensor> getSensor(OBSensorType type) override;
    bool                        isSensorExists(OBSensorType type) const override;
    std::vector<OBSensorType>   getSensorTypeList() const override;

    void postInitialize() override;

private:
    void init() override;
    void initSensorList();
    void initProperties();
    void initSensorStreamProfile(std::shared_ptr<ISensor> sensor);

    void fetchDeviceInfo() override;

    std::shared_ptr<const StreamProfile> loadDefaultStreamProfile(OBSensorType sensorType);

private:
    const uint64_t                                              deviceTimeFreq_ = 1000;     // in ms
    const uint64_t                                              frameTimeFreq_  = 1000000;  // in us
    bool                                                        isGmslDevice_;
    std::function<std::shared_ptr<IFrameTimestampCalculator>()> videoFrameTimestampCalculatorCreator_;
};

}  // namespace libobsensor
