// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once
#include "DeviceBase.hpp"
#include "IDeviceManager.hpp"

#include <map>
#include <memory>

namespace libobsensor {

class P157GDevice : public DeviceBase {
public:
    P157GDevice(const std::shared_ptr<const IDeviceEnumInfo> &info);
    virtual ~P157GDevice() noexcept override;

    std::vector<std::shared_ptr<IFilter>> createRecommendedPostProcessingFilters(OBSensorType type) override;

private:
    void init() override;
    void initSensorList();
    void initProperties();

    void fetchDeviceInfo() override;

    std::shared_ptr<const StreamProfile> loadDefaultStreamProfile(OBSensorType sensorType);

private:
    uint64_t deviceTimeFreq_ = 1000;     // milliseconds
    uint64_t frameTimeFreq_  = 1000000;
};

}  // namespace libobsensor
