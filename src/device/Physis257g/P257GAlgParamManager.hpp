// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "component/param/AlgParamManager.hpp"
#include <memory>
#include <mutex>
#include <vector>

namespace libobsensor {
class IDevice;

class P257GAlgParamManager : public DisparityAlgParamManagerBase {
public:
    P257GAlgParamManager(IDevice *owner);
    virtual ~P257GAlgParamManager() noexcept override = default;

    void                             bindIntrinsic(std::vector<std::shared_ptr<const StreamProfile>> streamProfileList) override;
    void                             reFetchDisparityParams();
    const std::vector<OBD2CProfile> &getD2CProfileList() const override;

    void getCalibrationTemperatures(float &leftTemperature, float &rightTemperature) const;
    void getTemperatureCoefficients(float &leftCoefficient, float &rightCoefficient) const;
    void getFirmwareStereoCalibration(OBCameraParam &calibration) const;

    void buildD2CProfiles(const std::vector<OBCameraParam> &calibrations);

private:
    void fetchParamFromDevice() override;
    void registerBasicExtrinsics() override;

    void loadCameraCalibrationParams();
    void loadIMUCalibrationParam();

    // Convert flattened firmware calibration data to SDK camera parameters.
    OBCameraParam convertCustomAlignParams(const CustomAlignParams &params);

private:
    mutable std::mutex paramMutex_;
    float              calibrationTemperatures_[2]{};
    float              temperatureCoefficients_[2]{};
};

}  // namespace libobsensor
