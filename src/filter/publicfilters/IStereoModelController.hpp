#pragma once

#include "libobsensor/h/ObTypes.h"
#include <vector>

namespace libobsensor {

class IStereoModelController {
public:
    virtual ~IStereoModelController() noexcept = default;

    virtual bool prepare(uint32_t inputWidth, uint32_t inputHeight, uint32_t outputWidth, uint32_t outputHeight) = 0;
    virtual void configureStereoModel(OBStereoModelType modelType)                                               = 0;

    virtual void setStereoRectifyMode(OBStereoRectifyMode mode)                       = 0;
    virtual void setStereoCalibration(const OBCameraParam &calibration)               = 0;
    virtual void setTemperatureCompensation(float leftCalibrationTemperature, float rightCalibrationTemperature, float leftCoefficient,
                                            float rightCoefficient)                   = 0;
    virtual bool setDepthTruncationRange(bool enable, uint16_t minMm, uint16_t maxMm) = 0;

    virtual bool getD2CCalibrations(std::vector<OBCameraParam> &calibrations) = 0;
    virtual bool getPreRectifiedCalibration(OBCameraParam &calibration)       = 0;

    virtual bool startSession() = 0;
    virtual void stopSession()  = 0;
};

}  // namespace libobsensor
