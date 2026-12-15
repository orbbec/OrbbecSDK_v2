// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.
#pragma once
#include "IFilter.hpp"
#include "IStereoModelController.hpp"
#include "libobsensor/h/ObTypes.h"
#include "stereo/StereoModel.hpp"

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

namespace libobsensor {

class StereoModelFilter : public IFilterBase, public IStereoModelController {
public:
    StereoModelFilter();
    virtual ~StereoModelFilter() noexcept override;

    void                   updateConfig(std::vector<std::string> &params) override;
    void                   setConfigData(void *data, uint32_t size) override;
    const std::string     &getConfigSchema() const override;
    void                   reset() override;
    std::shared_ptr<Frame> process(std::shared_ptr<const Frame> frame) override;

    bool prepare(uint32_t inputWidth, uint32_t inputHeight, uint32_t outputWidth, uint32_t outputHeight) override;
    void configureStereoModel(OBStereoModelType modelType) override;
    bool setDepthTruncationRange(bool enable, uint16_t minMm, uint16_t maxMm) override;
    void setStereoRectifyMode(OBStereoRectifyMode mode) override;
    void setStereoCalibration(const OBCameraParam &calibration) override;
    void setTemperatureCompensation(float leftCalibrationTemperature, float rightCalibrationTemperature, float leftCoefficient,
                                    float rightCoefficient) override;
    bool getD2CCalibrations(std::vector<OBCameraParam> &calibrations) override;
    bool getPreRectifiedCalibration(OBCameraParam &calibration) override;

    bool startSession() override;
    void stopSession() override;

private:
    struct PreparedTask {
        std::shared_ptr<Frame> leftFrame;
        std::shared_ptr<Frame> rightFrame;
        uint32_t               outputWidth          = 0;
        uint32_t               outputHeight         = 0;
        bool                   preRectifiedLeft     = false;
        bool                   preRectifiedRight    = false;
        bool                   outputDepth          = true;
        bool                   outputDisparity      = false;
        bool                   outputRectifiedColor = true;
    };

    bool ensureInitialized();

    std::shared_ptr<Frame> executePreparedTask(const PreparedTask &task);
    bool                   ensureRectifiedDeviceBuffers(size_t bytes, bool preRectified);
    void                   releaseRectifiedDeviceBuffers() noexcept;

    void startInferWorkerLocked();
    void stopInferWorkerLocked();
    void inferWorkerLoop();
    bool tryEnqueueTask(PreparedTask &task, bool &wasPrimedBefore);
    bool tryPopResult(std::shared_ptr<Frame> &result);

private:
    std::mutex          mutex_;
    OBStereoModelType   modelType_       = OB_STEREO_MODEL_MEDIUM;
    OBStereoRectifyMode rectifyMode_     = OB_STEREO_RECTIFY_MODE_CROP;

    float confidenceThreshold_;
    float truncationDistanceMm_;
    float truncationMinMm_ = 0.0f;
    float truncationMaxMm_ = 0.0f;  // Zero means the custom range is disabled.

    uint32_t configuredInputWidth_   = 0;
    uint32_t configuredInputHeight_  = 0;
    uint32_t configuredOutputWidth_  = 0;
    uint32_t configuredOutputHeight_ = 0;

    bool preRectifiedLeft_     = false;
    bool preRectifiedRight_    = false;
    bool outputDepth_          = true;
    bool outputColor_          = true;
    bool outputDisparity_      = false;
    bool outputRectifiedColor_ = true;

    OBCameraParam firmwareCameraParam_;
    double        calibrationTemperatures_[2] = { 0.0, 0.0 };
    double        temperatureCoefficients_[2] = { 0.0, 0.0 };

    bool                                 initialized_ = false;
    stereo::StereoCalibration            rectifiedCalibration_;
    std::vector<OBCameraParam>           d2cCalibrations_;
    std::shared_ptr<stereo::StereoModel> stereoModel_;

    // The inference worker is the sole owner of these buffers.
    std::vector<uint8_t> workerRectifiedLeftRgb_;
    std::vector<uint8_t> workerRectifiedRightRgb_;
    uint8_t             *rectifiedLeftDevice_     = nullptr;
    uint8_t             *rectifiedRightDevice_    = nullptr;
    size_t               rectifiedDeviceBytes_    = 0;
    uint8_t             *preRectifiedLeftDevice_  = nullptr;
    uint8_t             *preRectifiedRightDevice_ = nullptr;
    // Keep at most two results to bound latency while preserving output order.
    std::thread                        inferWorker_;
    std::mutex                         inferMutex_;
    std::condition_variable            inferInputCv_;
    std::queue<PreparedTask>           inferInputQueue_;
    std::queue<std::shared_ptr<Frame>> inferOutputQueue_;
    std::exception_ptr                 inferWorkerException_;
    bool                               inferWorkerStarted_ = false;
    bool                               inferWorkerStop_    = false;
    bool                               pipelinePrimed_     = false;
};

}  // namespace libobsensor
