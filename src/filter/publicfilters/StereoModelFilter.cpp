// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "StereoModelFilter.hpp"

#include "Physis257g/P257GVirtualProfileRegistry.hpp"
#include "frame/FrameFactory.hpp"
#include "stream/StreamProfile.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "exception/ObException.hpp"
#include "logger/LoggerInterval.hpp"
#include "stereo/StereoManager.hpp"
#include "utils/StringUtils.hpp"
#include "libobsensor/h/ObTypes.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <cuda_runtime_api.h>
#else
#include <dlfcn.h>
#endif

namespace libobsensor {

namespace {
#ifndef _WIN32
// Load libcudart dynamically so SDK builds do not require the CUDA toolkit.
typedef int           cudaError_t;
constexpr cudaError_t cudaSuccess           = 0;
constexpr cudaError_t kCudaRuntimeNotLoaded = 1;

class CudaRuntimeApi {
public:
    typedef cudaError_t (*MallocFn)(void **, size_t);
    typedef cudaError_t (*FreeFn)(void *);
    typedef const char *(*GetErrorStringFn)(cudaError_t);

    CudaRuntimeApi() {
        static const char *kLibraryNames[] = { "libcudart.so.13",
                                               "libcudart.so.12",
                                               "libcudart.so",
                                               "libcudart.so.1",
                                               "/usr/local/cuda/lib64/libcudart.so.13",
                                               "/usr/local/cuda/lib64/libcudart.so.12" };
        for(const char *name: kLibraryNames) {
            handle_ = dlopen(name, RTLD_NOW | RTLD_GLOBAL);
            if(!handle_) {
                continue;
            }

            mallocFn         = resolve<MallocFn>("cudaMalloc");
            freeFn           = resolve<FreeFn>("cudaFree");
            getErrorStringFn = resolve<GetErrorStringFn>("cudaGetErrorString");
            if(mallocFn && freeFn && getErrorStringFn) {
                // Keep libcudart loaded for the process lifetime.
                return;
            }

            dlclose(handle_);
            handle_          = nullptr;
            mallocFn         = nullptr;
            freeFn           = nullptr;
            getErrorStringFn = nullptr;
        }
    }

    MallocFn         mallocFn         = nullptr;
    FreeFn           freeFn           = nullptr;
    GetErrorStringFn getErrorStringFn = nullptr;

private:
    template <typename Fn> Fn resolve(const char *symbol) const {
        void *sym = dlsym(handle_, symbol);
        Fn    fn  = nullptr;
        if(sym) {
            std::memcpy(&fn, &sym, sizeof(fn));  // Avoid a function-pointer cast.
        }
        return fn;
    }

    void *handle_ = nullptr;
};

const CudaRuntimeApi &getCudaRuntimeApi() {
    static const CudaRuntimeApi api;
    return api;
}

cudaError_t cudaMalloc(void **devPtr, size_t size) {
    const CudaRuntimeApi &api = getCudaRuntimeApi();
    return api.mallocFn ? api.mallocFn(devPtr, size) : kCudaRuntimeNotLoaded;
}

cudaError_t cudaFree(void *devPtr) {
    const CudaRuntimeApi &api = getCudaRuntimeApi();
    return api.freeFn ? api.freeFn(devPtr) : kCudaRuntimeNotLoaded;
}

const char *cudaGetErrorString(cudaError_t error) {
    const CudaRuntimeApi &api = getCudaRuntimeApi();
    return api.getErrorStringFn ? api.getErrorStringFn(error) : "CUDA runtime (libcudart) not loaded";
}
#endif  // !_WIN32

constexpr float kDefaultTruncationDistanceMm = 10000.0F;

void packRgbToYuyv(const uint8_t *rgb, uint8_t *yuyv, size_t pixelCount) {
    if(!rgb || !yuyv) {
        return;
    }

    const auto clampByte = [](int value) { return static_cast<uint8_t>(std::max(0, std::min(255, value))); };
    for(size_t i = 0; i + 1 < pixelCount; i += 2) {
        const size_t p0 = i * 3;
        const size_t p1 = (i + 1) * 3;

        const int r0 = rgb[p0 + 0];
        const int g0 = rgb[p0 + 1];
        const int b0 = rgb[p0 + 2];
        const int r1 = rgb[p1 + 0];
        const int g1 = rgb[p1 + 1];
        const int b1 = rgb[p1 + 2];
        const int y0 = ((66 * r0 + 129 * g0 + 25 * b0 + 128) >> 8) + 16;
        const int u0 = ((-38 * r0 - 74 * g0 + 112 * b0 + 128) >> 8) + 128;
        const int v0 = ((112 * r0 - 94 * g0 - 18 * b0 + 128) >> 8) + 128;
        const int y1 = ((66 * r1 + 129 * g1 + 25 * b1 + 128) >> 8) + 16;
        const int u1 = ((-38 * r1 - 74 * g1 + 112 * b1 + 128) >> 8) + 128;
        const int v1 = ((112 * r1 - 94 * g1 - 18 * b1 + 128) >> 8) + 128;
        const int u  = (u0 + u1) / 2;
        const int v  = (v0 + v1) / 2;

        yuyv[i * 2 + 0] = clampByte(y0);
        yuyv[i * 2 + 1] = clampByte(u);
        yuyv[i * 2 + 2] = clampByte(y1);
        yuyv[i * 2 + 3] = clampByte(v);
    }

    if((pixelCount & 1u) != 0u) {
        const size_t p = (pixelCount - 1) * 3;
        const int    r = rgb[p + 0];
        const int    g = rgb[p + 1];
        const int    b = rgb[p + 2];
        const int    y = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
        const int    u = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
        const int    v = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;

        yuyv[(pixelCount - 1) * 2 + 0] = clampByte(y);
        yuyv[(pixelCount - 1) * 2 + 1] = clampByte((u + v) / 2);
    }
}

stereo::ModelSize toStereoModelSize(OBStereoModelType type) {
    switch(type) {
    case OB_STEREO_MODEL_SMALL:
        return stereo::ModelSize::Small;
    case OB_STEREO_MODEL_LARGE:
        return stereo::ModelSize::Large;
    case OB_STEREO_MODEL_MEDIUM:
        return stereo::ModelSize::Medium;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid stereo model type");
    }
}

bool tryGetDistortionModel(const OBCameraParam &param, stereo::DistortionModel &model) {
    switch(param.depthDistortion.model) {
    case OB_DISTORTION_KANNALA_BRANDT4:
        model = stereo::DistortionModel::KB;
        return true;
    case OB_DISTORTION_BROWN_CONRADY_K6:
        model = stereo::DistortionModel::K6;
        return true;
    default:
        return false;
    }
}

bool tryMapOutputResolution(uint32_t width, uint32_t height, stereo::OutputResolution &outputResolution) {
    if(width == 1920 && height == 1200) {
        outputResolution = stereo::OutputResolution::FHD1200;
        return true;
    }

    if(width == 960 && height == 600) {
        outputResolution = stereo::OutputResolution::SVGA600;
        return true;
    }

    if(width == 1920 && height == 1080) {
        outputResolution = stereo::OutputResolution::FHD1080;
        return true;
    }

    if(width == 1280 && height == 720) {
        outputResolution = stereo::OutputResolution::HD720;
        return true;
    }

    if(width == 848 && height == 480) {
        outputResolution = stereo::OutputResolution::W848H480;
        return true;
    }

    if(width == 640 && height == 480) {
        outputResolution = stereo::OutputResolution::VGA480;
        return true;
    }

    return false;
}

stereo::CameraCalibration toStereoCameraCalibration(const OBCameraIntrinsic &intrinsic, const OBCameraDistortion &distortion) {
    stereo::CameraCalibration calibration;
    calibration.width  = intrinsic.width;
    calibration.height = intrinsic.height;
    calibration.fx     = intrinsic.fx;
    calibration.fy     = intrinsic.fy;
    calibration.cx     = intrinsic.cx;
    calibration.cy     = intrinsic.cy;
    calibration.k1     = distortion.k1;
    calibration.k2     = distortion.k2;
    calibration.k3     = distortion.k3;
    calibration.k4     = distortion.k4;
    calibration.k5     = distortion.k5;
    calibration.k6     = distortion.k6;
    calibration.p1     = distortion.p1;
    calibration.p2     = distortion.p2;
    return calibration;
}

void rotationMatrixToEulerZYX(const float rot[9], double &rx, double &ry, double &rz) {
    const double r00 = rot[0];
    const double r10 = rot[3];
    const double r20 = rot[6];
    const double r21 = rot[7];
    const double r22 = rot[8];
    const double r11 = rot[4];
    const double r12 = rot[5];

    ry              = std::asin(std::max(-1.0, std::min(1.0, -r20)));
    const double cy = std::cos(ry);
    if(std::abs(cy) > 1e-6) {
        rx = std::atan2(r21, r22);
        rz = std::atan2(r10, r00);
    }
    else {
        rx = std::atan2(-r12, r11);
        rz = 0.0;
    }
}

void eulerZYXToRotationMatrix(double rx, double ry, double rz, float rot[9]) {
    const double sx = std::sin(rx);
    const double cx = std::cos(rx);
    const double sy = std::sin(ry);
    const double cy = std::cos(ry);
    const double sz = std::sin(rz);
    const double cz = std::cos(rz);

    rot[0] = static_cast<float>(cz * cy);
    rot[1] = static_cast<float>(cz * sy * sx - sz * cx);
    rot[2] = static_cast<float>(cz * sy * cx + sz * sx);
    rot[3] = static_cast<float>(sz * cy);
    rot[4] = static_cast<float>(sz * sy * sx + cz * cx);
    rot[5] = static_cast<float>(sz * sy * cx - cz * sx);
    rot[6] = static_cast<float>(-sy);
    rot[7] = static_cast<float>(cy * sx);
    rot[8] = static_cast<float>(cy * cx);
}

stereo::StereoCalibration toStereoCalibration(const OBCameraParam &param) {
    stereo::StereoCalibration calibration;
    calibration.left  = toStereoCameraCalibration(param.depthIntrinsic, param.depthDistortion);
    calibration.right = toStereoCameraCalibration(param.rgbIntrinsic, param.rgbDistortion);
    rotationMatrixToEulerZYX(param.transform.rot, calibration.rotation_rx, calibration.rotation_ry, calibration.rotation_rz);
    calibration.translation_tx = param.transform.trans[0];
    calibration.translation_ty = param.transform.trans[1];
    calibration.translation_tz = param.transform.trans[2];
    return calibration;
}

OBCameraIntrinsic toOBCameraIntrinsic(const stereo::CameraCalibration &calibration) {
    OBCameraIntrinsic intrinsic{};
    intrinsic.width  = static_cast<int16_t>(calibration.width);
    intrinsic.height = static_cast<int16_t>(calibration.height);
    intrinsic.fx     = static_cast<float>(calibration.fx);
    intrinsic.fy     = static_cast<float>(calibration.fy);
    intrinsic.cx     = static_cast<float>(calibration.cx);
    intrinsic.cy     = static_cast<float>(calibration.cy);
    return intrinsic;
}

OBCameraDistortion toOBCameraDistortion(const stereo::CameraCalibration &calibration) {
    OBCameraDistortion distortion{};
    distortion.k1 = static_cast<float>(calibration.k1);
    distortion.k2 = static_cast<float>(calibration.k2);
    distortion.k3 = static_cast<float>(calibration.k3);
    distortion.k4 = static_cast<float>(calibration.k4);
    distortion.k5 = static_cast<float>(calibration.k5);
    distortion.k6 = static_cast<float>(calibration.k6);
    distortion.p1 = static_cast<float>(calibration.p1);
    distortion.p2 = static_cast<float>(calibration.p2);
    return distortion;
}

OBCameraDistortionModel toOBCameraDistortionModel(stereo::DistortionModel model) {
    return model == stereo::DistortionModel::KB ? OB_DISTORTION_KANNALA_BRANDT4 : OB_DISTORTION_BROWN_CONRADY_K6;
}

OBCameraParam toOBCameraParam(const stereo::D2CParams &params) {
    OBCameraParam param{};
    param.depthIntrinsic        = toOBCameraIntrinsic(params.source_depth);
    param.rgbIntrinsic          = toOBCameraIntrinsic(params.target_rgb);
    param.depthDistortion       = toOBCameraDistortion(params.source_depth);
    param.depthDistortion.model = OB_DISTORTION_NONE;
    param.rgbDistortion         = toOBCameraDistortion(params.target_rgb);
    param.rgbDistortion.model   = toOBCameraDistortionModel(params.target_distortion_model);

    for(size_t i = 0; i < 9; ++i) {
        param.transform.rot[i] = static_cast<float>(params.rotation_row_major[i]);
    }
    for(size_t i = 0; i < 3; ++i) {
        param.transform.trans[i] = static_cast<float>(params.translation_mm[i]);
    }
    return param;
}

OBCameraParam toOBCameraParam(const stereo::StereoCalibration &calibration) {
    OBCameraParam param{};
    param.depthIntrinsic        = toOBCameraIntrinsic(calibration.left);
    param.rgbIntrinsic          = toOBCameraIntrinsic(calibration.right);
    param.depthDistortion       = toOBCameraDistortion(calibration.left);
    param.depthDistortion.model = toOBCameraDistortionModel(calibration.distortion_model);
    param.rgbDistortion         = toOBCameraDistortion(calibration.right);
    param.rgbDistortion.model   = toOBCameraDistortionModel(calibration.distortion_model);

    eulerZYXToRotationMatrix(calibration.rotation_rx, calibration.rotation_ry, calibration.rotation_rz, param.transform.rot);
    param.transform.trans[0] = static_cast<float>(calibration.translation_tx);
    param.transform.trans[1] = static_cast<float>(calibration.translation_ty);
    param.transform.trans[2] = static_cast<float>(calibration.translation_tz);
    return param;
}

}  // namespace

StereoModelFilter::StereoModelFilter()
    : confidenceThreshold_(stereo::kDefaultConfidenceThreshold), truncationDistanceMm_(kDefaultTruncationDistanceMm), firmwareCameraParam_{} {}

StereoModelFilter::~StereoModelFilter() noexcept {
    stopSession();
    releaseRectifiedDeviceBuffers();
}

void StereoModelFilter::updateConfig(std::vector<std::string> &params) {
    if(params.size() != 8) {
        THROW_INVALID_PARAM_EXCEPTION("StereoModelFilter config error: params size not match");
    }

    const auto readFloat = [](const std::string &param, const char *name, double minValue, double maxValue) -> float {
        double value;
        if(!utils::string::cvt2Double(param, value) || !(value >= minValue && value <= maxValue)) {
            THROW_INVALID_PARAM_EXCEPTION(std::string("Invalid ") + name + " value: " + param);
        }
        return static_cast<float>(value);
    };
    const auto readBool = [](const std::string &param, const char *name) -> bool {
        bool value;
        if(!utils::string::cvt2Boolean(param, value)) {
            THROW_INVALID_PARAM_EXCEPTION(std::string("Invalid ") + name + " value: " + param);
        }
        return value;
    };

    // Keep the parameter order aligned with getConfigSchema().
    const auto confidenceThreshold  = readFloat(params[0], "confidence_threshold", 0.0, 256.0);
    const auto truncationDistance   = readFloat(params[1], "truncation_distance_mm", 0.0, std::numeric_limits<float>::max());
    const bool rectifiedColorOutput = readBool(params[2], "rectified_color_output");
    const bool colorOutput          = readBool(params[3], "color_output");
    const bool preRectifiedLeft     = readBool(params[4], "pre_rectified_left_output");
    const bool preRectifiedRight    = readBool(params[5], "pre_rectified_right_output");
    const bool depthOutput          = readBool(params[6], "depth_output");
    const bool outputDisparity      = readBool(params[7], "output_disparity");

    std::lock_guard<std::mutex> lock(mutex_);
    if(initialized_ && confidenceThreshold_ != confidenceThreshold) {
        stereoModel_->setConfidenceThreshold(confidenceThreshold);
    }
    if(outputColor_ != colorOutput || preRectifiedLeft_ != preRectifiedLeft || preRectifiedRight_ != preRectifiedRight || outputDepth_ != depthOutput) {
        stopInferWorkerLocked();
    }

    confidenceThreshold_  = confidenceThreshold;
    truncationDistanceMm_ = truncationDistance;  // Applied on the next prepare.
    outputRectifiedColor_ = rectifiedColorOutput;
    outputColor_          = colorOutput;
    preRectifiedLeft_     = preRectifiedLeft;
    preRectifiedRight_    = preRectifiedRight;
    outputDepth_          = depthOutput;
    outputDisparity_      = outputDisparity;
}

void StereoModelFilter::setConfigData(void *data, uint32_t size) {
    if(!data && size == 0) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(inferWorkerStarted_) {
            THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the stereo session before clearing calibration");
        }

        d2cCalibrations_.clear();
        firmwareCameraParam_        = {};
        calibrationTemperatures_[0] = 0.0;
        calibrationTemperatures_[1] = 0.0;
        temperatureCoefficients_[0] = 0.0;
        temperatureCoefficients_[1] = 0.0;
        initialized_                = false;
        return;
    }

    if(!data || size != sizeof(OBCameraParam)) {
        LOG_WARN("Unsupported stereo configuration data size: {}", size);
        return;
    }

    const auto *cameraParam = static_cast<const OBCameraParam *>(data);
    setStereoCalibration(*cameraParam);
}

void StereoModelFilter::setStereoCalibration(const OBCameraParam &calibration) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(inferWorkerStarted_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the stereo session before changing calibration");
    }

    firmwareCameraParam_ = calibration;
    d2cCalibrations_.clear();
    initialized_ = false;
}

void StereoModelFilter::configureStereoModel(OBStereoModelType modelType) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(inferWorkerStarted_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the stereo session before changing the model");
    }
    toStereoModelSize(modelType);
    if(modelType_ == modelType) {
        return;
    }

    modelType_ = modelType;
    stereoModel_.reset();
    initialized_ = false;
}

void StereoModelFilter::setTemperatureCompensation(float leftCalibrationTemperature, float rightCalibrationTemperature, float leftCoefficient,
                                                   float rightCoefficient) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(inferWorkerStarted_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the stereo session before changing temperature compensation");
    }

    calibrationTemperatures_[0] = leftCalibrationTemperature;
    calibrationTemperatures_[1] = rightCalibrationTemperature;
    temperatureCoefficients_[0] = leftCoefficient;
    temperatureCoefficients_[1] = rightCoefficient;
    d2cCalibrations_.clear();
    initialized_ = false;
}

bool StereoModelFilter::setDepthTruncationRange(bool enable, uint16_t minMm, uint16_t maxMm) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!stereoModel_) {
        return false;
    }

    if(!enable) {
        if(truncationMaxMm_ > 0.0f) {
            stereoModel_->setDepthTruncation(truncationDistanceMm_);
            truncationMinMm_ = 0.0f;
            truncationMaxMm_ = 0.0f;
        }
        return true;
    }

    float minDepth = minMm;
    float maxDepth = maxMm;
    if(minMm >= maxMm) {
        // Match ThresholdFilter's empty range with a positive limit that rounds to zero mm.
        minDepth = 0.0f;
        maxDepth = 0.25f;
    }
    if(!stereoModel_->setDepthTruncation(minDepth, maxDepth)) {
        return false;
    }
    truncationMinMm_ = minDepth;
    truncationMaxMm_ = maxDepth;
    return true;
}

const std::string &StereoModelFilter::getConfigSchema() const {
    static const std::string schema = "confidence_threshold, float, 0, 256, 1, 179, Confidence threshold applied to depth/disparity output\n"
                                      "truncation_distance_mm, float, 0, 3.402823466e+38, 1, 10000, Max valid depth distance in mm (0 disables)\n"
                                      "rectified_color_output, bool, false, true, 1, true, Emit rectified left/right Color frames\n"
                                      "color_output, bool, false, true, 1, true, Enable Color frame readback and packing\n"
                                      "pre_rectified_left_output, bool, false, true, 1, false, Select left RGB before undistortion at the output resolution\n"
                                      "pre_rectified_right_output, bool, false, true, 1, false, Select right RGB before undistortion at the output resolution\n"
                                      "depth_output, bool, false, true, 1, true, Enable depth/disparity and confidence inference\n"
                                      "output_disparity, bool, false, true, 1, false, Output raw disparity";
    return schema;
}

void StereoModelFilter::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    stopInferWorkerLocked();
    releaseRectifiedDeviceBuffers();

    initialized_            = false;
    configuredInputWidth_   = 0;
    configuredInputHeight_  = 0;
    configuredOutputWidth_  = 0;
    configuredOutputHeight_ = 0;
    rectifiedCalibration_   = {};
    d2cCalibrations_.clear();

    stereoModel_.reset();
    workerRectifiedLeftRgb_.clear();
    workerRectifiedRightRgb_.clear();
}

bool StereoModelFilter::startSession() {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!initialized_) {
        LOG_ERROR("Cannot start stereo session before successful preparation");
        return false;
    }
    startInferWorkerLocked();
    return true;
}

void StereoModelFilter::stopSession() {
    std::lock_guard<std::mutex> lock(mutex_);
    stopInferWorkerLocked();
}

bool StereoModelFilter::prepare(uint32_t inputWidth, uint32_t inputHeight, uint32_t outputWidth, uint32_t outputHeight) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool                  changed = configuredInputWidth_ != inputWidth || configuredInputHeight_ != inputHeight || configuredOutputWidth_ != outputWidth
                         || configuredOutputHeight_ != outputHeight;
    if(changed && inferWorkerStarted_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the stereo session before changing its input mode");
    }

    configuredInputWidth_   = inputWidth;
    configuredInputHeight_  = inputHeight;
    configuredOutputWidth_  = outputWidth;
    configuredOutputHeight_ = outputHeight;
    if(changed) {
        initialized_ = false;
    }
    return ensureInitialized();
}

void StereoModelFilter::setStereoRectifyMode(OBStereoRectifyMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(rectifyMode_ != mode) {
        rectifyMode_ = mode;
        initialized_ = false;
    }
}

bool StereoModelFilter::ensureInitialized() {
    if(initialized_) {
        return true;
    }

    rectifiedCalibration_ = {};
    stereo::StereoCalibration calibration;

    try {
        calibration              = toStereoCalibration(firmwareCameraParam_);
        calibration.temp_calib_l = calibrationTemperatures_[0];
        calibration.temp_calib_r = calibrationTemperatures_[1];
        calibration.temp_coeff_l = temperatureCoefficients_[0];
        calibration.temp_coeff_r = temperatureCoefficients_[1];
    }
    catch(const std::exception &e) {
        LOG_ERROR("Failed to convert stereo calibration: {}", e.what());
        return false;
    }

    stereo::DistortionModel effectiveDistortionModel;
    if(!tryGetDistortionModel(firmwareCameraParam_, effectiveDistortionModel)) {
        LOG_ERROR("Unsupported firmware distortion models: depth={}, color={}", static_cast<int>(firmwareCameraParam_.depthDistortion.model),
                  static_cast<int>(firmwareCameraParam_.rgbDistortion.model));
        return false;
    }

    const uint32_t runtimeInputWidth  = configuredInputWidth_;
    const uint32_t runtimeInputHeight = configuredInputHeight_;

    try {
        if(!stereoModel_) {
            auto &stereoManager = StereoManager::instance();
            if(!stereoManager.ensureLoaded()) {
                LOG_ERROR("Stereo algorithm package unavailable: {}", stereoManager.describe());
                return false;
            }
            stereoModel_ = stereoManager.createModel();
        }
        if(!stereoModel_->initialized()) {
            stereoModel_->initialize(toStereoModelSize(modelType_));
            const auto version = stereoModel_->getVersionInfo();
            LOG_INFO("Stereo algorithm version: api={}, release={}, model={}, model_version={}", version.api_version, version.release_version,
                     version.model_name, version.model_version);
        }

        const auto               outputWidth  = configuredOutputWidth_;
        const auto               outputHeight = configuredOutputHeight_;
        stereo::OutputResolution outputResolution;
        if(!tryMapOutputResolution(outputWidth, outputHeight, outputResolution)) {
            LOG_ERROR("Unsupported stereo output resolution: {}x{}", outputWidth, outputHeight);
            return false;
        }

        auto                       requiredInputWidth  = outputWidth;
        auto                       requiredInputHeight = outputHeight;
        P257GVirtualProfileMapping mapping;
        if(P257GVirtualProfileRegistry::tryGetVirtualProfileMapping(outputWidth, outputHeight, mapping)) {
            requiredInputWidth  = mapping.sourceWidth;
            requiredInputHeight = mapping.sourceHeight;
        }

        if(runtimeInputWidth != requiredInputWidth || runtimeInputHeight != requiredInputHeight) {
            LOG_ERROR("Stereo input resolution mismatch: output={}x{} requires input={}x{}, configured={}x{}", outputWidth, outputHeight, requiredInputWidth,
                      requiredInputHeight, runtimeInputWidth, runtimeInputHeight);
            return false;
        }

        stereo::PrepareOptions options;
        options.output_resolution = outputResolution;
        options.rectify_mode      = static_cast<stereo::RectifyMode>(rectifyMode_);
        options.distortion_model  = effectiveDistortionModel;

        calibration.distortion_model = effectiveDistortionModel;

        LOG_INFO("Preparing stereo model: model_type={}, input={}x{}, output={}x{}, rectify_mode={}", static_cast<int>(modelType_), runtimeInputWidth,
                 runtimeInputHeight, configuredOutputWidth_, configuredOutputHeight_, static_cast<uint32_t>(rectifyMode_));
        stereoModel_->prepare(calibration, options);
        stereoModel_->setConfidenceThreshold(confidenceThreshold_);
        if(truncationMaxMm_ == 0.0f || !stereoModel_->setDepthTruncation(truncationMinMm_, truncationMaxMm_)) {
            stereoModel_->setDepthTruncation(truncationDistanceMm_);
        }
    }
    catch(const std::exception &e) {
        LOG_ERROR("Failed to prepare stereo model: input={}x{}, output={}x{}, error={}", runtimeInputWidth, runtimeInputHeight, configuredOutputWidth_,
                  configuredOutputHeight_, e.what());
        return false;
    }

    try {
        rectifiedCalibration_ = stereoModel_->getRectifiedParams();
        if(d2cCalibrations_.empty()) {
            const auto                 d2cParams      = stereoModel_->getD2CParams();
            const stereo::D2CParams   *calibrations[] = { &d2cParams.fhd1200, &d2cParams.fhd1080,  &d2cParams.svga600,
                                                          &d2cParams.hd720,   &d2cParams.w848h480, &d2cParams.vga480 };
            std::vector<OBCameraParam> convertedCalibrations;
            convertedCalibrations.reserve(6);

            for(const auto *calibration: calibrations) {
                convertedCalibrations.push_back(toOBCameraParam(*calibration));
            }

            d2cCalibrations_ = std::move(convertedCalibrations);
        }
    }
    catch(const std::exception &e) {
        LOG_ERROR("Failed to load stereo algorithm calibration: output={}x{}, error={}", configuredOutputWidth_, configuredOutputHeight_, e.what());
        return false;
    }

    initialized_ = true;
    LOG_INFO("Stereo model prepared: model_type={}, input={}x{}, output={}x{}, rectify_mode={}", static_cast<int>(modelType_), runtimeInputWidth,
             runtimeInputHeight, configuredOutputWidth_, configuredOutputHeight_, static_cast<uint32_t>(rectifyMode_));
    return true;
}

bool StereoModelFilter::ensureRectifiedDeviceBuffers(size_t bytes, bool preRectified) {
    if(bytes == 0) {
        return false;
    }
    if(rectifiedLeftDevice_ && rectifiedRightDevice_ && rectifiedDeviceBytes_ == bytes
       && (!preRectified || (preRectifiedLeftDevice_ && preRectifiedRightDevice_))) {
        return true;
    }

    releaseRectifiedDeviceBuffers();

    const auto allocate = [this](uint8_t **buffer, size_t bytes, const char *name) {
        const cudaError_t status = cudaMalloc(reinterpret_cast<void **>(buffer), bytes);
        if(status == cudaSuccess) {
            return true;
        }
        LOG_ERROR_INTVL("CUDA allocation failed for {} buffer ({} bytes): {}", name, bytes, cudaGetErrorString(status));
        return false;
    };

    if(!allocate(&rectifiedLeftDevice_, bytes, "left rectified RGB") || !allocate(&rectifiedRightDevice_, bytes, "right rectified RGB")
       || (preRectified
           && (!allocate(&preRectifiedLeftDevice_, bytes, "left pre-rectified RGB")
               || !allocate(&preRectifiedRightDevice_, bytes, "right pre-rectified RGB")))) {
        releaseRectifiedDeviceBuffers();
        return false;
    }

    rectifiedDeviceBytes_ = bytes;
    return true;
}

void StereoModelFilter::releaseRectifiedDeviceBuffers() noexcept {
    if(rectifiedLeftDevice_) {
        cudaFree(rectifiedLeftDevice_);
        rectifiedLeftDevice_ = nullptr;
    }
    if(rectifiedRightDevice_) {
        cudaFree(rectifiedRightDevice_);
        rectifiedRightDevice_ = nullptr;
    }
    if(preRectifiedLeftDevice_) {
        cudaFree(preRectifiedLeftDevice_);
        preRectifiedLeftDevice_ = nullptr;
    }
    if(preRectifiedRightDevice_) {
        cudaFree(preRectifiedRightDevice_);
        preRectifiedRightDevice_ = nullptr;
    }
    rectifiedDeviceBytes_ = 0;
}

bool StereoModelFilter::getD2CCalibrations(std::vector<OBCameraParam> &calibrations) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!initialized_ || d2cCalibrations_.empty()) {
        return false;
    }

    calibrations = d2cCalibrations_;
    return true;
}

bool StereoModelFilter::getPreRectifiedCalibration(OBCameraParam &calibration) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!initialized_) {
        return false;
    }

    try {
        calibration = toOBCameraParam(stereoModel_->getPreRectifiedParams());
    }
    catch(const std::exception &e) {
        LOG_ERROR("Failed to get pre-rectified stereo parameters: {}", e.what());
        return false;
    }
    return true;
}

std::shared_ptr<Frame> StereoModelFilter::executePreparedTask(const PreparedTask &task) {
    const auto leftVideo   = task.leftFrame->as<VideoFrame>();
    const auto inputWidth  = leftVideo->getWidth();
    const auto inputHeight = leftVideo->getHeight();

    const auto   outputTimestampUs = task.leftFrame->getTimeStampUsec();
    const size_t inferBytes        = static_cast<size_t>(task.outputWidth) * task.outputHeight * 3;

    const bool needPreRectified   = task.preRectifiedLeft || task.preRectifiedRight;
    const bool needRectifiedColor = task.outputRectifiedColor || needPreRectified;

    const size_t inputYuyvBytes = static_cast<size_t>(inputWidth) * inputHeight * 2U;
    const size_t expectedPixels = static_cast<size_t>(task.outputWidth) * task.outputHeight;
    if(!ensureRectifiedDeviceBuffers(inferBytes, needPreRectified)) {
        return nullptr;
    }

    if(needRectifiedColor) {
        workerRectifiedLeftRgb_.resize(inferBytes);
        workerRectifiedRightRgb_.resize(inferBytes);
    }

    try {
        stereo::ImageView leftInput{};
        leftInput.data       = task.leftFrame->getData();
        leftInput.width      = static_cast<int>(inputWidth);
        leftInput.height     = static_cast<int>(inputHeight);
        leftInput.byte_count = inputYuyvBytes;
        stereo::ImageView rightInput{};
        rightInput.data       = task.rightFrame->getData();
        rightInput.width      = static_cast<int>(inputWidth);
        rightInput.height     = static_cast<int>(inputHeight);
        rightInput.byte_count = inputYuyvBytes;
        stereoModel_->rectifyYuyv(leftInput, rightInput, rectifiedLeftDevice_, rectifiedRightDevice_, needPreRectified ? preRectifiedLeftDevice_ : nullptr,
                                  needPreRectified ? preRectifiedRightDevice_ : nullptr);
        if(needRectifiedColor) {
            stereoModel_->cudaDataToCpu(task.preRectifiedLeft ? preRectifiedLeftDevice_ : rectifiedLeftDevice_,
                                        task.preRectifiedRight ? preRectifiedRightDevice_ : rectifiedRightDevice_, workerRectifiedLeftRgb_.data(),
                                        workerRectifiedRightRgb_.data(), inferBytes);
        }
    }
    catch(const std::exception &e) {
        LOG_ERROR_INTVL("Stereo rectification failed: {}", e.what());
        return nullptr;
    }

    std::shared_ptr<Frame> depthFrame;
    std::shared_ptr<Frame> confFrame;

    if(task.outputDepth) {
        const uint32_t depthStride = task.outputWidth * static_cast<uint32_t>(sizeof(uint16_t));
        const uint32_t confStride  = task.outputWidth * static_cast<uint32_t>(sizeof(uint8_t));
        depthFrame                 = FrameFactory::createVideoFrame(OB_FRAME_DEPTH, OB_FORMAT_Y16, task.outputWidth, task.outputHeight, depthStride);
        confFrame                  = FrameFactory::createVideoFrame(OB_FRAME_CONFIDENCE, OB_FORMAT_Y8, task.outputWidth, task.outputHeight, confStride);
        if(depthFrame->getDataSize() < expectedPixels * sizeof(uint16_t) || confFrame->getDataSize() < expectedPixels) {
            LOG_ERROR_INTVL("Failed to allocate depth and confidence frames");
            return nullptr;
        }

        auto *depthData = reinterpret_cast<uint16_t *>(depthFrame->getDataMutable());
        auto *confData  = confFrame->getDataMutable();
        if(!depthData || !confData) {
            LOG_ERROR_INTVL("Depth or confidence frame has no data buffer");
            return nullptr;
        }

        try {
            stereoModel_->inferDisp(rectifiedLeftDevice_, rectifiedRightDevice_, inferBytes, depthData, confData, expectedPixels, !task.outputDisparity, true);
        }
        catch(const std::exception &e) {
            LOG_ERROR_INTVL("Stereo inference failed: {}", e.what());
            return nullptr;
        }

        depthFrame->setDataSize(expectedPixels * sizeof(uint16_t));
        depthFrame->Frame::copyInfoFromOther(task.leftFrame);
        depthFrame->setTimeStampUsec(outputTimestampUs);
        auto depthVideoFrame = depthFrame->as<VideoFrame>();
        if(task.outputDisparity) {
            depthVideoFrame->setPixelType(OB_PIXEL_DISPARITY);
            depthVideoFrame->setPixelAvailableBitSize(16);
        }
        else {
            depthVideoFrame->setPixelType(OB_PIXEL_DEPTH);
        }

        confFrame->setDataSize(expectedPixels);
        confFrame->Frame::copyInfoFromOther(task.leftFrame);
        confFrame->setTimeStampUsec(outputTimestampUs);
    }

    std::shared_ptr<Frame> rectLeftFrame;
    std::shared_ptr<Frame> rectRightFrame;
    if(needRectifiedColor) {
        const uint32_t rectifiedStride = task.outputWidth * 2u;
        rectLeftFrame  = FrameFactory::createVideoFrame(OB_FRAME_COLOR_LEFT, OB_FORMAT_YUYV, task.outputWidth, task.outputHeight, rectifiedStride);
        rectRightFrame = FrameFactory::createVideoFrame(OB_FRAME_COLOR_RIGHT, OB_FORMAT_YUYV, task.outputWidth, task.outputHeight, rectifiedStride);

        packRgbToYuyv(workerRectifiedLeftRgb_.data(), rectLeftFrame->getDataMutable(), expectedPixels);
        packRgbToYuyv(workerRectifiedRightRgb_.data(), rectRightFrame->getDataMutable(), expectedPixels);
        rectLeftFrame->setDataSize(expectedPixels * 2u);
        rectRightFrame->setDataSize(expectedPixels * 2u);

        const auto leftSourceProfile  = task.leftFrame->getStreamProfile()->as<VideoStreamProfile>();
        const auto rightSourceProfile = task.rightFrame->getStreamProfile()->as<VideoStreamProfile>();
        auto       leftProfile  = StreamProfileFactory::createVideoStreamProfile(OB_STREAM_COLOR_LEFT, OB_FORMAT_YUYV, task.outputWidth, task.outputHeight,
                                                                                 leftSourceProfile->getFps());
        auto       rightProfile = StreamProfileFactory::createVideoStreamProfile(OB_STREAM_COLOR_RIGHT, OB_FORMAT_YUYV, task.outputWidth, task.outputHeight,
                                                                                 rightSourceProfile->getFps());
        rectLeftFrame->setStreamProfile(leftProfile);
        rectRightFrame->setStreamProfile(rightProfile);

        rectLeftFrame->Frame::copyInfoFromOther(task.leftFrame);
        rectRightFrame->Frame::copyInfoFromOther(task.rightFrame);
        rectLeftFrame->setTimeStampUsec(outputTimestampUs);
        rectRightFrame->setTimeStampUsec(outputTimestampUs);
    }

    auto outputFrameSet = FrameFactory::createFrameSet();
    if(task.outputDepth) {
        outputFrameSet->pushFrame(depthFrame);
        outputFrameSet->pushFrame(confFrame);
    }
    if(needRectifiedColor) {
        outputFrameSet->pushFrame(rectLeftFrame);
        outputFrameSet->pushFrame(rectRightFrame);
    }

    return outputFrameSet;
}

void StereoModelFilter::startInferWorkerLocked() {
    if(inferWorkerStarted_) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(inferMutex_);
        while(!inferInputQueue_.empty()) {
            inferInputQueue_.pop();
        }
        while(!inferOutputQueue_.empty()) {
            inferOutputQueue_.pop();
        }
        inferWorkerException_ = nullptr;
        inferWorkerStop_      = false;
        pipelinePrimed_       = false;
    }

    inferWorker_        = std::thread(&StereoModelFilter::inferWorkerLoop, this);
    inferWorkerStarted_ = true;
}

void StereoModelFilter::stopInferWorkerLocked() {
    if(!inferWorkerStarted_) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(inferMutex_);
        inferWorkerStop_ = true;
    }
    inferInputCv_.notify_all();

    if(inferWorker_.joinable()) {
        inferWorker_.join();
    }

    {
        std::lock_guard<std::mutex> lock(inferMutex_);
        while(!inferInputQueue_.empty()) {
            inferInputQueue_.pop();
        }
        while(!inferOutputQueue_.empty()) {
            inferOutputQueue_.pop();
        }
        inferWorkerException_ = nullptr;
        inferWorkerStop_      = false;
        pipelinePrimed_       = false;
    }
    inferWorkerStarted_ = false;
}

void StereoModelFilter::inferWorkerLoop() {
    while(true) {
        PreparedTask task;
        {
            std::unique_lock<std::mutex> lock(inferMutex_);
            inferInputCv_.wait(lock, [this] { return inferWorkerStop_ || !inferInputQueue_.empty(); });
            if(inferWorkerStop_) {
                break;
            }
            task = std::move(inferInputQueue_.front());
            inferInputQueue_.pop();
        }

        std::shared_ptr<Frame> result;
        try {
            result = executePreparedTask(task);
        }
        catch(...) {
            std::lock_guard<std::mutex> lock(inferMutex_);
            inferWorkerException_ = std::current_exception();
            return;
        }

        {
            std::lock_guard<std::mutex> lock(inferMutex_);
            if(inferWorkerStop_) {
                break;
            }
            // Discard the oldest result when the two-entry queue is full.
            while(inferOutputQueue_.size() >= 2) {
                inferOutputQueue_.pop();
            }
            inferOutputQueue_.push(std::move(result));
        }
    }
}

bool StereoModelFilter::tryEnqueueTask(PreparedTask &task, bool &wasPrimedBefore) {
    std::lock_guard<std::mutex> lock(inferMutex_);
    wasPrimedBefore = pipelinePrimed_;
    if(inferWorkerStop_ || !inferWorkerStarted_ || inferWorkerException_) {
        return false;
    }

    if(inferInputQueue_.empty()) {
        inferInputQueue_.push(std::move(task));
    }
    else {
        // Replace stale pending work instead of accumulating latency.
        inferInputQueue_.front() = std::move(task);
    }

    pipelinePrimed_ = true;
    inferInputCv_.notify_one();
    return true;
}

bool StereoModelFilter::tryPopResult(std::shared_ptr<Frame> &result) {
    std::lock_guard<std::mutex> lock(inferMutex_);
    if(inferWorkerException_) {
        std::rethrow_exception(inferWorkerException_);
    }
    if(inferOutputQueue_.empty()) {
        return false;
    }

    // Preserve output order.
    result = std::move(inferOutputQueue_.front());
    inferOutputQueue_.pop();
    return true;
}

std::shared_ptr<Frame> StereoModelFilter::process(std::shared_ptr<const Frame> frame) {
    if(!frame) {
        return nullptr;
    }

    PreparedTask task;
    uint32_t     inputWidth   = 0;
    uint32_t     inputHeight  = 0;
    uint32_t     outputWidth  = 0;
    uint32_t     outputHeight = 0;
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if(!ensureInitialized()) {
            return nullptr;
        }

        startInferWorkerLocked();
        inputWidth   = configuredInputWidth_;
        inputHeight  = configuredInputHeight_;
        outputWidth  = static_cast<uint32_t>(rectifiedCalibration_.left.width);
        outputHeight = static_cast<uint32_t>(rectifiedCalibration_.left.height);

        task.outputDisparity      = outputDisparity_;
        task.outputRectifiedColor = outputColor_ && outputRectifiedColor_;
        task.preRectifiedLeft     = outputColor_ && preRectifiedLeft_;
        task.preRectifiedRight    = outputColor_ && preRectifiedRight_;
        task.outputDepth          = outputDepth_;
    }

    auto frameSet = std::dynamic_pointer_cast<const FrameSet>(frame);
    if(!frameSet) {
        LOG_WARN_INTVL("Stereo filter input is not a FrameSet");
        return nullptr;
    }

    auto leftMutable  = frameSet->getFrameMutable(OB_FRAME_COLOR_LEFT);
    auto rightMutable = frameSet->getFrameMutable(OB_FRAME_COLOR_RIGHT);
    if(!leftMutable || !rightMutable) {
        LOG_WARN_INTVL("Stereo input FrameSet is missing a left or right color frame");
        return nullptr;
    }

    const auto leftVideo  = leftMutable->as<VideoFrame>();
    const auto rightVideo = rightMutable->as<VideoFrame>();
    if(!leftVideo || !rightVideo) {
        LOG_WARN_INTVL("Stereo input frames are not video frames");
        return nullptr;
    }

    if(leftVideo->getWidth() != inputWidth || leftVideo->getHeight() != inputHeight || rightVideo->getWidth() != inputWidth
       || rightVideo->getHeight() != inputHeight) {
        LOG_WARN_INTVL("Unsupported stereo input size: left={}x{}, right={}x{}, expected={}x{}", leftVideo->getWidth(), leftVideo->getHeight(),
                       rightVideo->getWidth(), rightVideo->getHeight(), inputWidth, inputHeight);
        return nullptr;
    }

    const bool isInputYuyv = (leftMutable->getFormat() == OB_FORMAT_YUYV || leftMutable->getFormat() == OB_FORMAT_YUY2)
                             && (rightMutable->getFormat() == OB_FORMAT_YUYV || rightMutable->getFormat() == OB_FORMAT_YUY2);
    if(!isInputYuyv) {
        LOG_WARN_INTVL("Stereo inputs must use YUYV: left={}, right={}", leftMutable->getFormat(), rightMutable->getFormat());
        return nullptr;
    }

    const size_t yuyvBytes = static_cast<size_t>(inputWidth) * inputHeight * 2U;
    if(!leftMutable->getData() || !rightMutable->getData() || leftMutable->getDataSize() < yuyvBytes || rightMutable->getDataSize() < yuyvBytes) {
        LOG_WARN_INTVL("Stereo YUYV input buffer is too small: expected={} left={} right={}", yuyvBytes, leftMutable->getDataSize(),
                       rightMutable->getDataSize());
        return nullptr;
    }

    const uint32_t yuyvStride = inputWidth * 2u;
    if(leftVideo->getStride() != yuyvStride || rightVideo->getStride() != yuyvStride) {
        LOG_WARN_INTVL("Stereo YUYV inputs must be tightly packed: expected_stride={} left={} right={}", yuyvStride, leftVideo->getStride(),
                       rightVideo->getStride());
        return nullptr;
    }

    task.leftFrame    = leftMutable;
    task.rightFrame   = rightMutable;
    task.outputWidth  = outputWidth;
    task.outputHeight = outputHeight;

    std::shared_ptr<Frame> result;
    bool                   hasResult = false;
    bool                   wasPrimed = false;

    try {
        hasResult           = tryPopResult(result);
        const bool enqueued = tryEnqueueTask(task, wasPrimed);

        if(!wasPrimed) {
            return nullptr;
        }
        if(!enqueued) {
            LOG_WARN_INTVL("Stereo inference worker is unavailable. Skipping prepared frame.");
        }
        if(!hasResult) {
            // The pipeline may not have produced a result yet.
            return nullptr;
        }
        return result;
    }
    catch(const std::exception &e) {
        LOG_ERROR_INTVL("Asynchronous stereo inference failed: {}", e.what());
    }
    catch(...) {
        LOG_ERROR_INTVL("Asynchronous stereo inference failed with an unknown exception");
    }
    return nullptr;
}

}  // namespace libobsensor
