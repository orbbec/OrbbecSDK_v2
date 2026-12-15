// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "StereoModel.hpp"

#include "exception/ObException.hpp"
#include "logger/Logger.hpp"

#include <cstring>

namespace libobsensor {
namespace stereo {

namespace {

// The ABI reports failures as status codes and describes them through
// last_error(). Turn that into an exception so callers can use the usual
// try/catch pattern.
std::string describeStatus(const StereoDynamicApiV1 *api, int status, const char *operation) {
    std::string message = std::string(operation) + " failed (status " + std::to_string(status) + ")";
    if(api && api->last_error) {
        const char *detail = api->last_error();
        if(detail && detail[0]) {
            message += ": ";
            message += detail;
        }
    }
    return message;
}

}  // namespace

StereoModel::StereoModel(const StereoDynamicApiV1 *api) : api_(api) {
    if(!api_ || !api_->create) {
        THROW_IO_EXCEPTION("the stereo algorithm is not loaded");
    }
    if(api_->create(&handle_) != 0 || !handle_) {
        handle_ = nullptr;
        THROW_IO_EXCEPTION(describeStatus(api_, -1, "creating the stereo model"));
    }
}

StereoModel::~StereoModel() {
    if(handle_ && api_ && api_->destroy) {
        api_->destroy(handle_);
    }
    handle_ = nullptr;
}

void StereoModel::checkStatus(int status, const char *operation) const {
    if(status == 0) {
        return;
    }
    THROW_IO_EXCEPTION(describeStatus(api_, status, operation));
}

void StereoModel::initialize(ModelSize modelSize) {
    checkStatus(api_->initialize(handle_, static_cast<uint32_t>(modelSize)), "initializing the stereo model");
    initialized_ = true;
}

bool StereoModel::initialized() const {
    if(!initialized_) {
        return false;
    }
    // The package reports the state of the model it loaded. It is optional
    // in the ABI, so the locally tracked state is the fallback.
    if(!api_ || !stereoDynamicHasField(api_, initialized) || !api_->initialized || !handle_) {
        return true;
    }
    int value = 0;
    if(api_->initialized(handle_, &value) != 0) {
        return true;
    }
    return value != 0;
}

VersionInfo StereoModel::getVersionInfo() const {
    VersionInfo info;
    if(!api_ || !stereoDynamicHasField(api_, get_version_info) || !api_->get_version_info || !handle_) {
        return info;
    }
    StereoDynamicVersion version{};
    checkStatus(api_->get_version_info(handle_, &version), "reading the stereo model version");
    return fromAbiVersion(version);
}

void StereoModel::setCurrentTemperature(double temperature) {
    if(!api_ || !stereoDynamicHasField(api_, set_current_temperature) || !api_->set_current_temperature) {
        return;
    }
    checkStatus(api_->set_current_temperature(handle_, temperature), "setting the current temperature");
}

void StereoModel::prepare(const StereoCalibration &calibration, const PrepareOptions &options) {
    const auto abiCalibration = toAbiCalibration(calibration);
    checkStatus(api_->prepare(handle_, &abiCalibration, static_cast<uint32_t>(options.output_resolution),
                               static_cast<uint32_t>(options.rectify_mode), static_cast<uint32_t>(options.distortion_model)),
                "preparing the stereo model");
}

StereoCalibration StereoModel::getRectifiedParams() const {
    StereoDynamicCalibration abi{};
    checkStatus(api_->get_rectified_params(handle_, &abi), "reading the rectified calibration");
    return fromAbiCalibration(abi);
}

StereoCalibration StereoModel::getPreRectifiedParams() const {
    if(!api_ || !stereoDynamicHasField(api_, get_pre_rectified_params) || !api_->get_pre_rectified_params) {
        // The filter publishes this calibration, so a package that does not
        // provide it must not be used silently.
        THROW_IO_EXCEPTION("the stereo algorithm does not provide the pre-rectified calibration");
    }
    StereoDynamicCalibration abi{};
    checkStatus(api_->get_pre_rectified_params(handle_, &abi), "reading the pre-rectified calibration");
    return fromAbiCalibration(abi);
}

D2CParamsSet StereoModel::getD2CParams() const {
    StereoDynamicD2CSet abi{};
    checkStatus(api_->get_d2c_params(handle_, &abi), "reading the depth-to-color calibrations");
    return fromAbiD2CSet(abi);
}

D2CParams StereoModel::getCurrentD2CParams() const {
    if(!api_ || !stereoDynamicHasField(api_, get_current_d2c_params) || !api_->get_current_d2c_params) {
        THROW_IO_EXCEPTION("the stereo algorithm does not provide the current depth-to-color calibration");
    }
    StereoDynamicD2C abi{};
    checkStatus(api_->get_current_d2c_params(handle_, &abi), "reading the current depth-to-color calibration");
    return fromAbiD2C(abi);
}

bool StereoModel::hasCurrentD2CParams() const {
    return api_ && stereoDynamicHasField(api_, get_current_d2c_params) && api_->get_current_d2c_params;
}

void StereoModel::rectifyYuyv(const ImageView &left, const ImageView &right, uint8_t *leftRectified, uint8_t *rightRectified, uint8_t *leftPreRectified,
                              uint8_t *rightPreRectified) {
    const auto abiLeft  = toAbiImage(left);
    const auto abiRight = toAbiImage(right);
    checkStatus(api_->rectify_yuyv(handle_, &abiLeft, &abiRight, leftRectified, rightRectified, leftPreRectified, rightPreRectified),
                "rectifying the stereo pair");
}

void StereoModel::cudaDataToCpu(const uint8_t *leftDevice, const uint8_t *rightDevice, uint8_t *leftHost, uint8_t *rightHost, size_t rgbByteCount) {
    checkStatus(api_->cuda_data_to_cpu(handle_, leftDevice, rightDevice, leftHost, rightHost, rgbByteCount),
                "copying the rectified images to the host");
}

void StereoModel::inferDisp(const uint8_t *leftDevice, const uint8_t *rightDevice, size_t rgbByteCount, uint16_t *output, uint8_t *confidence,
                             size_t pixelCount, bool isDepth, bool applyConfidence) {
    checkStatus(api_->infer_disp(handle_, leftDevice, rightDevice, rgbByteCount, output, confidence, pixelCount, isDepth ? 1 : 0,
                                 applyConfidence ? 1 : 0),
                "running the stereo inference");
}

void StereoModel::setConfidenceThreshold(float threshold) {
    checkStatus(api_->set_confidence_threshold(handle_, threshold), "setting the confidence threshold");
}

float StereoModel::confidenceThreshold() const {
    if(!api_ || !stereoDynamicHasField(api_, get_confidence_threshold) || !api_->get_confidence_threshold) {
        return kDefaultConfidenceThreshold;
    }
    float value = 0.0F;
    checkStatus(api_->get_confidence_threshold(handle_, &value), "reading the confidence threshold");
    return value;
}

void StereoModel::setDepthTruncation(float truncationDistanceMm) {
    if(!api_ || !stereoDynamicHasField(api_, set_depth_truncation) || !api_->set_depth_truncation) {
        // Silently ignoring the limit would report a truncation the algorithm
        // does not apply.
        THROW_IO_EXCEPTION("the stereo algorithm does not support the depth truncation");
    }
    checkStatus(api_->set_depth_truncation(handle_, truncationDistanceMm), "setting the depth truncation");
}

bool StereoModel::setDepthTruncation(float minMm, float maxMm) {
    if(!api_ || !stereoDynamicHasField(api_, set_depth_truncation_range) || !api_->set_depth_truncation_range) {
        return false;
    }
    checkStatus(api_->set_depth_truncation_range(handle_, minMm, maxMm), "setting the stereo depth range");
    return true;
}

float StereoModel::depthTruncation() const {
    if(!api_ || !stereoDynamicHasField(api_, get_depth_truncation) || !api_->get_depth_truncation) {
        return 0.0F;
    }
    float value = 0.0F;
    checkStatus(api_->get_depth_truncation(handle_, &value), "reading the depth truncation");
    return value;
}

}  // namespace stereo
}  // namespace libobsensor
