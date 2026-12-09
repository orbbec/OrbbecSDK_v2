// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "StereoTypes.hpp"

#include <cstring>

namespace libobsensor {
namespace stereo {

namespace {

// Copies a fixed-size C character array into a std::string and stops at the
// first NUL. The ABI reports string fields as char[128] without a length.
std::string fromFixedString(const char *value, size_t capacity) {
    if(!value) {
        return std::string();
    }
    const size_t length = ::strnlen(value, capacity);
    return std::string(value, length);
}

}  // namespace

StereoDynamicCamera toAbiCamera(const CameraCalibration &camera) {
    StereoDynamicCamera abi{};
    abi.width  = camera.width;
    abi.height = camera.height;
    abi.fx     = camera.fx;
    abi.fy     = camera.fy;
    abi.cx     = camera.cx;
    abi.cy     = camera.cy;
    abi.k1     = camera.k1;
    abi.k2     = camera.k2;
    abi.k3     = camera.k3;
    abi.k4     = camera.k4;
    abi.k5     = camera.k5;
    abi.k6     = camera.k6;
    abi.p1     = camera.p1;
    abi.p2     = camera.p2;
    return abi;
}

CameraCalibration fromAbiCamera(const StereoDynamicCamera &camera) {
    CameraCalibration value{};
    value.width  = camera.width;
    value.height = camera.height;
    value.fx     = camera.fx;
    value.fy     = camera.fy;
    value.cx     = camera.cx;
    value.cy     = camera.cy;
    value.k1     = camera.k1;
    value.k2     = camera.k2;
    value.k3     = camera.k3;
    value.k4     = camera.k4;
    value.k5     = camera.k5;
    value.k6     = camera.k6;
    value.p1     = camera.p1;
    value.p2     = camera.p2;
    return value;
}

StereoDynamicCalibration toAbiCalibration(const StereoCalibration &calibration) {
    StereoDynamicCalibration abi{};
    abi.left              = toAbiCamera(calibration.left);
    abi.right             = toAbiCamera(calibration.right);
    abi.rotation_rx       = calibration.rotation_rx;
    abi.rotation_ry       = calibration.rotation_ry;
    abi.rotation_rz       = calibration.rotation_rz;
    abi.translation_tx    = calibration.translation_tx;
    abi.translation_ty    = calibration.translation_ty;
    abi.translation_tz    = calibration.translation_tz;
    abi.temp_coeff_l      = calibration.temp_coeff_l;
    abi.temp_calib_l      = calibration.temp_calib_l;
    abi.temp_coeff_r      = calibration.temp_coeff_r;
    abi.temp_calib_r      = calibration.temp_calib_r;
    abi.distortion_model  = static_cast<uint32_t>(calibration.distortion_model);
    return abi;
}

StereoCalibration fromAbiCalibration(const StereoDynamicCalibration &calibration) {
    StereoCalibration value{};
    value.left             = fromAbiCamera(calibration.left);
    value.right            = fromAbiCamera(calibration.right);
    value.rotation_rx      = calibration.rotation_rx;
    value.rotation_ry      = calibration.rotation_ry;
    value.rotation_rz      = calibration.rotation_rz;
    value.translation_tx   = calibration.translation_tx;
    value.translation_ty   = calibration.translation_ty;
    value.translation_tz   = calibration.translation_tz;
    value.temp_coeff_l     = calibration.temp_coeff_l;
    value.temp_calib_l     = calibration.temp_calib_l;
    value.temp_coeff_r     = calibration.temp_coeff_r;
    value.temp_calib_r     = calibration.temp_calib_r;
    value.distortion_model = static_cast<DistortionModel>(calibration.distortion_model);
    return value;
}

StereoDynamicD2C toAbiD2C(const D2CParams &params) {
    StereoDynamicD2C abi{};
    abi.source_depth          = toAbiCamera(params.source_depth);
    abi.target_rgb            = toAbiCamera(params.target_rgb);
    abi.target_distortion_model = static_cast<uint32_t>(params.target_distortion_model);
    std::memcpy(abi.rotation_row_major, params.rotation_row_major, sizeof(abi.rotation_row_major));
    std::memcpy(abi.translation_mm, params.translation_mm, sizeof(abi.translation_mm));
    return abi;
}

D2CParams fromAbiD2C(const StereoDynamicD2C &params) {
    D2CParams value{};
    value.source_depth            = fromAbiCamera(params.source_depth);
    value.target_rgb              = fromAbiCamera(params.target_rgb);
    value.target_distortion_model = static_cast<DistortionModel>(params.target_distortion_model);
    std::memcpy(value.rotation_row_major, params.rotation_row_major, sizeof(value.rotation_row_major));
    std::memcpy(value.translation_mm, params.translation_mm, sizeof(value.translation_mm));
    return value;
}

StereoDynamicD2CSet toAbiD2CSet(const D2CParamsSet &set) {
    StereoDynamicD2CSet abi{};
    abi.fhd1200 = toAbiD2C(set.fhd1200);
    abi.fhd1080 = toAbiD2C(set.fhd1080);
    abi.svga600 = toAbiD2C(set.svga600);
    abi.hd720   = toAbiD2C(set.hd720);
    abi.w848h480 = toAbiD2C(set.w848h480);
    abi.vga480  = toAbiD2C(set.vga480);
    return abi;
}

D2CParamsSet fromAbiD2CSet(const StereoDynamicD2CSet &set) {
    D2CParamsSet value{};
    value.fhd1200  = fromAbiD2C(set.fhd1200);
    value.fhd1080  = fromAbiD2C(set.fhd1080);
    value.svga600  = fromAbiD2C(set.svga600);
    value.hd720    = fromAbiD2C(set.hd720);
    value.w848h480 = fromAbiD2C(set.w848h480);
    value.vga480   = fromAbiD2C(set.vga480);
    return value;
}

StereoDynamicImage toAbiImage(const ImageView &image) {
    StereoDynamicImage abi{};
    abi.data       = image.data;
    abi.width      = image.width;
    abi.height     = image.height;
    abi.byte_count = image.byte_count;
    return abi;
}

VersionInfo fromAbiVersion(const StereoDynamicVersion &version) {
    VersionInfo info{};
    info.api_version        = fromFixedString(version.api_version, sizeof(version.api_version));
    info.release_version    = fromFixedString(version.release_version, sizeof(version.release_version));
    info.model_initialized  = version.model_initialized != 0;
    info.model_name         = fromFixedString(version.model_name, sizeof(version.model_name));
    info.model_version      = version.model_version;
    const size_t count      = version.dependency_count;
    const size_t maxCount   = static_cast<size_t>(STEREO_DYNAMIC_MAX_DEPENDENCIES);
    info.dependencies.reserve(count < maxCount ? count : maxCount);
    for(size_t index = 0; index < count && index < maxCount; ++index) {
        const auto &dependency = version.dependencies[index];
        DependencyVersion entry;
        entry.name           = fromFixedString(dependency.name, sizeof(dependency.name));
        entry.build_version  = fromFixedString(dependency.build_version, sizeof(dependency.build_version));
        entry.runtime_version = fromFixedString(dependency.runtime_version, sizeof(dependency.runtime_version));
        info.dependencies.push_back(entry);
    }
    return info;
}

}  // namespace stereo
}  // namespace libobsensor
