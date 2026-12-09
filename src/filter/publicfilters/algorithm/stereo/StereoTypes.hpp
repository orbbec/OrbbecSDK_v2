// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "stereo_dynamic.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// Tests whether an appended ABI V1 function-table field is present.
#define stereoDynamicHasField(table, field) \
    (offsetof(StereoDynamicApiV1, field) + sizeof((table)->field) <= (table)->struct_size)

// ---------------------------------------------------------------------------
// SDK-owned description of the stereo algorithm.
//
// These types are the SDK's view of the algorithm. They mirror the fields
// used by the SDK and are converted to the algorithm's C ABI types here. The
// SDK does not include the algorithm's C++ API header, stereo_model.hpp.
//
// Keeping the SDK-side types separate from the algorithm package is what
// makes the algorithm replaceable at runtime: a new package only has to
// expose the same C ABI, and nothing in the SDK has to be recompiled.
// ---------------------------------------------------------------------------

namespace libobsensor {
namespace stereo {

constexpr float kDefaultConfidenceThreshold = 179.0F;

// Output grid selected by the algorithm for a prepared session.
enum class OutputResolution : uint32_t {
    FHD1200  = 1,
    SVGA600  = 2,
    FHD1080 = 3,
    HD720    = 4,
    W848H480 = 5,
    VGA480   = 6,
    Asym1280 = 7,  // Stoat: 2560x1920 left / 1280x960 right -> 1280x960 output
    Asym640  = 8,  // Stoat: 2560x1920 left / 1280x960 right -> 640x480 output
};

// How the algorithm maps the rectified image back onto the output grid.
enum class RectifyMode : uint32_t {
    Crop     = 0,
    Preserve = 1,
    CropMax  = 2,
};

// Distortion model of the stereo pair.
enum class DistortionModel : uint32_t {
    K6   = 0,
    KB   = 1,
    Auto = 2,
};

// Bundled model selected by the algorithm.
enum class ModelSize : uint32_t {
    Small  = 0,
    Medium = 1,
    Large  = 2,
    Stoat  = 3,  // Asymmetric Stoat configuration (model selected by the output grid)
};

// Tightly packed image descriptor handed to the algorithm.
struct ImageView {
    const uint8_t *data{nullptr};
    int            width{0};
    int            height{0};
    size_t         byte_count{0};
};

struct CameraCalibration {
    int    width{0};
    int    height{0};
    double fx{0.0};
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
    double k1{0.0};
    double k2{0.0};
    double k3{0.0};
    double k4{0.0};
    double k5{0.0};
    double k6{0.0};
    double p1{0.0};
    double p2{0.0};
};

struct StereoCalibration {
    CameraCalibration left;
    CameraCalibration right;
    double            rotation_rx{0.0};
    double            rotation_ry{0.0};
    double            rotation_rz{0.0};
    double            translation_tx{0.0};
    double            translation_ty{0.0};
    double            translation_tz{0.0};
    double            temp_coeff_l{0.0};
    double            temp_calib_l{0.0};
    double            temp_coeff_r{0.0};
    double            temp_calib_r{0.0};
    DistortionModel   distortion_model{DistortionModel::K6};
};

struct D2CParams {
    CameraCalibration source_depth;
    CameraCalibration target_rgb;
    DistortionModel   target_distortion_model{DistortionModel::K6};
    double            rotation_row_major[9]{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    double            translation_mm[3]{0.0, 0.0, 0.0};
};

struct D2CParamsSet {
    D2CParams fhd1200;
    D2CParams fhd1080;
    D2CParams svga600;
    D2CParams hd720;
    D2CParams w848h480;
    D2CParams vga480;
};

struct PrepareOptions {
    OutputResolution output_resolution{OutputResolution::FHD1200};
    RectifyMode     rectify_mode{RectifyMode::Preserve};
    DistortionModel distortion_model{DistortionModel::Auto};
};

struct DependencyVersion {
    std::string name;
    std::string build_version;
    std::string runtime_version;
};

struct VersionInfo {
    std::string               api_version;
    std::string               release_version;
    bool                      model_initialized{false};
    std::string               model_name;
    uint32_t                  model_version{0};
    std::vector<DependencyVersion> dependencies;
};

// ---------------------------------------------------------------------------
// Conversions between the SDK types above and the algorithm's ABI structs.
// ---------------------------------------------------------------------------

StereoDynamicCamera      toAbiCamera(const CameraCalibration &camera);
CameraCalibration        fromAbiCamera(const StereoDynamicCamera &camera);
StereoDynamicCalibration toAbiCalibration(const StereoCalibration &calibration);
StereoCalibration        fromAbiCalibration(const StereoDynamicCalibration &calibration);
StereoDynamicD2C         toAbiD2C(const D2CParams &params);
D2CParams                fromAbiD2C(const StereoDynamicD2C &params);
StereoDynamicD2CSet      toAbiD2CSet(const D2CParamsSet &set);
D2CParamsSet             fromAbiD2CSet(const StereoDynamicD2CSet &set);
StereoDynamicImage       toAbiImage(const ImageView &image);
VersionInfo              fromAbiVersion(const StereoDynamicVersion &version);

}  // namespace stereo
}  // namespace libobsensor
