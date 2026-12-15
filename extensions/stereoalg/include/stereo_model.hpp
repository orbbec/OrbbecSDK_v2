#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#if defined(__GNUC__)
#define STEREO_API __attribute__((visibility("default")))
#else
#define STEREO_API
#endif

namespace stereo {

constexpr float kDefaultConfidenceThreshold = 179.0F;

enum class OutputResolution : std::uint32_t {
    FHD1200  = 1,
    SVGA600  = 2,
    FHD1080  = 3,
    HD720    = 4,
    W848H480 = 5,
    VGA480   = 6,
    Asym1280 = 7,
    Asym640  = 8,
};
enum class RectifyMode : std::uint32_t { Crop = 0, Preserve = 1, CropMax = 2, FisheyeEquidistant = 3 };
enum class DistortionModel : std::uint32_t { K6 = 0, KB = 1, Auto = 2 };

// Selects the corresponding model from the models directory. Stoat is used for both asymmetric input configurations.
enum class ModelSize : std::uint32_t {
    Small   = 0,
    Medium  = 1,
    Large   = 2,
    Stoat   = 3,
    ProInt8 = 4,
    ProFp16 = 5,
};

// Tightly packed image view. RGB888 uses 3 bytes per pixel and YUYV uses 2 bytes per pixel.
struct ImageView {
    const std::uint8_t *data{ nullptr };
    int                 width{ 0 };
    int                 height{ 0 };
    std::size_t         byte_count{ 0 };
};

// Reports build-time and runtime versions. An empty version means the version is unavailable and does not imply compatibility with all versions.
struct DependencyVersion {
    std::string name;
    std::string build_version;
    std::string runtime_version;
};

struct VersionInfo {
    std::string                    api_version;
    std::string                    release_version;
    bool                           model_initialized{ false };
    std::string                    model_name;
    std::uint32_t                  model_version{ 0 };
    std::vector<DependencyVersion> dependencies;
};

struct PrepareOptions {
    OutputResolution output_resolution{ OutputResolution::FHD1200 };
    RectifyMode      rectify_mode{ RectifyMode::Preserve };
    DistortionModel  distortion_model{ DistortionModel::Auto };
};

struct CameraCalibration {
    int    width{ 0 };
    int    height{ 0 };
    double fx{ 0.0 };
    double fy{ 0.0 };
    double cx{ 0.0 };
    double cy{ 0.0 };
    double k1{ 0.0 };
    double k2{ 0.0 };
    double k3{ 0.0 };
    double k4{ 0.0 };
    double k5{ 0.0 };
    double k6{ 0.0 };
    double p1{ 0.0 };
    double p2{ 0.0 };
};

struct StereoCalibration {
    CameraCalibration left;
    CameraCalibration right;
    double            rotation_rx{ 0.0 };
    double            rotation_ry{ 0.0 };
    double            rotation_rz{ 0.0 };
    double            translation_tx{ 0.0 };
    double            translation_ty{ 0.0 };
    double            translation_tz{ 0.0 };
    double            temp_coeff_l{ 0.0 };
    double            temp_calib_l{ 0.0 };
    double            temp_coeff_r{ 0.0 };
    double            temp_calib_r{ 0.0 };
    DistortionModel   distortion_model{ DistortionModel::K6 };
};

struct D2CParams {
    CameraCalibration source_depth;
    CameraCalibration target_rgb;
    DistortionModel   target_distortion_model{ DistortionModel::K6 };
    double            rotation_row_major[9]{ 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
    double            translation_mm[3]{ 0.0, 0.0, 0.0 };
};

struct D2CParamsSet {
    D2CParams fhd1200;
    D2CParams fhd1080;
    D2CParams svga600;
    D2CParams hd720;
    D2CParams w848h480;
    D2CParams vga480;
};

struct PointXYZRgb {
    float        x_mm{ 0.0F };
    float        y_mm{ 0.0F };
    float        z_mm{ 0.0F };
    std::uint8_t r{ 255 };
    std::uint8_t g{ 255 };
    std::uint8_t b{ 255 };
};

struct PointCloud {
    std::vector<PointXYZRgb> points;
};

STEREO_API StereoCalibration loadStereoCalibrationJson(const std::string &path);

STEREO_API void applyConfidenceThr(float *depth_mm, const float *confidence, std::size_t pixel_count, float confidence_threshold = kDefaultConfidenceThreshold);

STEREO_API void applyConfidenceThr(float *depth_mm, const std::uint8_t *confidence_u8, std::size_t pixel_count, std::uint8_t confidence_threshold = 178U);

// Filters in place on the device. Input and output buffers reside on the device, and filtering completes before the call returns.
STEREO_API void applyConfidenceThrDevice(float *depth_mm_device, const float *confidence_device, std::size_t pixel_count,
                                         float confidence_threshold = kDefaultConfidenceThreshold);
STEREO_API void applyConfidenceThrDevice(float *depth_mm_device, const std::uint8_t *confidence_u8_device, std::size_t pixel_count,
                                         std::uint8_t confidence_threshold = 178U);

class StereoModel {
public:
    STEREO_API StereoModel();
    STEREO_API explicit StereoModel(ModelSize model_size);
    STEREO_API ~StereoModel();
    StereoModel(const StereoModel &)                       = delete;
    StereoModel            &operator=(const StereoModel &) = delete;
    STEREO_API              StereoModel(StereoModel &&) noexcept;
    STEREO_API StereoModel &operator=(StereoModel &&) noexcept;

    STEREO_API void initialize(ModelSize model_size);
    STEREO_API bool initialized() const noexcept;
    // Can be queried before initialize(). Model information reflects the most recent successful initialization.
    STEREO_API VersionInfo       getVersionInfo() const;
    STEREO_API void              setCurrentTemperature(double temp_cur);
    STEREO_API void              prepare(const StereoCalibration &calibration, const PrepareOptions &options = {});
    STEREO_API StereoCalibration getRectifiedParams() const;
    STEREO_API StereoCalibration getPreRectifiedParams() const;
    STEREO_API D2CParamsSet      getD2CParams() const;
    STEREO_API D2CParams         getCurrentD2CParams() const;

    // Validates the left and right input dimensions separately. prepare() determines the output dimensions. Outputs are ready when the call returns.
    STEREO_API void rectify(const ImageView &left, const ImageView &right, std::uint8_t *left_rectified, std::uint8_t *right_rectified,
                            std::uint8_t *left_pre_rectified = nullptr, std::uint8_t *right_pre_rectified = nullptr);
    STEREO_API void rectifyDevice(const ImageView &left, const ImageView &right, std::uint8_t *left_rectified, std::uint8_t *right_rectified,
                                  std::uint8_t *left_pre_rectified = nullptr, std::uint8_t *right_pre_rectified = nullptr);
    STEREO_API void rectifyYuyv(const ImageView &left, const ImageView &right, std::uint8_t *left_rectified, std::uint8_t *right_rectified,
                                std::uint8_t *left_pre_rectified = nullptr, std::uint8_t *right_pre_rectified = nullptr);
    // Takes device YUYV422 input and produces device RGB888 output. Each input image must have an even width.
    STEREO_API void rectifyYuyvDevice(const ImageView &left, const ImageView &right, std::uint8_t *left_rectified, std::uint8_t *right_rectified,
                                      std::uint8_t *left_pre_rectified = nullptr, std::uint8_t *right_pre_rectified = nullptr);

    // Input is host RGB888; outputs are caller-owned CUDA device buffers.
    // Rectified outputs are at the prepared output resolution. Optional
    // pre-rectified outputs have the same geometry but no undistortion and
    // must be either both null or both non-null.
    STEREO_API void rectify(const std::uint8_t *left_rgb, const std::uint8_t *right_rgb, std::uint8_t *left_rectified, std::uint8_t *right_rectified,
                            std::size_t input_rgb_byte_count, std::uint8_t *left_pre_rectified = nullptr, std::uint8_t *right_pre_rectified = nullptr);

    // Input is full-resolution RGB888 already on the CUDA device; outputs are
    // caller-owned CUDA device RGB888 buffers. No host-to-device copy is
    // performed. input_rgb_byte_count is the byte count of each input image at
    // the prepared input resolution, matching rectify().
    STEREO_API void rectifyDevice(const std::uint8_t *left_rgb_device, const std::uint8_t *right_rgb_device, std::uint8_t *left_rectified_device,
                                  std::uint8_t *right_rectified_device, std::size_t input_rgb_byte_count, std::uint8_t *left_pre_rectified_device = nullptr,
                                  std::uint8_t *right_pre_rectified_device = nullptr);

    // Input is host YUYV422; outputs are caller-owned CUDA device RGB888 buffers.
    STEREO_API void rectifyYuyv(const std::uint8_t *left_yuyv, const std::uint8_t *right_yuyv, std::uint8_t *left_rectified, std::uint8_t *right_rectified,
                                std::size_t input_yuyv_byte_count, std::uint8_t *left_pre_rectified = nullptr, std::uint8_t *right_pre_rectified = nullptr);

    STEREO_API void rectifyYuyvDevice(const std::uint8_t *left_yuyv_device, const std::uint8_t *right_yuyv_device, std::uint8_t *left_rectified_device,
                                      std::uint8_t *right_rectified_device, std::size_t input_yuyv_byte_count,
                                      std::uint8_t *left_pre_rectified_device = nullptr, std::uint8_t *right_pre_rectified_device = nullptr);

    // Rectified inputs are CUDA device buffers; outputs are host arrays.
    // Compact output: disparity is pixels * 100, or depth in millimeters when
    // is_depth is true. Confidence is 0..255, higher is more reliable.
    // apply_conf filters the main output with the threshold configured by
    // setConfidenceThreshold(); filtered positions are written as 0.
    // When is_depth is true, depth beyond the distance configured by
    // setDepthTruncation() is also written as 0 when truncation is enabled.
    STEREO_API void inferDisp(const std::uint8_t *left_rectified_rgb, const std::uint8_t *right_rectified_rgb, std::size_t rgb_byte_count,
                              std::uint16_t *output, std::uint8_t *confidence_u8, std::size_t pixel_count, bool is_depth, bool apply_conf);

    // Device-output variant of inferDisp(): inputs and outputs are all CUDA
    // device buffers. The GPU pipeline runs end to end and never copies the
    // results to host memory; the internal stream is synchronized before the
    // call returns, so the output buffers are ready to use. Output encoding
    // matches inferDisp(): disparity is pixels * 100, or depth in millimeters
    // when is_depth is true; confidence is 0..255. apply_conf filters the main
    // output with the threshold configured by setConfidenceThreshold();
    // setDepthTruncation() truncates depth output in the same way as inferDisp().
    STEREO_API void inferDispDevice(const std::uint8_t *left_rectified_rgb, const std::uint8_t *right_rectified_rgb, std::size_t rgb_byte_count,
                                    std::uint16_t *output_device, std::uint8_t *confidence_u8_device, std::size_t pixel_count, bool is_depth, bool apply_conf);

    // Confidence threshold used when apply_conf is true. Range [0, 256];
    // the default is kDefaultConfidenceThreshold (179.0F).
    STEREO_API void  setConfidenceThreshold(float confidence_threshold);
    STEREO_API float confidenceThreshold() const noexcept;

    // Depth truncation distance in millimeters used when is_depth is true.
    // Depth beyond the distance is written as 0; disparity output is not
    // affected. 0 disables truncation (default). Must be finite and >= 0.
    STEREO_API void  setDepthTruncation(float truncation_distance_mm);
    STEREO_API float depthTruncation() const noexcept;

    // Closed range in millimeters. Zero disables the respective bound.
    // The range and its enable state are independent.
    STEREO_API void setDepthTruncation(float min_depth_mm, float max_depth_mm);
    STEREO_API void getDepthTruncation(float &min_depth_mm, float &max_depth_mm) const noexcept;
    // Initially enabled with both bounds zero. Disabling preserves the configured range.
    STEREO_API void setDepthTruncationEnabled(bool enabled) noexcept;
    STEREO_API bool depthTruncationEnabled() const noexcept;

    STEREO_API void cudaDataToCpu(const std::uint8_t *left_rectified_device, const std::uint8_t *right_rectified_device, std::uint8_t *left_rectified_rgb,
                                  std::uint8_t *right_rectified_rgb, std::size_t rgb_byte_count);

    // disparity must use the current prepare() output grid; pixel_count must
    // match its width*height. The uint16_t overload expects disparity * 100.
    // Applies the enabled model range. A positive per-call cutoff further limits
    // the upper bound. Both filters are bypassed when truncation is disabled.
    STEREO_API void dispToDepth(const float *disp, float *depth_mm, std::size_t pixel_count, float truncation_distance_mm = 0.0F) const;

    // Uses the same prepared output-grid calibration as the float overload.
    STEREO_API void dispToDepth(const std::uint16_t *disparity_x100, float *depth_mm, std::size_t pixel_count, float truncation_distance_mm = 0.0F) const;

    STEREO_API PointCloud depthToPointCloud(const float *depth_mm, std::size_t pixel_count, const std::uint8_t *rectified_rgb = nullptr,
                                            std::size_t rgb_byte_count = 0, float max_depth_mm = 0.0F) const;

    // Uses the same disparity units as the CPU conversion and writes float32 depth in millimeters to device memory.
    // Only prepare() is required. pixel_count must equal the number of pixels in the current output grid.
    STEREO_API void dispToDepthDevice(const float *disp_device, float *depth_mm_device, std::size_t pixel_count, float truncation_distance_mm = 0.0F) const;
    STEREO_API void dispToDepthDevice(const std::uint16_t *disparity_x100_device, float *depth_mm_device, std::size_t pixel_count,
                                      float truncation_distance_mm = 0.0F) const;

    // Writes an organized point cloud to device memory, with one point per pixel. Invalid points have zero XYZ and RGB values. Capacity must be at least
    // pixel_count. Valid points are white if no color input is provided. The optional valid-point count is written to device memory without a copy to the host.
    STEREO_API void depthToPointCloudDevice(const float *depth_mm_device, std::size_t pixel_count, PointXYZRgb *points_device, std::size_t point_capacity,
                                            const std::uint8_t *rectified_rgb_device = nullptr, std::size_t rgb_byte_count = 0, float max_depth_mm = 0.0F,
                                            std::uint32_t *valid_count_device = nullptr) const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace stereo

#undef STEREO_API
