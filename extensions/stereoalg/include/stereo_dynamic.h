#ifndef STEREO_DYNAMIC_H
#define STEREO_DYNAMIC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct StereoDynamicModel StereoDynamicModel;

enum { STEREO_DYNAMIC_ABI_V1 = 1 };
enum StereoDynamicResolution { STEREO_FHD1200 = 1, STEREO_SVGA600 = 2, STEREO_FHD1080 = 3, STEREO_HD720 = 4, STEREO_W848H480 = 5, STEREO_VGA480 = 6, STEREO_ASYM1280 = 7, STEREO_ASYM640 = 8 };
enum StereoDynamicMode { STEREO_CROP = 0, STEREO_PRESERVE = 1, STEREO_CROP_MAX = 2, STEREO_FISHEYE_EQUIDISTANT = 3 };
enum StereoDynamicDistortion { STEREO_K6 = 0, STEREO_KB = 1, STEREO_DISTORTION_AUTO = 2 };
enum StereoDynamicModelSize { STEREO_SMALL = 0, STEREO_MEDIUM = 1, STEREO_LARGE = 2, STEREO_STOAT = 3, STEREO_PRO_INT8 = 4, STEREO_PRO_FP16 = 5 };

typedef struct StereoDynamicCamera {
    int32_t width, height;
    double  fx, fy, cx, cy;
    double  k1, k2, k3, k4, k5, k6, p1, p2;
} StereoDynamicCamera;

typedef struct StereoDynamicCalibration {
    StereoDynamicCamera left, right;
    double              rotation_rx, rotation_ry, rotation_rz;
    double              translation_tx, translation_ty, translation_tz;
    double              temp_coeff_l, temp_calib_l, temp_coeff_r, temp_calib_r;
    uint32_t            distortion_model;
} StereoDynamicCalibration;

typedef struct StereoDynamicImage {
    const uint8_t *data;
    int32_t        width, height;
    size_t         byte_count;
} StereoDynamicImage;

typedef struct StereoDynamicD2C {
    StereoDynamicCamera source_depth, target_rgb;
    uint32_t            target_distortion_model;
    double              rotation_row_major[9], translation_mm[3];
} StereoDynamicD2C;
typedef struct StereoDynamicD2CSet {
    StereoDynamicD2C fhd1200, fhd1080, svga600, hd720, w848h480, vga480;
} StereoDynamicD2CSet;
typedef struct StereoDynamicPoint {
    float   x_mm, y_mm, z_mm;
    uint8_t r, g, b;
} StereoDynamicPoint;
typedef struct StereoDynamicDependency {
    char name[128], build_version[128], runtime_version[128];
} StereoDynamicDependency;
enum { STEREO_DYNAMIC_MAX_DEPENDENCIES = 32 };
typedef struct StereoDynamicVersion {
    char                    api_version[128], release_version[128], model_name[128];
    int                     model_initialized;
    uint32_t                model_version;
    size_t                  dependency_count;
    StereoDynamicDependency dependencies[STEREO_DYNAMIC_MAX_DEPENDENCIES];
} StereoDynamicVersion;

typedef struct StereoDynamicApiV1 {
    uint32_t abi_version;
    uint32_t struct_size;
    /* Error text is owned by the library and valid until the next API call on this thread. */
    const char *(*last_error)(void);
    int (*create)(StereoDynamicModel **out);
    void (*destroy)(StereoDynamicModel *model);
    int (*load_calibration_json)(const char *path, StereoDynamicCalibration *out);
    int (*prepare)(StereoDynamicModel *model, const StereoDynamicCalibration *calibration, uint32_t resolution, uint32_t mode, uint32_t distortion);
    int (*initialize)(StereoDynamicModel *model, uint32_t model_size);
    int (*get_rectified_params)(StereoDynamicModel *model, StereoDynamicCalibration *out);
    int (*rectify)(StereoDynamicModel *model, const StereoDynamicImage *left, const StereoDynamicImage *right, uint8_t *left_device, uint8_t *right_device);
    int (*infer_disp)(StereoDynamicModel *model, const uint8_t *left_device, const uint8_t *right_device, size_t rgb_bytes, uint16_t *output_host, uint8_t *confidence_host, size_t pixels,
                      int is_depth, int apply_conf);
    int (*disp_to_depth)(StereoDynamicModel *model, const uint16_t *disparity_x100, float *depth_mm, size_t pixels, float truncation_mm);
    int (*set_confidence_threshold)(StereoDynamicModel *model, float threshold);
    /* Added at the end of V1; check struct_size before using new fields. */
    int (*initialized)(StereoDynamicModel *, int *out);
    int (*get_version_info)(StereoDynamicModel *, StereoDynamicVersion *out);
    int (*set_current_temperature)(StereoDynamicModel *, double temperature);
    int (*get_pre_rectified_params)(StereoDynamicModel *, StereoDynamicCalibration *out);
    int (*get_current_d2c_params)(StereoDynamicModel *, StereoDynamicD2C *out);
    int (*get_d2c_params)(StereoDynamicModel *, StereoDynamicD2CSet *out);
    int (*rectify_with_pre)(StereoDynamicModel *, const StereoDynamicImage *, const StereoDynamicImage *, uint8_t *, uint8_t *, uint8_t *, uint8_t *);
    int (*rectify_device)(StereoDynamicModel *, const StereoDynamicImage *, const StereoDynamicImage *, uint8_t *, uint8_t *, uint8_t *, uint8_t *);
    int (*rectify_yuyv)(StereoDynamicModel *, const StereoDynamicImage *, const StereoDynamicImage *, uint8_t *, uint8_t *, uint8_t *, uint8_t *);
    int (*rectify_yuyv_device)(StereoDynamicModel *, const StereoDynamicImage *, const StereoDynamicImage *, uint8_t *, uint8_t *, uint8_t *, uint8_t *);
    int (*infer_disp_device)(StereoDynamicModel *, const uint8_t *, const uint8_t *, size_t, uint16_t *, uint8_t *, size_t, int, int);
    int (*get_confidence_threshold)(StereoDynamicModel *, float *out);
    int (*set_depth_truncation)(StereoDynamicModel *, float);
    int (*get_depth_truncation)(StereoDynamicModel *, float *out);
    int (*cuda_data_to_cpu)(StereoDynamicModel *, const uint8_t *, const uint8_t *, uint8_t *, uint8_t *, size_t);
    int (*disp_to_depth_f32)(StereoDynamicModel *, const float *, float *, size_t, float);
    int (*disp_to_depth_device_u16)(StereoDynamicModel *, const uint16_t *, float *, size_t, float);
    int (*disp_to_depth_device_f32)(StereoDynamicModel *, const float *, float *, size_t, float);
    /* CPU points are compact; query required count using points=NULL, capacity=0. */
    int (*depth_to_point_cloud)(StereoDynamicModel *, const float *, size_t, const uint8_t *, size_t, float, StereoDynamicPoint *, size_t, size_t *);
    /* GPU points are organized, one per pixel; point_capacity must be >= pixel count. */
    int (*depth_to_point_cloud_device)(StereoDynamicModel *, const float *, size_t, StereoDynamicPoint *, size_t, const uint8_t *, size_t, float, uint32_t *);
    int (*apply_confidence_f32)(float *, const float *, size_t, float);
    int (*apply_confidence_u8)(float *, const uint8_t *, size_t, uint8_t);
    int (*apply_confidence_device_f32)(float *, const float *, size_t, float);
    int (*apply_confidence_device_u8)(float *, const uint8_t *, size_t, uint8_t);
    /* R31 extensions. Check struct_size before using these entries. */
    int (*set_depth_truncation_range)(StereoDynamicModel *, float min_mm, float max_mm);
    int (*get_depth_truncation_range)(StereoDynamicModel *, float *min_mm, float *max_mm);
    int (*set_depth_truncation_enabled)(StereoDynamicModel *, int enabled);
    int (*get_depth_truncation_enabled)(StereoDynamicModel *, int *enabled);
} StereoDynamicApiV1;

typedef const StereoDynamicApiV1 *(*StereoGetDynamicApiFn)(uint32_t requested_version);

/* Load with RTLD_NODELETE; destroy all handles before dlclose. Table is library-owned. */
#if defined(__GNUC__)
__attribute__((visibility("default")))
#endif
const StereoDynamicApiV1 *
stereo_get_dynamic_api(uint32_t requested_version);

#ifdef __cplusplus
}
#endif
#endif
