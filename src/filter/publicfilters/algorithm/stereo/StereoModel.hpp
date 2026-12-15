// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "stereo_dynamic.h"
#include "StereoTypes.hpp"

#include <cstdint>
#include <string>

// ---------------------------------------------------------------------------
// C++ facade over the runtime-loaded stereo algorithm.
//
// The facade hides the C ABI from its users: it owns one algorithm model
// handle, converts the SDK types to and from the ABI structs and turns the
// ABI's status codes into exceptions.
//
// Nothing here links against the algorithm. The model only works on top of a
// StereoLibrary that has already resolved the ABI table.
// ---------------------------------------------------------------------------

namespace libobsensor {
namespace stereo {

class StereoModel {
public:
    // Takes ownership of a new algorithm model handle.
    explicit StereoModel(const StereoDynamicApiV1 *api);
    ~StereoModel();

    StereoModel(const StereoModel &)            = delete;
    StereoModel &operator=(const StereoModel &) = delete;

    // Loads the bundled model for the given size.
    void initialize(ModelSize modelSize);

    // True once a model has been loaded successfully.
    bool initialized() const;

    // Version of the loaded algorithm and of the model it reports.
    VersionInfo getVersionInfo() const;

    // Ambient temperature used for the temperature compensation.
    void setCurrentTemperature(double temperature);

    // Prepares the output grid for a calibration.
    void prepare(const StereoCalibration &calibration, const PrepareOptions &options = PrepareOptions());

    // Calibration of the rectified / pre-rectified output grid.
    StereoCalibration getRectifiedParams() const;
    StereoCalibration getPreRectifiedParams() const;

    // Depth-to-color calibrations published by the algorithm.
    D2CParamsSet getD2CParams() const;
    D2CParams    getCurrentD2CParams() const;

    // True when the loaded algorithm publishes the calibration of the
    // current output grid. Older packages do not provide it.
    bool hasCurrentD2CParams() const;

    // Rectifies a YUYV pair on the host and writes RGB888 into the caller's
    // device buffers. The pre-rectified outputs are optional and must be
    // either both null or both non-null.
    void rectifyYuyv(const ImageView &left, const ImageView &right, uint8_t *leftRectified, uint8_t *rightRectified,
                     uint8_t *leftPreRectified = nullptr, uint8_t *rightPreRectified = nullptr);

    // Copies RGB888 from device memory to the host.
    void cudaDataToCpu(const uint8_t *leftDevice, const uint8_t *rightDevice, uint8_t *leftHost, uint8_t *rightHost, size_t rgbByteCount);

    // Runs the model. The inputs are device buffers, the outputs are host
    // arrays: depth (or disparity) as uint16 and confidence as uint8.
    void inferDisp(const uint8_t *leftDevice, const uint8_t *rightDevice, size_t rgbByteCount, uint16_t *output, uint8_t *confidence,
                   size_t pixelCount, bool isDepth, bool applyConfidence);

    void  setConfidenceThreshold(float threshold);
    float confidenceThreshold() const;

    void  setDepthTruncation(float truncationDistanceMm);
    float depthTruncation() const;
    bool  setDepthTruncation(float minMm, float maxMm);

private:
    // Throws when the algorithm reports a failure.
    void checkStatus(int status, const char *operation) const;

    const StereoDynamicApiV1 *api_{nullptr};
    StereoDynamicModel       *handle_{nullptr};
    // Tracked locally so the state is known even when the loaded package
    // does not report it.
    bool initialized_{false};
};

}  // namespace stereo
}  // namespace libobsensor
