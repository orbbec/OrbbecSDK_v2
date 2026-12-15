// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P157GAlgParamManager.hpp"

#include "IDevice.hpp"
#include "logger/LoggerInterval.hpp"
#include "property/InternalProperty.hpp"
#include "stream/StreamIntrinsicsManager.hpp"
#include "stream/StreamProfile.hpp"
#include "stream/StreamProfileFactory.hpp"

#include <algorithm>
#include <vector>

namespace libobsensor {

namespace {

OBCameraDistortionModel inferDistortionModel(const float distortion[8]) {
    return distortion[4] != 0.0f || distortion[5] != 0.0f || distortion[6] != 0.0f || distortion[7] != 0.0f ? OB_DISTORTION_BROWN_CONRADY_K6
                                                                                                            : OB_DISTORTION_KANNALA_BRANDT4;
}

OBCameraParam convertCustomAlignParams(const CustomAlignParams &params) {
    OBCameraParam result{};

    result.rgbIntrinsic.width  = static_cast<int16_t>(params.resolutionLeftRight[0]);
    result.rgbIntrinsic.height = static_cast<int16_t>(params.resolutionLeftRight[1]);
    result.rgbIntrinsic.fx     = params.focalLengthLeft[0];
    result.rgbIntrinsic.fy     = params.focalLengthLeft[1];
    result.rgbIntrinsic.cx     = params.principalPointLeft[0];
    result.rgbIntrinsic.cy     = params.principalPointLeft[1];

    result.rgbDistortion.k1    = params.distortionLeft[0];
    result.rgbDistortion.k2    = params.distortionLeft[1];
    result.rgbDistortion.k3    = params.distortionLeft[2];
    result.rgbDistortion.k4    = params.distortionLeft[3];
    result.rgbDistortion.k5    = params.distortionLeft[4];
    result.rgbDistortion.k6    = params.distortionLeft[5];
    result.rgbDistortion.p1    = params.distortionLeft[6];
    result.rgbDistortion.p2    = params.distortionLeft[7];
    result.rgbDistortion.model = inferDistortionModel(params.distortionLeft);

    return result;
}

bool isFhdCrop(const OBCameraIntrinsic &intrinsic, uint32_t width, uint32_t height) {
    return intrinsic.width == 1920 && intrinsic.height == 1200 && width == 1920 && height == 1080;
}

void scaleIntrinsicToResolution(OBCameraIntrinsic &intrinsic, uint32_t width, uint32_t height) {
    if(isFhdCrop(intrinsic, width, height)) {
        // The 1080p mode crops 60 rows from each end of the calibrated image.
        intrinsic.cy -= 60.0f;
    }
    else if(static_cast<uint32_t>(intrinsic.width) != width) {
        // Same-aspect modes scale about pixel centers.
        const float scale = static_cast<float>(width) / intrinsic.width;
        intrinsic.fx *= scale;
        intrinsic.fy *= scale;
        intrinsic.cx = (intrinsic.cx + 0.5f) * scale - 0.5f;
        intrinsic.cy = (intrinsic.cy + 0.5f) * scale - 0.5f;
    }
    intrinsic.width  = static_cast<int16_t>(width);
    intrinsic.height = static_cast<int16_t>(height);
}

}  // namespace

P157GAlgParamManager::P157GAlgParamManager(IDevice *owner) : AlgParamManagerBase(owner) {
    fetchParamFromDevice();
    registerBasicExtrinsics();
}

void P157GAlgParamManager::fetchParamFromDevice() {
    auto propServer = getOwner()->getPropertyServer();

    try {
        std::vector<CustomAlignParams> params;
        try {
            params = propServer->getStructureDataListProtoV1_1_T<CustomAlignParams, 0>(OB_RAW_DATA_ALIGN_CALIB_PARAM);
        }
        catch(const std::exception &e) {
            LOG_WARN("Failed to read camera calibration parameters: {}", e.what());
        }
        if(params.empty()) {
            params = propServer->getStructureDataListProtoV1_1_T<CustomAlignParams, 1>(OB_RAW_DATA_ALIGN_CALIB_PARAM);
        }

        calibrationCameraParamList_.clear();
        for(const auto &item: params) {
            calibrationCameraParamList_.emplace_back(convertCustomAlignParams(item));
        }
    }
    catch(const std::exception &e) {
        LOG_ERROR("Failed to read camera calibration parameters: {}", e.what());
    }
}

void P157GAlgParamManager::registerBasicExtrinsics() {
    basicStreamProfileList_.push_back(StreamProfileFactory::createVideoStreamProfile(OB_STREAM_COLOR, OB_FORMAT_ANY, OB_WIDTH_ANY, OB_HEIGHT_ANY, OB_FPS_ANY));
}

void P157GAlgParamManager::bindIntrinsic(std::vector<std::shared_ptr<const StreamProfile>> streamProfileList) {
    if(calibrationCameraParamList_.empty()) {
        return;
    }

    auto intrinsicMgr = StreamIntrinsicsManager::getInstance();

    for(const auto &profile: streamProfileList) {
        auto videoProfile = std::dynamic_pointer_cast<const VideoStreamProfile>(profile);
        if(!videoProfile || videoProfile->getType() != OB_STREAM_COLOR) {
            continue;
        }

        const auto width  = videoProfile->getWidth();
        const auto height = videoProfile->getHeight();

        auto paramIter = std::find_if(calibrationCameraParamList_.begin(), calibrationCameraParamList_.end(), [&](const OBCameraParam &param) {
            return static_cast<uint32_t>(param.rgbIntrinsic.width) == width && static_cast<uint32_t>(param.rgbIntrinsic.height) == height;
        });

        if(paramIter == calibrationCameraParamList_.end()) {
            paramIter = std::find_if(calibrationCameraParamList_.begin(), calibrationCameraParamList_.end(), [&](const OBCameraParam &param) {
                const auto &intrinsic = param.rgbIntrinsic;
                return isFhdCrop(intrinsic, width, height)
                       || (intrinsic.width > 0 && static_cast<uint64_t>(intrinsic.width) * height == static_cast<uint64_t>(intrinsic.height) * width);
            });
        }
        if(paramIter == calibrationCameraParamList_.end()) {
            LOG_WARN("No matching camera parameters found for {} stream ({}x{})", profile->getType(), width, height);
            continue;
        }

        auto intrinsic  = paramIter->rgbIntrinsic;
        auto distortion = paramIter->rgbDistortion;
        scaleIntrinsicToResolution(intrinsic, width, height);

        intrinsicMgr->registerVideoStreamIntrinsics(profile, intrinsic);
        intrinsicMgr->registerVideoStreamDistortion(profile, distortion);
    }
}

}  // namespace libobsensor
