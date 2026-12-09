// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GAlgParamManager.hpp"
#include "P257GVirtualProfileRegistry.hpp"
#include "IDevice.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "stream/StreamIntrinsicsManager.hpp"
#include "stream/StreamExtrinsicsManager.hpp"
#include "stream/StreamProfile.hpp"
#include "property/InternalProperty.hpp"
#include "publicfilters/IMUCorrector.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <vector>

namespace libobsensor {

namespace {

OBCameraDistortionModel inferDistortionModel(const float distortion[8]) {
    // Nonzero coefficients 4-7 select Brown-Conrady K6; otherwise use KB4.
    if(distortion[4] != 0.0f || distortion[5] != 0.0f || distortion[6] != 0.0f || distortion[7] != 0.0f) {
        return OB_DISTORTION_BROWN_CONRADY_K6;
    }
    return OB_DISTORTION_KANNALA_BRANDT4;
}

void scaleIntrinsicToResolution(OBCameraIntrinsic &intrinsic, uint32_t targetWidth, uint32_t targetHeight) {
    const float scaleX = static_cast<float>(targetWidth) / static_cast<float>(intrinsic.width);
    const float scaleY = static_cast<float>(targetHeight) / static_cast<float>(intrinsic.height);
    intrinsic.fx *= scaleX;
    intrinsic.fy *= scaleY;
    intrinsic.cx *= scaleX;
    intrinsic.cy *= scaleY;
    intrinsic.width  = static_cast<int16_t>(targetWidth);
    intrinsic.height = static_cast<int16_t>(targetHeight);
}

OBD2CProfile makeD2CProfile(const OBCameraParam &calibration, uint8_t paramIndex) {
    OBD2CProfile profile{};
    profile.colorWidth                  = static_cast<uint16_t>(calibration.rgbIntrinsic.width);
    profile.colorHeight                 = static_cast<uint16_t>(calibration.rgbIntrinsic.height);
    profile.depthWidth                  = static_cast<uint16_t>(calibration.depthIntrinsic.width);
    profile.depthHeight                 = static_cast<uint16_t>(calibration.depthIntrinsic.height);
    profile.alignType                   = ALIGN_D2C_SW;
    profile.paramIndex                  = paramIndex;
    profile.postProcessParam.depthScale = 1.0f;
    return profile;
}

bool selectCalibrationForStream(const std::vector<OBCameraParam> &cameraParamList, OBStreamType streamType, uint32_t targetWidth, uint32_t targetHeight,
                                OBCameraIntrinsic &intrinsic, OBCameraDistortion &distortion) {
    // Left calibration uses depth fields; right uses RGB fields.
    bool useRightColorCalibration = false;
    switch(streamType) {
    case OB_STREAM_COLOR:
    case OB_STREAM_COLOR_LEFT:
    case OB_STREAM_DEPTH:
    case OB_STREAM_CONFIDENCE:
        break;
    case OB_STREAM_COLOR_RIGHT:
        useRightColorCalibration = true;
        break;
    default:
        return false;
    }

    const auto pickFromParam = [&](const OBCameraParam &param) {
        const auto &candidateIntrinsic  = useRightColorCalibration ? param.rgbIntrinsic : param.depthIntrinsic;
        const auto &candidateDistortion = useRightColorCalibration ? param.rgbDistortion : param.depthDistortion;
        if(candidateIntrinsic.width <= 0 || candidateIntrinsic.height <= 0) {
            return false;
        }

        intrinsic  = candidateIntrinsic;
        distortion = candidateDistortion;
        return true;
    };

    for(const auto &param: cameraParamList) {
        if((static_cast<uint32_t>(param.depthIntrinsic.width) != targetWidth || static_cast<uint32_t>(param.depthIntrinsic.height) != targetHeight)
           && (static_cast<uint32_t>(param.rgbIntrinsic.width) != targetWidth || static_cast<uint32_t>(param.rgbIntrinsic.height) != targetHeight)) {
            continue;
        }
        if(pickFromParam(param)) {
            return true;
        }
    }

    for(const auto &param: cameraParamList) {
        if(pickFromParam(param)) {
            return true;
        }
    }

    return false;
}

}  // namespace

P257GAlgParamManager::P257GAlgParamManager(IDevice *owner) : DisparityAlgParamManagerBase(owner) {
    fetchParamFromDevice();
    registerBasicExtrinsics();
}

void P257GAlgParamManager::getFirmwareStereoCalibration(OBCameraParam &calibration) const {
    std::lock_guard<std::mutex> lock(paramMutex_);
    calibration = calibrationCameraParamList_.empty() ? OBCameraParam{} : calibrationCameraParamList_.front();
}

void P257GAlgParamManager::getCalibrationTemperatures(float &leftTemperature, float &rightTemperature) const {
    std::lock_guard<std::mutex> lock(paramMutex_);
    leftTemperature  = calibrationTemperatures_[0];
    rightTemperature = calibrationTemperatures_[1];
}

void P257GAlgParamManager::getTemperatureCoefficients(float &leftCoefficient, float &rightCoefficient) const {
    std::lock_guard<std::mutex> lock(paramMutex_);
    leftCoefficient  = temperatureCoefficients_[0];
    rightCoefficient = temperatureCoefficients_[1];
}

OBCameraParam P257GAlgParamManager::convertCustomAlignParams(const CustomAlignParams &params) {
    OBCameraParam result{};

    result.depthIntrinsic.width  = static_cast<int16_t>(params.resolutionLeftRight[0]);
    result.depthIntrinsic.height = static_cast<int16_t>(params.resolutionLeftRight[1]);
    result.depthIntrinsic.fx     = params.focalLengthLeft[0];
    result.depthIntrinsic.fy     = params.focalLengthLeft[1];
    result.depthIntrinsic.cx     = params.principalPointLeft[0];
    result.depthIntrinsic.cy     = params.principalPointLeft[1];

    result.rgbIntrinsic.width  = static_cast<int16_t>(params.resolutionLeftRight[0]);
    result.rgbIntrinsic.height = static_cast<int16_t>(params.resolutionLeftRight[1]);
    result.rgbIntrinsic.fx     = params.focalLengthRight[0];
    result.rgbIntrinsic.fy     = params.focalLengthRight[1];
    result.rgbIntrinsic.cx     = params.principalPointRight[0];
    result.rgbIntrinsic.cy     = params.principalPointRight[1];

    result.depthDistortion.k1    = params.distortionLeft[0];
    result.depthDistortion.k2    = params.distortionLeft[1];
    result.depthDistortion.k3    = params.distortionLeft[2];
    result.depthDistortion.k4    = params.distortionLeft[3];
    result.depthDistortion.k5    = params.distortionLeft[4];
    result.depthDistortion.k6    = params.distortionLeft[5];
    result.depthDistortion.p1    = params.distortionLeft[6];
    result.depthDistortion.p2    = params.distortionLeft[7];
    result.depthDistortion.model = inferDistortionModel(params.distortionLeft);

    result.rgbDistortion.k1    = params.distortionRight[0];
    result.rgbDistortion.k2    = params.distortionRight[1];
    result.rgbDistortion.k3    = params.distortionRight[2];
    result.rgbDistortion.k4    = params.distortionRight[3];
    result.rgbDistortion.k5    = params.distortionRight[4];
    result.rgbDistortion.k6    = params.distortionRight[5];
    result.rgbDistortion.p1    = params.distortionRight[6];
    result.rgbDistortion.p2    = params.distortionRight[7];
    result.rgbDistortion.model = inferDistortionModel(params.distortionRight);

    memcpy(result.transform.rot, params.rotationLeftRight, sizeof(result.transform.rot));
    memcpy(result.transform.trans, params.translationLeftRight, sizeof(result.transform.trans));
    result.isMirrored = false;
    return result;
}

void P257GAlgParamManager::fetchParamFromDevice() {
    loadCameraCalibrationParams();
    reFetchDisparityParams();
    loadIMUCalibrationParam();
}

void P257GAlgParamManager::loadCameraCalibrationParams() {
    auto propServer = getOwner()->getPropertyServer();

    temperatureCoefficients_[0] = 0.0f;
    temperatureCoefficients_[1] = 0.0f;
    try {
        auto coefficients           = propServer->getStructureDataT<OBDeviceTemperatureCoeff>(OB_STRUCT_DEVICE_TEMPERATURE_COEFF, PROP_ACCESS_INTERNAL);
        temperatureCoefficients_[0] = coefficients.rgbLeftCompCoef;
        temperatureCoefficients_[1] = coefficients.rgbRightCompCoef;
    }
    catch(const std::exception &e) {
        LOG_WARN("Failed to read temperature coefficients: {}", e.what());
    }

    try {
        std::vector<CustomAlignParams> customAlignParamList;
        try {
            customAlignParamList = propServer->getStructureDataListProtoV1_1_T<CustomAlignParams, 0>(OB_RAW_DATA_ALIGN_CALIB_PARAM);
        }
        catch(const std::exception &e) {
            LOG_WARN("Failed to read camera calibration parameters: {}", e.what());
        }
        if(customAlignParamList.empty()) {
            customAlignParamList = propServer->getStructureDataListProtoV1_1_T<CustomAlignParams, 1>(OB_RAW_DATA_ALIGN_CALIB_PARAM);
        }

        if(!customAlignParamList.empty()) {
            calibrationCameraParamList_.clear();
            d2cProfileList_.clear();
            calibrationTemperatures_[0] = customAlignParamList.front().temperaturesLeftRight[0];
            calibrationTemperatures_[1] = customAlignParamList.front().temperaturesLeftRight[1];

            for(const auto &cameraParam: customAlignParamList) {
                OBCameraParam param = convertCustomAlignParams(cameraParam);

                calibrationCameraParamList_.emplace_back(param);
            }

            return;
        }
    }
    catch(const std::exception &e) {
        LOG_ERROR("Failed to read camera calibration parameters: {}", e.what());
    }
}

void P257GAlgParamManager::reFetchDisparityParams() {
    try {
        auto       owner               = getOwner();
        auto       propServer          = owner->getPropertyServer();
        const auto depthCalibParamList = propServer->getStructureDataListProtoV1_1_T<OBDepthCalibrationParam, 1>(OB_RAW_DATA_DEPTH_CALIB_PARAM);

        const auto &depthCalib       = depthCalibParamList.at(0);
        disparityParam_.baseline     = depthCalib.baseline;
        disparityParam_.zpd          = 0;
        disparityParam_.fx           = depthCalib.focalPix;
        disparityParam_.zpps         = 0;
        disparityParam_.bitSize      = 16;
        disparityParam_.dispIntPlace = 10;
        disparityParam_.unit         = depthCalib.unit;
        disparityParam_.dispOffset   = depthCalib.dispOffset;
        disparityParam_.invalidDisp  = depthCalib.invalidDisp;
        disparityParam_.packMode     = OB_DISP_PACK_PHYSIS;
        disparityParam_.isDualCamera = true;
    }
    catch(const std::exception &e) {
        LOG_ERROR("Failed to read depth calibration parameters: {}", e.what());
    }
}

void P257GAlgParamManager::loadIMUCalibrationParam() {
    auto propServer = getOwner()->getPropertyServer();

    if(propServer->isPropertySupported(OB_RAW_DATA_IMU_CALIB_PARAM, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
        std::vector<uint8_t> data;
        BEGIN_TRY_EXECUTE({
            propServer->getRawData(
                OB_RAW_DATA_IMU_CALIB_PARAM,
                [&](OBDataTranState state, OBDataChunk *dataChunk) {
                    if(state == DATA_TRAN_STAT_TRANSFERRING) {
                        data.insert(data.end(), dataChunk->data, dataChunk->data + dataChunk->size);
                    }
                },
                PROP_ACCESS_INTERNAL);
        })
        CATCH_EXCEPTION_AND_EXECUTE({ data.clear(); })

        if(!data.empty()) {
            imuCalibParam_ = IMUCorrector::parserIMUCalibParamRaw(data.data(), static_cast<uint32_t>(data.size()));
            return;
        }
        LOG_WARN("IMU calibration unavailable; using defaults.");
    }
    else {
        LOG_DEBUG("IMU calibration property unavailable; using defaults.");
    }

    // Use default IMU calibration when firmware data is unavailable.
    imuCalibParam_ = IMUCorrector::getDefaultImuCalibParam();
}

void P257GAlgParamManager::registerBasicExtrinsics() {
    auto extrinsicMgr = StreamExtrinsicsManager::getInstance();

    auto depthBasicStreamProfile = StreamProfileFactory::createVideoStreamProfile(OB_STREAM_DEPTH, OB_FORMAT_ANY, OB_WIDTH_ANY, OB_HEIGHT_ANY, OB_FPS_ANY);
    auto confidenceBasicStreamProfile =
        StreamProfileFactory::createVideoStreamProfile(OB_STREAM_CONFIDENCE, OB_FORMAT_ANY, OB_WIDTH_ANY, OB_HEIGHT_ANY, OB_FPS_ANY);
    auto colorBasicStreamProfile = StreamProfileFactory::createVideoStreamProfile(OB_STREAM_COLOR, OB_FORMAT_ANY, OB_WIDTH_ANY, OB_HEIGHT_ANY, OB_FPS_ANY);
    auto leftColorBasicStreamProfile =
        StreamProfileFactory::createVideoStreamProfile(OB_STREAM_COLOR_LEFT, OB_FORMAT_ANY, OB_WIDTH_ANY, OB_HEIGHT_ANY, OB_FPS_ANY);
    auto rightColorBasicStreamProfile =
        StreamProfileFactory::createVideoStreamProfile(OB_STREAM_COLOR_RIGHT, OB_FORMAT_ANY, OB_WIDTH_ANY, OB_HEIGHT_ANY, OB_FPS_ANY);
    auto accelBasicStreamProfile = StreamProfileFactory::createAccelStreamProfile(OB_ACCEL_FS_2g, OB_SAMPLE_RATE_1_5625_HZ);
    auto gyroBasicStreamProfile  = StreamProfileFactory::createGyroStreamProfile(OB_GYRO_FS_16dps, OB_SAMPLE_RATE_1_5625_HZ);

    // Firmware's Depth->RGB transform represents left-to-right color extrinsics.
    OBExtrinsic identityExtrinsic = { 0 };
    identityExtrinsic.rot[0]      = 1.0f;
    identityExtrinsic.rot[4]      = 1.0f;
    identityExtrinsic.rot[8]      = 1.0f;

    extrinsicMgr->registerExtrinsics(colorBasicStreamProfile, depthBasicStreamProfile, identityExtrinsic);
    extrinsicMgr->registerExtrinsics(leftColorBasicStreamProfile, depthBasicStreamProfile, identityExtrinsic);
    if(!calibrationCameraParamList_.empty()) {
        auto leftToRightExtrinsic = calibrationCameraParamList_.front().transform;
        extrinsicMgr->registerExtrinsics(leftColorBasicStreamProfile, rightColorBasicStreamProfile, leftToRightExtrinsic);
    }
    else {
        extrinsicMgr->registerExtrinsics(rightColorBasicStreamProfile, depthBasicStreamProfile, identityExtrinsic);
        LOG_WARN("Right-color calibration unavailable; using identity extrinsics.");
    }

    extrinsicMgr->registerSameExtrinsics(confidenceBasicStreamProfile, depthBasicStreamProfile);

    // IMU extrinsics are relative to the left color camera.
    const auto &imuCalibParam = getIMUCalibrationParam();
    double      imuExtr[16]   = { 0 };
    memcpy(imuExtr, imuCalibParam.singleIMUParams[0].imu_to_cam_extrinsics, sizeof(imuExtr));

    OBExtrinsic imu_to_left_color;
    imu_to_left_color.rot[0]   = (float)imuExtr[0];
    imu_to_left_color.rot[1]   = (float)imuExtr[1];
    imu_to_left_color.rot[2]   = (float)imuExtr[2];
    imu_to_left_color.rot[3]   = (float)imuExtr[4];
    imu_to_left_color.rot[4]   = (float)imuExtr[5];
    imu_to_left_color.rot[5]   = (float)imuExtr[6];
    imu_to_left_color.rot[6]   = (float)imuExtr[8];
    imu_to_left_color.rot[7]   = (float)imuExtr[9];
    imu_to_left_color.rot[8]   = (float)imuExtr[10];
    imu_to_left_color.trans[0] = (float)imuExtr[3];
    imu_to_left_color.trans[1] = (float)imuExtr[7];
    imu_to_left_color.trans[2] = (float)imuExtr[11];

    extrinsicMgr->registerExtrinsics(accelBasicStreamProfile, leftColorBasicStreamProfile, imu_to_left_color);
    extrinsicMgr->registerSameExtrinsics(gyroBasicStreamProfile, accelBasicStreamProfile);

    basicStreamProfileList_.emplace_back(depthBasicStreamProfile);
    basicStreamProfileList_.emplace_back(confidenceBasicStreamProfile);
    basicStreamProfileList_.emplace_back(colorBasicStreamProfile);
    basicStreamProfileList_.emplace_back(leftColorBasicStreamProfile);
    basicStreamProfileList_.emplace_back(rightColorBasicStreamProfile);
    basicStreamProfileList_.emplace_back(accelBasicStreamProfile);
    basicStreamProfileList_.emplace_back(gyroBasicStreamProfile);
}

void P257GAlgParamManager::buildD2CProfiles(const std::vector<OBCameraParam> &calibrations) {
    std::lock_guard<std::mutex> lock(paramMutex_);
    d2cProfileList_.clear();

    const auto appendProfile = [&](const OBCameraParam &calibration) {
        if(calibrationCameraParamList_.size() > std::numeric_limits<uint8_t>::max()) {
            LOG_ERROR("D2C calibration table full; remaining entries skipped.");
            return false;
        }

        const auto paramIndex = static_cast<uint8_t>(calibrationCameraParamList_.size());
        calibrationCameraParamList_.push_back(calibration);
        d2cProfileList_.push_back(makeD2CProfile(calibration, paramIndex));
        return true;
    };

    for(const auto &calibration: calibrations) {
        if(!appendProfile(calibration)) {
            return;
        }
    }

    for(const auto &calibration: calibrations) {
        const auto depthWidth  = calibration.depthIntrinsic.width;
        const auto depthHeight = calibration.depthIntrinsic.height;
        P257GVirtualProfileMapping mapping;
        if(!P257GVirtualProfileRegistry::tryGetVirtualProfileMapping(depthWidth, depthHeight, mapping)) {
            continue;
        }

        const auto colorWidth  = static_cast<int32_t>(mapping.sourceWidth);
        const auto colorHeight = static_cast<int32_t>(mapping.sourceHeight);
        const bool exists = std::any_of(d2cProfileList_.begin(), d2cProfileList_.end(), [&](const OBD2CProfile &profile) {
            return profile.depthWidth == depthWidth && profile.depthHeight == depthHeight && profile.colorWidth == colorWidth
                   && profile.colorHeight == colorHeight;
        });
        if(exists) {
            continue;
        }

        const auto nativeCalibration = std::find_if(calibrations.begin(), calibrations.end(), [&](const OBCameraParam &param) {
            return param.rgbIntrinsic.width == colorWidth && param.rgbIntrinsic.height == colorHeight
                   && param.depthIntrinsic.width == colorWidth && param.depthIntrinsic.height == colorHeight;
        });
        if(nativeCalibration == calibrations.end()) {
            continue;
        }

        // Depth extrinsics use the raw left color camera as their reference.
        auto mixedCalibration          = calibration;
        mixedCalibration.rgbIntrinsic  = nativeCalibration->rgbIntrinsic;
        mixedCalibration.rgbDistortion = nativeCalibration->rgbDistortion;
        if(!appendProfile(mixedCalibration)) {
            return;
        }
    }
}

const std::vector<OBD2CProfile> &P257GAlgParamManager::getD2CProfileList() const {
    return d2cProfileList_;
}

void P257GAlgParamManager::bindIntrinsic(std::vector<std::shared_ptr<const StreamProfile>> streamProfileList) {
    auto intrinsicMgr = StreamIntrinsicsManager::getInstance();

    for(const auto &sp: streamProfileList) {
        if(sp->is<AccelStreamProfile>()) {
            const auto &imuCalibParam = getIMUCalibrationParam();
            intrinsicMgr->registerAccelStreamIntrinsics(sp, imuCalibParam.singleIMUParams[0].acc);
        }
        else if(sp->is<GyroStreamProfile>()) {
            const auto &imuCalibParam = getIMUCalibrationParam();
            intrinsicMgr->registerGyroStreamIntrinsics(sp, imuCalibParam.singleIMUParams[0].gyro);
        }
        else if(sp->is<VideoStreamProfile>()) {
            auto vsp = sp->as<VideoStreamProfile>();

            OBCameraIntrinsic          intrinsic  = { 0 };
            OBCameraDistortion         distortion = { 0 };
            P257GVirtualProfileMapping mapping;
            if(P257GVirtualProfileRegistry::tryGetVirtualProfileMapping(vsp->getWidth(), vsp->getHeight(), mapping)) {
                continue;
            }

            if(selectCalibrationForStream(calibrationCameraParamList_, sp->getType(), vsp->getWidth(), vsp->getHeight(), intrinsic, distortion)) {
                scaleIntrinsicToResolution(intrinsic, vsp->getWidth(), vsp->getHeight());
                intrinsicMgr->registerVideoStreamIntrinsics(sp, intrinsic);
                intrinsicMgr->registerVideoStreamDistortion(sp, distortion);
            }
            else {
                LOG_WARN("No matching camera parameters found for {} stream ({}x{})", sp->getType(), vsp->getWidth(), vsp->getHeight());
            }
        }
    }
}

}  // namespace libobsensor
