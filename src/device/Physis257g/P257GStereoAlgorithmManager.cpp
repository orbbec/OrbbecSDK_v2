// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GStereoAlgorithmManager.hpp"

#include "logger/LoggerInterval.hpp"

#include "IDevice.hpp"
#include "ISensor.hpp"
#include "P257GAlgParamManager.hpp"
#include "FilterFactory.hpp"
#include "exception/ObException.hpp"
#include "environment/EnvConfig.hpp"
#include "utils/StringUtils.hpp"
#include "FilterDecorator.hpp"
#include "IFilter.hpp"
#include "frame/Frame.hpp"
#include "frame/FrameFactory.hpp"
#include "publicfilters/IStereoModelController.hpp"
#include "stream/StreamExtrinsicsManager.hpp"
#include "stream/StreamIntrinsicsManager.hpp"
#include "stream/StreamProfile.hpp"
#include "stream/StreamProfileFactory.hpp"

#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <tuple>

namespace libobsensor {

namespace {

std::string getDeviceName(IDevice *owner) {
    if(owner) {
        const auto deviceInfo = owner->getInfo();
        if(deviceInfo && !deviceInfo->name_.empty()) {
            return utils::string::removeSpace(deviceInfo->name_);
        }
    }
    return "Physis257g";
}

const char *stereoModelTypeName(OBStereoModelType type) {
    switch(type) {
    case OB_STEREO_MODEL_SMALL:
        return "small";
    case OB_STEREO_MODEL_MEDIUM:
        return "medium";
    case OB_STEREO_MODEL_LARGE:
        return "large";
    default:
        return nullptr;
    }
}

std::shared_ptr<IStereoModelController> getController(const std::shared_ptr<IFilter> &filter) {
    auto controller = std::dynamic_pointer_cast<IStereoModelController>(filter);
    if(controller) {
        return controller;
    }

    auto decorator = std::dynamic_pointer_cast<FilterDecorator>(filter);
    controller     = decorator ? std::dynamic_pointer_cast<IStereoModelController>(decorator->getBaseFilter()) : nullptr;
    if(!controller) {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION("Stereo model filter does not support the required controller.");
    }
    return controller;
}

std::shared_ptr<const Frame> createStereoTaggedInputFrame(const std::shared_ptr<VideoFrame> &srcFrame, const std::shared_ptr<Frame> &rawFrame,
                                                          OBFrameType targetType) {
    auto taggedFrame =
        FrameFactory::createVideoFrameFromUserBuffer(targetType, srcFrame->getFormat(), srcFrame->getWidth(), srcFrame->getHeight(), srcFrame->getStride(),
                                                     const_cast<uint8_t *>(srcFrame->getData()), srcFrame->getDataSize(), [srcFrame]() {});
    taggedFrame->copyInfoFromOther(rawFrame);
    return std::shared_ptr<const Frame>(taggedFrame);
}

const OBCameraParam &getD2CCalibrationForProfile(const std::map<std::pair<uint32_t, uint32_t>, OBCameraParam> &calibrations,
                                                 const std::shared_ptr<const StreamProfile>                   &profile) {
    const auto videoProfile = profile->as<VideoStreamProfile>();
    return calibrations.at({ videoProfile->getWidth(), videoProfile->getHeight() });
}

}  // namespace

P257GStereoAlgorithmManager::P257GStereoAlgorithmManager(IDevice *owner) : owner_(owner) {}

IDevice *P257GStereoAlgorithmManager::getOwner() const {
    return owner_;
}

OBStereoModelType P257GStereoAlgorithmManager::getStereoModelType() const {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    return stereoModelType_;
}

void P257GStereoAlgorithmManager::setStereoRectifyMode(OBStereoRectifyMode mode) {
    if(mode != OB_STEREO_RECTIFY_MODE_CROP && mode != OB_STEREO_RECTIFY_MODE_PRESERVE) {
        THROW_INVALID_PARAM_EXCEPTION("Invalid stereo rectify mode");
    }

    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    if(sessionActive_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the stereo session before changing the rectify mode");
    }

    if(stereoModelRectifyMode_ == mode) {
        return;
    }

    stereoModelRectifyMode_ = mode;
    stereoModelPrepared_    = false;
    if(stereoModelFilter_) {
        auto controller = getController(stereoModelFilter_);
        controller->setStereoRectifyMode(mode);
    }
}

OBStereoRectifyMode P257GStereoAlgorithmManager::getStereoRectifyMode() const {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    return stereoModelRectifyMode_;
}

void P257GStereoAlgorithmManager::loadConfiguration() {
    const auto envConfig  = EnvConfig::getInstance();
    const auto deviceName = getDeviceName(owner_);
    const auto devicePath = "Device." + deviceName + ".";

    float truncationDistance = stereoModelTruncationDistanceMm_;
    if(envConfig->getFloatValue(devicePath + "Depth.TruncationDistanceMm", truncationDistance) && truncationDistance > 0.0f) {
        stereoModelTruncationDistanceMm_ = truncationDistance;
    }

    envConfig->getBooleanValue(devicePath + "LeftColor.RectifyOutput", leftRectifyOutput_);
    envConfig->getBooleanValue(devicePath + "RightColor.RectifyOutput", rightRectifyOutput_);
}

void P257GStereoAlgorithmManager::initialize() {
    loadConfiguration();

    const auto profiles = owner_->getSensor(OB_SENSOR_DEPTH)->getStreamProfileList();
    if(profiles.empty()) {
        THROW_IO_EXCEPTION("No depth profiles available for stereo algorithm preparation");
    }

    if(!createStereoModel()) {
        THROW_IO_EXCEPTION("Initial stereo output preparation failed");
    }

    const auto controller      = getController(stereoModelFilter_);
    const auto algParamManager = owner_->getComponentT<P257GAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER);

    OBCameraParam firmwareCalibration{};
    algParamManager->getFirmwareStereoCalibration(firmwareCalibration);

    float leftCalibrationTemperature  = 0.0f;
    float rightCalibrationTemperature = 0.0f;
    float leftCoefficient             = 0.0f;
    float rightCoefficient            = 0.0f;

    algParamManager->getCalibrationTemperatures(leftCalibrationTemperature, rightCalibrationTemperature);
    algParamManager->getTemperatureCoefficients(leftCoefficient, rightCoefficient);

    controller->setStereoCalibration(firmwareCalibration);
    controller->setTemperatureCompensation(leftCalibrationTemperature, rightCalibrationTemperature, leftCoefficient, rightCoefficient);

    if(!prepareAlgorithm(1920, 1200, 1920, 1200)) {
        THROW_IO_EXCEPTION("Initial stereo calibration preparation failed");
    }

    std::vector<OBCameraParam> d2cProfileCalibrations;
    if(!controller->getD2CCalibrations(d2cProfileCalibrations)) {
        THROW_IO_EXCEPTION("Stereo D2C calibration retrieval failed");
    }

    d2cCalibrations_.clear();

    for(const auto &calibration: d2cProfileCalibrations) {
        d2cCalibrations_.emplace(std::make_pair(calibration.depthIntrinsic.width, calibration.depthIntrinsic.height), calibration);
    }

    algParamManager->buildD2CProfiles(d2cProfileCalibrations);

    auto depthProfiles      = owner_->getSensor(OB_SENSOR_DEPTH)->getStreamProfileList();
    auto confidenceProfiles = owner_->getSensor(OB_SENSOR_CONFIDENCE)->getStreamProfileList();
    auto colorProfiles      = owner_->getSensor(OB_SENSOR_COLOR)->getStreamProfileList();
    auto leftProfiles       = owner_->getSensor(OB_SENSOR_COLOR_LEFT)->getStreamProfileList();
    colorProfiles.insert(colorProfiles.end(), leftProfiles.begin(), leftProfiles.end());

    bindProfileCalibrations(depthProfiles, confidenceProfiles, colorProfiles);
}

void P257GStereoAlgorithmManager::setStereoModel(OBStereoModelType modelType) {
    const char *typeName = stereoModelTypeName(modelType);
    if(!typeName) {
        THROW_INVALID_PARAM_EXCEPTION("Invalid stereo model type.");
    }
    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    if(sessionActive_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the stereo session before changing the model");
    }

    if(stereoModelType_ == modelType) {
        return;
    }

    stereoModelType_     = modelType;
    stereoModelPrepared_ = false;
    LOG_INFO("Stereo model selection updated: model_type={}", typeName);
}

void P257GStereoAlgorithmManager::setConfidenceThreshold(int threshold) {
    if(threshold < 0 || threshold > 255) {
        THROW_INVALID_PARAM_EXCEPTION("Confidence threshold must be between 0 and 255.");
    }

    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    if(stereoModelFilter_) {
        stereoModelFilter_->setConfigValueSync("confidence_threshold", threshold);
    }
    stereoModelConfidenceThreshold_ = static_cast<float>(threshold);
}

int P257GStereoAlgorithmManager::getConfidenceThreshold() const {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    return static_cast<int>(std::lround(stereoModelConfidenceThreshold_));
}

bool P257GStereoAlgorithmManager::getOutputDisparity() const {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    return outputDisparity_;
}

void P257GStereoAlgorithmManager::setOutputDisparity(bool enabled) {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);

    if(stereoModelFilter_) {
        stereoModelFilter_->setConfigValueSync("output_disparity", enabled);
    }

    outputDisparity_ = enabled;
}

void P257GStereoAlgorithmManager::setDepthOutputEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);

    if(stereoModelFilter_) {
        stereoModelFilter_->setConfigValueSync("depth_output", enabled);
    }
}

void P257GStereoAlgorithmManager::setColorOutputEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);

    if(stereoModelFilter_) {
        stereoModelFilter_->setConfigValueSync("color_output", enabled);
    }
}

bool P257GStereoAlgorithmManager::createStereoModel() {
    if(stereoModelFilter_) {
        return true;
    }

    const auto filterFactory = FilterFactory::getInstance();
    if(!filterFactory || !filterFactory->isFilterCreatorExists("StereoModelFilter")) {
        LOG_ERROR("StereoModelFilter unavailable.");
        return false;
    }

    stereoModelFilter_ = filterFactory->createFilter("StereoModelFilter");
    if(!stereoModelFilter_) {
        LOG_ERROR("Failed to create StereoModelFilter.");
        return false;
    }

    try {
        // Values follow the StereoModelFilter config schema.
        const bool               rectifiedColorOutput = leftRectifyOutput_ || rightRectifyOutput_;
        std::vector<std::string> config               = { std::to_string(stereoModelConfidenceThreshold_),
                                                          std::to_string(stereoModelTruncationDistanceMm_),
                                                          rectifiedColorOutput ? "1" : "0",
                                                          "0",
                                                          "0",
                                                          "0",
                                                          "1",
                                            outputDisparity_ ? "1" : "0" };
        stereoModelFilter_->updateConfig(config);
        getController(stereoModelFilter_)->setStereoRectifyMode(stereoModelRectifyMode_);
    }
    catch(...) {
        stereoModelFilter_.reset();
        throw;
    }

    stereoModelPrepared_ = false;
    return true;
}

bool P257GStereoAlgorithmManager::prepareForProfile(uint32_t sourceWidth, uint32_t sourceHeight, const std::shared_ptr<const StreamProfile> &outputProfile) {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    const auto                  videoProfile = outputProfile->as<VideoStreamProfile>();
    return prepareAlgorithm(sourceWidth, sourceHeight, videoProfile->getWidth(), videoProfile->getHeight(), outputProfile);
}

bool P257GStereoAlgorithmManager::prepareAlgorithm(uint32_t sourceWidth, uint32_t sourceHeight, uint32_t outputWidth, uint32_t outputHeight,
                                                   const std::shared_ptr<const StreamProfile> &outputProfile) {
    outputWidth                = outputWidth ? outputWidth : sourceWidth;
    outputHeight               = outputHeight ? outputHeight : sourceHeight;
    const bool geometryChanged = sourceWidth_ != sourceWidth || sourceHeight_ != sourceHeight || outputWidth_ != outputWidth || outputHeight_ != outputHeight;
    if(sessionActive_ && (!stereoModelPrepared_ || geometryChanged)) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the stereo session before changing its input mode");
    }

    if(stereoModelPrepared_ && !geometryChanged) {
        return outputProfile ? bindPreRectifiedColorProfiles(outputProfile) : true;
    }

    stereoModelPrepared_ = false;

    sourceWidth_  = sourceWidth;
    sourceHeight_ = sourceHeight;
    outputWidth_  = outputWidth;
    outputHeight_ = outputHeight;

    if(!createStereoModel()) {
        return false;
    }

    const bool derivedOutput = outputWidth != sourceWidth || outputHeight != sourceHeight;
    stereoModelFilter_->setConfigValue("pre_rectified_left_output", derivedOutput && !leftRectifyOutput_);
    stereoModelFilter_->setConfigValueSync("pre_rectified_right_output", derivedOutput && !rightRectifyOutput_);

    const auto controller = getController(stereoModelFilter_);
    controller->configureStereoModel(stereoModelType_);

    if(!controller->prepare(sourceWidth, sourceHeight, outputWidth, outputHeight)) {
        return false;
    }

    stereoModelPrepared_ = true;
    return bindPreRectifiedColorProfiles(outputProfile);
}

bool P257GStereoAlgorithmManager::bindPreRectifiedColorProfiles(const std::shared_ptr<const StreamProfile> &outputProfile) {
    OBCameraParam calibration{};
    if(!getController(stereoModelFilter_)->getPreRectifiedCalibration(calibration)) {
        LOG_ERROR("Failed to retrieve pre-rectified stereo parameters");
        return false;
    }

    const auto intrinsicMgr = StreamIntrinsicsManager::getInstance();
    const auto bindProfile  = [&](const std::shared_ptr<const StreamProfile> &profile, const OBCameraIntrinsic &intrinsic,
                                 const OBCameraDistortion &distortion) {
        if(!profile) {
            return;
        }

        const auto videoProfile = profile->as<VideoStreamProfile>();
        if(videoProfile->getWidth() != static_cast<uint32_t>(intrinsic.width) || videoProfile->getHeight() != static_cast<uint32_t>(intrinsic.height)) {
            return;
        }
        intrinsicMgr->registerVideoStreamIntrinsics(profile, intrinsic);
        intrinsicMgr->registerVideoStreamDistortion(profile, distortion);
    };

    const auto bindProfiles = [&](OBSensorType sensorType, const OBCameraIntrinsic &intrinsic, const OBCameraDistortion &distortion) {
        const auto sensor = owner_->getSensor(sensorType);
        for(const auto &profile: sensor->getStreamProfileList()) {
            bindProfile(profile, intrinsic, distortion);
        }
    };

    bindProfiles(OB_SENSOR_COLOR, calibration.depthIntrinsic, calibration.depthDistortion);
    bindProfiles(OB_SENSOR_COLOR_LEFT, calibration.depthIntrinsic, calibration.depthDistortion);
    bindProfiles(OB_SENSOR_COLOR_RIGHT, calibration.rgbIntrinsic, calibration.rgbDistortion);

    if(outputProfile) {
        switch(outputProfile->getType()) {
        case OB_STREAM_COLOR:
        case OB_STREAM_COLOR_LEFT:
            bindProfile(outputProfile, calibration.depthIntrinsic, calibration.depthDistortion);
            break;
        case OB_STREAM_COLOR_RIGHT:
            bindProfile(outputProfile, calibration.rgbIntrinsic, calibration.rgbDistortion);
            break;
        default:
            break;
        }
    }
    return true;
}

bool P257GStereoAlgorithmManager::startSession(uint32_t sourceWidth, uint32_t sourceHeight) {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);
    if(!prepareAlgorithm(sourceWidth, sourceHeight, outputWidth_, outputHeight_)) {
        return false;
    }

    const auto controller = getController(stereoModelFilter_);
    if(!controller->startSession()) {
        return false;
    }

    sessionActive_ = true;
    return true;
}

void P257GStereoAlgorithmManager::stopSession() {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);

    if(stereoModelFilter_) {
        getController(stereoModelFilter_)->stopSession();
    }

    sessionActive_ = false;
}

std::shared_ptr<Frame> P257GStereoAlgorithmManager::processStereoModel(const std::shared_ptr<Frame> &leftFrame, const std::shared_ptr<Frame> &rightFrame) {
    std::lock_guard<std::mutex> lock(stereoModelMutex_);

    if(!sessionActive_) {
        return nullptr;
    }

    const auto leftVideoFrame  = std::dynamic_pointer_cast<VideoFrame>(leftFrame);
    const auto rightVideoFrame = std::dynamic_pointer_cast<VideoFrame>(rightFrame);
    if(!leftVideoFrame || !rightVideoFrame) {
        LOG_ERROR_INTVL("Unsupported frame type for stereo matching");
        return nullptr;
    }

    auto inputFrameSet = FrameFactory::createFrameSet();
    inputFrameSet->pushFrame(createStereoTaggedInputFrame(leftVideoFrame, leftFrame, OB_FRAME_COLOR_LEFT));
    inputFrameSet->pushFrame(createStereoTaggedInputFrame(rightVideoFrame, rightFrame, OB_FRAME_COLOR_RIGHT));

    return stereoModelFilter_->process(inputFrameSet);
}

void P257GStereoAlgorithmManager::bindProfileCalibrations(const StreamProfileList &depthProfiles, const StreamProfileList &confidenceProfiles,
                                                          const StreamProfileList &rawLeftColorProfiles) {
    const auto algParamManager = owner_->getComponentT<P257GAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER);

    const auto intrinsicMgr         = StreamIntrinsicsManager::getInstance();
    const auto extrinsicMgr         = StreamExtrinsicsManager::getInstance();
    const auto rawColorBasicProfile = StreamProfileFactory::createStreamProfile(OB_STREAM_COLOR);

    algParamManager->bindExtrinsic({ rawColorBasicProfile });
    basicStreamProfileList_.push_back(rawColorBasicProfile);

    std::vector<std::pair<OBExtrinsic, std::shared_ptr<const StreamProfile>>> depthCoordinateSystems;
    const auto getDepthBasicProfile = [&](const OBExtrinsic &transform) -> std::shared_ptr<const StreamProfile> {
        for(const auto &entry: depthCoordinateSystems) {
            if(std::memcmp(&entry.first, &transform, sizeof(OBExtrinsic)) == 0) {
                return entry.second;
            }
        }

        const auto basicProfile = StreamProfileFactory::createStreamProfile(OB_STREAM_DEPTH);

        extrinsicMgr->registerExtrinsics(basicProfile, rawColorBasicProfile, transform);
        basicStreamProfileList_.push_back(basicProfile);
        depthCoordinateSystems.emplace_back(transform, basicProfile);

        return basicProfile;
    };
    std::map<std::tuple<uint32_t, uint32_t, uint32_t>, std::shared_ptr<const StreamProfile>> depthByGeometry;
    for(const auto &profile: depthProfiles) {
        const auto  videoProfile = profile->as<VideoStreamProfile>();
        const auto &calibration  = getD2CCalibrationForProfile(d2cCalibrations_, profile);

        intrinsicMgr->registerVideoStreamIntrinsics(profile, calibration.depthIntrinsic);
        intrinsicMgr->registerVideoStreamDistortion(profile, calibration.depthDistortion);

        const auto depthBasicProfile = getDepthBasicProfile(calibration.transform);
        extrinsicMgr->registerSameExtrinsics(profile, depthBasicProfile);
        depthByGeometry[std::make_tuple(videoProfile->getWidth(), videoProfile->getHeight(), videoProfile->getFps())] = profile;
    }

    for(const auto &profile: confidenceProfiles) {
        const auto  videoProfile = profile->as<VideoStreamProfile>();
        const auto &calibration  = getD2CCalibrationForProfile(d2cCalibrations_, profile);

        intrinsicMgr->registerVideoStreamIntrinsics(profile, calibration.depthIntrinsic);
        intrinsicMgr->registerVideoStreamDistortion(profile, calibration.depthDistortion);

        const auto depthIter = depthByGeometry.find(std::make_tuple(videoProfile->getWidth(), videoProfile->getHeight(), videoProfile->getFps()));
        if(depthIter != depthByGeometry.end()) {
            extrinsicMgr->registerSameExtrinsics(profile, depthIter->second);
        }
    }

    for(const auto &colorProfile: rawLeftColorProfiles) {
        extrinsicMgr->registerSameExtrinsics(colorProfile, rawColorBasicProfile);
    }
}
}  // namespace libobsensor
