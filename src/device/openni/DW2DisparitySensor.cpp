// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "DW2DisparitySensor.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "stream/StreamIntrinsicsManager.hpp"
#include "stream/StreamExtrinsicsManager.hpp"
#include "component/property/InternalProperty.hpp"
#include "logger/LoggerInterval.hpp"
#include "logger/LoggerHelper.hpp"
#include "frame/FrameFactory.hpp"
#include "frame/Frame.hpp"
#include "IProperty.hpp"

namespace libobsensor {

constexpr uint16_t REAL_PROFILE_WIDTH_540  = 540;
constexpr uint16_t REAL_PROFILE_HEIGHT_400 = 400;
constexpr uint16_t REAL_PROFILE_WIDTH_270  = 270;
constexpr uint16_t REAL_PROFILE_HEIGHT_200 = 200;

constexpr uint16_t VIRTUAL_PROFILE_WIDTH_640  = 640;
constexpr uint16_t VIRTUAL_PROFILE_HEIGHT_400 = 400;
constexpr uint16_t VIRTUAL_PROFILE_WIDTH_320  = 320;
constexpr uint16_t VIRTUAL_PROFILE_HEIGHT_200 = 200;

DW2DisparitySensor::DW2DisparitySensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend)
    : OpenNIDisparitySensor(owner, sensorType, backend) {}

DW2DisparitySensor::~DW2DisparitySensor() noexcept {}

void DW2DisparitySensor::start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) {
    auto                                 owner             = getOwner();
    auto                                 propertyServer    = owner->getPropertyServer();
    std::shared_ptr<const StreamProfile> playStreamProfile = sp;

    auto inVsp = sp->as<const VideoStreamProfile>();
    for(const auto &entry: profileVirtualRealMap_) {
        auto virtualSp  = entry.first;
        auto virtualVsp = virtualSp->as<const VideoStreamProfile>();
        if(virtualVsp->getHeight() == inVsp->getHeight() && virtualVsp->getFps() == inVsp->getFps() && virtualVsp->getFormat() == inVsp->getFormat()) {
            playStreamProfile = entry.second;
            break;
        }
    }

    if(!getOwner()->isPlaybackDevice()) {
        bool                    foundProcessParam = false;
        OpenNIFrameProcessParam processParam      = { 1, 0, 0, 0, 0, 0, 0 };
        currentProcessParam_                      = { 1, 0, 0, 0, 0, 0, 0 };
        auto it                                   = profileProcessParamMap_.find(sp);
        if(it != profileProcessParamMap_.end()) {
            processParam      = it->second;
            foundProcessParam = true;
        }

        if(!foundProcessParam) {
            if(playbackProcessParam_.size() == 1) {
                processParam = playbackProcessParam_[0];
            }
        }

        auto        processor        = getOwner()->getComponentT<FrameProcessor>(OB_DEV_COMPONENT_DEPTH_FRAME_PROCESSOR);
        std::string configSchemaName = "DisparityTransform#3";
        double      configValue      = static_cast<double>(processParam.dstWidth);
        processor->setConfigValue(configSchemaName, configValue);

        configSchemaName = "DisparityTransform#4";
        configValue      = static_cast<double>(processParam.dstHeight);
        processor->setConfigValue(configSchemaName, configValue);

        configSchemaName = "DisparityTransform#5";
        configValue      = static_cast<double>(processParam.scale);
        processor->setConfigValue(configSchemaName, configValue);

        configSchemaName = "DisparityTransform#6";
        configValue      = static_cast<double>(processParam.xCut);
        processor->setConfigValue(configSchemaName, configValue);

        configSchemaName = "DisparityTransform#7";
        configValue      = static_cast<double>(processParam.yCut);
        processor->setConfigValue(configSchemaName, configValue);

        configSchemaName = "DisparityTransform#8";
        configValue      = static_cast<double>(processParam.ySet);
        processor->setConfigValue(configSchemaName, configValue);

        configSchemaName = "DisparityTransform#9";
        configValue      = static_cast<double>(processParam.xSet);
        processor->setConfigValue(configSchemaName, configValue);

        currentProcessParam_ = processParam;
    }

    std::shared_ptr<const StreamProfile> outputProfile;
    if(playStreamProfile != sp) {
        auto derivedVsp = std::make_shared<DisparityBasedStreamProfile>(inVsp->getOwner(), OB_STREAM_DEPTH, OB_FORMAT_Y16, inVsp->getWidth(),
                                                                        inVsp->getHeight(), inVsp->getFps());
        derivedVsp->setDecimationConfig(inVsp->getDecimationConfig());
        auto intrinsicsMgr = StreamIntrinsicsManager::getInstance();
        if(intrinsicsMgr->containsVideoStreamIntrinsics(sp)) {
            derivedVsp->bindIntrinsic(intrinsicsMgr->getVideoStreamIntrinsics(sp));
        }
        if(intrinsicsMgr->containsVideoStreamDistortion(sp)) {
            derivedVsp->bindDistortion(intrinsicsMgr->getVideoStreamDistortion(sp));
        }
        if(intrinsicsMgr->containsDisparityBasedStreamDisparityParam(sp)) {
            derivedVsp->bindDisparityParam(intrinsicsMgr->getDisparityBasedStreamDisparityParam(sp));
        }
        StreamExtrinsicsManager::getInstance()->registerSameExtrinsics(derivedVsp, sp);
        outputProfile = derivedVsp;
    }

    std::shared_ptr<OpenNIVirtualProfileAdapter> profileAdapter;
    if(outputProfile) {
        profileAdapter = std::make_shared<OpenNIVirtualProfileAdapter>(playStreamProfile, outputProfile);
    }

    FrameCallback wrappedCallback = [profileAdapter, callback, this](std::shared_ptr<const Frame> frame) {
        if(profileAdapter) {
            profileAdapter->applyToFrame(frame);
        }

        FrameCallback recordingCallback;
        {
            std::lock_guard<std::mutex> lock(processedFrameRecordingCallbackMutex_);
            recordingCallback = processedFrameRecordingCallback_;
        }
        if(recordingCallback) {
            recordingCallback(frame);
        }
        callback(frame);
    };
    VideoSensor::start(playStreamProfile, wrappedCallback);
}

void DW2DisparitySensor::setFrameRecordingCallback(FrameCallback callback) {
    std::lock_guard<std::mutex> lock(processedFrameRecordingCallbackMutex_);
    processedFrameRecordingCallback_ = std::move(callback);
}

void DW2DisparitySensor::initProfileVirtualRealMap() {
    StreamProfileList profileList = getStreamProfileList();

    StreamProfileList realProfileList;
    StreamProfileList virtualProfileList;
    for(const auto &streamProfile: profileList) {
        auto                    vsp          = streamProfile->as<const VideoStreamProfile>();
        OpenNIFrameProcessParam processParam = { 1, 0, 0, 0, 0, 0, 0 };
        if(vsp->getWidth() == REAL_PROFILE_WIDTH_540 || vsp->getWidth() == REAL_PROFILE_WIDTH_270) {
            processParam.dstWidth  = vsp->getWidth();
            processParam.dstHeight = vsp->getHeight();
            processParam.xCut      = vsp->getWidth() == REAL_PROFILE_WIDTH_540 ? 50 : 25;
            realProfileList.push_back(vsp);
        }

        if(vsp->getWidth() == VIRTUAL_PROFILE_WIDTH_640 || vsp->getWidth() == VIRTUAL_PROFILE_WIDTH_320) {
            virtualProfileList.push_back(vsp);
        }
        profileProcessParamMap_[streamProfile] = processParam;
    }

    for(const auto &streamProfile: realProfileList) {
        auto vsp = streamProfile->as<const VideoStreamProfile>();
        for(const auto &vStreamProfile: virtualProfileList) {
            auto virtualVsp = vStreamProfile->as<const VideoStreamProfile>();

            if(vsp->getWidth() == REAL_PROFILE_WIDTH_540 && vsp->getHeight() == REAL_PROFILE_HEIGHT_400) {
                if(virtualVsp->getWidth() == VIRTUAL_PROFILE_WIDTH_640 && virtualVsp->getHeight() == VIRTUAL_PROFILE_HEIGHT_400
                   && vsp->getFps() == virtualVsp->getFps() && vsp->getFormat() == virtualVsp->getFormat()) {
                    profileVirtualRealMap_[streamProfile] = vStreamProfile;
                }
            }

            if(vsp->getWidth() == REAL_PROFILE_WIDTH_270 && vsp->getHeight() == REAL_PROFILE_HEIGHT_200) {
                if(virtualVsp->getWidth() == VIRTUAL_PROFILE_WIDTH_320 && virtualVsp->getHeight() == VIRTUAL_PROFILE_HEIGHT_200
                   && vsp->getFps() == virtualVsp->getFps() && vsp->getFormat() == virtualVsp->getFormat()) {
                    profileVirtualRealMap_[streamProfile] = vStreamProfile;
                }
            }
        }
    }
}

}  // namespace libobsensor
