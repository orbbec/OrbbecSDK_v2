// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "DWDisparitySensor.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "stream/StreamIntrinsicsManager.hpp"
#include "stream/StreamExtrinsicsManager.hpp"
#include "component/property/InternalProperty.hpp"
#include "logger/LoggerInterval.hpp"
#include "logger/LoggerHelper.hpp"
#include "frame/FrameFactory.hpp"
#include "frame/Frame.hpp"
#include "IProperty.hpp"
#include "OpenNIAlgParamManager.hpp"

#include <cstring>

namespace libobsensor {
static constexpr uint32_t DEPTH_REAL_WIDTH_1280 = 1280;
static constexpr uint32_t DEPTH_REAL_HEIGHT_800 = 800;
static constexpr uint32_t DEPTH_REAL_WIDTH_640  = 640;
static constexpr uint32_t DEPTH_REAL_HEIGHT_400 = 400;
static constexpr uint32_t DEPTH_REAL_WIDTH_320  = 320;
static constexpr uint32_t DEPTH_REAL_HEIGHT_200 = 200;
static constexpr uint32_t DEPTH_REAL_WIDTH_160  = 160;
static constexpr uint32_t DEPTH_REAL_HEIGHT_100 = 100;

DWDisparitySensor::DWDisparitySensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend)
    : OpenNIDisparitySensor(owner, sensorType, backend) {}

DWDisparitySensor::~DWDisparitySensor() noexcept {}

void DWDisparitySensor::start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) {
    std::shared_ptr<const StreamProfile> playStreamProfile = sp;

    auto inVsp = sp->as<const VideoStreamProfile>();
    for(const auto &entry: profileVirtualRealMap_) {
        auto virtualVsp = entry.first->as<const VideoStreamProfile>();
        if(virtualVsp->getWidth() == inVsp->getWidth() && virtualVsp->getHeight() == inVsp->getHeight() && virtualVsp->getFps() == inVsp->getFps()
           && virtualVsp->getFormat() == inVsp->getFormat()) {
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
        configValue      = static_cast<double>(processParam.xSet);
        processor->setConfigValue(configSchemaName, configValue);

        configSchemaName = "DisparityTransform#9";
        configValue      = static_cast<double>(processParam.ySet);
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

void DWDisparitySensor::setFrameRecordingCallback(FrameCallback callback) {
    std::lock_guard<std::mutex> lock(processedFrameRecordingCallbackMutex_);
    processedFrameRecordingCallback_ = std::move(callback);
}

void DWDisparitySensor::initProfileProcessParam() {
    StreamProfileList profileList = streamProfileList_;
    StreamProfileList realProfileList;

    for(const auto &streamProfile: profileList) {
        auto vsp = streamProfile->as<const VideoStreamProfile>();
        if((vsp->getWidth() == DEPTH_REAL_WIDTH_1280 && vsp->getHeight() == DEPTH_REAL_HEIGHT_800)
           || (vsp->getWidth() == DEPTH_REAL_WIDTH_640 && vsp->getHeight() == DEPTH_REAL_HEIGHT_400)
           || (vsp->getWidth() == DEPTH_REAL_WIDTH_320 && vsp->getHeight() == DEPTH_REAL_HEIGHT_200)
           || (vsp->getWidth() == DEPTH_REAL_WIDTH_160 && vsp->getHeight() == DEPTH_REAL_HEIGHT_100)) {
            realProfileList.push_back(streamProfile);
        }
    }

    for(const auto &streamProfile: profileList) {
        auto                    vsp          = streamProfile->as<const VideoStreamProfile>();
        OpenNIFrameProcessParam processParam = { 1, 0, 0, 0, 0, 0, 0 };
        processParam.dstWidth                = static_cast<int>(vsp->getWidth());
        processParam.dstHeight               = static_cast<int>(vsp->getHeight());
        uint32_t realWidth                   = 0;
        uint32_t realHeight                  = 0;

        if(vsp->getWidth() == 1024 && vsp->getHeight() == 768) {
            processParam.xCut = 128;
            processParam.yCut = 16;
            realWidth         = DEPTH_REAL_WIDTH_1280;
            realHeight        = DEPTH_REAL_HEIGHT_800;
        }
        else if(vsp->getWidth() == 640 && vsp->getHeight() == 480) {
            processParam.scale = static_cast<float>(vsp->getWidth()) / 512.0f;
            processParam.xCut  = 64;
            processParam.yCut  = 8;
            processParam.ySet  = 10;
            realWidth          = DEPTH_REAL_WIDTH_640;
            realHeight         = DEPTH_REAL_HEIGHT_400;
        }
        else if(vsp->getWidth() == 512 && vsp->getHeight() == 384) {
            processParam.xCut = 64;
            processParam.yCut = 8;
            processParam.ySet = 8;
            realWidth         = DEPTH_REAL_WIDTH_640;
            realHeight        = DEPTH_REAL_HEIGHT_400;
        }
        else if(vsp->getWidth() == 480 && vsp->getHeight() == 360) {
            processParam.xCut = 80;
            processParam.yCut = 20;
            processParam.ySet = 7;
            realWidth         = DEPTH_REAL_WIDTH_640;
            realHeight        = DEPTH_REAL_HEIGHT_400;
        }
        else if(vsp->getWidth() == 640 && vsp->getHeight() == 360) {
            realWidth  = DEPTH_REAL_WIDTH_640;
            realHeight = DEPTH_REAL_HEIGHT_400;
        }
        else if(vsp->getWidth() == 320 && vsp->getHeight() == 180) {
            realWidth  = DEPTH_REAL_WIDTH_320;
            realHeight = DEPTH_REAL_HEIGHT_200;
        }
        else if(vsp->getWidth() == 320 && vsp->getHeight() == 240) {
            processParam.scale = static_cast<float>(vsp->getWidth()) / 256.0f;
            processParam.xCut  = 32;
            processParam.yCut  = 4;
            processParam.ySet  = 5;
            realWidth          = DEPTH_REAL_WIDTH_320;
            realHeight         = DEPTH_REAL_HEIGHT_200;
        }
        else if(vsp->getWidth() == 240 && vsp->getHeight() == 180) {
            processParam.xCut = 40;
            processParam.yCut = 10;
            processParam.ySet = 3;
            realWidth         = DEPTH_REAL_WIDTH_320;
            realHeight        = DEPTH_REAL_HEIGHT_200;
        }
        else if(vsp->getWidth() == 160 && vsp->getHeight() == 120) {
            processParam.scale = static_cast<float>(vsp->getWidth()) / 128.0f;
            processParam.xCut  = 16;
            processParam.yCut  = 2;
            processParam.ySet  = 2;
            realWidth          = DEPTH_REAL_WIDTH_160;
            realHeight         = DEPTH_REAL_HEIGHT_100;
        }

        profileProcessParamMap_[streamProfile] = processParam;

        if(realWidth != 0) {
            for(const auto &realStreamProfile: realProfileList) {
                auto realVsp = realStreamProfile->as<const VideoStreamProfile>();
                if(realVsp->getWidth() == realWidth && realVsp->getHeight() == realHeight && realVsp->getFps() == vsp->getFps()
                   && realVsp->getFormat() == vsp->getFormat()) {
                    profileVirtualRealMap_[streamProfile] = realStreamProfile;
                    break;
                }
            }
        }
    }

    auto algParamManager = getOwner()->getComponentT<OpenNIAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER);
    if(algParamManager) {
        algParamManager->bindStreamProfileParams(profileList);
    }
}

}  // namespace libobsensor
