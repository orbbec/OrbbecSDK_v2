// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "DWDisparitySensor.hpp"
#include <algorithm>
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
#include "utils/PublicTypeHelper.hpp"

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
    : OpenNIDisparitySensor(owner, sensorType, backend), stageCallback_(std::make_shared<OpenNIStageCallback>()) {}

DWDisparitySensor::~DWDisparitySensor() noexcept {}

void DWDisparitySensor::start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) {
    if(getOwner()->isPlaybackDevice()) {
        VideoSensor::start(sp, callback);
        return;
    }
    if(isStreamActivated() && activatedStreamProfile_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Stop the OpenNI stream before changing its profile");
    }

    auto inVsp   = sp->as<const VideoStreamProfile>();
    auto profile = std::find_if(streamProfileList_.begin(), streamProfileList_.end(),
                                [&](const std::shared_ptr<const StreamProfile> &entry) { return *entry->as<const VideoStreamProfile>() == *inVsp; });
    if(profile == streamProfileList_.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Invalid OpenNI stream profile");
    }
    sp = *profile;

    auto mapping           = profileVirtualRealMap_.find(sp);
    auto playStreamProfile = mapping != profileVirtualRealMap_.end() ? mapping->second : sp;
    if(!playStreamProfile) {
        THROW_INVALID_PARAM_EXCEPTION("No capture profile for the requested OpenNI resolution");
    }

    auto       processor          = getOwner()->getComponentT<DepthFrameProcessor>(OB_DEV_COMPONENT_DEPTH_FRAME_PROCESSOR).get();
    const auto virtualProfile     = sp->as<const VideoStreamProfile>();
    const auto hardwareD2CEnabled = processor->validateOpenNIHardwareD2C(*virtualProfile);
    {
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

    auto outputProfile = playStreamProfile != sp ? sp->clone(OB_FORMAT_Y16) : nullptr;
    setDepthRecordingConfig(*processor, hardwareD2CEnabled);
    stageCallback_->configure(outputProfile, hardwareD2CEnabled);
    auto stageCallback = stageCallback_;
    processor->setStageCallback([stageCallback](const std::shared_ptr<Frame> &frame, FrameProcessorStage stage, bool hardwareD2CApplied) {
        return stageCallback->process(frame, stage, hardwareD2CApplied);
    });
    requestedProfile_ = sp;
    try {
        auto propertyServer = getOwner()->getPropertyServer();
        if(propertyServer->isPropertySupported(OB_STRUCT_DEPTH_STREAM_PROFILE, PROP_OP_WRITE, PROP_ACCESS_INTERNAL)) {
            OBInternalVideoStreamProfile firmwareProfile{};
            firmwareProfile.sensorType   = OB_SENSOR_DEPTH;
            firmwareProfile.width        = virtualProfile->getWidth();
            firmwareProfile.height       = virtualProfile->getHeight();
            firmwareProfile.fps          = virtualProfile->getFps();
            firmwareProfile.formatFourcc = utils::obFormatToUvcFourcc(virtualProfile->getFormat());
            firmwareProfile.port         = 0;  // USB stream
            propertyServer->setStructureDataT(OB_STRUCT_DEPTH_STREAM_PROFILE, firmwareProfile);
        }
        VideoSensor::start(playStreamProfile, callback);
    }
    catch(...) {
        processor->clearStageCallback();
        requestedProfile_.reset();
        throw;
    }
}

void DWDisparitySensor::stop() {
    VideoSensor::stop();
    if(!getOwner()->isPlaybackDevice()) {
        auto processor = getOwner()->getComponentT<FrameProcessor>(OB_DEV_COMPONENT_DEPTH_FRAME_PROCESSOR, false);
        if(processor) {
            processor->clearStageCallback();
        }
    }
    requestedProfile_.reset();
}

std::shared_ptr<const StreamProfile> DWDisparitySensor::getRestartStreamProfile() const {
    return requestedProfile_ ? requestedProfile_ : SensorBase::getRestartStreamProfile();
}

void DWDisparitySensor::setFrameRecordingCallback(FrameCallback callback) {
    if(getOwner()->isPlaybackDevice()) {
        VideoSensor::setFrameRecordingCallback(std::move(callback));
        return;
    }
    stageCallback_->setRecordingCallback(std::move(callback));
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
            profileVirtualRealMap_[streamProfile] = nullptr;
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
