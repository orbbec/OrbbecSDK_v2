// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "DW2DisparitySensor.hpp"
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
    : OpenNIDisparitySensor(owner, sensorType, backend), stageCallback_(std::make_shared<OpenNIStageCallback>()) {}

DW2DisparitySensor::~DW2DisparitySensor() noexcept {}

static void configureDisparityTransform(FrameProcessor &processor, const OpenNIFrameProcessParam &param) {
    processor.setConfigValue("DisparityTransform#3", param.dstWidth);
    processor.setConfigValue("DisparityTransform#4", param.dstHeight);
    processor.setConfigValue("DisparityTransform#5", param.scale);
    processor.setConfigValue("DisparityTransform#6", param.xCut);
    processor.setConfigValue("DisparityTransform#7", param.yCut);
    processor.setConfigValue("DisparityTransform#8", param.ySet);
    processor.setConfigValue("DisparityTransform#9", param.xSet);
}

void DW2DisparitySensor::start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) {
    if(getOwner()->isPlaybackDevice()) {
        if(!playbackProcessParam_.empty()) {
            if(!frameProcessor_) {
                THROW_UNSUPPORTED_OPERATION_EXCEPTION("Legacy DW2 playback requires a depth frame processor");
            }
            const auto &param = playbackProcessParam_.front();
            const auto  input = sp->as<const VideoStreamProfile>();
            // Legacy DW2 profiles use a unit scale and crop the captured image.
            if(param.scale != 1.0f || param.dstWidth < 0 || param.dstHeight < 0 || (param.dstWidth == 0) != (param.dstHeight == 0) || param.xCut < 0
               || param.yCut < 0 || static_cast<int64_t>(param.xCut) + param.dstWidth > input->getWidth()
               || static_cast<int64_t>(param.yCut) + param.dstHeight > input->getHeight()) {
                THROW_INVALID_DATA_EXCEPTION("Invalid crop parameters for the recorded DW2 stream");
            }
            configureDisparityTransform(*frameProcessor_, param);
        }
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
    const auto hardwareD2CEnabled = processor->validateOpenNIHardwareD2C(*sp->as<const VideoStreamProfile>());
    auto       it                 = profileProcessParamMap_.find(sp);
    currentProcessParam_          = it != profileProcessParamMap_.end() ? it->second : OpenNIFrameProcessParam{ 1, 0, 0, 0, 0, 0, 0 };
    configureDisparityTransform(*processor, currentProcessParam_);

    auto outputProfile = playStreamProfile != sp ? sp->clone(OB_FORMAT_Y16) : nullptr;
    setDepthRecordingConfig(*processor, hardwareD2CEnabled);
    stageCallback_->configure(outputProfile, hardwareD2CEnabled);
    auto stageCallback = stageCallback_;
    processor->setStageCallback([stageCallback](const std::shared_ptr<Frame> &frame, FrameProcessorStage stage, bool hardwareD2CApplied) {
        return stageCallback->process(frame, stage, hardwareD2CApplied);
    });
    requestedProfile_ = sp;
    try {
        VideoSensor::start(playStreamProfile, callback);
    }
    catch(...) {
        processor->clearStageCallback();
        requestedProfile_.reset();
        throw;
    }
}

void DW2DisparitySensor::stop() {
    VideoSensor::stop();
    if(!getOwner()->isPlaybackDevice()) {
        auto processor = getOwner()->getComponentT<FrameProcessor>(OB_DEV_COMPONENT_DEPTH_FRAME_PROCESSOR, false);
        if(processor) {
            processor->clearStageCallback();
        }
    }
    requestedProfile_.reset();
}

std::shared_ptr<const StreamProfile> DW2DisparitySensor::getRestartStreamProfile() const {
    return requestedProfile_ ? requestedProfile_ : SensorBase::getRestartStreamProfile();
}

void DW2DisparitySensor::setFrameRecordingCallback(FrameCallback callback) {
    if(getOwner()->isPlaybackDevice()) {
        VideoSensor::setFrameRecordingCallback(std::move(callback));
        return;
    }
    stageCallback_->setRecordingCallback(std::move(callback));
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
            profileVirtualRealMap_[streamProfile] = nullptr;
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
