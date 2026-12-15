// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "DWIrSensor.hpp"
#include <algorithm>
#include "stream/StreamProfileFactory.hpp"
#include "stream/StreamIntrinsicsManager.hpp"
#include "stream/StreamExtrinsicsManager.hpp"
#include "frame/Frame.hpp"
#include "OpenNIAlgParamManager.hpp"
#include "OpenNIDisparitySensor.hpp"

namespace libobsensor {

static constexpr uint32_t IR_REAL_WIDTH_512  = 512;
static constexpr uint32_t IR_REAL_HEIGHT_384 = 384;
static constexpr uint32_t IR_REAL_WIDTH_256  = 256;
static constexpr uint32_t IR_REAL_HEIGHT_192 = 192;

DWIrSensor::DWIrSensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend)
    : VideoSensor(owner, sensorType, backend), stageCallback_(std::make_shared<OpenNIStageCallback>()) {}

DWIrSensor::~DWIrSensor() noexcept {}

void DWIrSensor::start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) {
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
    auto processor = getOwner()->getComponentT<FrameProcessor>(OB_DEV_COMPONENT_IR_FRAME_PROCESSOR).get();
    processor->setConfigValue("IrResizer#0", playStreamProfile == sp ? 0.0 : static_cast<double>(inVsp->getWidth()));
    processor->setConfigValue("IrResizer#1", playStreamProfile == sp ? 0.0 : static_cast<double>(inVsp->getHeight()));

    auto outputProfile = playStreamProfile != sp ? sp->clone(OB_FORMAT_Y16) : nullptr;
    stageCallback_->configure(outputProfile, false);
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

void DWIrSensor::stop() {
    VideoSensor::stop();
    if(!getOwner()->isPlaybackDevice()) {
        auto processor = getOwner()->getComponentT<FrameProcessor>(OB_DEV_COMPONENT_IR_FRAME_PROCESSOR, false);
        if(processor) {
            processor->clearStageCallback();
        }
    }
    requestedProfile_.reset();
}

std::shared_ptr<const StreamProfile> DWIrSensor::getRestartStreamProfile() const {
    return requestedProfile_ ? requestedProfile_ : SensorBase::getRestartStreamProfile();
}

void DWIrSensor::setFrameRecordingCallback(FrameCallback callback) {
    if(getOwner()->isPlaybackDevice()) {
        VideoSensor::setFrameRecordingCallback(std::move(callback));
        return;
    }
    stageCallback_->setRecordingCallback(std::move(callback));
}

void DWIrSensor::initProfileVirtualRealMap() {
    StreamProfileList profileList = streamProfileList_;
    StreamProfileList realProfileList;
    for(const auto &streamProfile: profileList) {
        auto vsp = streamProfile->as<const VideoStreamProfile>();
        if((vsp->getWidth() == IR_REAL_WIDTH_512 && vsp->getHeight() == IR_REAL_HEIGHT_384)
           || (vsp->getWidth() == IR_REAL_WIDTH_256 && vsp->getHeight() == IR_REAL_HEIGHT_192)) {
            realProfileList.push_back(streamProfile);
        }
    }

    for(const auto &streamProfile: profileList) {
        auto vsp = streamProfile->as<const VideoStreamProfile>();

        uint32_t targetWidth  = 0;
        uint32_t targetHeight = 0;
        if((vsp->getWidth() == 640 && vsp->getHeight() == 480) || (vsp->getWidth() == 480 && vsp->getHeight() == 360)) {
            targetWidth  = IR_REAL_WIDTH_512;
            targetHeight = IR_REAL_HEIGHT_384;
        }
        else if((vsp->getWidth() == 320 && vsp->getHeight() == 240) || (vsp->getWidth() == 240 && vsp->getHeight() == 180)
                || (vsp->getWidth() == 160 && vsp->getHeight() == 120)) {
            targetWidth  = IR_REAL_WIDTH_256;
            targetHeight = IR_REAL_HEIGHT_192;
        }

        if(targetWidth == 0) {
            continue;
        }

        profileVirtualRealMap_[streamProfile] = nullptr;
        for(const auto &realStreamProfile: realProfileList) {
            auto realVsp = realStreamProfile->as<const VideoStreamProfile>();
            if(realVsp->getWidth() == targetWidth && realVsp->getHeight() == targetHeight && realVsp->getFps() == vsp->getFps()
               && realVsp->getFormat() == vsp->getFormat()) {
                profileVirtualRealMap_[streamProfile] = realStreamProfile;
                break;
            }
        }
    }

    auto algParamManager = getOwner()->getComponentT<OpenNIAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER, false);
    if(algParamManager && !realProfileList.empty()) {
        algParamManager->bindStreamProfileParams(realProfileList);
    }
}

}  // namespace libobsensor
