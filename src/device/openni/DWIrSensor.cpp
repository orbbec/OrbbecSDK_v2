// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "DWIrSensor.hpp"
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

DWIrSensor::DWIrSensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend) : VideoSensor(owner, sensorType, backend) {}

DWIrSensor::~DWIrSensor() noexcept {}

void DWIrSensor::start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) {
    auto                                 inVsp             = sp->as<const VideoStreamProfile>();
    std::shared_ptr<const StreamProfile> playStreamProfile = sp;

    for(const auto &entry: profileVirtualRealMap_) {
        auto virtualVsp = entry.first->as<const VideoStreamProfile>();
        if(virtualVsp->getWidth() == inVsp->getWidth() && virtualVsp->getHeight() == inVsp->getHeight() && virtualVsp->getFps() == inVsp->getFps()
           && virtualVsp->getFormat() == inVsp->getFormat()) {
            auto processor = getOwner()->getComponentT<FrameProcessor>(OB_DEV_COMPONENT_IR_FRAME_PROCESSOR);
            processor->setConfigValue("IrResizer#0", static_cast<double>(inVsp->getWidth()));
            processor->setConfigValue("IrResizer#1", static_cast<double>(inVsp->getHeight()));
            playStreamProfile = entry.second;
            break;
        }
    }

    if(playStreamProfile == sp) {
        auto processor = getOwner()->getComponentT<FrameProcessor>(OB_DEV_COMPONENT_IR_FRAME_PROCESSOR, false);
        if(processor) {
            processor->setConfigValue("IrResizer#0", 0);
            processor->setConfigValue("IrResizer#1", 0);
        }
    }

    std::shared_ptr<const StreamProfile> outputProfile;
    if(playStreamProfile != sp) {
        auto derivedVsp = StreamProfileFactory::createVideoStreamProfile(inVsp->getOwner(), inVsp->getType(), OB_FORMAT_Y16, inVsp->getWidth(),
                                                                         inVsp->getHeight(), inVsp->getFps());
        derivedVsp->setDecimationConfig(inVsp->getDecimationConfig());
        auto intrinsicsMgr = StreamIntrinsicsManager::getInstance();
        if(intrinsicsMgr->containsVideoStreamIntrinsics(sp)) {
            derivedVsp->bindIntrinsic(intrinsicsMgr->getVideoStreamIntrinsics(sp));
        }
        if(intrinsicsMgr->containsVideoStreamDistortion(sp)) {
            derivedVsp->bindDistortion(intrinsicsMgr->getVideoStreamDistortion(sp));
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

void DWIrSensor::setFrameRecordingCallback(FrameCallback callback) {
    std::lock_guard<std::mutex> lock(processedFrameRecordingCallbackMutex_);
    processedFrameRecordingCallback_ = std::move(callback);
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
