// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GDepthBasedSensor.hpp"
#include "P257GAlgParamManager.hpp"
#include "P257GDepthStreamer.hpp"
#include "IDevice.hpp"
#include "frame/Frame.hpp"
#include "stream/StreamExtrinsicsManager.hpp"
#include "stream/StreamIntrinsicsManager.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "exception/ObException.hpp"
#include "frameprocessor/FrameProcessor.hpp"
#include "logger/LoggerHelper.hpp"
#include "timestamp/HostTimestampProvider.hpp"

namespace libobsensor {

P257GDepthBasedSensor::P257GDepthBasedSensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend)
    : VideoSensor(owner, sensorType, backend) {
    initializeStreamProfiles();
}

P257GDepthBasedSensor::~P257GDepthBasedSensor() noexcept {}

void P257GDepthBasedSensor::initializeStreamProfiles() {
    auto p257gDepthStreamer = std::dynamic_pointer_cast<P257GDepthStreamer>(backend_);
    if(sensorType_ == OB_SENSOR_CONFIDENCE && p257gDepthStreamer) {
        const auto confidenceProfiles = p257gDepthStreamer->getConfidenceStreamProfileList();
        backendStreamProfileList_.clear();
        streamProfileList_.clear();
        streamProfileBackendMap_.clear();
        VideoSensor::setStreamProfileList(confidenceProfiles);
    }

    if(sensorType_ == OB_SENSOR_DEPTH) {
        convertDepthProfilesToDisparityProfiles();
    }
}

void P257GDepthBasedSensor::updateFormatFilterConfig(const std::vector<FormatFilterConfig> &configs) {
    VideoSensor::updateFormatFilterConfig(configs);
    if(sensorType_ == OB_SENSOR_DEPTH) {
        convertDepthProfilesToDisparityProfiles();
    }
    bindProfileParams();
}

void P257GDepthBasedSensor::setStreamProfileList(const StreamProfileList &profileList) {
    VideoSensor::setStreamProfileList(profileList);
    if(sensorType_ == OB_SENSOR_DEPTH) {
        convertDepthProfilesToDisparityProfiles();
    }
    bindProfileParams();
}

void P257GDepthBasedSensor::setDepthUnit(float unit) {
    if(unit <= 0.0f) {
        THROW_INVALID_PARAM_EXCEPTION("depthUnit must be positive");
    }
    depthUnit_ = unit;
}

float P257GDepthBasedSensor::getDepthUnit() const {
    return depthUnit_;
}

void P257GDepthBasedSensor::setFrameProcessor(std::shared_ptr<FrameProcessor> frameProcessor) {
    if(isStreamActivated()) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Can not update frame processor while streaming");
    }

    frameProcessor_ = frameProcessor;
    frameProcessor_->setCallback([this](std::shared_ptr<Frame> frame) {
        if(activatedStreamProfile_) {
            syncActiveCalibrationFromFrame(frame);
            bindActiveProfileParams();
            frame->setStreamProfile(activatedStreamProfile_);
        }

        if(frameCallback_) {
            frameCallback_(frame);
        }
    });
}

void P257GDepthBasedSensor::outputFrame(std::shared_ptr<Frame> frame) {
    syncActiveCalibrationFromFrame(frame);
    bindActiveProfileParams();

    auto videoFrame = frame->as<VideoFrame>();
    if(sensorType_ == OB_SENSOR_DEPTH && videoFrame->getPixelType() == OB_PIXEL_DISPARITY) {
        // The depth frame processor expects distance samples. Preserve the raw
        // model disparity payload instead.
        outputDisparityFrame(frame);
        return;
    }

    if(sensorType_ == OB_SENSOR_DEPTH && frame->is<DepthFrame>()) {
        auto depthFrame = frame->as<DepthFrame>();
        depthFrame->setValueScale(depthUnit_);
        auto     format        = currentBackendStreamProfile_ ? currentBackendStreamProfile_->getFormat() : frame->getFormat();
        uint16_t maxValidDepth = getOwner()->getDepthMaxValidValue(format);
        depthFrame->setMaxValidDepthValue(maxValidDepth);
    }

    VideoSensor::outputFrame(frame);
}

void P257GDepthBasedSensor::outputDisparityFrame(std::shared_ptr<Frame> frame) {
    if(deviceActivityRecorder_) {
        deviceActivityRecorder_->touch(DeviceActivity::Stream);
    }

    if(streamState_ != STREAM_STATE_STREAMING && streamState_ != STREAM_STATE_STARTING) {
        return;
    }

    if(activatedStreamProfile_) {
        frame->setStreamProfile(activatedStreamProfile_);
    }
    frame->setDeviceInfo(owner_->getInfo());
    // VideoSensor shadows this member; use the container configured through SensorBase.
    if(SensorBase::frameMetadataParserContainer_) {
        TRY_EXECUTE(frame->registerMetadataParsers(SensorBase::frameMetadataParserContainer_));
    }

    if(frameTimestampCalculator_) {
        TRY_EXECUTE(frameTimestampCalculator_->calculate(frame));
    }

    if(intraCameraSyncTimestampAdjuster_) {
        TRY_EXECUTE(intraCameraSyncTimestampAdjuster_->calculate(frame));
    }

    if(hostTimestampProvider_) {
        hostTimestampProvider_->applyHostTimestamp(frame);
    }

    if(globalTimestampCalculator_) {
        TRY_EXECUTE(globalTimestampCalculator_->calculate(frame));
    }

    if(timestampAnomalyDetector_) {
        bool validTimestamp = false;
        try {
            timestampAnomalyDetector_->calculate(frame);
            validTimestamp = true;
        }
        catch(const recoverable_exception &) {
            // The detector's exception already logs the timestamps and tolerance.
        }
        CATCH_EXCEPTION

        if(!validTimestamp) {
            droppedFrameStatus_.fetch_or(OB_SDK_STATUS_FRAME_DROP_TIMESTAMP, std::memory_order_relaxed);
            return;
        }
    }

    FrameCallback recordingCallback;
    {
        std::lock_guard<std::mutex> lock(frameRecordingCallbackMutex_);
        recordingCallback = frameRecordingCallback_;
    }

    if(recordingCallback) {
        recordingCallback(frame);
    }

    if(frameCallback_) {
        frameCallback_(frame);
    }
}

void P257GDepthBasedSensor::convertDepthProfilesToDisparityProfiles() {
    auto oldSpList = streamProfileList_;
    auto oldMap    = streamProfileBackendMap_;

    streamProfileList_.clear();
    streamProfileBackendMap_.clear();

    for(auto &sp: oldSpList) {
        auto vsp   = sp->as<const VideoStreamProfile>();
        auto newSp = StreamProfileFactory::createDisparityBasedStreamProfile(vsp);
        auto iter  = oldMap.find(sp);
        if(iter != oldMap.end()) {
            streamProfileBackendMap_[newSp] = { iter->second.first, iter->second.second };
        }

        streamProfileList_.push_back(newSp);
    }
}

void P257GDepthBasedSensor::bindProfileParams() {
    if(streamProfileList_.empty()) {
        return;
    }

    auto algParamManager = getOwner()->getComponentT<P257GAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER, false);
    if(!algParamManager) {
        LOG_WARN("Algorithm parameters unavailable for {} profiles.", sensorType_);
        return;
    }

    algParamManager->bindStreamProfileParams(streamProfileList_);
}

void P257GDepthBasedSensor::bindActiveProfileParams() {
    if(!activatedStreamProfile_) {
        return;
    }

    auto intrinsicMgr = StreamIntrinsicsManager::getInstance();
    if(intrinsicMgr->containsVideoStreamIntrinsics(activatedStreamProfile_)) {
        boundProfileId_ = activatedStreamProfile_->getInstanceId();
        return;
    }

    const auto profileId = activatedStreamProfile_->getInstanceId();
    if(boundProfileId_ == profileId || warnedProfileId_ == profileId) {
        return;
    }

    auto algParamManager = getOwner()->getComponentT<P257GAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER, false);
    if(!algParamManager) {
        LOG_WARN("Algorithm parameters unavailable for active {} profile.", sensorType_);
        warnedProfileId_ = profileId;
        return;
    }
    algParamManager->bindStreamProfileParams({ activatedStreamProfile_ });

    if(intrinsicMgr->containsVideoStreamIntrinsics(activatedStreamProfile_)) {
        boundProfileId_ = profileId;
    }
    else {
        LOG_WARN("Failed to bind algorithm parameters for {}.", activatedStreamProfile_);
        warnedProfileId_ = profileId;
    }
}

void P257GDepthBasedSensor::syncActiveCalibrationFromFrame(const std::shared_ptr<Frame> &frame) {
    if(!frame || !activatedStreamProfile_) {
        return;
    }

    auto frameProfile = frame->getStreamProfile();
    if(frameProfile == activatedStreamProfile_) {
        return;
    }

    const auto frameVsp     = std::dynamic_pointer_cast<const VideoStreamProfile>(frameProfile);
    const auto activatedVsp = std::dynamic_pointer_cast<const VideoStreamProfile>(activatedStreamProfile_);
    if(!frameVsp || !activatedVsp || frameVsp->getType() != activatedVsp->getType() || frameVsp->getWidth() != activatedVsp->getWidth()
       || frameVsp->getHeight() != activatedVsp->getHeight() || frameVsp->getFps() != activatedVsp->getFps()) {
        return;
    }

    auto intrinsicMgr = StreamIntrinsicsManager::getInstance();
    if(intrinsicMgr->containsVideoStreamIntrinsics(frameProfile)) {
        intrinsicMgr->registerVideoStreamIntrinsics(activatedStreamProfile_, intrinsicMgr->getVideoStreamIntrinsics(frameProfile));
    }

    if(intrinsicMgr->containsVideoStreamDistortion(frameProfile)) {
        intrinsicMgr->registerVideoStreamDistortion(activatedStreamProfile_, intrinsicMgr->getVideoStreamDistortion(frameProfile));
    }

    if(frameProfile->is<DisparityBasedStreamProfile>() && activatedStreamProfile_->is<DisparityBasedStreamProfile>()
       && intrinsicMgr->containsDisparityBasedStreamDisparityParam(frameProfile)) {
        intrinsicMgr->registerDisparityBasedStreamDisparityParam(activatedStreamProfile_, intrinsicMgr->getDisparityBasedStreamDisparityParam(frameProfile));
    }

    StreamExtrinsicsManager::getInstance()->registerSameExtrinsics(activatedStreamProfile_, frameProfile);
}

}  // namespace libobsensor
