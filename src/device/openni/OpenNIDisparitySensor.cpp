// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "OpenNIDisparitySensor.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "frame/Frame.hpp"
#include "IProperty.hpp"
#include "logger/LoggerInterval.hpp"
#include <utility>

namespace libobsensor {
OpenNIDisparitySensor::OpenNIDisparitySensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend)
    : VideoSensor(owner, sensorType, backend) {
    convertProfileAsDisparityBasedProfile();
}

OpenNIDisparitySensor::~OpenNIDisparitySensor() noexcept {}

void OpenNIDisparitySensor::start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) {
    VideoSensor::start(sp, callback);
}

void OpenNIDisparitySensor::updateFormatFilterConfig(const std::vector<FormatFilterConfig> &configs) {
    VideoSensor::updateFormatFilterConfig(configs);
    convertProfileAsDisparityBasedProfile();
}

void OpenNIDisparitySensor::convertProfileAsDisparityBasedProfile() {
    auto oldSpList = streamProfileList_;
    streamProfileList_.clear();
    for(auto &sp: oldSpList) {
        auto vsp   = sp->as<const VideoStreamProfile>();
        auto newSp = StreamProfileFactory::createDisparityBasedStreamProfile(vsp);
        auto iter  = streamProfileBackendMap_.find(sp);
        streamProfileBackendMap_.insert({ newSp, { iter->second.first, iter->second.second } });
        streamProfileList_.push_back(newSp);
    }
}

void OpenNIDisparitySensor::markOutputDisparityFrame(bool enable) {
    outputDisparityFrame_ = enable;
}

void OpenNIDisparitySensor::setDepthUnit(float unit) {
    depthUnit_ = unit;
}

void OpenNIDisparitySensor::outputFrame(std::shared_ptr<Frame> frame) {
    if(outputDisparityFrame_) {
        auto vsp = frame->as<VideoFrame>();
        vsp->setPixelType(OB_PIXEL_DISPARITY);
    }

    auto depthFrame = frame->as<DepthFrame>();
    if(depthFrame) {
        depthFrame->setValueScale(depthUnit_);
        depthFrame->setMaxValidDepthValue(65535);
    }

    VideoSensor::outputFrame(frame);
}

void OpenNIDisparitySensor::setFrameProcessor(std::shared_ptr<FrameProcessor> frameProcessor) {
    VideoSensor::setFrameProcessor(frameProcessor);
}

std::shared_ptr<const OpenNIDepthRecordingConfig> OpenNIDisparitySensor::getDepthRecordingConfig() const {
    return depthRecordingConfig_.load();
}

void OpenNIDisparitySensor::setDepthRecordingConfig(const DepthFrameProcessor &processor, bool hardwareD2CEnabled) {
    const OBD2CProfile               d2cProfile = hardwareD2CEnabled ? processor.getHardwareD2CProfile() : OBD2CProfile{};
    const OpenNIDepthRecordingConfig config{ currentProcessParam_, d2cProfile, hardwareD2CEnabled && processor.usesHardwareD2CTargetResolution() };
    depthRecordingConfig_.store(std::make_shared<OpenNIDepthRecordingConfig>(config));
}

void OpenNIStageCallback::configure(std::shared_ptr<const StreamProfile> outputProfile, bool hardwareD2CEnabled) {
    outputProfile_      = std::move(outputProfile);
    hardwareD2CEnabled_ = hardwareD2CEnabled;
    d2cSourceProfile_.reset();
    d2cInputProfile_.reset();
}

bool OpenNIStageCallback::process(const std::shared_ptr<Frame> &frame, FrameProcessorStage stage, bool hardwareD2CApplied) {
    auto videoFrame = frame->as<VideoFrame>();
    if(stage == FrameProcessorStage::Mapped) {
        if(outputProfile_) {
            auto       profile  = outputProfile_->as<const VideoStreamProfile>();
            const auto rowBytes = static_cast<size_t>(profile->getWidth()) * sizeof(uint16_t);
            const auto stride   = videoFrame->getStride();
            const auto height   = videoFrame->getHeight();
            if(videoFrame->getWidth() != profile->getWidth() || height != profile->getHeight() || frame->getFormat() != profile->getFormat() || height == 0
               || stride < rowBytes || frame->getDataSize() < static_cast<size_t>(height - 1) * stride + rowBytes) {
                LOG_WARN_INTVL("OpenNI frame {} does not match the mapped profile {}x{}, format {}", frame->getNumber(), profile->getWidth(),
                               profile->getHeight(), profile->getFormat());
                return false;
            }
            videoFrame->setStreamProfile(outputProfile_);
        }
        if(hardwareD2CEnabled_) {
            auto profile = frame->getStreamProfile();
            if(profile != d2cSourceProfile_) {
                d2cInputProfile_  = profile->clone();
                d2cSourceProfile_ = profile;
            }
            videoFrame->setStreamProfile(d2cInputProfile_);
        }
        return true;
    }

    if(hardwareD2CApplied != hardwareD2CEnabled_) {
        LOG_WARN_INTVL("OpenNI frame {} did not pass the configured hardware D2C stage", frame->getNumber());
        return false;
    }
    videoFrame->setHardwareD2CAligned(hardwareD2CApplied);

    FrameCallback recordingCallback;
    {
        std::lock_guard<std::mutex> lock(recordingCallbackMutex_);
        recordingCallback = recordingCallback_;
    }
    if(recordingCallback) {
        try {
            recordingCallback(frame);
        }
        catch(const std::exception &e) {
            LOG_ERROR_INTVL("Failed to record OpenNI frame {}: {}", frame->getNumber(), e.what());
        }
    }
    return true;
}

void OpenNIStageCallback::setRecordingCallback(FrameCallback callback) {
    std::lock_guard<std::mutex> lock(recordingCallbackMutex_);
    recordingCallback_ = std::move(callback);
}

}  // namespace libobsensor
