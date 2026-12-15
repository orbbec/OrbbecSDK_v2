// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "SensorBase.hpp"
#include "IDeviceSyncConfigurator.hpp"
#include "utils/PublicTypeHelper.hpp"
#include "frame/Frame.hpp"
#include "stream/StreamProfile.hpp"
#include "logger/LoggerInterval.hpp"
#include "logger/LoggerHelper.hpp"
#include "environment/EnvConfig.hpp"
#include "IDevice.hpp"
#include "IDepthWorkModeManager.hpp"
#include "context/Context.hpp"
#ifdef __linux__
#include "usb/uvc/UvcDevicePort.hpp"
#endif

#include "logger/LoggerSnWrapper.hpp"  // Must be included last to override log macros

namespace libobsensor {

#define GetCurrentSN() owner_->getSn()

SensorBase::SensorBase(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend)
    : owner_(owner),
      sensorType_(sensorType),
      backend_(backend),
      streamState_(STREAM_STATE_STOPPED),
      onRecovering_(false),
      recoveryEnabled_(false),
      maxRecoveryCount_(DefaultMaxRecoveryCount),
      recoveryCount_(0),
      noStreamTimeoutMs_(DefaultNoStreamTimeoutMs),
      streamInterruptTimeoutMs_(DefaultStreamInterruptTimeoutMs) {
#ifdef __linux__
    auto uvcPort               = std::dynamic_pointer_cast<UvcDevicePort>(backend_);
    prefetchTimestampMetadata_ = uvcPort && uvcPort->getBackendType() == OB_UVC_BACKEND_TYPE_V4L2;
#endif

    enableTimestampAnomalyDetection(true);
    startStreamRecovery();

    hostTimestampProvider_ = Context::getInstance()->getHostTimestampProvider();

    auto activityRecorder = owner->getComponentT<IDeviceActivityRecorder>(OB_DEV_COMPONENT_DEVICE_ACTIVITY_RECORDER, false);
    if(activityRecorder) {
        deviceActivityRecorder_ = activityRecorder.get();
    }
}

SensorBase::~SensorBase() noexcept {
    if(streamStateWatcherThread_.joinable()) {
        {
            std::lock_guard<std::mutex> lock(streamStateMutex_);
            recoveryEnabled_ = false;
        }
        streamStateCv_.notify_all();
        streamStateWatcherThread_.join();
    }
    LOG_INFO("SensorBase is destroyed");
}

OBSensorType SensorBase::getSensorType() const {
    return sensorType_;
}

IDevice *SensorBase::getOwner() const {
    return owner_;
}

std::shared_ptr<ISourcePort> SensorBase::getBackend() const {
    return backend_;
}

OBStreamState SensorBase::getStreamState() const {
    return streamState_.load();
}

bool SensorBase::isStreamActivated() const {
    return streamState_ == STREAM_STATE_STARTING || streamState_ == STREAM_STATE_STREAMING || streamState_ == STREAM_STATE_ERROR
           || streamState_ == STREAM_STATE_STOPPING;
}

uint32_t SensorBase::registerStreamStateChangedCallback(StreamStateChangedCallback callback) {
    std::unique_lock<std::mutex> lock(streamStateCallbackMutex_);
    uint32_t                     token  = StreamStateChangedCallbackTokenCounter_++;
    streamStateChangedCallbacks_[token] = callback;
    return token;
}

void SensorBase::unregisterStreamStateChangedCallback(uint32_t token) {
    std::unique_lock<std::mutex> lock(streamStateCallbackMutex_);
    streamStateChangedCallbacks_.erase(token);
}

StreamProfileList SensorBase::getStreamProfileList() const {
    auto spList = streamProfileList_;
    if(streamProfileFilter_) {
        spList = streamProfileFilter_->filter(spList);
    }
    return spList;
}

void SensorBase::setStreamProfileFilter(std::shared_ptr<IStreamProfileFilter> filter) {
    streamProfileFilter_ = filter;
}

void SensorBase::setStreamProfileList(const StreamProfileList &profileList) {
    streamProfileList_ = profileList;
}

void SensorBase::updateDefaultStreamProfile(const std::shared_ptr<const StreamProfile> &profile) {
    std::shared_ptr<const StreamProfile> defaultProfile;
    LOG_DEBUG("Set default stream profile to: {}", profile);
    for(auto iter = streamProfileList_.begin(); iter != streamProfileList_.end(); ++iter) {
        if((*iter)->is<VideoStreamProfile>() && profile->is<VideoStreamProfile>()) {
            auto vsp    = (*iter)->as<VideoStreamProfile>();
            auto vspCmp = profile->as<VideoStreamProfile>();
            if(vsp->getFormat() == vspCmp->getFormat() && vsp->getWidth() == vspCmp->getWidth() && vsp->getHeight() == vspCmp->getHeight()
               && vsp->getFps() == vspCmp->getFps()) {
                defaultProfile = *iter;
                streamProfileList_.erase(iter);
                break;
            }
        }
        else if((*iter)->is<AccelStreamProfile>() && profile->is<AccelStreamProfile>()) {
            auto asp    = (*iter)->as<AccelStreamProfile>();
            auto aspCmp = profile->as<AccelStreamProfile>();
            if(asp->getFullScaleRange() == aspCmp->getFullScaleRange() && asp->getSampleRate() == aspCmp->getSampleRate()) {
                defaultProfile = *iter;
                streamProfileList_.erase(iter);
                break;
            }
        }
        else if((*iter)->is<GyroStreamProfile>() && profile->is<GyroStreamProfile>()) {
            auto gsp    = (*iter)->as<GyroStreamProfile>();
            auto gspCmp = profile->as<GyroStreamProfile>();
            if(gsp->getFullScaleRange() == gspCmp->getFullScaleRange() && gsp->getSampleRate() == gspCmp->getSampleRate()) {
                defaultProfile = *iter;
                streamProfileList_.erase(iter);
                break;
            }
        }
        else if((*iter)->is<LiDARStreamProfile>() && profile->is<LiDARStreamProfile>()) {
            auto lsp    = (*iter)->as<LiDARStreamProfile>();
            auto lspCmp = profile->as<LiDARStreamProfile>();
            if(lsp->getFormat() == lspCmp->getFormat() && lsp->getScanRate() == lspCmp->getScanRate()) {
                defaultProfile = *iter;
                streamProfileList_.erase(iter);
                break;
            }
        }
    }

    if(defaultProfile) {
        // insert the default profile at the beginning of the list
        streamProfileList_.insert(streamProfileList_.begin(), defaultProfile);
    }
    else {
        LOG_WARN("Failed to update default stream profile for sensor due to no matching stream profile found");
    }
}

std::shared_ptr<const StreamProfile> SensorBase::getActivatedStreamProfile() const {
    return activatedStreamProfile_;
}

FrameCallback SensorBase::getFrameCallback() const {
    return frameCallback_;
}

std::shared_ptr<const StreamProfile> SensorBase::getRestartStreamProfile() const {
    return activatedStreamProfile_;
}

void SensorBase::restartStream() {
    auto curSp = getRestartStreamProfile();
    VALIDATE_NOT_NULL(curSp);
    auto callback = frameCallback_;
    stop();
    BEGIN_TRY_EXECUTE(start(curSp, callback);)
    CATCH_EXCEPTION_AND_EXECUTE({
        activatedStreamProfile_ = curSp;
        frameCallback_          = callback;
        LOG_ERROR("Failed to restart stream");
        throw;
    });
}

void SensorBase::updateStreamState(OBStreamState state) {
    decltype(streamStateChangedCallbacks_) callbacksCopy;
    std::shared_ptr<const StreamProfile>   profileCopy;

    std::unique_lock<std::mutex> lock(streamStateMutex_);
    if(onRecovering_) {
        return;
    }
    auto oldState = streamState_.load();
    if(oldState != state) {
        if(state == STREAM_STATE_STREAMING && oldState != STREAM_STATE_STARTING) {
            return;
        }
        streamState_.store(state);
        if(state == STREAM_STATE_STARTING) {
            if(frameTimestampCalculator_) {
                frameTimestampCalculator_->clear();
            }
            if(globalTimestampCalculator_) {
                globalTimestampCalculator_->clear();
            }

            if(timestampAnomalyDetector_) {
                timestampAnomalyDetector_->clear();
                uint32_t fps = 0;
                if(activatedStreamProfile_->is<VideoStreamProfile>()) {
                    fps = activatedStreamProfile_->as<VideoStreamProfile>()->getFps();
                }
                else if(activatedStreamProfile_->is<AccelStreamProfile>()) {
                    fps = static_cast<uint32_t>(utils::mapIMUSampleRateToValue(activatedStreamProfile_->as<AccelStreamProfile>()->getSampleRate()));
                }
                else if(activatedStreamProfile_->is<GyroStreamProfile>()) {
                    fps = static_cast<uint32_t>(utils::mapIMUSampleRateToValue(activatedStreamProfile_->as<GyroStreamProfile>()->getSampleRate()));
                }
                timestampAnomalyDetector_->setCurrentFps(fps);
            }
        }
        LOG_INFO("Stream state changed from {} to {}@{}", STREAM_STATE_STR(oldState), STREAM_STATE_STR(state), sensorType_);
        profileCopy   = activatedStreamProfile_;
        callbacksCopy = streamStateChangedCallbacks_;
    }
    lock.unlock();

    // Invoke callbacks outside the lock to avoid potential deadlock with resourceMutex_.
    for(auto &cb: callbacksCopy) {
        if(streamState_ != state) {
            break;
        }
        cb.second(state, profileCopy);
    }

    // Notify waiters after all callbacks complete.
    streamStateCv_.notify_all();
}

void SensorBase::enableStreamRecovery(uint32_t maxRecoveryCount, int noStreamTimeoutMs, int streamInterruptTimeoutMs) {
    if(owner_->isPlaybackDevice()) {
        LOG_WARN("Sensor {}: the current device is a playback device and does not support stream recovery", sensorType_);
        return;
    }

    {
        std::unique_lock<std::mutex> lock(streamStateMutex_);
        recoveryCount_            = 0;
        recoveryEnabled_          = true;
        maxRecoveryCount_         = maxRecoveryCount == 0 ? maxRecoveryCount_ : maxRecoveryCount;
        noStreamTimeoutMs_        = noStreamTimeoutMs == 0 ? noStreamTimeoutMs_ : noStreamTimeoutMs;
        streamInterruptTimeoutMs_ = streamInterruptTimeoutMs == 0 ? streamInterruptTimeoutMs_ : streamInterruptTimeoutMs;
    }
    if(streamStateWatcherThread_.joinable()) {
        return;
    }
    streamStateWatcherThread_ = std::thread([this]() { watchStreamState(); });
}

void SensorBase::startStreamRecovery() {
    if(owner_->isPlaybackDevice()) {
        LOG_WARN("Sensor {}: the current device is a playback device and does not support stream recovery", sensorType_);
        return;
    }

    auto        envConfig     = EnvConfig::getInstance();
    std::string nodePathName  = "Device." + getOwner()->getInfo()->name_ + ".";
    auto        nodePath      = nodePathName + utils::obSensorToStr(getSensorType());
    nodePath                  = utils::string::removeSpace(nodePath);
    int streamFailedRetry     = 0;
    int maxStartStreamDelayMs = 0;
    int maxFrameIntervalMs    = 0;
    if(envConfig->getIntValue(nodePath + ".StreamFailedRetry", streamFailedRetry)
       && envConfig->getIntValue(nodePath + ".MaxStartStreamDelayMs", maxStartStreamDelayMs)
       && envConfig->getIntValue(nodePath + ".MaxFrameIntervalMs", maxFrameIntervalMs)) {
        LOG_DEBUG(" Recovery config found for sensor: {}", utils::obSensorToStr(sensorType_));
        LOG_DEBUG(" StreamFailedRetry: {}, MaxStartStreamDelayMs: {}, MaxFrameIntervalMs: {}", streamFailedRetry, maxStartStreamDelayMs, maxFrameIntervalMs);
        if(streamFailedRetry > 0) {
            enableStreamRecovery(streamFailedRetry, maxStartStreamDelayMs, maxFrameIntervalMs);
        }
    }
    else {
        LOG_DEBUG(" No recovery config found for sensor: {}", utils::obSensorToStr(sensorType_));
    }
}

void SensorBase::disableStreamRecovery() {
    {
        std::lock_guard<std::mutex> lock(streamStateMutex_);
        recoveryEnabled_ = false;
    }
    streamStateCv_.notify_all();
    if(streamStateWatcherThread_.joinable()) {
        streamStateWatcherThread_.join();
    }
}

void SensorBase::waitRecoveringFinished() {
    std::unique_lock<std::recursive_mutex> lock(streamRecoverMutex_);
}

void SensorBase::watchStreamState() {
    recoveryCount_ = 0;
    while(recoveryEnabled_) {
        bool isTriggeringMode = false;
        if((streamState_ == STREAM_STATE_STARTING && noStreamTimeoutMs_ > 0) || (streamState_ == STREAM_STATE_STREAMING && streamInterruptTimeoutMs_ > 0)) {
            BEGIN_TRY_EXECUTE(auto configurator =
                                  getOwner()->getComponentT<libobsensor::IDeviceSyncConfigurator>(libobsensor::OB_DEV_COMPONENT_DEVICE_SYNC_CONFIGURATOR);
                              auto oBMultiDeviceSyncConfig = configurator->getSyncConfig();
                              if(oBMultiDeviceSyncConfig.syncMode == OB_MULTI_DEVICE_SYNC_MODE_SOFTWARE_TRIGGERING
                                 || oBMultiDeviceSyncConfig.syncMode == OB_MULTI_DEVICE_SYNC_MODE_HARDWARE_TRIGGERING
                                 || oBMultiDeviceSyncConfig.syncMode == OB_MULTI_DEVICE_SYNC_MODE_GROUP_ACTIONS) {
                                  isTriggeringMode = true;
                                  LOG_DEBUG_INTVL_MS(5000, "{} Curent mode is not supported stream recovery", sensorType_);
                              })
            CATCH_EXCEPTION_AND_EXECUTE({
                std::lock_guard<std::mutex> lk(streamStateMutex_);
                recoveryEnabled_ = false;
            } streamStateCv_.notify_all();)
        }

        if(streamState_ == STREAM_STATE_STOPPED || streamState_ == STREAM_STATE_STOPPING || streamState_ == STREAM_STATE_ERROR) {
            auto                         oldState = streamState_.load();
            std::unique_lock<std::mutex> lock(streamStateMutex_);
            streamStateCv_.wait(lock, [&]() { return streamState_ != oldState || !recoveryEnabled_; });
            recoveryCount_ = 0;
        }
        else if(streamState_ == STREAM_STATE_STARTING && noStreamTimeoutMs_ > 0) {
            {
                std::unique_lock<std::mutex> lock(streamStateMutex_);
                streamStateCv_.wait_for(lock, std::chrono::milliseconds(noStreamTimeoutMs_));
                if(streamState_ != STREAM_STATE_STARTING || recoveryEnabled_ == false || isTriggeringMode) {
                    recoveryCount_ = 0;
                    continue;
                }
            }
            if(recoveryCount_ < maxRecoveryCount_) {
                LOG_INFO("Start stream for {} sensor failed, retrying...", utils::obSensorToStr(sensorType_));
                std::unique_lock<std::recursive_mutex> lock(streamRecoverMutex_);
                onRecovering_ = true;
                TRY_EXECUTE(restartStream());
                recoveryCount_++;
                onRecovering_ = false;
                continue;
            }
            updateStreamState(STREAM_STATE_ERROR);
            LOG_ERROR("Failed to start stream for sensor after {} retries", maxRecoveryCount_);
        }
        else if(streamState_ == STREAM_STATE_STREAMING && streamInterruptTimeoutMs_ > 0) {
            {
                std::unique_lock<std::mutex> lock(streamStateMutex_);
                auto                         sts = streamStateCv_.wait_for(lock, std::chrono::milliseconds(streamInterruptTimeoutMs_));
                if(sts != std::cv_status::timeout || streamState_ != STREAM_STATE_STREAMING || recoveryEnabled_ == false || isTriggeringMode) {
                    recoveryCount_ = 0;
                    continue;
                }
            }
            if(recoveryCount_ < maxRecoveryCount_) {
                LOG_INFO("Stream interrupted for {} sensor, retrying...", utils::obSensorToStr(sensorType_));
                std::unique_lock<std::recursive_mutex> lock(streamRecoverMutex_);
                onRecovering_ = true;
                TRY_EXECUTE(restartStream());
                recoveryCount_++;
                onRecovering_ = false;
                continue;
            }
            updateStreamState(STREAM_STATE_ERROR);
            LOG_ERROR("Failed to recover stream for sensor after {} retries", maxRecoveryCount_);
        }
    }
}

void SensorBase::setFrameMetadataParserContainer(std::shared_ptr<IFrameMetadataParserContainer> container) {
    frameMetadataParserContainer_ = container;
}

void SensorBase::setFrameTimestampCalculator(std::shared_ptr<IFrameTimestampCalculator> calculator) {
    frameTimestampCalculator_ = calculator;
}

void SensorBase::setGlobalTimestampCalculator(std::shared_ptr<IFrameTimestampCalculator> calculator) {
    globalTimestampCalculator_ = calculator;
}

void SensorBase::setIntraCameraSyncTimestampAdjuster(std::shared_ptr<IFrameTimestampCalculator> adjuster) {
    intraCameraSyncTimestampAdjuster_ = adjuster;
}

void SensorBase::setFrameRecordingCallback(FrameCallback callback) {
    std::lock_guard<std::mutex> lock(frameRecordingCallbackMutex_);
    frameRecordingCallback_ = std::move(callback);
}

uint64_t SensorBase::getAndResetDroppedFrameStatus() {
    uint64_t status = droppedFrameStatus_.exchange(0, std::memory_order_acq_rel);
    if(backend_) {
        status |= backend_->getPortStatus();
    }
    return status;
}

void SensorBase::setFrameProcessor(std::shared_ptr<FrameProcessor> frameProcessor) {
    if(isStreamActivated()) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Can not update frame processor while streaming");
    }
    frameProcessor_ = frameProcessor;
    frameProcessor_->setCallback([this](std::shared_ptr<Frame> frame) {
        LOG_FREQ_CALC(DEBUG, 5000, "{} frameProcessor_ callback frameRate={freq}fps", sensorType_);
        if(frameCallback_) {
            frameCallback_(frame);
        }

        LOG_FREQ_CALC(INFO, 5000, "{} Streaming... frameRate={freq}fps", sensorType_);
    });
}

void SensorBase::enableTimestampAnomalyDetection(bool enable) {
    if(enable) {
        if(owner_->isPlaybackDevice()) {
            LOG_WARN("Sensor {}: the current device is a playback device and does not support timestamp anomaly detection", sensorType_);
            return;
        }
        if(!timestampAnomalyDetector_) {
            TRY_EXECUTE({ timestampAnomalyDetector_ = std::make_shared<TimestampAnomalyDetector>(owner_); });
        }
    }
    else {
        timestampAnomalyDetector_.reset();
    }
}

void SensorBase::outputFrame(std::shared_ptr<Frame> frame) {
    if(deviceActivityRecorder_) {
        // update device activity
        deviceActivityRecorder_->touch(DeviceActivity::Stream);
    }

    if(streamState_ != STREAM_STATE_STREAMING && streamState_ != STREAM_STATE_STARTING) {
        return;
    }

    if(activatedStreamProfile_) {
        frame->setStreamProfile(activatedStreamProfile_);
    }
    frame->setDeviceInfo(owner_->getInfo());
    if(frameMetadataParserContainer_) {
        TRY_EXECUTE(frame->registerMetadataParsers(frameMetadataParserContainer_));
        if(prefetchTimestampMetadata_) {
            // Resolve stateful timestamp parsers before later frames can advance their rollover base.
            // Frame caches these values for timestamp calculation and delayed application reads.
            for(auto type: { OB_FRAME_METADATA_TYPE_TIMESTAMP, OB_FRAME_METADATA_TYPE_SENSOR_TIMESTAMP }) {
                TRY_EXECUTE({
                    if(frame->hasMetadata(type)) {
                        frame->cacheTimestampMetadata(type);
                    }
                });
            }
        }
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
        BEGIN_TRY_EXECUTE({ timestampAnomalyDetector_->calculate(frame); })
        CATCH_EXCEPTION_AND_EXECUTE({
            LOG_ERROR("Timestamp anomaly detected, frame: {}, sensor: {}", frame->getTimeStampUsec(), utils::obSensorToStr(sensorType_));
            droppedFrameStatus_.fetch_or(OB_SDK_STATUS_FRAME_DROP_TIMESTAMP, std::memory_order_relaxed);
            return;
        });
    }

    FrameCallback recordingCallback;
    {
        std::lock_guard<std::mutex> lock(frameRecordingCallbackMutex_);
        recordingCallback = frameRecordingCallback_;
    }

    if(recordingCallback) {
        recordingCallback(frame);
    }

    if(frameProcessor_) {
        frameProcessor_->pushFrame(frame);
    }
    else {
        if(frameCallback_) {
            frameCallback_(frame);
        }
        LOG_FREQ_CALC(INFO, 5000, "{} Streaming... frameRate={freq}fps", sensorType_);
    }
}

void SensorBase::validateDeviceState(const std::shared_ptr<const StreamProfile> &profile) {
    auto device = getOwner();

    if(!device->hasWriteAccess()) {
        std::ostringstream oss;
        oss << "The current access mode is " << device->getAccessMode() << " and does not allow write operations";
        THROW_ACCESS_DENIED_EXCEPTION(oss.str());
    }

    // check if device firmware upgrade is in progress
    if(device->isFirmwareUpdating()) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Device firmware is currently upgrading, stream cannot be started now!");
    }

    // check device error state
    auto errorState = device->getDeviceErrorState();
    if(errorState != 0) {
        uint64_t flag = 0;

        // add flag to be checked
        auto streamType = profile->getType();
        switch(streamType) {
        case OB_STREAM_COLOR:
        case OB_STREAM_COLOR_LEFT:
        case OB_STREAM_COLOR_RIGHT:
            flag |= DEVICE_ERROR_RGB_SENSOR;
            break;
        case OB_STREAM_ACCEL:
        case OB_STREAM_GYRO:
            flag |= DEVICE_ERROR_IMU_SENSOR;
            break;
        case OB_STREAM_DEPTH:
        case OB_STREAM_IR:
        case OB_STREAM_IR_LEFT:
        case OB_STREAM_IR_RIGHT: {
            // Skip device error state if the depth work mode is Factory Calibration
            auto depthWorkModeManager = device->getComponentT<IDepthWorkModeManager>(OB_DEV_COMPONENT_DEPTH_WORK_MODE_MANAGER, false);
            if(depthWorkModeManager) {
                auto        currentDepthMode = depthWorkModeManager->getCurrentDepthWorkMode();
                const char *factoryMode      = "Factory Calib";
                if(strncmp(currentDepthMode.mode.name, factoryMode, strlen(factoryMode) + 1) == 0) {
                    // Factory Calibration mode
                    flag = 0;
                    break;
                }
            }
            flag |= DEVICE_ERROR_IRL_SENSOR | DEVICE_ERROR_IRR_SENSOR | DEVICE_ERROR_CFG_PARAM;
        } break;
        default:
            break;
        }

        if((errorState & flag) != 0) {
            THROW_UNSUPPORTED_OPERATION_EXCEPTION(utils::string::to_string() << "Unexpected device state: " << errorState
                                                                             << ". Please update your camera firmware before streaming data.");
        }
    }
}

}  // namespace libobsensor
