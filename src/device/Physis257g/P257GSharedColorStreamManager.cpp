// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GSharedColorStreamManager.hpp"

#include "IDevice.hpp"
#include "exception/ObException.hpp"
#include "frame/Frame.hpp"
#include "frame/FrameFactory.hpp"
#include "P257GMetadataModifier.hpp"
#include "P257GStereoAlgorithmManager.hpp"
#include "P257GVirtualProfileRegistry.hpp"
#include "logger/Logger.hpp"
#include "logger/LoggerInterval.hpp"
#include "stream/StreamProfile.hpp"
#include "utils/PublicTypeHelper.hpp"

#include <utility>
#include <vector>

namespace libobsensor {

namespace {

std::shared_ptr<const StreamProfile> cloneProfileWithStreamType(const std::shared_ptr<const StreamProfile> &profile, OBStreamType streamType) {
    if(!profile) {
        return nullptr;
    }

    auto cloned = profile->clone();
    cloned->setType(streamType);
    return cloned;
}

std::shared_ptr<Frame> retagFrameForRequestedStream(const std::shared_ptr<Frame> &frame, const std::shared_ptr<const StreamProfile> &requestedProfile) {
    if(!requestedProfile) {
        return frame;
    }

    auto sourceVideo = std::dynamic_pointer_cast<VideoFrame>(frame);
    if(!sourceVideo) {
        return frame;
    }

    auto targetFrameType = utils::mapStreamTypeToFrameType(requestedProfile->getType());
    if(targetFrameType == OB_FRAME_UNKNOWN) {
        return frame;
    }

    auto taggedFrame = FrameFactory::createVideoFrameFromUserBuffer(targetFrameType, sourceVideo->getFormat(), sourceVideo->getWidth(),
                                                                    sourceVideo->getHeight(), sourceVideo->getStride(),
                                                                    const_cast<uint8_t *>(sourceVideo->getData()), sourceVideo->getDataSize(), [frame]() {});
    // Each consumer's profile owns its calibration. Reusing the backend frame
    // profile here would overwrite the calibration bound for the requested stream.
    taggedFrame->setStreamProfile(requestedProfile);
    taggedFrame->copyInfoFromOther(frame);
    return taggedFrame;
}

}  // namespace

P257GSharedColorStreamManager::P257GSharedColorStreamManager(IDevice *owner, const std::string &sideName, const std::shared_ptr<IVideoStreamPort> &backend,
                                                             bool rectifiedOutputConfigured)
    : owner_(owner), sideName_(sideName), backend_(backend), rectifiedOutputConfigured_(rectifiedOutputConfigured) {
    if(!backend_) {
        THROW_INVALID_PARAM_EXCEPTION("Shared color stream backend is null");
    }
}

P257GSharedColorStreamManager::~P257GSharedColorStreamManager() noexcept {
    std::shared_ptr<const StreamProfile> profileToStop;
    {
        std::lock_guard<std::mutex> lk(stateMutex_);
        consumerContexts_.clear();
        if(backendState_ == BackendState::RUNNING && activeBackendProfile_) {
            profileToStop = activeBackendProfile_;
            backendState_ = BackendState::IDLE;
            activeBackendProfile_.reset();
        }
    }

    if(profileToStop) {
        TRY_EXECUTE({ backend_->stopStream(profileToStop); });
    }
}

IDevice *P257GSharedColorStreamManager::getOwner() const {
    return owner_;
}

std::shared_ptr<const SourcePortInfo> P257GSharedColorStreamManager::getSourcePortInfo() const {
    return backend_->getSourcePortInfo();
}

StreamProfileList P257GSharedColorStreamManager::getStreamProfileList() {
    return P257GVirtualProfileRegistry::buildExposedProfiles(backend_->getStreamProfileList());
}

std::shared_ptr<const StreamProfile> P257GSharedColorStreamManager::getActiveBackendProfile() {
    std::lock_guard<std::mutex> lk(stateMutex_);
    return activeBackendProfile_;
}

uint64_t P257GSharedColorStreamManager::createConsumerId() {
    return nextConsumerId_.fetch_add(1);
}

P257GSharedColorStreamManager::VideoProfileKey P257GSharedColorStreamManager::makeProfileKey(const std::shared_ptr<const StreamProfile> &profile) {
    auto vsp = profile->as<VideoStreamProfile>();

    VideoProfileKey k;
    k.width  = vsp->getWidth();
    k.height = vsp->getHeight();
    k.fps    = vsp->getFps();
    k.format = vsp->getFormat();
    return k;
}

bool P257GSharedColorStreamManager::areProfilesCompatible(const VideoProfileKey &a, const VideoProfileKey &b) {
    return a.width == b.width && a.height == b.height && a.fps == b.fps && a.format == b.format;
}

void P257GSharedColorStreamManager::acquire(uint64_t consumerId, std::shared_ptr<const StreamProfile> profile, MutableFrameCallback callback,
                                            bool rawFrameOnly) {
    if(!callback) {
        THROW_INVALID_PARAM_EXCEPTION("Color stream callback is null");
    }

    auto physicalProfiles = backend_->getStreamProfileList();

    std::shared_ptr<const StreamProfile> sourceProfile;
    P257GVirtualProfileMapping           virtualMapping;
    if(!P257GVirtualProfileRegistry::resolveSourceProfile(physicalProfiles, profile, sourceProfile, &virtualMapping)) {
        THROW_INVALID_PARAM_EXCEPTION("Color stream profile is not supported by virtual profile registry");
    }

    const bool isVirtual = virtualMapping.isVirtual;
    if(isVirtual && !rawFrameOnly && !rectifiedOutputActive_.load()) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Derived color requires an active stereo algorithm session");
    }

    if(!rawFrameOnly) {
        try {
            const auto stereoManager      = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
            const auto sourceVideoProfile = sourceProfile->as<VideoStreamProfile>();
            if(!stereoManager->prepareForProfile(sourceVideoProfile->getWidth(), sourceVideoProfile->getHeight(), profile)) {
                if(isVirtual) {
                    THROW_IO_EXCEPTION("Failed to prepare virtual color profile calibration");
                }
                LOG_WARN("Color profile calibration is unavailable");
            }
        }
        catch(const std::exception &e) {
            if(isVirtual) {
                throw;
            }
            LOG_WARN("Failed to prepare color profile calibration: {}", e.what());
        }
    }

    auto                                 requestKey = makeProfileKey(sourceProfile);
    std::shared_ptr<const StreamProfile> profileToStart;
    ConsumerContext                      context;
    context.requestedProfile = profile;
    context.callback         = std::move(callback);
    context.isVirtual        = isVirtual;
    context.rawFrameOnly     = rawFrameOnly;

    {
        std::unique_lock<std::mutex> lk(stateMutex_);

        while(backendState_ == BackendState::STARTING || backendState_ == BackendState::STOPPING) {
            stateCv_.wait(lk);
        }

        auto existed = consumerContexts_.find(consumerId);
        if(existed != consumerContexts_.end()) {
            THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Color stream consumer already started");
        }

        if(backendState_ == BackendState::RUNNING) {
            if(!areProfilesCompatible(activeProfileKey_, requestKey)) {
                THROW_UNSUPPORTED_OPERATION_EXCEPTION(sideName_ + " color stream profile conflicts with active stream");
            }
            consumerContexts_[consumerId] = context;
            LOG_DEBUG("Reusing {} color source: requested={}, source={}", sideName_, profile, activeBackendProfile_);
            return;
        }

        backendState_                 = BackendState::STARTING;
        activeBackendProfile_         = sourceProfile;
        activeProfileKey_             = requestKey;
        consumerContexts_[consumerId] = context;
        profileToStart                = sourceProfile;
    }

    try {
        backend_->startStream(profileToStart, [this](std::shared_ptr<Frame> frame) { dispatchFrame(frame); });
        LOG_DEBUG("Started {} color source: requested={}, source={}", sideName_, profile, profileToStart);

        std::lock_guard<std::mutex> lk(stateMutex_);
        backendState_ = BackendState::RUNNING;
        stateCv_.notify_all();
    }
    catch(...) {
        {
            std::lock_guard<std::mutex> lk(stateMutex_);
            consumerContexts_.erase(consumerId);
            activeBackendProfile_.reset();
            activeProfileKey_ = VideoProfileKey{};
            backendState_     = BackendState::IDLE;
            stateCv_.notify_all();
        }
        throw;
    }
}

void P257GSharedColorStreamManager::release(uint64_t consumerId) {
    std::shared_ptr<const StreamProfile> profileToStop;

    {
        std::unique_lock<std::mutex> lk(stateMutex_);

        while(backendState_ == BackendState::STARTING || backendState_ == BackendState::STOPPING) {
            stateCv_.wait(lk);
        }

        auto iter = consumerContexts_.find(consumerId);
        if(iter == consumerContexts_.end()) {
            THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Color stream consumer has not been started");
        }

        consumerContexts_.erase(iter);
        if(!consumerContexts_.empty()) {
            return;
        }

        if(backendState_ == BackendState::RUNNING && activeBackendProfile_) {
            profileToStop = activeBackendProfile_;
            backendState_ = BackendState::STOPPING;
        }
        else {
            activeBackendProfile_.reset();
            activeProfileKey_ = VideoProfileKey{};
            backendState_     = BackendState::IDLE;
            stateCv_.notify_all();
            return;
        }
    }

    try {
        backend_->stopStream(profileToStop);
    }
    catch(...) {
        LOG_WARN("Failed to stop {} color source", sideName_);
    }

    {
        std::lock_guard<std::mutex> lk(stateMutex_);
        activeBackendProfile_.reset();
        activeProfileKey_ = VideoProfileKey{};
        backendState_     = BackendState::IDLE;
        stateCv_.notify_all();
    }
}

void P257GSharedColorStreamManager::setRectifiedOutputActive(bool active) {
    rectifiedOutputActive_ = active;
}

bool P257GSharedColorStreamManager::isRectifiedOutputConfigured() const {
    return rectifiedOutputConfigured_;
}

void P257GSharedColorStreamManager::dispatchFrame(std::shared_ptr<Frame> frame) {
    P257GRawColorMetadataModifier(owner_).modify(frame);

    std::vector<ConsumerContext> consumers;
    {
        std::lock_guard<std::mutex> lk(stateMutex_);
        consumers.reserve(consumerContexts_.size());
        for(const auto &it: consumerContexts_) {
            consumers.push_back(it.second);
        }
    }

    const bool algorithmOutputActive = rectifiedOutputActive_.load();
    for(auto &consumer: consumers) {
        if(algorithmOutputActive && !consumer.rawFrameOnly && (rectifiedOutputConfigured_ || consumer.isVirtual)) {
            continue;
        }

        try {
            consumer.callback(retagFrameForRequestedStream(frame, consumer.requestedProfile));
        }
        catch(...) {
            LOG_WARN_INTVL("{} color callback failed", sideName_);
        }
    }
}

void P257GSharedColorStreamManager::dispatchRectifiedFrame(std::shared_ptr<Frame> frame) {
    if(!rectifiedOutputActive_.load() || !frame) {
        return;
    }

    std::vector<ConsumerContext> consumers;
    {
        std::lock_guard<std::mutex> lk(stateMutex_);
        consumers.reserve(consumerContexts_.size());
        for(const auto &it: consumerContexts_) {
            if(!it.second.rawFrameOnly && (rectifiedOutputConfigured_ || it.second.isVirtual)) {
                consumers.push_back(it.second);
            }
        }
    }

    for(auto &consumer: consumers) {
        try {
            auto video          = frame->as<VideoFrame>();
            auto requestedVideo = consumer.requestedProfile->as<VideoStreamProfile>();
            if(video->getWidth() != requestedVideo->getWidth() || video->getHeight() != requestedVideo->getHeight()) {
                LOG_WARN_INTVL("{} color output does not match requested profile: {}x{}", sideName_, video->getWidth(), video->getHeight());
                continue;
            }

            consumer.callback(retagFrameForRequestedStream(frame, consumer.requestedProfile));
        }
        catch(...) {
            LOG_WARN_INTVL("{} rectified color callback failed", sideName_);
        }
    }
}

P257GSharedColorStreamPort::P257GSharedColorStreamPort(const std::shared_ptr<P257GSharedColorStreamManager> &manager, OBStreamType streamType,
                                                       bool rawFrameOnlyConsumer, UserStreamCallback onUserStart, UserStreamCallback onUserStop)
    : manager_(manager),
      streamType_(streamType),
      rawFrameOnlyConsumer_(rawFrameOnlyConsumer),
      onUserStart_(std::move(onUserStart)),
      onUserStop_(std::move(onUserStop)) {
    if(!manager_) {
        THROW_INVALID_PARAM_EXCEPTION("Shared color stream manager is null");
    }
    consumerId_ = manager_->createConsumerId();
}

P257GSharedColorStreamPort::~P257GSharedColorStreamPort() noexcept {
    TRY_EXECUTE({ stopAllStream(); });
}

std::shared_ptr<const SourcePortInfo> P257GSharedColorStreamPort::getSourcePortInfo() const {
    return manager_->getSourcePortInfo();
}

StreamProfileList P257GSharedColorStreamPort::getStreamProfileList() {
    auto profiles = manager_->getStreamProfileList();
    for(auto &sp: profiles) {
        sp = cloneProfileWithStreamType(sp, streamType_);
    }
    return profiles;
}

std::shared_ptr<const StreamProfile> P257GSharedColorStreamPort::getActiveBackendProfile() {
    return manager_->getActiveBackendProfile();
}

void P257GSharedColorStreamPort::startStream(std::shared_ptr<const StreamProfile> profile, MutableFrameCallback callback) {
    std::lock_guard<std::mutex> lk(localMutex_);
    if(activeProfile_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Shared color port already started");
    }

    P257GVirtualProfileMapping mapping;

    const auto videoProfile     = profile->as<VideoStreamProfile>();
    const bool isVirtualProfile = P257GVirtualProfileRegistry::tryGetVirtualProfileMapping(videoProfile->getWidth(), videoProfile->getHeight(), mapping);
    const bool rectifiedOutput  = !rawFrameOnlyConsumer_ && (manager_->isRectifiedOutputConfigured() || isVirtualProfile);
    if(rectifiedOutput && onUserStart_) {
        onUserStart_(profile);
    }

    std::shared_ptr<const StreamProfile> normalizedProfile;
    try {
        normalizedProfile = profile->getType() == streamType_ ? profile : cloneProfileWithStreamType(profile, streamType_);
        manager_->acquire(consumerId_, normalizedProfile, callback, rawFrameOnlyConsumer_);
    }
    catch(...) {
        if(rectifiedOutput && onUserStop_) {
            TRY_EXECUTE({ onUserStop_(profile); });
        }
        throw;
    }

    activeProfile_       = normalizedProfile;
    usesRectifiedOutput_ = rectifiedOutput;
}

void P257GSharedColorStreamPort::stopStream(std::shared_ptr<const StreamProfile> profile) {
    (void)profile;
    std::lock_guard<std::mutex> lk(localMutex_);
    if(!activeProfile_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Shared color port has not been started");
    }

    manager_->release(consumerId_);
    if(usesRectifiedOutput_ && onUserStop_) {
        onUserStop_(activeProfile_);
    }

    activeProfile_.reset();
    usesRectifiedOutput_ = false;
}

void P257GSharedColorStreamPort::stopAllStream() {
    std::lock_guard<std::mutex> lk(localMutex_);
    if(!activeProfile_) {
        return;
    }

    TRY_EXECUTE({ manager_->release(consumerId_); });
    if(usesRectifiedOutput_ && onUserStop_) {
        TRY_EXECUTE({ onUserStop_(activeProfile_); });
    }

    activeProfile_.reset();
    usesRectifiedOutput_ = false;
}

void P257GSharedColorStreamPort::setRectifiedOutputActive(bool active) {
    manager_->setRectifiedOutputActive(active);
}

void P257GSharedColorStreamPort::dispatchRectifiedFrame(std::shared_ptr<Frame> frame) {
    manager_->dispatchRectifiedFrame(frame);
}

}  // namespace libobsensor
