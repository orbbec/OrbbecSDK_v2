// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GDepthStreamer.hpp"
#include "P257GVirtualProfileRegistry.hpp"
#include "P257GStereoAlgorithmManager.hpp"
#include "P257GMetadataModifier.hpp"
#include "P257GSharedColorStreamManager.hpp"
#include "IDevice.hpp"
#include "frame/Frame.hpp"
#include "stream/StreamProfile.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "logger/LoggerInterval.hpp"
#include "exception/ObException.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

#ifdef _WIN32
#undef min
#undef max
#endif

namespace libobsensor {

namespace {

constexpr size_t kMaxFrameQueueSize = 5;

using CallbackList = std::vector<std::pair<std::shared_ptr<const StreamProfile>, MutableFrameCallback>>;

struct StereoSourceSelection {
    std::shared_ptr<const StreamProfile> leftProfile;
    std::shared_ptr<const StreamProfile> rightProfile;
    uint32_t                             sourceWidth  = 0;
    uint32_t                             sourceHeight = 0;
    uint32_t                             sourceFps    = 0;
};

bool findStereoColorPair(const StreamProfileList &leftProfiles, const StreamProfileList &rightProfiles, uint32_t targetWidth, uint32_t targetHeight,
                         uint32_t targetFps, const std::shared_ptr<const StreamProfile> &lockedLeftProfile,
                         const std::shared_ptr<const StreamProfile> &lockedRightProfile, std::shared_ptr<const StreamProfile> &leftProfile,
                         std::shared_ptr<const StreamProfile> &rightProfile) {
    // Only YUYV profiles can feed stereo depth and confidence.
    const auto matches = [&](const std::shared_ptr<const StreamProfile> &profile) {
        const auto video = profile->as<VideoStreamProfile>();
        return video->getFormat() == OB_FORMAT_YUYV && video->getWidth() == targetWidth && video->getHeight() == targetHeight
               && video->getFps() == targetFps;
    };

    const auto selectProfile = [&](const StreamProfileList                    &profiles,
                                   const std::shared_ptr<const StreamProfile> &lockedProfile) -> std::shared_ptr<const StreamProfile> {
        if(lockedProfile) {
            return matches(lockedProfile) ? lockedProfile : nullptr;
        }

        const auto match = std::find_if(profiles.begin(), profiles.end(), matches);
        return match != profiles.end() ? *match : nullptr;
    };

    const auto left = selectProfile(leftProfiles, lockedLeftProfile);
    if(!left) {
        return false;
    }

    const auto right = selectProfile(rightProfiles, lockedRightProfile);
    if(!right) {
        return false;
    }

    leftProfile  = left;
    rightProfile = right;
    return true;
}

std::shared_ptr<const StreamProfile> getActiveSharedColorBackendProfile(const std::shared_ptr<IVideoStreamPort> &backend) {
    auto sharedPort = std::dynamic_pointer_cast<P257GSharedColorStreamPort>(backend);
    if(!sharedPort) {
        return nullptr;
    }
    return sharedPort->getActiveBackendProfile();
}

void setSharedColorRectifiedOutputActive(const std::shared_ptr<IVideoStreamPort> &backend, bool active) {
    auto sharedPort = std::dynamic_pointer_cast<P257GSharedColorStreamPort>(backend);
    if(!sharedPort) {
        return;
    }
    sharedPort->setRectifiedOutputActive(active);
}

void dispatchSharedColorRectifiedFrame(const std::shared_ptr<IVideoStreamPort> &backend, std::shared_ptr<Frame> frame) {
    auto sharedPort = std::dynamic_pointer_cast<P257GSharedColorStreamPort>(backend);
    if(!sharedPort) {
        return;
    }
    sharedPort->dispatchRectifiedFrame(std::move(frame));
}

bool selectStereoSourcePair(const StreamProfileList &leftProfiles, const StreamProfileList &rightProfiles, const VideoStreamProfile &requestVideo,
                            const std::shared_ptr<const StreamProfile> &lockedLeftProfile, const std::shared_ptr<const StreamProfile> &lockedRightProfile,
                            StereoSourceSelection &selection) {
    const auto requestFps   = requestVideo.getFps();
    auto       sourceWidth  = requestVideo.getWidth();
    auto       sourceHeight = requestVideo.getHeight();
    auto       sourceFps    = requestFps;

    P257GVirtualProfileMapping mapping;
    if(P257GVirtualProfileRegistry::tryGetVirtualProfileMapping(sourceWidth, sourceHeight, mapping)) {
        sourceWidth  = mapping.sourceWidth;
        sourceHeight = mapping.sourceHeight;
    }

    if(lockedLeftProfile || lockedRightProfile) {
        auto lockedProfile = lockedLeftProfile ? lockedLeftProfile : lockedRightProfile;
        auto lockedVideo   = lockedProfile->as<VideoStreamProfile>();
        if(lockedVideo->getWidth() != sourceWidth || lockedVideo->getHeight() != sourceHeight) {
            return false;
        }
        sourceFps = lockedVideo->getFps();
    }

    std::shared_ptr<const StreamProfile> leftProfile;
    std::shared_ptr<const StreamProfile> rightProfile;
    if(sourceFps != requestFps
       || !findStereoColorPair(leftProfiles, rightProfiles, sourceWidth, sourceHeight, sourceFps, lockedLeftProfile, lockedRightProfile, leftProfile,
                               rightProfile)) {
        return false;
    }

    selection.leftProfile  = leftProfile;
    selection.rightProfile = rightProfile;
    selection.sourceWidth  = sourceWidth;
    selection.sourceHeight = sourceHeight;
    selection.sourceFps    = sourceFps;
    return true;
}

CallbackList snapshotCallbacks(const std::map<std::shared_ptr<const StreamProfile>, MutableFrameCallback> &callbacks) {
    CallbackList result;
    result.reserve(callbacks.size());
    for(const auto &entry: callbacks) {
        result.push_back(entry);
    }
    return result;
}

}  // namespace

P257GDepthStreamer::P257GDepthStreamer(IDevice *owner, const std::shared_ptr<IVideoStreamPort> &leftColorBackend,
                                       const std::shared_ptr<IVideoStreamPort> &rightColorBackend)
    : owner_(owner), leftColorBackend_(leftColorBackend), rightColorBackend_(rightColorBackend) {

    // Get stream profile lists from backends
    leftColorStreamProfileList_  = leftColorBackend_->getStreamProfileList();
    rightColorStreamProfileList_ = rightColorBackend_->getStreamProfileList();

    validateStereoSourceProfiles();
    buildStreamProfileLists();
}

P257GDepthStreamer::~P257GDepthStreamer() noexcept {
    rectifiedColorConsumerCount_ = 0;
    TRY_EXECUTE(stopAllStream());
    running_ = false;
}
IDevice *P257GDepthStreamer::getOwner() const {
    return owner_;
}

std::shared_ptr<const SourcePortInfo> P257GDepthStreamer::getSourcePortInfo() const {
    return leftColorBackend_->getSourcePortInfo();
}

void P257GDepthStreamer::validateStereoSourceProfiles() const {
    using ProfileKey = std::tuple<uint32_t, uint32_t, uint32_t>;

    std::set<ProfileKey> leftKeys;
    std::set<ProfileKey> rightKeys;

    auto collectKeys = [](const StreamProfileList &profiles, std::set<ProfileKey> &keys) {
        for(const auto &profile: profiles) {
            const auto video = profile->as<VideoStreamProfile>();
            if(video->getFormat() != OB_FORMAT_YUYV) {
                // Non-YUYV formats (e.g. RW10) are exposed as pure left/right color streams only;
                // they do not participate in stereo depth/confidence computation, so skip them here.
                continue;
            }

            keys.emplace(video->getWidth(), video->getHeight(), video->getFps());
        }
    };

    collectKeys(leftColorStreamProfileList_, leftKeys);
    collectKeys(rightColorStreamProfileList_, rightKeys);

    if(leftKeys != rightKeys) {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION("Left and right YUYV profile lists must match for depth and confidence.");
    }
}

void P257GDepthStreamer::buildStreamProfileLists() {
    depthStreamProfileList_.clear();
    confidenceStreamProfileList_.clear();

    auto exposedColorProfiles = P257GVirtualProfileRegistry::buildExposedProfiles(leftColorStreamProfileList_);
    std::set<std::tuple<int, int, uint32_t, uint32_t, uint32_t>> existingKeys;

    for(const auto &profile: exposedColorProfiles) {
        const auto sp = profile->as<VideoStreamProfile>();

        // Only YUYV color sources feed the stereo depth/confidence pipeline. Non-YUYV formats
        // (e.g. RW10) are color-only streams and must not expose depth/confidence profiles.
        if(sp->getFormat() != OB_FORMAT_YUYV) {
            continue;
        }
        auto width  = sp->getWidth();
        auto height = sp->getHeight();
        auto fps    = sp->getFps();

        // Create DEPTH stream profile (Y16 format)
        auto depthKey = std::make_tuple(static_cast<int>(OB_STREAM_DEPTH), static_cast<int>(OB_FORMAT_Y16), width, height, fps);
        if(existingKeys.insert(depthKey).second) {
            auto depthSp = StreamProfileFactory::createVideoStreamProfile(OB_STREAM_DEPTH, OB_FORMAT_Y16, width, height, fps);
            depthStreamProfileList_.push_back(depthSp);
        }

        // Create CONFIDENCE stream profile (Y8 format)
        auto confKey = std::make_tuple(static_cast<int>(OB_STREAM_CONFIDENCE), static_cast<int>(OB_FORMAT_Y8), width, height, fps);
        if(existingKeys.insert(confKey).second) {
            auto confSp = StreamProfileFactory::createVideoStreamProfile(OB_STREAM_CONFIDENCE, OB_FORMAT_Y8, width, height, fps);
            confidenceStreamProfileList_.push_back(confSp);
        }
    }
}

void P257GDepthStreamer::clearFrameQueuesNoLock() {
    leftFrameQueue_.clear();
    rightFrameQueue_.clear();
}

StreamProfileList P257GDepthStreamer::getStreamProfileList() {
    return depthStreamProfileList_;
}

StreamProfileList P257GDepthStreamer::getConfidenceStreamProfileList() const {
    return confidenceStreamProfileList_;
}

bool P257GDepthStreamer::isRunning() const {
    return running_;
}

void P257GDepthStreamer::acquireRectifiedColorOutput(std::shared_ptr<const StreamProfile> profile) {
    std::unique_lock<std::mutex> streamLock(streamMutex_);
    if(!profile || !profile->is<VideoStreamProfile>()) {
        THROW_INVALID_PARAM_EXCEPTION("Rectified color output requires a video profile");
    }
    const auto requestedVideo = profile->as<VideoStreamProfile>();

    if(running_) {
        StereoSourceSelection selection;
        if(!selectStereoSourcePair(leftColorStreamProfileList_, rightColorStreamProfileList_, *requestedVideo,
                                   getActiveSharedColorBackendProfile(leftColorBackend_), getActiveSharedColorBackendProfile(rightColorBackend_), selection)) {
            THROW_INVALID_PARAM_EXCEPTION("Rectified color profile is incompatible with the active stereo session.");
        }

        auto stereoAlgorithmManager = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
        if(!stereoAlgorithmManager->prepareForProfile(selection.sourceWidth, selection.sourceHeight, profile)) {
            THROW_IO_EXCEPTION("Stereo algorithm preparation failed");
        }
        if(requestedVideo->getFps() != targetOutputFps_) {
            THROW_INVALID_PARAM_EXCEPTION("Stereo output frame rates must match.");
        }

        stereoAlgorithmManager->setColorOutputEnabled(true);
        ++rectifiedColorConsumerCount_;
        return;
    }

    StereoSourceSelection selection;
    const auto            lockedLeftProfile  = getActiveSharedColorBackendProfile(leftColorBackend_);
    const auto            lockedRightProfile = getActiveSharedColorBackendProfile(rightColorBackend_);
    if(!selectStereoSourcePair(leftColorStreamProfileList_, rightColorStreamProfileList_, *requestedVideo, lockedLeftProfile, lockedRightProfile, selection)) {
        THROW_INVALID_PARAM_EXCEPTION("No compatible color source for rectified RGB.");
    }

    try {
        auto stereoAlgorithmManager = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER, false);
        if(!stereoAlgorithmManager || !stereoAlgorithmManager->prepareForProfile(selection.sourceWidth, selection.sourceHeight, profile)) {
            THROW_IO_EXCEPTION("Stereo algorithm unavailable for rectified RGB.");
        }

        {
            std::lock_guard<std::mutex> lock(frameQueueMutex_);
            clearFrameQueuesNoLock();
        }

        {
            std::lock_guard<std::mutex> lock(paramMutex_);
            activeSourceWidth_  = selection.sourceWidth;
            activeSourceHeight_ = selection.sourceHeight;
            targetOutputFps_    = selection.sourceFps;
        }

        stereoAlgorithmManager->setColorOutputEnabled(true);
        stereoAlgorithmManager->setDepthOutputEnabled(false);
        startStereoProcessingThread();

        running_ = true;
        setSharedColorRectifiedOutputActive(leftColorBackend_, true);
        setSharedColorRectifiedOutputActive(rightColorBackend_, true);

        leftColorBackend_->startStream(selection.leftProfile, [this](std::shared_ptr<Frame> frame) { onLeftColorFrame(frame); });
        rightColorBackend_->startStream(selection.rightProfile, [this](std::shared_ptr<Frame> frame) { onRightColorFrame(frame); });

        rectifiedColorOwnsBackends_ = true;
        ++rectifiedColorConsumerCount_;
        LOG_DEBUG("Rectified color session started: requested={}, left={}, right={}", profile, selection.leftProfile, selection.rightProfile);
    }
    catch(...) {
        TRY_EXECUTE(owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER)->setColorOutputEnabled(false));
        running_ = false;

        setSharedColorRectifiedOutputActive(leftColorBackend_, false);
        setSharedColorRectifiedOutputActive(rightColorBackend_, false);

        TRY_EXECUTE(leftColorBackend_->stopAllStream());
        TRY_EXECUTE(rightColorBackend_->stopAllStream());
        TRY_EXECUTE(stopStereoProcessingThread());

        rectifiedColorOwnsBackends_ = false;
        throw;
    }
}

void P257GDepthStreamer::releaseRectifiedColorOutput() {
    std::unique_lock<std::mutex> streamLock(streamMutex_);
    if(rectifiedColorConsumerCount_ == 0) {
        return;
    }
    --rectifiedColorConsumerCount_;
    if(rectifiedColorConsumerCount_ == 0) {
        owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER)->setColorOutputEnabled(false);
    }
    if(rectifiedColorConsumerCount_ != 0 || !rectifiedColorOwnsBackends_) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(cbMtx_);
        if(!depthCallbacks_.empty() || !confidenceCallbacks_.empty()) {
            rectifiedColorOwnsBackends_ = false;
            return;
        }
    }

    running_ = false;
    setSharedColorRectifiedOutputActive(leftColorBackend_, false);
    setSharedColorRectifiedOutputActive(rightColorBackend_, false);
    stopStereoProcessingThread();
    TRY_EXECUTE(leftColorBackend_->stopAllStream());
    TRY_EXECUTE(rightColorBackend_->stopAllStream());
    {
        std::lock_guard<std::mutex> lock(frameQueueMutex_);
        clearFrameQueuesNoLock();
    }
    rectifiedColorOwnsBackends_ = false;
}

void P257GDepthStreamer::startStream(std::shared_ptr<const StreamProfile> sp, MutableFrameCallback callback) {
    std::unique_lock<std::mutex> streamLock(streamMutex_);

    if(!callback) {
        THROW_INVALID_PARAM_EXCEPTION("Stream callback is null.");
    }

    const auto videoSp = std::dynamic_pointer_cast<const VideoStreamProfile>(sp);
    if(!videoSp || (videoSp->getType() != OB_STREAM_DEPTH && videoSp->getType() != OB_STREAM_CONFIDENCE)) {
        THROW_INVALID_PARAM_EXCEPTION("Unsupported stream type for stereo depth.");
    }

    auto &callbacks = videoSp->getType() == OB_STREAM_DEPTH ? depthCallbacks_ : confidenceCallbacks_;

    {
        std::lock_guard<std::mutex> lock(cbMtx_);

        const auto hasDifferentGeometry = [&](const std::pair<const std::shared_ptr<const StreamProfile>, MutableFrameCallback> &entry) {
            const auto profile = entry.first->as<VideoStreamProfile>();
            return profile->getWidth() != videoSp->getWidth() || profile->getHeight() != videoSp->getHeight() || profile->getFps() != videoSp->getFps();
        };
        if(std::any_of(depthCallbacks_.begin(), depthCallbacks_.end(), hasDifferentGeometry)
           || std::any_of(confidenceCallbacks_.begin(), confidenceCallbacks_.end(), hasDifferentGeometry)) {
            THROW_INVALID_PARAM_EXCEPTION("Requested depth/confidence profile must match the active resolution and frame rate.");
        }

        callbacks[sp] = callback;
    }

    if(running_) {
        StereoSourceSelection sourceSelection;
        try {
            const auto lockedLeftProfile  = getActiveSharedColorBackendProfile(leftColorBackend_);
            const auto lockedRightProfile = getActiveSharedColorBackendProfile(rightColorBackend_);
            if(!selectStereoSourcePair(leftColorStreamProfileList_, rightColorStreamProfileList_, *videoSp, lockedLeftProfile, lockedRightProfile,
                                       sourceSelection)) {
                THROW_INVALID_PARAM_EXCEPTION("Depth/confidence profile is incompatible with rectified color.");
            }

            auto stereoAlgorithmManager = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
            if(!stereoAlgorithmManager->prepareForProfile(sourceSelection.sourceWidth, sourceSelection.sourceHeight, sp)) {
                THROW_IO_EXCEPTION("Stereo algorithm preparation failed");
            }
            if(videoSp->getFps() != targetOutputFps_) {
                THROW_INVALID_PARAM_EXCEPTION("Stereo output frame rates must match.");
            }

            stereoAlgorithmManager->setDepthOutputEnabled(true);
        }
        catch(...) {
            std::lock_guard<std::mutex> lock(cbMtx_);
            callbacks.erase(sp);
            throw;
        }
        {
            std::lock_guard<std::mutex> lock(paramMutex_);
            activeSourceWidth_  = sourceSelection.sourceWidth;
            activeSourceHeight_ = sourceSelection.sourceHeight;
            targetOutputFps_    = videoSp->getFps();
        }
        return;
    }

    bool leftStartedBySelf  = false;
    bool rightStartedBySelf = false;

    try {
        {
            std::lock_guard<std::mutex> lock(frameQueueMutex_);
            clearFrameQueuesNoLock();
        }

        auto lockedLeftProfile  = getActiveSharedColorBackendProfile(leftColorBackend_);
        auto lockedRightProfile = getActiveSharedColorBackendProfile(rightColorBackend_);

        StereoSourceSelection sourceSelection;
        if(!selectStereoSourcePair(leftColorStreamProfileList_, rightColorStreamProfileList_, *videoSp, lockedLeftProfile, lockedRightProfile,
                                   sourceSelection)) {
            THROW_INVALID_PARAM_EXCEPTION("No compatible color source for depth/confidence.");
        }

        auto leftColorProfile  = sourceSelection.leftProfile;
        auto rightColorProfile = sourceSelection.rightProfile;

        auto stereoAlgorithmManager = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER, false);
        if(!stereoAlgorithmManager || !stereoAlgorithmManager->prepareForProfile(sourceSelection.sourceWidth, sourceSelection.sourceHeight, sp)) {
            THROW_IO_EXCEPTION("Stereo algorithm preparation failed.");
        }
        {
            std::lock_guard<std::mutex> lock(paramMutex_);
            activeSourceWidth_  = sourceSelection.sourceWidth;
            activeSourceHeight_ = sourceSelection.sourceHeight;
        }

        stereoAlgorithmManager->setDepthOutputEnabled(true);
        startStereoProcessingThread();

        {
            std::lock_guard<std::mutex> lock(paramMutex_);
            targetOutputFps_ = videoSp->getFps();
        }

        // Set running_ BEFORE starting color backends so that early frames are not
        // dropped by onLeftColorFrame/onRightColorFrame during startup.
        // The catch block sets running_ = false on failure.
        running_ = true;
        setSharedColorRectifiedOutputActive(leftColorBackend_, true);
        setSharedColorRectifiedOutputActive(rightColorBackend_, true);

        leftColorBackend_->startStream(leftColorProfile, [this](std::shared_ptr<Frame> frame) { onLeftColorFrame(frame); });
        leftStartedBySelf = true;

        rightColorBackend_->startStream(rightColorProfile, [this](std::shared_ptr<Frame> frame) { onRightColorFrame(frame); });
        rightStartedBySelf = true;
        LOG_DEBUG("Stereo session started: requested={}, left={}, right={}", sp, leftColorProfile, rightColorProfile);
    }
    catch(...) {
        running_ = false;
        setSharedColorRectifiedOutputActive(leftColorBackend_, false);
        setSharedColorRectifiedOutputActive(rightColorBackend_, false);

        if(rightStartedBySelf) {
            TRY_EXECUTE(rightColorBackend_->stopAllStream());
        }
        if(leftStartedBySelf) {
            TRY_EXECUTE(leftColorBackend_->stopAllStream());
        }

        if(stereoProcessingThread_.joinable()) {
            TRY_EXECUTE(stopStereoProcessingThread());
        }

        {
            std::lock_guard<std::mutex> lock(frameQueueMutex_);
            clearFrameQueuesNoLock();
        }

        {
            std::lock_guard<std::mutex> lock(paramMutex_);
            activeSourceWidth_  = 0;
            activeSourceHeight_ = 0;
            targetOutputFps_    = 0;
        }

        {
            std::lock_guard<std::mutex> lock(cbMtx_);
            callbacks.erase(sp);
        }

        throw;
    }
}

void P257GDepthStreamer::stopStream(std::shared_ptr<const StreamProfile> sp) {
    std::unique_lock<std::mutex> streamLock(streamMutex_);

    {
        std::lock_guard<std::mutex> lock(cbMtx_);

        auto depthIter = depthCallbacks_.find(sp);
        auto confIter  = confidenceCallbacks_.find(sp);

        if(depthIter == depthCallbacks_.end() && confIter == confidenceCallbacks_.end()) {
            THROW_INVALID_PARAM_EXCEPTION("Stop stream failed: stream profile not found");
        }

        if(depthIter != depthCallbacks_.end()) {
            depthCallbacks_.erase(depthIter);
        }

        if(confIter != confidenceCallbacks_.end()) {
            confidenceCallbacks_.erase(confIter);
        }

        if(!depthCallbacks_.empty() || !confidenceCallbacks_.empty()) {
            return;
        }
    }

    stopDepthOutputLocked();
}

void P257GDepthStreamer::stopAllStream() {
    std::unique_lock<std::mutex> streamLock(streamMutex_);

    {
        std::lock_guard<std::mutex> lock(cbMtx_);
        depthCallbacks_.clear();
        confidenceCallbacks_.clear();
    }

    stopDepthOutputLocked();
}

void P257GDepthStreamer::stopDepthOutputLocked() {
    // Depth is only one consumer of the stereo session. If rectified RGB is
    // still subscribed, retain the raw-only stereo inputs and processing thread.
    if(rectifiedColorConsumerCount_ != 0) {
        rectifiedColorOwnsBackends_ = true;
        auto stereoAlgorithmManager = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
        stereoAlgorithmManager->setDepthOutputEnabled(false);
        return;
    }

    running_ = false;

    setSharedColorRectifiedOutputActive(leftColorBackend_, false);
    setSharedColorRectifiedOutputActive(rightColorBackend_, false);
    stopStereoProcessingThread();

    TRY_EXECUTE(leftColorBackend_->stopAllStream());
    TRY_EXECUTE(rightColorBackend_->stopAllStream());

    {
        std::lock_guard<std::mutex> lock(frameQueueMutex_);
        clearFrameQueuesNoLock();
    }

    {
        std::lock_guard<std::mutex> lock(paramMutex_);
        activeSourceWidth_  = 0;
        activeSourceHeight_ = 0;
        targetOutputFps_    = 0;
    }
}

void P257GDepthStreamer::onLeftColorFrame(std::shared_ptr<Frame> frame) {
    if(!running_) {
        return;
    }

    std::unique_lock<std::mutex> lock(frameQueueMutex_);
    while(leftFrameQueue_.size() >= kMaxFrameQueueSize) {
        leftFrameQueue_.pop_front();
    }

    leftFrameQueue_.push_back(frame);
    frameQueueCV_.notify_one();
}

void P257GDepthStreamer::onRightColorFrame(std::shared_ptr<Frame> frame) {
    if(!running_) {
        return;
    }

    std::unique_lock<std::mutex> lock(frameQueueMutex_);
    while(rightFrameQueue_.size() >= kMaxFrameQueueSize) {
        rightFrameQueue_.pop_front();
    }

    rightFrameQueue_.push_back(frame);
    frameQueueCV_.notify_one();
}

bool P257GDepthStreamer::trySyncFrames(std::shared_ptr<Frame> &leftFrame, std::shared_ptr<Frame> &rightFrame) {
    std::unique_lock<std::mutex> lock(frameQueueMutex_);

    if(leftFrameQueue_.empty() || rightFrameQueue_.empty()) {
        return false;
    }

    constexpr int64_t halfGapUs = 16666;

    // Search best pair (minimum timestamp difference) in bounded queues.
    size_t  bestLeftIdx  = 0;
    size_t  bestRightIdx = 0;
    int64_t bestDiff     = std::numeric_limits<int64_t>::max();

    // Use the host-side steady clock for stereo sync pairing. The raw UVC SCR
    // timestamp (getTimeStampUsec) comes from two independent physical cameras
    // with different clock bases, so left/right can never align within the
    // half-frame tolerance when no color sensor is running. The steady
    // timestamp is set by the V4L2 capture loop from a single host monotonic
    // clock, guaranteeing a common base for left/right pairing regardless of
    // whether the user-facing color sensor is streaming.
    for(size_t i = 0; i < leftFrameQueue_.size(); ++i) {
        auto leftTs = leftFrameQueue_[i]->getSteadyTimeStampUsec();
        for(size_t j = 0; j < rightFrameQueue_.size(); ++j) {
            auto rightTs = rightFrameQueue_[j]->getSteadyTimeStampUsec();
            auto diff    = std::llabs(static_cast<int64_t>(leftTs) - static_cast<int64_t>(rightTs));
            if(diff < bestDiff) {
                bestDiff     = diff;
                bestLeftIdx  = i;
                bestRightIdx = j;
            }
        }
    }

    // Found a valid pair within tolerance.
    if(bestDiff <= halfGapUs) {
        leftFrame  = leftFrameQueue_[bestLeftIdx];
        rightFrame = rightFrameQueue_[bestRightIdx];

        leftFrameQueue_.erase(leftFrameQueue_.begin(), leftFrameQueue_.begin() + static_cast<long>(bestLeftIdx + 1));
        rightFrameQueue_.erase(rightFrameQueue_.begin(), rightFrameQueue_.begin() + static_cast<long>(bestRightIdx + 1));
        return true;
    }

    // No valid pair, drop the older front frame to move forward.
    auto leftFrontTs  = leftFrameQueue_.front()->getSteadyTimeStampUsec();
    auto rightFrontTs = rightFrameQueue_.front()->getSteadyTimeStampUsec();
    if(leftFrontTs <= rightFrontTs) {
        leftFrameQueue_.pop_front();
    }
    else {
        rightFrameQueue_.pop_front();
    }

    lock.unlock();
    LOG_DEBUG_INTVL("Stereo pair dropped: gap={}us, limit={}us", bestDiff, halfGapUs);
    return false;
}

void P257GDepthStreamer::processStereoPair(std::shared_ptr<Frame> leftFrame, std::shared_ptr<Frame> rightFrame) {
    std::shared_ptr<Frame> depthFrameOut;
    std::shared_ptr<Frame> confFrameOut;

    auto stereoAlgorithmManager = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER, false);

    try {
        auto outputFrame = stereoAlgorithmManager->processStereoModel(leftFrame, rightFrame);
        if(!outputFrame) {
            // The asynchronous filter may still be warming up or waiting for an inference result.
            return;
        }

        auto outputFrameSet = outputFrame->as<FrameSet>();

        auto depthOut     = outputFrameSet->getFrameMutable(OB_FRAME_DEPTH);
        auto confOut      = outputFrameSet->getFrameMutable(OB_FRAME_CONFIDENCE);
        auto rectLeftOut  = outputFrameSet->getFrameMutable(OB_FRAME_COLOR_LEFT);
        auto rectRightOut = outputFrameSet->getFrameMutable(OB_FRAME_COLOR_RIGHT);
        if(rectLeftOut && rectRightOut) {
            dispatchSharedColorRectifiedFrame(leftColorBackend_, rectLeftOut);
            dispatchSharedColorRectifiedFrame(rightColorBackend_, rectRightOut);
        }

        if(!depthOut && !confOut && rectLeftOut && rectRightOut) {
            return;
        }
        if(!depthOut || !confOut) {
            LOG_WARN_INTVL("Invalid stereo depth/confidence output");
            return;
        }

        auto depthVideo = depthOut->as<VideoFrame>();
        auto confVideo  = confOut->as<VideoFrame>();
        if(!depthOut->getData() || !confOut->getData()) {
            LOG_WARN_INTVL("Invalid stereo depth/confidence output");
            return;
        }

        const size_t depthPixels = static_cast<size_t>(depthVideo->getWidth()) * depthVideo->getHeight();
        const size_t confPixels  = static_cast<size_t>(confVideo->getWidth()) * confVideo->getHeight();
        if(depthPixels != confPixels || depthOut->getDataSize() != depthPixels * sizeof(uint16_t) || confOut->getDataSize() != confPixels) {
            LOG_WARN_INTVL("Invalid stereo depth/confidence output");
            return;
        }
        depthFrameOut = depthOut;
        confFrameOut  = confOut;
    }
    catch(...) {
        LOG_ERROR_INTVL("Stereo processing failed");
        return;
    }

    P257GMetadataModifier metadataModifier(owner_);
    metadataModifier.modify(depthFrameOut);
    metadataModifier.modify(confFrameOut);

    CallbackList depthCallbacks;
    CallbackList confidenceCallbacks;
    {
        std::lock_guard<std::mutex> lock(cbMtx_);
        depthCallbacks      = snapshotCallbacks(depthCallbacks_);
        confidenceCallbacks = snapshotCallbacks(confidenceCallbacks_);
    }

    for(const auto &iter: depthCallbacks) {
        try {
            depthFrameOut->setStreamProfile(iter.first);
            iter.second(depthFrameOut);
        }
        catch(...) {
            LOG_WARN_INTVL("Depth callback failed");
        }
    }

    for(const auto &iter: confidenceCallbacks) {
        try {
            confFrameOut->setStreamProfile(iter.first);
            iter.second(confFrameOut);
        }
        catch(...) {
            LOG_WARN_INTVL("Confidence callback failed");
        }
    }
}

void P257GDepthStreamer::startStereoProcessingThread() {
    if(stereoProcessingThread_.joinable()) {
        return;  // Already running
    }

    auto stereoAlgorithmManager = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER, false);
    if(!stereoAlgorithmManager->startSession(activeSourceWidth_, activeSourceHeight_)) {
        THROW_IO_EXCEPTION("Stereo algorithm session failed to start");
    }

    stereoProcessingThreadExit_ = false;
    auto processFrames          = [this]() {
        std::shared_ptr<Frame> leftFrame, rightFrame;
        while(!stereoProcessingThreadExit_) {
            // Wait for synchronized frame pair
            {
                std::unique_lock<std::mutex> lock(frameQueueMutex_);
                frameQueueCV_.wait(lock, [&]() { return (!leftFrameQueue_.empty() && !rightFrameQueue_.empty()) || stereoProcessingThreadExit_; });

                if(stereoProcessingThreadExit_) {
                    break;
                }
            }

            if(trySyncFrames(leftFrame, rightFrame)) {
                try {
                    processStereoPair(leftFrame, rightFrame);
                }
                catch(...) {
                    LOG_ERROR_INTVL("Stereo pair processing failed");
                }
            }
        }
    };

    try {
        stereoProcessingThread_ = std::thread(std::move(processFrames));
    }
    catch(...) {
        LOG_ERROR("Failed to create stereo processing thread; stopping session");
        stereoAlgorithmManager->stopSession();
        throw;
    }
}

void P257GDepthStreamer::stopStereoProcessingThread() {
    if(!stereoProcessingThread_.joinable()) {
        return;
    }

    stereoProcessingThreadExit_ = true;
    {
        std::unique_lock<std::mutex> lock(frameQueueMutex_);
        frameQueueCV_.notify_all();
    }

    stereoProcessingThread_.join();

    auto stereoAlgorithmManager = owner_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER, false);
    if(stereoAlgorithmManager) {
        stereoAlgorithmManager->stopSession();
    }
}

}  // namespace libobsensor
