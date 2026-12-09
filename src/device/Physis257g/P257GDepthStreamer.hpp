// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include <condition_variable>
#include <atomic>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

#include "ISourcePort.hpp"
#include "IDeviceComponent.hpp"
#include "libobsensor/h/ObTypes.h"

namespace libobsensor {

class P257GDepthStreamer : public IDeviceComponent, public IVideoStreamPort {
public:
    P257GDepthStreamer(IDevice *owner, const std::shared_ptr<IVideoStreamPort> &leftColorBackend, const std::shared_ptr<IVideoStreamPort> &rightColorBackend);
    virtual ~P257GDepthStreamer() noexcept override;

    IDevice *getOwner() const override;

    std::shared_ptr<const SourcePortInfo> getSourcePortInfo() const override;
    StreamProfileList                     getStreamProfileList() override;
    StreamProfileList                     getConfidenceStreamProfileList() const;

    void startStream(std::shared_ptr<const StreamProfile> profile, MutableFrameCallback callback) override;
    void stopStream(std::shared_ptr<const StreamProfile> profile) override;
    void stopAllStream() override;

    bool isRunning() const;

    // Rectified RGB is an algorithm output, not a Depth prerequisite. Normal
    // color ports use these methods to retain the shared stereo session.
    void acquireRectifiedColorOutput(std::shared_ptr<const StreamProfile> profile);
    void releaseRectifiedColorOutput();

private:
    void onLeftColorFrame(std::shared_ptr<Frame> frame);
    void onRightColorFrame(std::shared_ptr<Frame> frame);
    bool trySyncFrames(std::shared_ptr<Frame> &leftFrame, std::shared_ptr<Frame> &rightFrame);
    void processStereoPair(std::shared_ptr<Frame> leftFrame, std::shared_ptr<Frame> rightFrame);
    void startStereoProcessingThread();
    void stopDepthOutputLocked();
    void stopStereoProcessingThread();
    void validateStereoSourceProfiles() const;
    void buildStreamProfileLists();
    void clearFrameQueuesNoLock();

private:
    IDevice                          *owner_;
    std::shared_ptr<IVideoStreamPort> leftColorBackend_;
    std::shared_ptr<IVideoStreamPort> rightColorBackend_;

    std::mutex                                                           cbMtx_;
    std::map<std::shared_ptr<const StreamProfile>, MutableFrameCallback> depthCallbacks_;
    std::map<std::shared_ptr<const StreamProfile>, MutableFrameCallback> confidenceCallbacks_;

    std::mutex       streamMutex_;
    std::atomic_bool running_{ false };
    size_t           rectifiedColorConsumerCount_ = 0;
    bool             rectifiedColorOwnsBackends_  = false;

    StreamProfileList leftColorStreamProfileList_;
    StreamProfileList rightColorStreamProfileList_;
    StreamProfileList depthStreamProfileList_;
    StreamProfileList confidenceStreamProfileList_;

    // Frame synchronization queues
    std::mutex                         frameQueueMutex_;
    std::condition_variable            frameQueueCV_;
    std::deque<std::shared_ptr<Frame>> leftFrameQueue_;
    std::deque<std::shared_ptr<Frame>> rightFrameQueue_;

    // Stereo processing thread
    std::thread      stereoProcessingThread_;
    std::atomic_bool stereoProcessingThreadExit_{ false };

    // Active stream profile state shared with the processing thread.
    std::mutex paramMutex_;

    uint32_t activeSourceWidth_  = 0;
    uint32_t activeSourceHeight_ = 0;
    uint32_t targetOutputFps_    = 0;
};

}  // namespace libobsensor
