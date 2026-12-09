// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include <atomic>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "IDeviceComponent.hpp"
#include "ISourcePort.hpp"

namespace libobsensor {

class P257GSharedColorStreamManager : public IDeviceComponent {
public:
    P257GSharedColorStreamManager(IDevice *owner, const std::string &sideName, const std::shared_ptr<IVideoStreamPort> &backend,
                                  bool rectifiedOutputConfigured = false);
    ~P257GSharedColorStreamManager() noexcept override;

    IDevice *getOwner() const override;

    std::shared_ptr<const SourcePortInfo> getSourcePortInfo() const;
    StreamProfileList                     getStreamProfileList();
    std::shared_ptr<const StreamProfile>  getActiveBackendProfile();

    uint64_t createConsumerId();

    void acquire(uint64_t consumerId, std::shared_ptr<const StreamProfile> profile, MutableFrameCallback callback, bool rawFrameOnly = false);
    void release(uint64_t consumerId);
    void setRectifiedOutputActive(bool active);
    bool isRectifiedOutputConfigured() const;
    void dispatchRectifiedFrame(std::shared_ptr<Frame> frame);

private:
    struct ConsumerContext {
        std::shared_ptr<const StreamProfile> requestedProfile;
        MutableFrameCallback                 callback;
        bool                                 isVirtual    = false;
        bool                                 rawFrameOnly = false;
    };

    enum class BackendState {
        IDLE,
        STARTING,
        RUNNING,
        STOPPING,
    };

    struct VideoProfileKey {
        uint32_t width  = 0;
        uint32_t height = 0;
        uint32_t fps    = 0;
        OBFormat format = OB_FORMAT_UNKNOWN;
    };

    VideoProfileKey makeProfileKey(const std::shared_ptr<const StreamProfile> &profile);
    bool            areProfilesCompatible(const VideoProfileKey &a, const VideoProfileKey &b);

    void dispatchFrame(std::shared_ptr<Frame> frame);

private:
    IDevice                          *owner_;
    std::string                       sideName_;
    std::shared_ptr<IVideoStreamPort> backend_;
    bool                              rectifiedOutputConfigured_ = false;
    std::atomic_bool                  rectifiedOutputActive_{ false };

    std::mutex              stateMutex_;
    std::condition_variable stateCv_;

    BackendState                         backendState_ = BackendState::IDLE;
    std::shared_ptr<const StreamProfile> activeBackendProfile_;
    VideoProfileKey                      activeProfileKey_;
    std::map<uint64_t, ConsumerContext>  consumerContexts_;

    std::atomic<uint64_t> nextConsumerId_{ 1 };
};

class P257GSharedColorStreamPort : public IVideoStreamPort {
public:
    using UserStreamCallback = std::function<void(const std::shared_ptr<const StreamProfile> &)>;

    explicit P257GSharedColorStreamPort(const std::shared_ptr<P257GSharedColorStreamManager> &manager, OBStreamType streamType,
                                        bool rawFrameOnlyConsumer = false, UserStreamCallback onUserStart = {}, UserStreamCallback onUserStop = {});
    ~P257GSharedColorStreamPort() noexcept override;

    std::shared_ptr<const SourcePortInfo> getSourcePortInfo() const override;
    StreamProfileList                     getStreamProfileList() override;
    std::shared_ptr<const StreamProfile>  getActiveBackendProfile();

    void startStream(std::shared_ptr<const StreamProfile> profile, MutableFrameCallback callback) override;
    void stopStream(std::shared_ptr<const StreamProfile> profile) override;
    void stopAllStream() override;
    void setRectifiedOutputActive(bool active);
    void dispatchRectifiedFrame(std::shared_ptr<Frame> frame);

private:
    std::shared_ptr<P257GSharedColorStreamManager> manager_;

    OBStreamType       streamType_           = OB_STREAM_COLOR;
    bool               rawFrameOnlyConsumer_ = false;
    bool               usesRectifiedOutput_  = false;
    UserStreamCallback onUserStart_;
    UserStreamCallback onUserStop_;
    uint64_t           consumerId_ = 0;

    std::mutex                           localMutex_;
    std::shared_ptr<const StreamProfile> activeProfile_;
};

}  // namespace libobsensor
