// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "ISensor.hpp"
#include "IDevice.hpp"
#include "ISourcePort.hpp"
#include "IFrameTimestamp.hpp"
#include "frameprocessor/FrameProcessor.hpp"
#include "timestamp/TimestampAnomalyDetector.hpp"
#include "monitor/DeviceActivityRecorder.hpp"

#include <map>
#include <mutex>
#include <thread>
#include <utility>
#include "utils/SteadyCondVar.hpp"

namespace libobsensor {

class HostTimestampProvider;

class SensorBase : public ISensor, public std::enable_shared_from_this<SensorBase> {
    static constexpr int DefaultNoStreamTimeoutMs        = 3000;
    static constexpr int DefaultStreamInterruptTimeoutMs = 3000;
    static constexpr int DefaultMaxRecoveryCount         = 3;

public:
    SensorBase(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend);
    ~SensorBase() noexcept override;

    OBSensorType                 getSensorType() const override;
    IDevice                     *getOwner() const override;
    std::shared_ptr<ISourcePort> getBackend() const override;

    OBStreamState getStreamState() const override;
    bool          isStreamActivated() const override;
    uint32_t      registerStreamStateChangedCallback(StreamStateChangedCallback callback) override;
    void          unregisterStreamStateChangedCallback(uint32_t token) override;

    StreamProfileList                    getStreamProfileList() const override;
    void                                 setStreamProfileFilter(std::shared_ptr<IStreamProfileFilter> filter) override;
    void                                 setStreamProfileList(const StreamProfileList &profileList) override;
    void                                 updateDefaultStreamProfile(const std::shared_ptr<const StreamProfile> &profile) override;
    std::shared_ptr<const StreamProfile> getActivatedStreamProfile() const override;

    FrameCallback getFrameCallback() const override;

    // when start Stream fails or interrupts, try to recover by restarting the stream; If Timeout<0, never timeout. if Timeout=0, use default timeout.
    void enableStreamRecovery(uint32_t maxRecoveryCount = DefaultMaxRecoveryCount, int noStreamTimeoutMs = DefaultNoStreamTimeoutMs,
                              int streamInterruptTimeoutMs = DefaultStreamInterruptTimeoutMs);
    void startStreamRecovery();
    // stop trying to recover the stream
    void disableStreamRecovery();
    // Waits for the sensor to finish the recovering process.
    void waitRecoveringFinished();

    void setFrameMetadataParserContainer(std::shared_ptr<IFrameMetadataParserContainer> container);
    void setFrameTimestampCalculator(std::shared_ptr<IFrameTimestampCalculator> calculator);
    void setGlobalTimestampCalculator(std::shared_ptr<IFrameTimestampCalculator> calculator);
    void setIntraCameraSyncTimestampAdjuster(std::shared_ptr<IFrameTimestampCalculator> adjuster);
    void setFrameProcessor(std::shared_ptr<FrameProcessor> frameProcessor);
    void enableTimestampAnomalyDetection(bool enable);

    void setFrameRecordingCallback(FrameCallback callback) override;

    // Pipeline status: get and reset accumulated dropped frame status bits
    uint64_t getAndResetDroppedFrameStatus() override;

protected:
    virtual void                                 restartStream();
    virtual std::shared_ptr<const StreamProfile> getRestartStreamProfile() const;
    virtual void                                 updateStreamState(OBStreamState state);
    virtual void                                 watchStreamState();

    virtual void outputFrame(std::shared_ptr<Frame> frame);

    virtual void validateDeviceState(const std::shared_ptr<const StreamProfile> &profile);

protected:
    IDevice                     *owner_;
    const OBSensorType           sensorType_;
    std::shared_ptr<ISourcePort> backend_;
    bool                         prefetchTimestampMetadata_ = false;

    StreamProfileList                     streamProfileList_;
    std::shared_ptr<IStreamProfileFilter> streamProfileFilter_;

    std::shared_ptr<const StreamProfile> activatedStreamProfile_;
    FrameCallback                        frameCallback_;
    FrameCallback                        frameRecordingCallback_;

    // Guards frameRecordingCallback_ against concurrent set/clear vs. read in outputFrame.
    // Lifetime of the callee is guarded by the callback itself (RecordDevice holds a weak_ptr),
    // so no in-flight counting is needed here.
    std::mutex frameRecordingCallbackMutex_;

    std::mutex                                     streamStateCallbackMutex_;
    std::map<uint32_t, StreamStateChangedCallback> streamStateChangedCallbacks_;
    uint32_t                                       StreamStateChangedCallbackTokenCounter_ = 0;

    std::recursive_mutex streamRecoverMutex_;

    std::mutex                 streamStateMutex_;
    utils::SteadyCondVar       streamStateCv_;
    std::atomic<OBStreamState> streamState_;
    std::thread                streamStateWatcherThread_;

    std::atomic<bool> onRecovering_;
    std::atomic<bool> recoveryEnabled_;
    uint32_t          maxRecoveryCount_;
    uint32_t          recoveryCount_;
    uint32_t          noStreamTimeoutMs_;
    uint32_t          streamInterruptTimeoutMs_;

    std::shared_ptr<IFrameMetadataParserContainer> frameMetadataParserContainer_;
    std::shared_ptr<IFrameTimestampCalculator>     frameTimestampCalculator_;
    std::shared_ptr<IFrameTimestampCalculator>     globalTimestampCalculator_;
    std::shared_ptr<FrameProcessor>                frameProcessor_;
    std::shared_ptr<TimestampAnomalyDetector>      timestampAnomalyDetector_;
    std::shared_ptr<IDeviceActivityRecorder>       deviceActivityRecorder_;
    std::shared_ptr<IFrameTimestampCalculator>     intraCameraSyncTimestampAdjuster_;
    std::shared_ptr<HostTimestampProvider>         hostTimestampProvider_;

    std::atomic<uint64_t> droppedFrameStatus_{ 0 };
};

}  // namespace libobsensor
