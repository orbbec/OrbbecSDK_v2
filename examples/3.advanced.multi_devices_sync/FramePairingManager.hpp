#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

struct DeviceTimestamp {
    int64_t hwFrameNum = -1;
    int64_t swFrameNum = -1;
    int64_t systemTs   = 0;
    int64_t deviceTs   = 0;
    int64_t globalTs   = 0;
};

class FramePairingManager {
public:
    FramePairingManager();
    ~FramePairingManager();

    void init(const std::vector<std::string> &deviceSNs, const std::vector<std::vector<std::string>> &deviceStreamNames, const std::string &outputDir = ".");
    void pushFrame(int deviceIndex, const std::string &streamName, int64_t hwFrameNum, int64_t swFrameNum, int64_t systemTs, int64_t deviceTs, int64_t globalTs);

    void setRecording(bool v);
    void resetCounters();
    void startBackgroundFlush();
    void stopBackgroundFlush();

    void release();

private:
    struct SensorSink {
        std::deque<DeviceTimestamp> queue;
        uint64_t                    capturedCounter = 0;
        mutable std::mutex          mtx;
        std::ofstream               csv;
        uint64_t                    rowId = 0;
        std::atomic<uint64_t>       rowsWritten{ 0 };
        std::vector<char>           fileBuf;
    };

    std::string makeSinkKey(size_t deviceIndex, const std::string &streamName) const;

    void openSinkCsv(SensorSink &sink, const std::string &path);
    void writeCsvHeader(std::ostream &csv);
    void writeCsvRow(std::ostream &csv, uint64_t rowId, const DeviceTimestamp &t);
    void flushSink(SensorSink &sink);
    void flushThreadFunc();

    size_t                                                       deviceCount_ = 0;
    std::vector<std::string>                                     deviceSNs_;
    std::unordered_map<std::string, std::shared_ptr<SensorSink>> sinks_;

    std::atomic<bool> recording_{ false };
    std::atomic<bool> destroy_{ false };

    std::thread             flushThread_;
    std::mutex              flushCvMtx_;
    std::condition_variable flushCv_;
    std::atomic<bool>       flushThreadRunning_{ false };
    std::atomic<bool>       flushThreadStop_{ false };
};

extern FramePairingManager gTimestampBuffer;
