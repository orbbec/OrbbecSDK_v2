#include "FramePairingManager.hpp"
#include <chrono>
#include <iostream>
#include <sstream>
#include <stdexcept>

static constexpr size_t MAX_QUEUE_SIZE = 600;
static constexpr size_t CSV_BUF_SIZE   = 65536;

FramePairingManager::FramePairingManager() {}

FramePairingManager::~FramePairingManager() {
    release();
}

void FramePairingManager::init(const std::vector<std::string> &deviceSNs, const std::vector<std::vector<std::string>> &deviceStreamNames, const std::string &outputDir) {
    // Close any previously opened sinks before rebuilding (supports re-init).
    for(auto &entry: sinks_) {
        auto &s = entry.second;
        if(!s)
            continue;
        std::lock_guard<std::mutex> lk(s->mtx);
        if(s->csv.is_open()) {
            s->csv.flush();
            s->csv.close();
        }
    }
    destroy_.store(false);

    deviceCount_ = deviceSNs.size();
    deviceSNs_   = deviceSNs;
    sinks_.clear();
    if(deviceStreamNames.size() != deviceCount_) {
        throw std::invalid_argument("The stream name list must contain one stream-name list per device");
    }
    for(size_t d = 0; d < deviceCount_; ++d) {
        for(const auto &streamName: deviceStreamNames[d]) {
            auto key = makeSinkKey(d, streamName);
            if(sinks_.count(key) != 0) {
                throw std::invalid_argument("Duplicate stream configured for device " + std::to_string(d) + ": " + streamName);
            }
            auto s = std::make_shared<SensorSink>();
            s->fileBuf.assign(CSV_BUF_SIZE, 0);
            openSinkCsv(*s, outputDir + "/sync_" + streamName + "_dev" + std::to_string(d) + "_" + deviceSNs_[d] + ".csv");
            sinks_.emplace(key, s);
        }
    }
}

std::string FramePairingManager::makeSinkKey(size_t deviceIndex, const std::string &streamName) const {
    return std::to_string(deviceIndex) + ":" + streamName;
}

void FramePairingManager::openSinkCsv(SensorSink &sink, const std::string &path) {
    std::lock_guard<std::mutex> lk(sink.mtx);
    // pubsetbuf MUST be called before open() to take effect.
    if(!sink.fileBuf.empty()) {
        sink.csv.rdbuf()->pubsetbuf(sink.fileBuf.data(), sink.fileBuf.size());
    }
    sink.csv.open(path);
    if(sink.csv.is_open()) {
        writeCsvHeader(sink.csv);
        std::cout << "CSV: " << path << std::endl;
    }
    else {
        std::cerr << "Failed to open CSV: " << path << std::endl;
    }
}

void FramePairingManager::writeCsvHeader(std::ostream &csv) {
    csv << "rowId,swNum,hwNum,systemUs,deviceUs,globalUs\n";
}

void FramePairingManager::writeCsvRow(std::ostream &csv, uint64_t rowId, const DeviceTimestamp &t) {
    csv << rowId << "," << t.swFrameNum << "," << t.hwFrameNum << "," << t.systemTs << "," << t.deviceTs << "," << t.globalTs << "\n";
}

void FramePairingManager::pushFrame(int deviceIndex, const std::string &streamName, int64_t hwFrameNum, int64_t swFrameNum, int64_t systemTs, int64_t deviceTs, int64_t globalTs) {
    if(!recording_.load()) {
        return;
    }
    if(static_cast<size_t>(deviceIndex) >= deviceCount_) {
        return;
    }
    auto sinkIt = sinks_.find(makeSinkKey(static_cast<size_t>(deviceIndex), streamName));
    if(sinkIt == sinks_.end()) {
        return;
    }
    auto                       &s = sinkIt->second;
    std::lock_guard<std::mutex> lk(s->mtx);
    if(s->queue.size() >= MAX_QUEUE_SIZE) {
        s->queue.pop_front();
    }
    DeviceTimestamp t;
    t.hwFrameNum = hwFrameNum;
    t.swFrameNum = swFrameNum;
    t.systemTs   = systemTs;
    t.deviceTs   = deviceTs;
    t.globalTs   = globalTs;
    s->queue.push_back(t);
    ++s->capturedCounter;
}

void FramePairingManager::flushSink(SensorSink &sink) {
    std::deque<DeviceTimestamp> batch;
    uint64_t                    startRowId = 0;
    {
        std::lock_guard<std::mutex> lk(sink.mtx);
        if(!sink.csv.is_open()) {
            sink.queue.clear();
            return;
        }
        batch.swap(sink.queue);
        startRowId = sink.rowId;
        sink.rowId += batch.size();
    }
    if(batch.empty()) {
        return;
    }
    std::ostringstream batchSs;
    uint64_t           rowId = startRowId;
    for(auto &t: batch) {
        writeCsvRow(batchSs, rowId++, t);
    }
    {
        std::lock_guard<std::mutex> lk(sink.mtx);
        if(sink.csv.is_open()) {
            sink.csv << batchSs.str();
        }
    }
    sink.rowsWritten += batch.size();
}

void FramePairingManager::flushThreadFunc() {
    std::unique_lock<std::mutex> lk(flushCvMtx_);
    while(!flushThreadStop_.load()) {
        flushCv_.wait_for(lk, std::chrono::milliseconds(100));
        if(!recording_.load()) {
            continue;
        }
        for(auto &entry: sinks_) {
            auto &s = entry.second;
            if(s)
                flushSink(*s);
        }
    }
}

void FramePairingManager::startBackgroundFlush() {
    if(flushThreadRunning_.exchange(true)) {
        return;
    }
    flushThreadStop_.store(false);
    flushThread_ = std::thread(&FramePairingManager::flushThreadFunc, this);
}

void FramePairingManager::stopBackgroundFlush() {
    if(!flushThreadRunning_.exchange(false)) {
        return;
    }
    flushThreadStop_.store(true);
    flushCv_.notify_all();
    if(flushThread_.joinable()) {
        flushThread_.join();
    }
    // Drain anything still queued.
    for(auto &entry: sinks_) {
        auto &s = entry.second;
        if(s)
            flushSink(*s);
    }
}

void FramePairingManager::setRecording(bool v) {
    recording_.store(v);
}

void FramePairingManager::resetCounters() {
    for(auto &entry: sinks_) {
        auto                       &s = entry.second;
        std::lock_guard<std::mutex> lk(s->mtx);
        s->capturedCounter = 0;
        s->rowId           = 0;
        s->rowsWritten.store(0);
    }
}

void FramePairingManager::release() {
    stopBackgroundFlush();
    if(destroy_.exchange(true)) {
        return;
    }
    for(auto &entry: sinks_) {
        auto &s = entry.second;
        if(!s)
            continue;
        std::lock_guard<std::mutex> lk(s->mtx);
        if(s->csv.is_open()) {
            s->csv.flush();
            s->csv.close();
        }
    }
}

FramePairingManager gTimestampBuffer;
