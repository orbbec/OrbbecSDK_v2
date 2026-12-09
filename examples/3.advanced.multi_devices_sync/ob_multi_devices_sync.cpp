// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "FramePairingManager.hpp"
#include "PipelineHolder.hpp"
#include "utils.hpp"
#include "utils/cJSON.h"
#include "utils_opencv.hpp"
#include <libobsensor/ObSensor.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#if defined(_WIN32) || defined(__WIN32__) || defined(__NT__)
#include <direct.h>
#define MKDIR(path) _mkdir(path)
#else
#include <unistd.h>
#define MKDIR(path) ::mkdir(path, 0755)
#endif

#define KEY_ESC 27

constexpr const char *CONFIG_FILE = "./MultiDeviceSyncConfig.json";

struct DeviceConfigInfo {
    std::string                       deviceSN;
    OBMultiDeviceSyncConfig           syncConfig;
    std::vector<StreamProfileRequest> streams;
};

struct LatchedTs {
    uint64_t frame;
    uint64_t global;
    uint64_t system;
};

ob::Context                                    context;
std::vector<std::shared_ptr<ob::Device>>       streamDevList;
std::vector<std::shared_ptr<ob::Device>>       configDevList;
std::vector<std::shared_ptr<DeviceConfigInfo>> deviceConfigList;
std::vector<std::shared_ptr<PipelineHolder>>   pipelineHolderList;
static bool                                    gHeartbeatEnable = false;

static std::atomic<bool> quitStreamPreview(false);

bool                  loadConfigFile();
int                   configMultiDeviceSync();
void                  startDeviceStreams(const std::vector<std::shared_ptr<ob::Device>> &devices, int startIndex);
std::string           OBSyncModeToString(const OBMultiDeviceSyncMode syncMode);
OBSensorType          streamKeyToSensorType(const std::string &streamKey);
OBMultiDeviceSyncMode stringToOBSyncMode(const std::string &modeString);
std::string           readFileContent(const char *filePath);
int                   strcmpNocase(const char *str0, const char *str1);
void                  handleKeyPress(int key);
void                  printSyncMonitor(const std::unordered_map<std::string, std::vector<LatchedTs>> &timestamps, int64_t halfGapUs, bool useGlobal,
                                       std::unordered_map<std::string, std::vector<LatchedTs>> &lastPrinted);
int                   testMultiDeviceSync(bool headless);
void                  onSigint(int);

int main(int argc, char *argv[]) try {
    bool                      headless = false;
    int                       choice;
    int                       exitValue      = 0;
    constexpr std::streamsize maxInputIgnore = 10000;

    for(int i = 1; i < argc; i++) {
        if(std::string(argv[i]) == "--headless") {
            headless = true;
        }
    }

    std::signal(SIGINT, onSigint);

    while(true) {
        std::cout << "\n--------------------------------------------------\n";
        std::cout << "Please select options: \n";
        std::cout << " 0 --> config devices sync mode. \n";
        std::cout << " 1 --> start stream \n";
        std::cout << "--------------------------------------------------\n";
        std::cout << "Please select input: ";
        if(!(std::cin >> choice)) {
            if(std::cin.eof()) {
                std::cout << "Input stream closed (EOF), exiting." << std::endl;
                break;
            }
            std::cin.clear();
            std::cin.ignore(maxInputIgnore, '\n');
            std::cout << "Invalid input. Please enter a number [0~1]" << std::endl;
            continue;
        }
        std::cout << std::endl;

        switch(choice) {
        case 0:
            exitValue = configMultiDeviceSync();
            if(exitValue == 0) {
                std::cout << "Config MultiDeviceSync Success. \n" << std::endl;
                exitValue = testMultiDeviceSync(headless);
            }
            break;
        case 1:
            std::cout << "\nStart Devices video stream." << std::endl;
            exitValue = testMultiDeviceSync(headless);
            break;
        default:
            break;
        }

        if(exitValue == 0) {
            break;
        }
    }
    return exitValue;
}
catch(ob::Error &e) {
    std::cerr << "function:" << e.getName() << "\nargs:" << e.getArgs() << "\nmessage:" << e.what() << "\nstatus:" << e.getStatus()
              << "\ntype:" << e.getExceptionType() << std::endl;
    std::cout << "\nPress any key to exit.";
    ob_smpl::waitForKeyPressed();
    exit(EXIT_FAILURE);
}

int configMultiDeviceSync() {
    try {
        configDevList.clear();
        streamDevList.clear();
        if(!loadConfigFile()) {
            std::cout << "load config failed" << std::endl;
            return -1;
        }

        if(deviceConfigList.empty()) {
            std::cout << "DeviceConfigList is empty. please check config file: " << CONFIG_FILE << std::endl;
            return -1;
        }

        auto devList  = context.queryDeviceList();
        auto devCount = devList->deviceCount();
        if(devCount == 0) {
            std::cerr << "Device list is empty. please check device connection state" << std::endl;
            return -1;
        }

        std::vector<std::shared_ptr<ob::Device>> selectedDevices;
        int                                      notFoundCount = 0;
        for(const auto &config: deviceConfigList) {
            auto deviceIndex = devCount;
            for(uint32_t i = 0; i < devCount; ++i) {
                if(strcmpNocase(devList->getSerialNumber(i), config->deviceSN.c_str()) == 0) {
                    deviceIndex = i;
                    break;
                }
            }
            if(deviceIndex == devCount) {
                std::cerr << "ERROR: Device SN " << config->deviceSN << " not found in connected devices!" << std::endl;
                notFoundCount++;
                continue;
            }
            selectedDevices.push_back(devList->getDevice(deviceIndex));
        }

        if(notFoundCount > 0) {
            std::cerr << notFoundCount << " device(s) not found. All devices must be connected." << std::endl;
            return -1;
        }

        configDevList = selectedDevices;
        streamDevList = selectedDevices;
        for(size_t i = 0; i < deviceConfigList.size(); ++i) {
            const auto &config = deviceConfigList[i];
            auto        device = selectedDevices[i];
            device->setMultiDeviceSyncConfig(config->syncConfig);

            auto curConfig = device->getMultiDeviceSyncConfig();
            std::cout << "Sync config for SN " << config->deviceSN << ":" << std::endl;
            std::cout << "  syncMode: " << OBSyncModeToString(curConfig.syncMode) << std::endl;
            std::cout << "  depthDelayUs: " << (int)curConfig.depthDelayUs << std::endl;
            std::cout << "  colorDelayUs: " << (int)curConfig.colorDelayUs << std::endl;
            std::cout << "  trigger2ImageDelayUs: " << (int)curConfig.trigger2ImageDelayUs << std::endl;
            std::cout << "  triggerOutEnable: " << (curConfig.triggerOutEnable ? "true" : "false") << std::endl;
            std::cout << "  triggerOutDelayUs: " << (int)curConfig.triggerOutDelayUs << std::endl;
            std::cout << "  framesPerTrigger: " << (int)curConfig.framesPerTrigger << std::endl;
        }

        return 0;
    }
    catch(ob::Error &e) {
        std::cerr << "function:" << e.getName() << "\nargs:" << e.getArgs() << "\nmessage:" << e.what() << "\nstatus:" << e.getStatus()
                  << "\ntype:" << e.getExceptionType() << std::endl;
        return -1;
    }
}

void startDeviceStreams(const std::vector<std::shared_ptr<ob::Device>> &devices, int startIndex) {
    for(auto &dev: devices) {
        auto holder   = std::make_shared<PipelineHolder>(dev, startIndex);
        auto sn       = dev->getDeviceInfo()->serialNumber();
        auto configIt = std::find_if(deviceConfigList.begin(), deviceConfigList.end(),
                                     [&](const std::shared_ptr<DeviceConfigInfo> &config) { return strcmpNocase(config->deviceSN.c_str(), sn) == 0; });
        if(configIt == deviceConfigList.end()) {
            std::cout << "Skip device without stream configuration: " << sn << std::endl;
            continue;
        }
        holder->setStreamConfigs((*configIt)->streams);
        pipelineHolderList.push_back(holder);
        startIndex++;
    }
}

void syncStreamingDeviceClocks() {
    std::cout << "Syncing device clocks..." << std::endl;
    for(const auto &device: streamDevList) {
        try {
            device->timerSyncWithHost();
        }
        catch(const ob::Error &e) {
            std::cerr << "Sync device clock failed: " << e.what() << std::endl;
        }
    }
}

void handleKeyPress(int key) {
    if(key == 't' || key == 'T') {
        // Query each device's persisted sync config so manual trigger also works
        // when streams were started via menu 1 (config list not loaded this run).
        std::vector<std::shared_ptr<ob::Device>> swTriggerDevs;
        for(auto &dev: streamDevList) {
            try {
                if(dev->getMultiDeviceSyncConfig().syncMode == OB_MULTI_DEVICE_SYNC_MODE_SOFTWARE_TRIGGERING) {
                    swTriggerDevs.push_back(dev);
                }
            }
            catch(ob::Error &e) {
                std::cerr << "getMultiDeviceSyncConfig failed: " << e.what() << std::endl;
            }
        }
        if(swTriggerDevs.empty()) {
            std::cout << "No SOFTWARE_TRIGGERING device, skip manual trigger." << std::endl;
            return;
        }
        std::cout << "Manual trigger..." << std::endl;
        for(auto &dev: swTriggerDevs) {
            try {
                dev->triggerCapture();
            }
            catch(ob::Error &e) {
                std::cerr << "triggerCapture failed: " << e.what() << std::endl;
            }
        }
    }
    else if(key == 's' || key == 'S') {
        syncStreamingDeviceClocks();
    }
}

void shutdownStreams() {
    for(auto &holder: pipelineHolderList) {
        holder->stopStream();
    }
    gTimestampBuffer.setRecording(false);
    gTimestampBuffer.release();

    std::cout << "\n========== Device Info (Stop) ==========" << std::endl;
    for(auto &dev: streamDevList) {
        try {
            auto info = dev->getDeviceInfo();
            std::cout << "  SN: " << info->serialNumber() << ", Name: " << info->name() << std::endl;
        }
        catch(const ob::Error &) {
        }
    }
    std::cout << "========================================\n" << std::endl;

    pipelineHolderList.clear();
    streamDevList.clear();
    configDevList.clear();
    deviceConfigList.clear();
}

bool isSameMoment(const std::vector<LatchedTs> &ts, int64_t halfGapUs, bool useGlobal) {
    if(halfGapUs <= 0 || ts.empty()) {
        return false;
    }
    int64_t ref    = 0;
    bool    hasRef = false;
    for(auto &t: ts) {
        uint64_t v = useGlobal ? t.global : t.frame;
        if(v != 0) {
            ref    = (int64_t)v;
            hasRef = true;
            break;
        }
    }
    if(!hasRef) {
        return false;
    }
    for(auto &t: ts) {
        uint64_t v = useGlobal ? t.global : t.frame;
        if(v == 0) {
            return false;
        }
        int64_t d = (int64_t)v - ref;
        if(d < 0) {
            d = -d;
        }
        if(d > halfGapUs) {
            return false;
        }
    }
    return true;
}

static bool sameLatchedTs(const std::vector<LatchedTs> &a, const std::vector<LatchedTs> &b) {
    if(a.size() != b.size()) {
        return false;
    }
    for(size_t i = 0; i < a.size(); ++i) {
        if(a[i].frame != b[i].frame || a[i].global != b[i].global || a[i].system != b[i].system) {
            return false;
        }
    }
    return true;
}

void printSyncMonitor(const std::unordered_map<std::string, std::vector<LatchedTs>> &timestamps, int64_t halfGapUs, bool useGlobal,
                      std::unordered_map<std::string, std::vector<LatchedTs>> &lastPrinted) {
    for(auto &entry: timestamps) {
        auto &last = lastPrinted[entry.first];
        if(!isSameMoment(entry.second, halfGapUs, useGlobal) || sameLatchedTs(entry.second, last)) {
            continue;
        }
        std::cout << "Sync monitor [" << entry.first << "]" << std::endl;
        for(size_t i = 0; i < entry.second.size(); ++i) {
            const auto &ts = entry.second[i];
            std::cout << "  Device#" << i << ": frame=" << ts.frame << ", global=" << ts.global << ", system=" << ts.system << std::endl;
        }
        last = entry.second;
    }
}

int testMultiDeviceSync(bool headless) {
    // Keep the callback state alive until all pipelines stop, including on error.
    std::vector<std::shared_ptr<ob::FrameSet>> latestFrames;
    std::vector<std::mutex>                    frameMutexes;
    try {
        if(deviceConfigList.empty() && !loadConfigFile()) {
            return -1;
        }
        if(streamDevList.empty()) {
            auto devList  = context.queryDeviceList();
            auto devCount = devList->deviceCount();
            for(const auto &config: deviceConfigList) {
                auto deviceIndex = devCount;
                for(uint32_t i = 0; i < devCount; ++i) {
                    if(strcmpNocase(devList->getSerialNumber(i), config->deviceSN.c_str()) == 0) {
                        deviceIndex = i;
                        break;
                    }
                }
                if(deviceIndex == devCount) {
                    throw std::runtime_error("Configured device is not connected: " + config->deviceSN);
                }
                streamDevList.push_back(devList->getDevice(deviceIndex));
            }
        }
        if(streamDevList.empty()) {
            std::cerr << "Device list is empty. Please check device connection state." << std::endl;
            return -1;
        }
        std::cout << "\n========== Device Info (Start) ==========" << std::endl;
        for(auto &dev: streamDevList) {
            auto info = dev->getDeviceInfo();
            std::cout << "  SN: " << info->serialNumber() << ", Name: " << info->name() << ", FW: " << info->firmwareVersion() << std::endl;
        }
        std::cout << "========================================\n" << std::endl;
        quitStreamPreview = false;

        std::vector<std::shared_ptr<ob::Device>> primaryDevices;
        std::vector<std::shared_ptr<ob::Device>> secondaryDevices;
        for(auto &dev: streamDevList) {
            auto sn       = dev->getDeviceInfo()->serialNumber();
            auto configIt = std::find_if(deviceConfigList.begin(), deviceConfigList.end(),
                                         [&](const std::shared_ptr<DeviceConfigInfo> &config) { return strcmpNocase(config->deviceSN.c_str(), sn) == 0; });
            if(configIt != deviceConfigList.end()) {
                if((*configIt)->syncConfig.syncMode == OB_MULTI_DEVICE_SYNC_MODE_PRIMARY) {
                    primaryDevices.push_back(dev);
                }
                else {
                    secondaryDevices.push_back(dev);
                }
            }
            else {
                secondaryDevices.push_back(dev);
            }
        }

        bool useGlobalTimestamp = true;
        for(const auto &device: streamDevList) {
            if(device->isGlobalTimestampSupported()) {
                device->enableGlobalTimestamp(true);
                std::cout << "Enabled global timestamp for device: " << device->getDeviceInfo()->serialNumber() << std::endl;
            }
            else {
                useGlobalTimestamp = false;
                std::cout << "Global timestamp not supported for device: " << device->getDeviceInfo()->serialNumber() << std::endl;
            }
        }
        std::cout << (useGlobalTimestamp ? "Sync monitor: using global timestamp" : "Sync monitor: using device timestamp") << std::endl;

        for(const auto &device: streamDevList) {
            device->enableHeartbeat(gHeartbeatEnable);
            std::cout << "Heartbeat " << (gHeartbeatEnable ? "enabled" : "disabled") << " for device: " << device->getDeviceInfo()->serialNumber() << std::endl;
        }

        syncStreamingDeviceClocks();

        // Start secondary devices first so they wait for the primary trigger
        std::cout << "Secondary devices start..." << std::endl;
        startDeviceStreams(secondaryDevices, 0);

        if(!primaryDevices.empty()) {
            std::cout << "Primary device start..." << std::endl;
            startDeviceStreams(primaryDevices, static_cast<int>(pipelineHolderList.size()));
        }

        if(pipelineHolderList.empty()) {
            throw std::runtime_error("No connected devices match the serial numbers in the configuration.");
        }

        std::vector<std::string>              deviceSNs;
        std::vector<std::vector<std::string>> deviceStreamNames;
        for(auto &h: pipelineHolderList) {
            deviceSNs.push_back(h->getSerialNumber());
            std::vector<std::string> names;
            for(const auto &stream: h->getStreamConfigs()) {
                names.push_back(stream.name);
            }
            deviceStreamNames.push_back(names);
        }
        const std::string outputDir = "./output";
        MKDIR(outputDir.c_str());
        gTimestampBuffer.init(deviceSNs, deviceStreamNames, outputDir);

        // Per-device frame exchange buffers: callback writes, main loop reads
        latestFrames.resize(pipelineHolderList.size());
        frameMutexes = std::vector<std::mutex>(pipelineHolderList.size());

        for(auto &holder: pipelineHolderList) {
            auto *h = holder.get();
            holder->setFrameCallback([h, &latestFrames, &frameMutexes](std::shared_ptr<ob::FrameSet> frameSet) {
                for(const auto &stream: h->getStreamConfigs()) {
                    auto frame = frameSet->getFrame(sensorTypeToFrameType(stream.sensor));
                    if(!frame) {
                        continue;
                    }
                    int64_t frameNum = -1;
                    if(frame->hasMetadata(OB_FRAME_METADATA_TYPE_FRAME_NUMBER)) {
                        frameNum = frame->getMetadataValue(OB_FRAME_METADATA_TYPE_FRAME_NUMBER);
                    }
                    gTimestampBuffer.pushFrame(h->getDeviceIndex(), stream.name, frameNum, frame->getIndex(), frame->getSystemTimeStampUs(),
                                               frame->getTimeStampUs(), frame->getGlobalTimeStampUs());
                }

                // Store latest frame for rendering (thread-safe write)
                size_t renderIdx = static_cast<size_t>(h->getDeviceIndex());
                if(renderIdx < latestFrames.size()) {
                    std::lock_guard<std::mutex> lk(frameMutexes[renderIdx]);
                    latestFrames[renderIdx] = frameSet;
                }
            });
        }

        // Now start all pipelines (callbacks already registered)
        gTimestampBuffer.setRecording(true);
        std::cout << "Starting all device streams..." << std::endl;
        for(auto &holder: pipelineHolderList) {
            holder->startStream();
            if(!holder->isStreaming()) {
                throw std::runtime_error("Could not start streams for device " + holder->getSerialNumber());
            }
        }

        gTimestampBuffer.startBackgroundFlush();

        // Latch timestamps for each configured stream and detect frame rate from the first available video frame.
        auto latchTimestamps = [&](std::unordered_map<std::string, std::vector<LatchedTs>> &timestamps, uint32_t &streamFps, int64_t &halfGapUs) {
            for(size_t i = 0; i < pipelineHolderList.size(); i++) {
                std::shared_ptr<ob::FrameSet> frameSet;
                {
                    std::lock_guard<std::mutex> lk(frameMutexes[i]);
                    frameSet = latestFrames[i];
                }
                if(!frameSet) {
                    continue;
                }

                for(const auto &stream: pipelineHolderList[i]->getStreamConfigs()) {
                    auto frame = frameSet->getFrame(sensorTypeToFrameType(stream.sensor));
                    if(!frame) {
                        continue;
                    }
                    auto &streamTs = timestamps[stream.name];
                    if(streamTs.empty()) {
                        streamTs.resize(pipelineHolderList.size());
                    }
                    streamTs[i] = LatchedTs{ frame->getTimeStampUs(), frame->getGlobalTimeStampUs(), frame->getSystemTimeStampUs() };
                    auto sp     = frame->getStreamProfile();
                    if(sp && sp->is<ob::VideoStreamProfile>()) {
                        if(streamFps == 0) {
                            streamFps = sp->as<ob::VideoStreamProfile>()->getFps();
                            if(streamFps > 0) {
                                halfGapUs = 1000000LL / streamFps / 2;
                            }
                        }
                    }
                }
            }
        };

        std::unordered_map<std::string, std::vector<LatchedTs>> timestamps;
        std::unordered_map<std::string, std::vector<LatchedTs>> lastPrintedTimestamps;
        auto                                                    lastSyncLog = std::chrono::steady_clock::now();
        uint32_t                                                streamFps   = 0;
        int64_t                                                 halfGapUs   = 0;

        if(headless) {
            std::cout << "Headless mode: no preview window. Press Ctrl+C to stop and exit." << std::endl;
            while(!quitStreamPreview.load()) {
                latchTimestamps(timestamps, streamFps, halfGapUs);

                auto now = std::chrono::steady_clock::now();
                if(now - lastSyncLog >= std::chrono::seconds(1)) {
                    lastSyncLog = now;
                    printSyncMonitor(timestamps, halfGapUs, useGlobalTimestamp, lastPrintedTimestamps);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
        else {
            ob_smpl::CVWindow win("MultiDeviceSyncViewer", 1600, 900, ob_smpl::ARRANGE_GRID);
            win.setKeyPrompt("'S': syncDevicesTime, 'T': software trigger, 'ESC': quit");
            win.setKeyPressedCallback(handleKeyPress);
            win.setShowInfo(true);
            win.setShowSyncTimeInfo(true);

            std::vector<std::shared_ptr<const ob::Frame>> renderFrames;
            while(win.run() && !quitStreamPreview.load()) {
                latchTimestamps(timestamps, streamFps, halfGapUs);

                for(size_t i = 0; i < pipelineHolderList.size(); i++) {
                    std::shared_ptr<ob::FrameSet> frameSet;
                    {
                        std::lock_guard<std::mutex> lk(frameMutexes[i]);
                        frameSet = latestFrames[i];
                    }
                    if(!frameSet) {
                        continue;
                    }

                    renderFrames.clear();
                    for(const auto &stream: pipelineHolderList[i]->getStreamConfigs()) {
                        auto frame = frameSet->getFrame(sensorTypeToFrameType(stream.sensor));
                        if(frame) {
                            renderFrames.push_back(frame);
                        }
                    }
                    if(!renderFrames.empty()) {
                        win.pushFramesToView(renderFrames, static_cast<int>(i + 1));
                    }
                }

                auto now = std::chrono::steady_clock::now();
                if(now - lastSyncLog >= std::chrono::seconds(1)) {
                    lastSyncLog = now;
                    printSyncMonitor(timestamps, halfGapUs, useGlobalTimestamp, lastPrintedTimestamps);
                }
            }
        }

        quitStreamPreview = true;
        shutdownStreams();
        return 0;
    }
    catch(ob::Error &e) {
        std::cerr << "function:" << e.getName() << "\nargs:" << e.getArgs() << "\nmessage:" << e.what() << "\nstatus:" << e.getStatus()
                  << "\ntype:" << e.getExceptionType() << std::endl;
        shutdownStreams();
        return -1;
    }
    catch(const std::exception &e) {
        std::cerr << "Error: " << e.what() << std::endl;
        shutdownStreams();
        return -1;
    }
}

std::string readFileContent(const char *filePath) {
    std::ostringstream oss;
    std::ifstream      file(filePath, std::fstream::in);
    if(!file.is_open()) {
        std::cerr << "Failed to open file: " << filePath << std::endl;
        return "";
    }
    oss << file.rdbuf();
    file.close();
    return oss.str();
}

bool loadConfigFile() {
    deviceConfigList.clear();
    std::vector<std::shared_ptr<DeviceConfigInfo>> parsedDeviceConfigList;
    bool                                           parsedHeartbeatEnable = false;
    int                               deviceCount   = 0;
    std::shared_ptr<DeviceConfigInfo> devConfigInfo = nullptr;
    cJSON                            *deviceElem    = nullptr;

    auto content = readFileContent(CONFIG_FILE);
    if(content.empty()) {
        std::cerr << "load config file failed." << std::endl;
        return false;
    }

    cJSON *rootElem = cJSON_Parse(content.c_str());
    if(rootElem == nullptr) {
        const char *errMsg = cJSON_GetErrorPtr();
        if(errMsg) {
            std::cerr << "JSON parse error: " << std::string(errMsg) << std::endl;
        }
        cJSON_Delete(rootElem);
        return false;
    }

    cJSON *heartbeatElem = cJSON_GetObjectItem(rootElem, "heartbeatEnable");
    if(cJSON_IsBool(heartbeatElem)) {
        parsedHeartbeatEnable = (bool)heartbeatElem->valueint;
    }

    cJSON *devicesElem = cJSON_GetObjectItem(rootElem, "devices");
    cJSON_ArrayForEach(deviceElem, devicesElem) {
        devConfigInfo = std::make_shared<DeviceConfigInfo>();
        memset(&devConfigInfo->syncConfig, 0, sizeof(devConfigInfo->syncConfig));
        devConfigInfo->syncConfig.syncMode = OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN;

        cJSON *snElem = cJSON_GetObjectItem(deviceElem, "sn");
        if(cJSON_IsString(snElem) && snElem->valuestring != nullptr) {
            devConfigInfo->deviceSN = std::string(snElem->valuestring);
        }
        cJSON *deviceConfigElem = cJSON_GetObjectItem(deviceElem, "syncConfig");
        if(cJSON_IsObject(deviceConfigElem)) {
            cJSON *numberElem = nullptr;
            cJSON *strElem    = nullptr;
            cJSON *bElem      = nullptr;
            strElem           = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "syncMode");
            if(cJSON_IsString(strElem) && strElem->valuestring != nullptr) {
                try {
                    devConfigInfo->syncConfig.syncMode = stringToOBSyncMode(strElem->valuestring);
                    std::cout << "config[" << (deviceCount++) << "]: SN=" << std::string(devConfigInfo->deviceSN) << ", mode=" << strElem->valuestring
                              << std::endl;
                }
                catch(const std::invalid_argument &e) {
                    std::cerr << "Invalid syncMode '" << strElem->valuestring << "' for device SN: " << devConfigInfo->deviceSN << ". " << e.what()
                              << std::endl;
                    std::cerr << "Valid modes: OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN / "
                                 "STANDALONE / PRIMARY / SECONDARY / SECONDARY_SYNCED / "
                                 "SOFTWARE_TRIGGERING / HARDWARE_TRIGGERING"
                              << std::endl;
                    cJSON_Delete(rootElem);
                    return false;
                }
            }
            numberElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "depthDelayUs");
            if(cJSON_IsNumber(numberElem)) {
                devConfigInfo->syncConfig.depthDelayUs = numberElem->valueint;
            }
            numberElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "colorDelayUs");
            if(cJSON_IsNumber(numberElem)) {
                devConfigInfo->syncConfig.colorDelayUs = numberElem->valueint;
            }
            numberElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "trigger2ImageDelayUs");
            if(cJSON_IsNumber(numberElem)) {
                devConfigInfo->syncConfig.trigger2ImageDelayUs = numberElem->valueint;
            }
            numberElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "triggerOutDelayUs");
            if(cJSON_IsNumber(numberElem)) {
                devConfigInfo->syncConfig.triggerOutDelayUs = numberElem->valueint;
            }
            bElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "triggerOutEnable");
            if(cJSON_IsBool(bElem)) {
                devConfigInfo->syncConfig.triggerOutEnable = (bool)bElem->valueint;
            }
            bElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "framesPerTrigger");
            if(cJSON_IsNumber(bElem)) {
                devConfigInfo->syncConfig.framesPerTrigger = bElem->valueint;
            }
        }

        cJSON *streamConfigElem = cJSON_GetObjectItem(deviceElem, "streamConfig");
        if(!cJSON_IsObject(streamConfigElem)) {
            std::cerr << "Device SN " << devConfigInfo->deviceSN << " must provide a streamConfig object" << std::endl;
            cJSON_Delete(rootElem);
            return false;
        }

        cJSON *streamElem = nullptr;
        cJSON_ArrayForEach(streamElem, streamConfigElem) {
            const char          *sensorName = streamElem->string;
            StreamProfileRequest request;
            request.sensor = streamKeyToSensorType(sensorName);
            if(request.sensor == OB_SENSOR_UNKNOWN) {
                std::cerr << "Unknown stream key '" << sensorName << "' for device SN " << devConfigInfo->deviceSN << std::endl;
                cJSON_Delete(rootElem);
                return false;
            }
            if(!cJSON_IsObject(streamElem)) {
                std::cerr << "Stream profile '" << sensorName << "' must be an object for device SN " << devConfigInfo->deviceSN << std::endl;
                cJSON_Delete(rootElem);
                return false;
            }
            request.name = sensorTypeToName(request.sensor);
            if(std::any_of(devConfigInfo->streams.begin(), devConfigInfo->streams.end(),
                           [&](const StreamProfileRequest &item) { return item.sensor == request.sensor; })) {
                std::cerr << "Duplicate sensor '" << sensorName << "' for device SN " << devConfigInfo->deviceSN << std::endl;
                cJSON_Delete(rootElem);
                return false;
            }
            cJSON *numberElem = cJSON_GetObjectItemCaseSensitive(streamElem, "width");
            if(cJSON_IsNumber(numberElem))
                request.width = numberElem->valueint;
            numberElem = cJSON_GetObjectItemCaseSensitive(streamElem, "height");
            if(cJSON_IsNumber(numberElem))
                request.height = numberElem->valueint;
            numberElem = cJSON_GetObjectItemCaseSensitive(streamElem, "fps");
            if(cJSON_IsNumber(numberElem))
                request.fps = numberElem->valuedouble;
            cJSON *formatElem = cJSON_GetObjectItemCaseSensitive(streamElem, "format");
            if(cJSON_IsString(formatElem) && formatElem->valuestring != nullptr) {
                try {
                    stringToOBFormat(formatElem->valuestring);
                    request.format = formatElem->valuestring;
                }
                catch(const std::invalid_argument &e) {
                    std::cerr << "Invalid format '" << formatElem->valuestring << "' for device SN " << devConfigInfo->deviceSN << ". " << e.what()
                              << std::endl;
                    cJSON_Delete(rootElem);
                    return false;
                }
            }
            devConfigInfo->streams.push_back(request);
        }
        if(devConfigInfo->streams.empty()) {
            std::cerr << "streamConfig must enable at least one stream for device SN " << devConfigInfo->deviceSN << std::endl;
            cJSON_Delete(rootElem);
            return false;
        }

        if(OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN != devConfigInfo->syncConfig.syncMode) {
            parsedDeviceConfigList.push_back(devConfigInfo);
        }
        else {
            std::cerr << "Invalid sync mode of deviceSN: " << devConfigInfo->deviceSN << std::endl;
        }
        devConfigInfo = nullptr;
    }
    cJSON_Delete(rootElem);
    deviceConfigList = std::move(parsedDeviceConfigList);
    gHeartbeatEnable = parsedHeartbeatEnable;
    std::cout << "config: heartbeatEnable=" << (gHeartbeatEnable ? "true" : "false") << std::endl;
    return true;
}

OBSensorType streamKeyToSensorType(const std::string &streamKey) {
    static const std::unordered_map<std::string, OBSensorType> sensorTypes = {
        { "depth", OB_SENSOR_DEPTH }, { "color", OB_SENSOR_COLOR },     { "color_left", OB_SENSOR_COLOR_LEFT }, { "color_right", OB_SENSOR_COLOR_RIGHT },
        { "ir", OB_SENSOR_IR },       { "ir_left", OB_SENSOR_IR_LEFT }, { "ir_right", OB_SENSOR_IR_RIGHT },     { "confidence", OB_SENSOR_CONFIDENCE },
    };
    auto it = sensorTypes.find(streamKey);
    return it != sensorTypes.end() ? it->second : OB_SENSOR_UNKNOWN;
}

OBMultiDeviceSyncMode stringToOBSyncMode(const std::string &modeString) {
    static const std::unordered_map<std::string, OBMultiDeviceSyncMode> syncModeMap = {
        { "OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN", OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN },
        { "OB_MULTI_DEVICE_SYNC_MODE_STANDALONE", OB_MULTI_DEVICE_SYNC_MODE_STANDALONE },
        { "OB_MULTI_DEVICE_SYNC_MODE_PRIMARY", OB_MULTI_DEVICE_SYNC_MODE_PRIMARY },
        { "OB_MULTI_DEVICE_SYNC_MODE_SECONDARY", OB_MULTI_DEVICE_SYNC_MODE_SECONDARY },
        { "OB_MULTI_DEVICE_SYNC_MODE_SECONDARY_SYNCED", OB_MULTI_DEVICE_SYNC_MODE_SECONDARY_SYNCED },
        { "OB_MULTI_DEVICE_SYNC_MODE_SOFTWARE_TRIGGERING", OB_MULTI_DEVICE_SYNC_MODE_SOFTWARE_TRIGGERING },
        { "OB_MULTI_DEVICE_SYNC_MODE_HARDWARE_TRIGGERING", OB_MULTI_DEVICE_SYNC_MODE_HARDWARE_TRIGGERING }
    };
    auto it = syncModeMap.find(modeString);
    if(it != syncModeMap.end()) {
        return it->second;
    }
    std::stringstream ss;
    ss << "Unrecognized sync mode: " << modeString;
    throw std::invalid_argument(ss.str());
}

std::string OBSyncModeToString(const OBMultiDeviceSyncMode syncMode) {
    static const std::unordered_map<OBMultiDeviceSyncMode, std::string> modeToStringMap = {
        { OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN, "OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN" },
        { OB_MULTI_DEVICE_SYNC_MODE_STANDALONE, "OB_MULTI_DEVICE_SYNC_MODE_STANDALONE" },
        { OB_MULTI_DEVICE_SYNC_MODE_PRIMARY, "OB_MULTI_DEVICE_SYNC_MODE_PRIMARY" },
        { OB_MULTI_DEVICE_SYNC_MODE_SECONDARY, "OB_MULTI_DEVICE_SYNC_MODE_SECONDARY" },
        { OB_MULTI_DEVICE_SYNC_MODE_SECONDARY_SYNCED, "OB_MULTI_DEVICE_SYNC_MODE_SECONDARY_SYNCED" },
        { OB_MULTI_DEVICE_SYNC_MODE_SOFTWARE_TRIGGERING, "OB_MULTI_DEVICE_SYNC_MODE_SOFTWARE_TRIGGERING" },
        { OB_MULTI_DEVICE_SYNC_MODE_HARDWARE_TRIGGERING, "OB_MULTI_DEVICE_SYNC_MODE_HARDWARE_TRIGGERING" }
    };

    auto it = modeToStringMap.find(syncMode);
    if(it != modeToStringMap.end()) {
        return it->second;
    }
    std::stringstream ss;
    ss << "Unmapped sync mode value: " << static_cast<int>(syncMode) << ". Please check the sync mode value.";
    throw std::invalid_argument(ss.str());
}

int strcmpNocase(const char *str0, const char *str1) {
#if defined(WIN32) || defined(_WIN32) || defined(__WIN32__) || defined(__NT__)
    return _strcmpi(str0, str1);
#else
    return strcasecmp(str0, str1);
#endif
}

void onSigint(int) {
    quitStreamPreview.store(true);
}
