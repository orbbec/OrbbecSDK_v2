#include "PipelineHolder.hpp"
#include <iostream>
#include <stdexcept>
#include <unordered_map>

OBFormat stringToOBFormat(const std::string &formatString) {
    static const std::unordered_map<std::string, OBFormat> formatMap = {
        { "OB_FORMAT_ANY", OB_FORMAT_ANY },     { "OB_FORMAT_UNKNOWN", OB_FORMAT_UNKNOWN },
        { "OB_FORMAT_YUYV", OB_FORMAT_YUYV },   { "OB_FORMAT_YUY2", OB_FORMAT_YUY2 },
        { "OB_FORMAT_UYVY", OB_FORMAT_UYVY },   { "OB_FORMAT_NV12", OB_FORMAT_NV12 },
        { "OB_FORMAT_NV21", OB_FORMAT_NV21 },   { "OB_FORMAT_MJPG", OB_FORMAT_MJPG },
        { "OB_FORMAT_H264", OB_FORMAT_H264 },   { "OB_FORMAT_H265", OB_FORMAT_H265 },
        { "OB_FORMAT_Y16", OB_FORMAT_Y16 },     { "OB_FORMAT_Y8", OB_FORMAT_Y8 },
        { "OB_FORMAT_Y10", OB_FORMAT_Y10 },     { "OB_FORMAT_Y11", OB_FORMAT_Y11 },
        { "OB_FORMAT_Y12", OB_FORMAT_Y12 },     { "OB_FORMAT_GRAY", OB_FORMAT_GRAY },
        { "OB_FORMAT_HEVC", OB_FORMAT_HEVC },   { "OB_FORMAT_I420", OB_FORMAT_I420 },
        { "OB_FORMAT_POINT", OB_FORMAT_POINT }, { "OB_FORMAT_RGB_POINT", OB_FORMAT_RGB_POINT },
        { "OB_FORMAT_RLE", OB_FORMAT_RLE },     { "OB_FORMAT_RGB", OB_FORMAT_RGB },
        { "OB_FORMAT_BGR", OB_FORMAT_BGR },     { "OB_FORMAT_Y14", OB_FORMAT_Y14 },
        { "OB_FORMAT_BGRA", OB_FORMAT_BGRA },   { "OB_FORMAT_Z16", OB_FORMAT_Z16 },
        { "OB_FORMAT_YV12", OB_FORMAT_YV12 },   { "OB_FORMAT_BA81", OB_FORMAT_BA81 },
        { "OB_FORMAT_RGBA", OB_FORMAT_RGBA },   { "OB_FORMAT_BYR2", OB_FORMAT_BYR2 },
        { "OB_FORMAT_RW16", OB_FORMAT_RW16 },   { "OB_FORMAT_RW10", OB_FORMAT_RW10 },
        { "OB_FORMAT_Y12C4", OB_FORMAT_Y12C4 },
    };
    auto it = formatMap.find(formatString);
    if(it != formatMap.end()) {
        return it->second;
    }
    throw std::invalid_argument("Unrecognized stream format: " + formatString);
}

PipelineHolder::PipelineHolder(std::shared_ptr<ob::Device> device, int deviceIndex) : device_(device), deviceIndex_(deviceIndex) {
    if(device_) {
        pipeline_ = std::make_shared<ob::Pipeline>(device_);
        deviceSN_ = device_->getDeviceInfo()->serialNumber();
    }
}

PipelineHolder::~PipelineHolder() {
    stopStream();
}

void PipelineHolder::setFrameCallback(FrameCallback cb) {
    userCallback_ = cb;
}

void PipelineHolder::setStreamConfigs(const std::vector<StreamProfileRequest> &streams) {
    streamRequests_ = streams;
}

std::string sensorTypeToName(OBSensorType sensor) {
    switch(sensor) {
    case OB_SENSOR_DEPTH:
        return "depth";
    case OB_SENSOR_COLOR:
        return "color";
    case OB_SENSOR_COLOR_LEFT:
        return "color_left";
    case OB_SENSOR_COLOR_RIGHT:
        return "color_right";
    case OB_SENSOR_IR:
        return "ir";
    case OB_SENSOR_IR_LEFT:
        return "ir_left";
    case OB_SENSOR_IR_RIGHT:
        return "ir_right";
    case OB_SENSOR_CONFIDENCE:
        return "confidence";
    default:
        throw std::invalid_argument("Unsupported sensor type: " + std::to_string(static_cast<int>(sensor)));
    }
}

OBFrameType sensorTypeToFrameType(OBSensorType sensor) {
    switch(sensor) {
    case OB_SENSOR_DEPTH:
        return OB_FRAME_DEPTH;
    case OB_SENSOR_COLOR:
        return OB_FRAME_COLOR;
    case OB_SENSOR_COLOR_LEFT:
        return OB_FRAME_COLOR_LEFT;
    case OB_SENSOR_COLOR_RIGHT:
        return OB_FRAME_COLOR_RIGHT;
    case OB_SENSOR_IR:
        return OB_FRAME_IR;
    case OB_SENSOR_IR_LEFT:
        return OB_FRAME_IR_LEFT;
    case OB_SENSOR_IR_RIGHT:
        return OB_FRAME_IR_RIGHT;
    case OB_SENSOR_CONFIDENCE:
        return OB_FRAME_CONFIDENCE;
    default:
        throw std::invalid_argument("Unsupported sensor type: " + std::to_string(static_cast<int>(sensor)));
    }
}

const std::vector<StreamProfileRequest> &PipelineHolder::getStreamConfigs() const {
    return streamRequests_;
}

void PipelineHolder::startStream() {
    if(streaming_.load() || !pipeline_) {
        return;
    }

    try {
        if(streamRequests_.empty()) {
            throw std::invalid_argument("No streams configured for device " + deviceSN_);
        }
        std::shared_ptr<ob::Config> config = std::make_shared<ob::Config>();
        for(const auto &request: streamRequests_) {
            OBFormat format = request.format.empty() ? OB_FORMAT_ANY : stringToOBFormat(request.format);
            config->enableVideoStream(request.sensor, request.width, request.height, static_cast<uint32_t>(request.fps), format);
        }

        pipeline_->start(config, [this](std::shared_ptr<ob::FrameSet> frameSet) { onFrameSet(frameSet); });

        streaming_ = true;
        std::cout << "startStream: " << deviceSN_ << " (device #" << deviceIndex_ << ")" << std::endl;
    }
    catch(ob::Error &e) {
        std::cerr << "starting stream failed: " << deviceSN_ << std::endl;
        std::cerr << "function:" << e.getName() << "\nargs:" << e.getArgs() << "\nmessage:" << e.what() << "\nstatus:" << e.getStatus() << "\ntype:" << e.getExceptionType() << std::endl;
    }
    catch(const std::exception &e) {
        std::cerr << "starting stream failed: " << deviceSN_ << ", " << e.what() << std::endl;
    }
}

void PipelineHolder::onFrameSet(std::shared_ptr<ob::FrameSet> frameSet) {
    if(!frameSet) {
        return;
    }
    {
        std::lock_guard<std::mutex> lk(frameMutex_);
        latestFrameSet_ = frameSet;
    }
    if(userCallback_) {
        userCallback_(frameSet);
    }
}

std::shared_ptr<ob::FrameSet> PipelineHolder::getLatestFrameSet() {
    std::lock_guard<std::mutex> lk(frameMutex_);
    return latestFrameSet_;
}

void PipelineHolder::stopStream() {
    if(!streaming_.exchange(false) || !pipeline_) {
        return;
    }

    try {
        std::cout << "stopStream: " << deviceSN_ << " (device #" << deviceIndex_ << ")" << std::endl;
        pipeline_->stop();
    }
    catch(ob::Error &e) {
        std::cerr << "stopping stream failed: " << deviceSN_ << std::endl;
        std::cerr << "function:" << e.getName() << "\nargs:" << e.getArgs() << "\nmessage:" << e.what() << "\nstatus:" << e.getStatus() << "\ntype:" << e.getExceptionType() << std::endl;
    }

    std::lock_guard<std::mutex> lk(frameMutex_);
    latestFrameSet_.reset();
}
