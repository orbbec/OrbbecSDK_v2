// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "Frame.hpp"
#include "logger/Logger.hpp"
#include "utils/Utils.hpp"
#include "stream/StreamProfile.hpp"
#include "frame/FrameMemoryPool.hpp"
#include "frame/FrameBufferManager.hpp"

namespace libobsensor {

int64_t IFrameMetadataParser::getValue(const Frame &frame) {
    return getValue(frame.getMetadata(), frame.getMetadataSize());
}

FrameBackendLifeSpan::FrameBackendLifeSpan()
    : logger_(Logger::getInstance()), memoryPool_(FrameMemoryPool::getInstance()), memoryAllocator_(FrameMemoryAllocator::getInstance()) {}

FrameBackendLifeSpan::~FrameBackendLifeSpan() {
    memoryAllocator_.reset();
    memoryPool_.reset();
    logger_.reset();
}

Frame::Frame(uint8_t *data, size_t dataBufSize, OBFrameType type, FrameBufferReclaimFunc bufferReclaimFunc)
    : dataSize_(dataBufSize),
      number_(0),
      timeStampUsec_(0),
      systemTimeStampUsec_(0),
      steadyTimeStampUsec_(0),
      globalTimeStampUsec_(0),
      metadataSize_(0),
      metadata_{},
      metadataPhasers_(nullptr),
      streamProfile_(nullptr),
      frameToken_(0),
      deviceInfo_(nullptr),
      type_(type),
      frameData_(data),
      dataBufSize_(dataBufSize),
      bufferReclaimFunc_(bufferReclaimFunc) {}

Frame::Frame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc) : Frame(data, dataBufSize, OB_FRAME_UNKNOWN, bufferReclaimFunc) {}

Frame::~Frame() noexcept {
    if(bufferReclaimFunc_) {
        bufferReclaimFunc_();
    }
    else {
        delete[] frameData_;
    }
}

OBFrameType Frame::getType() const {
    return type_;
}

OBFormat Frame::getFormat() const {
    if(!streamProfile_) {
        return OB_FORMAT_UNKNOWN;
    }
    return streamProfile_->getFormat();
}

uint64_t Frame::getNumber() const {
    return number_;
}

void Frame::setNumber(const uint64_t number) {
    number_ = number;
}

size_t Frame::getDataSize() const {
    return dataSize_;
}

void Frame::setDataSize(size_t dataSize) {
    dataSize_ = dataSize;
}

const uint8_t *Frame::getData() const {
    return frameData_;
}

uint8_t *Frame::getDataMutable() const {
    return const_cast<uint8_t *>(frameData_);
}

void Frame::updateData(const uint8_t *data, size_t dataSize) {
    if(dataSize > dataBufSize_) {
        THROW_MEMORY_EXCEPTION(utils::string::to_string() << "Update data size(" << dataSize << ") > data buffer size! (" << dataBufSize_ << ")");
    }
    dataSize_ = dataSize;
    memcpy(const_cast<uint8_t *>(frameData_), data, dataSize);
}

uint64_t Frame::getTimeStampUsec() const {
    return timeStampUsec_;
}

void Frame::setTimeStampUsec(uint64_t ts) {
    timeStampUsec_ = ts;
}

uint64_t Frame::getSystemTimeStampUsec() const {
    return systemTimeStampUsec_;
}

void Frame::setSystemTimeStampUsec(uint64_t ts) {
    systemTimeStampUsec_ = ts;
}

uint64_t Frame::getSteadyTimeStampUsec() const {
    return steadyTimeStampUsec_;
}

void Frame::setSteadyTimeStampUsec(uint64_t ts) {
    steadyTimeStampUsec_ = ts;
}

uint64_t Frame::getGlobalTimeStampUsec() const {
    return globalTimeStampUsec_;
}

void Frame::setGlobalTimeStampUsec(uint64_t ts) {
    globalTimeStampUsec_ = ts;
}

bool Frame::isDeviceTimestampFromHost() const {
    return deviceTimestampFromHost_;
}

void Frame::setDeviceTimestampFromHost(bool enable) {
    deviceTimestampFromHost_ = enable;
}

uint32_t VideoFrame::getFps() const {
    if(!streamProfile_) {
        THROW_INVALID_DATA_EXCEPTION("Error: this frame dose not have a stream profile!");
    }
    if(!streamProfile_->is<VideoStreamProfile>()) {
        THROW_INVALID_DATA_EXCEPTION("Error! A VideoFrame contain a non-video stream profile!");
    }
    return streamProfile_->as<VideoStreamProfile>()->getFps();
}

uint32_t VideoFrame::getWidth() const {
    if(!streamProfile_) {
        THROW_INVALID_DATA_EXCEPTION("Error: this frame dose not have a stream profile!");
    }
    if(!streamProfile_->is<const VideoStreamProfile>()) {
        THROW_INVALID_DATA_EXCEPTION("Error! A VideoFrame contain a non-video stream profile!");
    }
    return streamProfile_->as<VideoStreamProfile>()->getWidth();
}

uint32_t VideoFrame::getHeight() const {
    if(!streamProfile_) {
        THROW_INVALID_DATA_EXCEPTION("Error: this frame dose not have a stream profile!");
    }
    if(!streamProfile_->is<VideoStreamProfile>()) {
        THROW_INVALID_DATA_EXCEPTION("Error! A VideoFrame contain a non-video stream profile!");
    }
    return streamProfile_->as<VideoStreamProfile>()->getHeight();
}

uint32_t VideoFrame::getStride() const {
    if(stride_ > 0) {
        return stride_;
    }
    auto format = getFormat();
    auto width  = getWidth();
    return utils::calcDefaultStrideBytes(format, width);
}

void VideoFrame::setStride(uint32_t stride) {
    stride_ = stride;
}

size_t Frame::getMetadataSize() const {
    return metadataSize_;
}

void Frame::setMetadataSize(size_t metadataSize) {
    timestampMetadataValid_ = sensorTimestampMetadataValid_ = false;
    metadataSize_                                           = metadataSize;
}

void Frame::updateMetadata(const uint8_t *metadata, size_t metadataSize) {
    if(metadataSize > 0 && metadata == nullptr) {
        // In the try_read_metadata() function, metadata may be empty.
        THROW_MEMORY_EXCEPTION("Metadata is null!");
    }
    if(metadataSize > sizeof(metadata_)) {
        THROW_MEMORY_EXCEPTION("Metadata size is too large!");
    }
    timestampMetadataValid_ = sensorTimestampMetadataValid_ = false;
    memcpy(metadata_, metadata, metadataSize);
    metadataSize_ = metadataSize;
}

void Frame::appendMetadata(const uint8_t *metadata, size_t metadataSize) {
    if(metadataSize > 0 && metadata == nullptr) {
        // In the try_read_metadata() function, metadata may be empty.
        THROW_MEMORY_EXCEPTION("Metadata is null!");
    }
    if(metadataSize_ + metadataSize > sizeof(metadata_)) {
        THROW_MEMORY_EXCEPTION("Metadata size is too large!");
    }
    timestampMetadataValid_ = sensorTimestampMetadataValid_ = false;
    memcpy(metadata_ + metadataSize_, metadata, metadataSize);
    metadataSize_ += metadataSize;
}

const uint8_t *Frame::getMetadata() const {
    return metadata_;
}

uint8_t *Frame::getMetadataMutable() const {
    timestampMetadataValid_ = sensorTimestampMetadataValid_ = false;
    return const_cast<uint8_t *>(metadata_);
}

void Frame::registerMetadataParsers(std::shared_ptr<IFrameMetadataParserContainer> parsers) {
    timestampMetadataValid_ = sensorTimestampMetadataValid_ = false;
    metadataPhasers_                                        = parsers;
}

bool Frame::hasMetadata(OBFrameMetadataType type) const {
    if(!metadataPhasers_) {
        return false;
    }
    if(!metadataPhasers_->isContained(type)) {
        return false;
    }
    auto parser = metadataPhasers_->get(type);
    return parser->isSupported(metadata_, metadataSize_);
}

int64_t Frame::getMetadataValue(OBFrameMetadataType type) const {
    if(!metadataPhasers_) {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION(utils::string::to_string()
                                              << "Metadata phasers are not registered! Unsupported to get metadata for type: " << type);
    }
    if(type == OB_FRAME_METADATA_TYPE_TIMESTAMP && timestampMetadataValid_) {
        return timestampMetadata_;
    }
    if(type == OB_FRAME_METADATA_TYPE_SENSOR_TIMESTAMP && sensorTimestampMetadataValid_) {
        return sensorTimestampMetadata_;
    }
    auto parser = metadataPhasers_->get(type);
    if(!parser->isSupported(metadata_, metadataSize_)) {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION(utils::string::to_string() << "Current metadata does not contain metadata for type: " << type);
    }
    return parser->getValue(*this);
}

void Frame::cacheTimestampMetadata(OBFrameMetadataType type) {
    if(type == OB_FRAME_METADATA_TYPE_TIMESTAMP) {
        const auto value        = getMetadataValue(type);
        timestampMetadata_      = value;
        timestampMetadataValid_ = true;
    }
    else if(type == OB_FRAME_METADATA_TYPE_SENSOR_TIMESTAMP) {
        // Sensor parsers may depend on TIMESTAMP. Resolve it once before deriving the sensor value.
        if(hasMetadata(OB_FRAME_METADATA_TYPE_TIMESTAMP) && !timestampMetadataValid_) {
            cacheTimestampMetadata(OB_FRAME_METADATA_TYPE_TIMESTAMP);
        }
        const auto value              = getMetadataValue(type);
        sensorTimestampMetadata_      = value;
        sensorTimestampMetadataValid_ = true;
    }
    else {
        THROW_INVALID_PARAM_EXCEPTION("Only timestamp metadata can be cached");
    }
}

void Frame::setAuthToken(uint64_t token) {
    frameToken_ = token;
}

uint64_t Frame::getAuthToken() const {
    return frameToken_;
}

void Frame::setDeviceInfo(std::shared_ptr<const DeviceInfo> info) {
    deviceInfo_ = std::move(info);
}

std::shared_ptr<const DeviceInfo> Frame::getDeviceInfo() const {
    return deviceInfo_;
}

std::shared_ptr<const StreamProfile> Frame::getStreamProfile() const {
    return streamProfile_;
}

void Frame::setStreamProfile(std::shared_ptr<const StreamProfile> streamProfile) {
    streamProfile_ = streamProfile;
}

void Frame::copyInfoFromOther(const std::shared_ptr<const Frame> otherFrame) {
    if(otherFrame.get() == this) {
        return;
    }
    number_                  = otherFrame->number_;
    timeStampUsec_           = otherFrame->timeStampUsec_;
    systemTimeStampUsec_     = otherFrame->systemTimeStampUsec_;
    steadyTimeStampUsec_     = otherFrame->steadyTimeStampUsec_;
    globalTimeStampUsec_     = otherFrame->globalTimeStampUsec_;
    deviceTimestampFromHost_ = otherFrame->deviceTimestampFromHost_;

    metadataSize_ = otherFrame->metadataSize_;
    memcpy(metadata_, otherFrame->metadata_, metadataSize_);
    metadataPhasers_              = otherFrame->metadataPhasers_;
    timestampMetadata_            = otherFrame->timestampMetadata_;
    sensorTimestampMetadata_      = otherFrame->sensorTimestampMetadata_;
    timestampMetadataValid_       = otherFrame->timestampMetadataValid_;
    sensorTimestampMetadataValid_ = otherFrame->sensorTimestampMetadataValid_;
    frameToken_                   = otherFrame->frameToken_;
    deviceInfo_                   = otherFrame->deviceInfo_;
}

size_t Frame::getDataBufSize() const {
    return dataBufSize_;
}

VideoFrame::VideoFrame(uint8_t *data, size_t dataBufSize, OBFrameType type, FrameBufferReclaimFunc bufferReclaimFunc)
    : Frame(data, dataBufSize, type, bufferReclaimFunc), pixelType_(OB_PIXEL_UNKNOWN), availablePixelBitSize_(0) {}

void VideoFrame::setPixelType(OBPixelType pixelType) {
    pixelType_ = pixelType;
}

OBPixelType VideoFrame::getPixelType() const {
    return pixelType_;
}

VideoFrame::VideoFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : Frame(data, dataBufSize, OB_FRAME_VIDEO, bufferReclaimFunc), pixelType_(OB_PIXEL_UNKNOWN), availablePixelBitSize_(0) {}

uint8_t VideoFrame::getPixelAvailableBitSize() const {
    if(availablePixelBitSize_ == 0) {
        auto format = getFormat();
        return static_cast<uint8_t>(utils::getBytesPerPixel(format) * 8);
    }
    return availablePixelBitSize_;
}

void VideoFrame::setPixelAvailableBitSize(uint8_t bitSize) {
    availablePixelBitSize_ = bitSize;
}

void VideoFrame::copyInfoFromOther(std::shared_ptr<const Frame> sourceFrame) {
    Frame::copyInfoFromOther(sourceFrame);
    if(sourceFrame->is<VideoFrame>()) {
        auto vf                = sourceFrame->as<VideoFrame>();
        pixelType_             = vf->pixelType_;
        availablePixelBitSize_ = vf->availablePixelBitSize_;
        stride_                = vf->stride_;
        hardwareD2CAligned_    = vf->hardwareD2CAligned_;
    }
}

ColorFrame::ColorFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : VideoFrame(data, dataBufSize, OB_FRAME_COLOR, bufferReclaimFunc) {}

ColorLeftFrame::ColorLeftFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : VideoFrame(data, dataBufSize, OB_FRAME_COLOR_LEFT, bufferReclaimFunc) {}

ColorRightFrame::ColorRightFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : VideoFrame(data, dataBufSize, OB_FRAME_COLOR_RIGHT, bufferReclaimFunc) {}

DepthFrame::DepthFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : VideoFrame(data, dataBufSize, OB_FRAME_DEPTH, bufferReclaimFunc), valueScale_(1.0f) {
    setPixelType(OB_PIXEL_DEPTH);  // set default pixel type to OB_PIXEL_DEPTH
}

void DepthFrame::setValueScale(float valueScale) {
    valueScale_ = valueScale;
}

float DepthFrame::getValueScale() const {
    return valueScale_;
}

void DepthFrame::setMaxValidDepthValue(uint16_t maxDepthValue) {
    maxValidDepthValue_ = maxDepthValue;
}

uint16_t DepthFrame::getMaxValidDepthValue() const {
    return maxValidDepthValue_;
}

void DepthFrame::copyInfoFromOther(std::shared_ptr<const Frame> sourceFrame) {
    VideoFrame::copyInfoFromOther(sourceFrame);
    if(sourceFrame->is<DepthFrame>()) {
        auto df             = sourceFrame->as<DepthFrame>();
        valueScale_         = df->valueScale_;
        maxValidDepthValue_ = df->maxValidDepthValue_;
    }
}

ConfidenceFrame::ConfidenceFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : VideoFrame(data, dataBufSize, OB_FRAME_CONFIDENCE, bufferReclaimFunc) {}

IRFrame::IRFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc, OBFrameType frameType)
    : VideoFrame(data, dataBufSize, frameType, bufferReclaimFunc) {}

IRLeftFrame::IRLeftFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : IRFrame(data, dataBufSize, bufferReclaimFunc, OB_FRAME_IR_LEFT) {}

IRRightFrame::IRRightFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : IRFrame(data, dataBufSize, bufferReclaimFunc, OB_FRAME_IR_RIGHT) {}

PointsFrame::PointsFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : Frame(data, dataBufSize, OB_FRAME_POINTS, bufferReclaimFunc), coordValueScale_(0), width_(0), height_(0) {}

void PointsFrame::setCoordinateValueScale(float valueScale) {
    coordValueScale_ = valueScale;
}

float PointsFrame::getCoordinateValueScale() const {
    return coordValueScale_;
}

void PointsFrame::setWidth(uint32_t width) {
    width_ = width;
}
uint32_t PointsFrame::getWidth() const {
    return width_;
}

void PointsFrame::setHeight(uint32_t height) {
    height_ = height;
}
uint32_t PointsFrame::getHeight() const {
    return height_;
}

AccelFrame::AccelFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : Frame(data, dataBufSize, OB_FRAME_ACCEL, bufferReclaimFunc) {}

OBAccelValue AccelFrame::value() const {
    return *(OBAccelValue *)getData();
}

float AccelFrame::temperature() const {
    return ((AccelFrame::Data *)getData())->temp;
}

GyroFrame::GyroFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : Frame(data, dataBufSize, OB_FRAME_GYRO, bufferReclaimFunc) {}

OBGyroValue GyroFrame ::value() const {
    return *(OBGyroValue *)getData();
}

float GyroFrame ::temperature() const {
    return ((GyroFrame::Data *)getData())->temp;
}

LiDARPointsFrame::LiDARPointsFrame(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc)
    : Frame(data, dataBufSize, OB_FRAME_LIDAR_POINTS, bufferReclaimFunc) {}

FrameSet::FrameSet(uint8_t *data, size_t dataBufSize, FrameBufferReclaimFunc bufferReclaimFunc) : Frame(data, dataBufSize, OB_FRAME_SET, bufferReclaimFunc) {}

FrameSet::~FrameSet() noexcept {
    clearAllFrame();
}

uint32_t FrameSet::getCount() const {
    uint32_t frameCnt = 0;
    foreachFrame([&](void *item) {
        auto pFrame = (std::shared_ptr<const Frame> *)item;
        if(*pFrame) {
            frameCnt++;
        }
        return false;
    });
    return frameCnt;
}

std::shared_ptr<const Frame> FrameSet::getFrame(OBFrameType frameType) const {
    std::shared_ptr<const Frame> frame;
    foreachFrame([&](void *item) {
        auto pFrame = (std::shared_ptr<const Frame> *)item;
        if(*pFrame && (*pFrame)->getType() == frameType) {
            frame = *pFrame;
            return true;
        }
        return false;
    });
    return frame;
}

std::shared_ptr<const Frame> FrameSet::getFrame(int index) const {
    std::shared_ptr<const Frame> frame;
    size_t                       itemSize = sizeof(std::shared_ptr<const Frame>);
    auto                         itemCnt  = getDataBufSize() / itemSize;
    if(index >= (int)itemCnt) {
        THROW_INVALID_PARAM_EXCEPTION("FrameSet::getFrame() index out of range");
    }
    auto pItem = getData();
    pItem += itemSize * index;
    auto pFrame = (std::shared_ptr<Frame> *)pItem;
    frame       = *pFrame;
    return frame;
}

std::shared_ptr<Frame> FrameSet::getFrameMutable(OBFrameType frameType) const {
    auto frame = getFrame(frameType);
    return std::const_pointer_cast<Frame>(frame);
}

std::shared_ptr<Frame> FrameSet::getFrameMutable(int index) const {
    auto frame = getFrame(index);
    return std::const_pointer_cast<Frame>(frame);
}

// It is recommended to use the rvalue reference interface. If you have a need, you can uncomment the following
// void FrameSet::pushFrame(ob_frame_type type, std::shared_ptr<Frame> frame) {
// pushFrame(std::move(frame));
// }

void FrameSet::pushFrame(std::shared_ptr<const Frame> &&frame) {
    OBFrameType type = frame->getType();
    foreachFrame([&](void *item) {
        auto pFrame = (std::shared_ptr<const Frame> *)item;
        if(*pFrame && (*pFrame)->getType() == type) {
            (*pFrame).reset();
            *pFrame = nullptr;
            // LOG( ERROR ) << "The reason for dropping frames is to wait for another frame. Drop Frame type=" << type;
        }
        if(!(*pFrame)) {
            *pFrame = frame;
            return true;
        }
        return false;
    });
}

void FrameSet::clearAllFrame() {
    foreachFrame([](void *item) {
        auto pFrame = (std::shared_ptr<Frame> *)item;
        if(*pFrame) {
            (*pFrame).reset();
        }
        *pFrame = nullptr;
        return false;
    });
}

void FrameSet::foreachFrame(ForeachBack foreachBack) const {
    uint32_t itemSize = sizeof(std::shared_ptr<Frame>);
    auto     itemCnt  = getDataBufSize() / itemSize;
    auto     pItem    = const_cast<uint8_t *>(getData());
    for(uint32_t i = 0; i < itemCnt; i++) {
        if(foreachBack(pItem)) {
            break;
        }
        pItem += itemSize;
    }
}

}  // namespace libobsensor
