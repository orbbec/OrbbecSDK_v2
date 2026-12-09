// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GMetadataModifier.hpp"
#include "P257GMetadataTypes.hpp"
#include "frame/Frame.hpp"
#include "logger/LoggerInterval.hpp"

#include <algorithm>
#include <cstring>

namespace libobsensor {

P257GMetadataModifier::P257GMetadataModifier(IDevice *owner) : DeviceComponentBase(owner) {}

void P257GMetadataModifier::modify(std::shared_ptr<Frame> frame) {
    if(!frame || !frame->is<VideoFrame>()) {
        return;
    }

    auto       videoFrame = frame->as<VideoFrame>();
    const auto type       = frame->getType();
    if(type == OB_FRAME_DEPTH || type == OB_FRAME_CONFIDENCE) {
        // Virtual outputs retain the source identity without inheriting color settings.
        P257GDepthUvcMetadata metadata = {};
        fillFrameIdentity(metadata, frame);
        metadata.width  = static_cast<uint16_t>(videoFrame->getWidth());
        metadata.height = static_cast<uint16_t>(videoFrame->getHeight());

        frame->setMetadataSize(sizeof(metadata));
        std::memcpy(frame->getMetadataMutable(), &metadata, sizeof(metadata));
        return;
    }

    if(type != OB_FRAME_VIDEO && type != OB_FRAME_COLOR && type != OB_FRAME_COLOR_LEFT && type != OB_FRAME_COLOR_RIGHT) {
        return;
    }

    const size_t          sourceMetadataSize = frame->getMetadataSize();
    P257GColorUvcMetadata metadata           = {};
    if(sourceMetadataSize > 0) {
        std::memcpy(&metadata, frame->getMetadata(), std::min(sourceMetadataSize, sizeof(metadata)));
    }

    // Output frames retain source exposure and gain without reading their pixels.
    fillFrameIdentity(metadata, frame);
    frame->setMetadataSize(sizeof(metadata));
    std::memcpy(frame->getMetadataMutable(), &metadata, sizeof(metadata));
}

void P257GMetadataModifier::fillFrameIdentity(P257GCommonUvcMetadata &metadata, const std::shared_ptr<Frame> &frame) {
    const uint64_t timestamp                       = frame->getTimeStampUsec();
    const uint32_t high                            = static_cast<uint32_t>(timestamp >> 32);
    metadata.uvc_payload_header.dwPresentationTime = static_cast<uint32_t>(timestamp);
    std::memcpy(metadata.uvc_payload_header.scrSourceClock, &high, sizeof(high));
    metadata.frame_counter      = static_cast<uint32_t>(frame->getNumber());
    metadata.timestamp_sof_sec  = static_cast<uint32_t>(timestamp / 1000000);
    metadata.timestamp_sof_nsec = static_cast<uint32_t>((timestamp % 1000000) * 1000);
}

P257GRawColorMetadataModifier::P257GRawColorMetadataModifier(IDevice *owner) : P257GMetadataModifier(owner) {}

void P257GRawColorMetadataModifier::modify(std::shared_ptr<Frame> frame) {
    if(!frame || !frame->is<VideoFrame>()) {
        return;
    }

    P257GMetadataModifier::modify(frame);
    const auto type = frame->getType();
    if(type != OB_FRAME_VIDEO && type != OB_FRAME_COLOR && type != OB_FRAME_COLOR_LEFT && type != OB_FRAME_COLOR_RIGHT) {
        return;
    }

    auto videoFrame = frame->as<VideoFrame>();
    if(videoFrame->getFormat() != OB_FORMAT_YUYV || frame->getDataSize() < 22) {
        return;
    }

    // Read the physical source before cropping or rectification.
    const auto data        = frame->getData();
    const auto gainReg     = (static_cast<uint32_t>(data[3]) << 8) | data[5];
    const auto exposureReg = (static_cast<uint32_t>(data[19]) << 8) | data[21];
    const auto fps         = videoFrame->getFps();
    const auto vts         = videoFrame->getHeight() == 1080 ? 1125U : 1248U;
    auto       metadata    = reinterpret_cast<P257GColorUvcMetadata *>(frame->getMetadataMutable());

    metadata->gain_level = static_cast<uint16_t>(gainReg * 2);
    metadata->exposure   = 0;
    if(fps > 0) {
        // Exposure uses 16 register units per line and is reported in microseconds.
        const auto frameTiming = fps * vts;
        metadata->exposure     = ((exposureReg / 16) * 1000000U + frameTiming / 2) / frameTiming;
    }
    else {
        LOG_WARN_INTVL("Invalid frame rate; exposure conversion skipped.");
    }
}

}  // namespace libobsensor
