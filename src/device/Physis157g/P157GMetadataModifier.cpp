// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P157GMetadataModifier.hpp"
#include "frame/Frame.hpp"
#include "P157GMetadataTypes.hpp"
#include "logger/LoggerInterval.hpp"

#include <algorithm>
#include <cstring>

namespace libobsensor {

P157GMetadataModifier::P157GMetadataModifier(IDevice *owner) : DeviceComponentBase(owner) {}

void P157GMetadataModifier::modify(std::shared_ptr<Frame> frame) {
    if(!frame) {
        return;
    }

    const size_t        sourceMetadataSize = frame->getMetadataSize();
    P157GColorUvcMetadata metadata          = {};
    if(sourceMetadataSize > 0) {
        std::memcpy(&metadata, frame->getMetadata(), std::min(sourceMetadataSize, sizeof(metadata)));
    }

    const auto type = frame->getType();
    if(frame->is<VideoFrame>() && (type == OB_FRAME_COLOR || type == OB_FRAME_COLOR_LEFT || type == OB_FRAME_COLOR_RIGHT)) {
        auto videoFrame = frame->as<VideoFrame>();
        if(videoFrame->getFormat() == OB_FORMAT_YUYV && frame->getDataSize() >= 22) {
            const auto data        = frame->getData();
            const auto gainReg     = (static_cast<uint32_t>(data[3]) << 8) | data[5];
            const auto exposureReg = (static_cast<uint32_t>(data[19]) << 8) | data[21];
            const auto fps         = videoFrame->getFps();
            const auto vts         = videoFrame->getHeight() == 1080 ? 1125U : 1248U;

            metadata.gain_level = static_cast<uint16_t>(gainReg * 2);
            metadata.exposure   = 0;
            if(fps > 0) {
                // Exposure uses 16 register units per line and is reported in microseconds.
                const auto frameTiming = fps * vts;
                metadata.exposure      = ((exposureReg / 16) * 1000000U + frameTiming / 2) / frameTiming;
            }
            else {
                LOG_WARN_INTVL("Invalid frame rate; exposure conversion skipped.");
            }
        }
    }

    const auto timestamp                         = frame->getTimeStampUsec();
    const auto high                              = static_cast<uint32_t>(timestamp >> 32);
    metadata.uvc_payload_header.dwPresentationTime = static_cast<uint32_t>(timestamp);
    std::memcpy(metadata.uvc_payload_header.scrSourceClock, &high, sizeof(high));
    metadata.frame_counter      = static_cast<uint32_t>(frame->getNumber());
    metadata.timestamp_sof_sec  = static_cast<uint32_t>(timestamp / 1000000);
    metadata.timestamp_sof_nsec = static_cast<uint32_t>((timestamp % 1000000) * 1000);

    frame->setMetadataSize(sizeof(metadata));
    std::memcpy(frame->getMetadataMutable(), &metadata, sizeof(metadata));
}

}  // namespace libobsensor
