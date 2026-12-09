// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "usb/uvc/UvcTypes.hpp"

#include <stdint.h>

namespace libobsensor {

#define P257G_UVC_METADATA_SIZE (96 + sizeof(StandardUvcFramePayloadHeader))
#pragma pack(push, 1)
struct P257GCommonUvcMetadata {
    StandardUvcFramePayloadHeader uvc_payload_header;
    uint32_t                      frame_counter;
    uint32_t                      timestamp_fsin_h32;
    uint32_t                      timestamp_fsin_l32;
    uint32_t                      timestamp_sof_sec;
    uint32_t                      timestamp_sof_nsec;
    uint32_t                      exposure;
    uint32_t                      timestamp_sync_in_h32;
    uint32_t                      timestamp_sync_in_l32;
    uint32_t                      timestamp_lpps_h32;
    uint32_t                      timestamp_lpps_l32;
    uint32_t                      timestamp_offset_h32;
    uint32_t                      timestamp_offset_l32;
    uint16_t                      digital_gain;
    uint16_t                      analog_gain;

    struct bitmap_union_0_fields {
        uint8_t frame_type : 4;
        uint8_t pixel_available_bits : 4;
        uint8_t padding_mode : 2;
        uint8_t auto_exposure : 1;
        uint8_t timestamp_resync_flag : 1;
    };
    uint32_t bitmap_union_0;
    uint32_t timestamp_offset_usec;
};

struct P257GColorUvcMetadata : public P257GCommonUvcMetadata {
    uint8_t  low_light_compensation;
    uint8_t  power_line_frequency;
    uint16_t gain_level;
    uint16_t white_balance;
    uint8_t  actual_fps;
    uint8_t  manual_white_balance;
    uint16_t contrast;
    int16_t  brightness;
    uint16_t sharpness;
    uint16_t saturation;
    uint16_t backlight_compensation;
    uint16_t auto_white_balance;
    int16_t  hue;
    uint16_t gamma;
    uint16_t exposure_roi_right;
    uint16_t exposure_roi_left;
    uint16_t exposure_roi_bottom;
    uint16_t exposure_roi_top;
    int32_t  sensor_timestamp_offset_usec;
};

struct P257GDepthUvcMetadata : public P257GCommonUvcMetadata {
    uint16_t height;
    uint16_t width;
    uint8_t  reserved_before_fps[20];
    uint8_t  actual_fps;
    uint8_t  reserved_after_fps[11];
};

#pragma pack(pop)

static_assert(sizeof(P257GColorUvcMetadata) == P257G_UVC_METADATA_SIZE, "P257GColorUvcMetadata size mismatch!");
static_assert(sizeof(P257GDepthUvcMetadata) == P257G_UVC_METADATA_SIZE, "P257GDepthUvcMetadata size mismatch!");
}  // namespace libobsensor
