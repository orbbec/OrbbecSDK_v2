// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "exception/ObException.hpp"
#include "libobsensor/h/ObTypes.h"
#include <cstdint>
#include <cstring>
#include <cmath>
#include <array>
#include <vector>

namespace libobsensor {

constexpr uint32_t OpenNIRecordedDepthUnitProperty  = 0x10000100u;
constexpr uint32_t OpenNIRecordedD2CProfileProperty = 0x10000101u;

inline std::array<uint8_t, 4> encodeOpenNIDepthUnit(float scale) {
    static_assert(sizeof(float) == sizeof(uint32_t), "OpenNI depth unit requires a 32-bit float");
    uint32_t bits;
    std::memcpy(&bits, &scale, sizeof(bits));
    return { static_cast<uint8_t>(bits), static_cast<uint8_t>(bits >> 8), static_cast<uint8_t>(bits >> 16), static_cast<uint8_t>(bits >> 24) };
}

inline float decodeOpenNIDepthUnit(const std::vector<uint8_t> &data) {
    if(data.empty()) {
        return 0;
    }
    if(data.size() != 4) {
        THROW_INVALID_DATA_EXCEPTION("Invalid OpenNI recorded depth unit");
    }
    uint32_t bits = 0;
    for(size_t i = 0; i < data.size(); ++i) {
        bits |= static_cast<uint32_t>(data[i]) << (i * 8);
    }
    float scale;
    std::memcpy(&scale, &bits, sizeof(scale));
    if(!std::isfinite(scale) || scale <= 0) {
        THROW_INVALID_DATA_EXCEPTION("Invalid OpenNI recorded depth unit");
    }
    return scale;
}

enum class OpenNIRecordingState : uint8_t {
    Unspecified          = 0,  // No processing state was recorded for this stream. This value is never serialized.
    Infrared             = 1,
    Disparity            = 2,
    Depth                = 3,
    HardwareAlignedDepth = 4,
};

inline uint32_t openNIRecordingStateProperty(OBSensorType sensor) {
    return 0x10000000u + static_cast<uint32_t>(sensor);
}

inline OpenNIRecordingState readOpenNIRecordingState(OBSensorType sensor, const std::vector<uint8_t> &data) {
    if(data.empty()) {
        return OpenNIRecordingState::Unspecified;
    }
    if(data.size() != 2 || data[0] != 1 || (sensor == OB_SENSOR_IR && data[1] != static_cast<uint8_t>(OpenNIRecordingState::Infrared))
       || (sensor == OB_SENSOR_DEPTH
           && (data[1] < static_cast<uint8_t>(OpenNIRecordingState::Disparity)
               || data[1] > static_cast<uint8_t>(OpenNIRecordingState::HardwareAlignedDepth)))) {
        THROW_INVALID_DATA_EXCEPTION("Invalid OpenNI recording state");
    }
    return static_cast<OpenNIRecordingState>(data[1]);
}

}  // namespace libobsensor
