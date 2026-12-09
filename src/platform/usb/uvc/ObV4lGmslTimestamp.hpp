// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include <cstdint>
#include <sys/time.h>

namespace libobsensor {
namespace v4l2ts {

// V4L2 timestamp flags are kept here to avoid depending on a specific kernel header.
constexpr uint32_t kV4l2BufFlagTimestampMask      = 0x0000e000;
constexpr uint32_t kV4l2BufFlagTimestampMonotonic = 0x00002000;
constexpr uint32_t kV4l2BufFlagTimestampCopy      = 0x00004000;

struct HostTimeUs {
    int64_t realtimeUs;      // CLOCK_REALTIME
    int64_t monotonicUs;     // CLOCK_MONOTONIC
    int64_t monotonicRawUs;  // CLOCK_MONOTONIC_RAW
};

// Per-device calibration state. The primary path converts TSC to MONOTONIC_RAW;
// the fallback estimates the offset from raw - MONOTONIC_RAW samples.
struct V4l2TimestampCalibrator {
    enum { kEstWindowSize = 64 };  // ~2.1 s at 30 fps

    bool     windowInitialized = false;
    int64_t  betaUs            = 0;
    int64_t  estWindow[kEstWindowSize];
    uint32_t windowCount = 0;
    uint32_t windowIdx   = 0;
    uint32_t jumpCount   = 0;

    // TSC domain lock/unlock requires consecutive agreeing frames.
    uint32_t tscMatchStreak    = 0;
    uint32_t tscMismatchStreak = 0;
    bool     tscLocked         = false;

    // Diagnostics for the last converted buffer.
    bool    lastTscDomain      = false;
    int64_t lastMonoRawStampUs = 0;
    int64_t lastDqLatencyUs    = 0;
};

HostTimeUs readHostTimeUs();
uint64_t   v4l2TimevalToUsec(const timeval &timestamp);

uint64_t v4l2BufTimestampToRealtimeUs(const timeval &timestamp, uint32_t bufFlags, const HostTimeUs &hostAtDq, V4l2TimestampCalibrator &calibrator);

}  // namespace v4l2ts
}  // namespace libobsensor
