// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "ObV4lGmslTimestamp.hpp"

#include <atomic>
#include <cerrno>
#include <cstdlib>
#include <ctime>

#if defined(__linux__)
#include <fcntl.h>
#include <unistd.h>
#endif

#include "logger/Logger.hpp"

namespace libobsensor {
namespace v4l2ts {
namespace {

// Plausible bounds for a driver timestamp relative to the DQBUF host sample.
constexpr int64_t kMaxDqLatencyUs = 1000000;
constexpr int64_t kMaxFutureUs    = 5000;
// TSC is confirmed only after consecutive frames fit CLOCK_MONOTONIC_RAW.
constexpr int64_t  kTscDomainMaxToleranceUs        = 200000;
constexpr uint32_t kTscDomainConfirmFrames         = 3;
constexpr int      kTscOffsetSamples               = 15;
constexpr int64_t  kTscOffsetCrossCheckToleranceNs = 10000000;
// Large fallback offset jumps require confirmation after the warm-up frames.
constexpr int64_t  kBetaJumpGuardUs      = 200000;
constexpr uint32_t kFallbackWarmupFrames = 3;

struct TscClockInfo {
    bool        valid    = false;
    int64_t     offsetUs = 0;
    const char *source   = "unavailable";
};

// JP5.x (L4T 35.x) exports the boot-time offset; JP6.x (L4T 36.x) removed it.
bool readSysfsTscOffsetNs(int64_t &offsetNs) {
#if defined(__linux__)
    constexpr const char *kOffsetPath = "/sys/devices/system/clocksource/clocksource0/offset_ns";
    int                   fd          = ::open(kOffsetPath, O_RDONLY | O_CLOEXEC);
    if(fd < 0) {
        return false;
    }
    char    buf[64] = { 0 };
    ssize_t n       = ::read(fd, buf, sizeof(buf) - 1);
    ::close(fd);
    if(n <= 0) {
        return false;
    }
    errno         = 0;
    char     *end = nullptr;
    long long v   = std::strtoll(buf, &end, 10);
    if(errno != 0 || end == buf || v <= 0) {
        return false;
    }
    while(*end == ' ' || *end == '\t' || *end == '\n' || *end == '\r') {
        ++end;
    }
    if(*end != '\0') {
        return false;
    }
    offsetNs = static_cast<int64_t>(v);
    return true;
#else
    (void)offsetNs;
    return false;
#endif
}

int64_t nsToUsRounded(int64_t ns) {
    return ns >= 0 ? (ns + 500) / 1000 : (ns - 500) / 1000;
}

#if defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
int64_t timespecToNs(const struct timespec &ts) {
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
}

// Preserve precision without 128-bit intermediates; multiplying all cycles by
// 1e9 first can overflow before conversion to nanoseconds.
uint64_t cntVctToNs(uint64_t cycles, uint64_t frq) {
    uint64_t sec = cycles / frq;
    uint64_t rem = cycles % frq;
    return sec * 1000000000ull + (rem * 1000000000ull) / frq;
}

uint64_t readCntFrq() {
    uint64_t v;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
    return v;
}

uint64_t readCntVct() {
    uint64_t v;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(v));
    return v;
}

bool measureTscOffsetNs(int64_t &offsetNs) {
    uint64_t frq = readCntFrq();
    if(frq == 0) {
        return false;
    }

    int64_t vals[kTscOffsetSamples];
    for(int i = 0; i < kTscOffsetSamples; ++i) {
        // Midpoint sampling reduces the effect of clock-read latency.
        struct timespec tp0;
        struct timespec tp1;
        clock_gettime(CLOCK_MONOTONIC_RAW, &tp0);
        uint64_t cycles = readCntVct();
        clock_gettime(CLOCK_MONOTONIC_RAW, &tp1);

        int64_t tscNs = static_cast<int64_t>(cntVctToNs(cycles, frq));
        int64_t rawNs = (timespecToNs(tp0) + timespecToNs(tp1)) / 2;
        vals[i]       = tscNs - rawNs;
    }

    for(int i = 1; i < kTscOffsetSamples; ++i) {
        int64_t k = vals[i];
        int     j = i - 1;
        while(j >= 0 && vals[j] > k) {
            vals[j + 1] = vals[j];
            --j;
        }
        vals[j + 1] = k;
    }
    offsetNs = vals[kTscOffsetSamples / 2];
    return true;
}
#else
bool measureTscOffsetNs(int64_t &offsetNs) {
    (void)offsetNs;
    return false;
}
#endif

TscClockInfo probeTscClockInfo() {
    TscClockInfo info;

    int64_t sysfsNs    = 0;
    int64_t measuredNs = 0;
    bool    sysfsOk    = readSysfsTscOffsetNs(sysfsNs);
    bool    measuredOk = measureTscOffsetNs(measuredNs);

    int64_t offsetNs = 0;
    if(sysfsOk && measuredOk) {
        int64_t diff = sysfsNs - measuredNs;
        if(diff < 0) {
            diff = -diff;
        }
        if(diff > kTscOffsetCrossCheckToleranceNs) {
            LOG_WARN("V4L2 timestamp: sysfs TSC offset {} ns disagrees with measured {} ns by {} ns, using measured value", sysfsNs, measuredNs, diff);
            offsetNs    = measuredNs;
            info.source = "cntvct (sysfs mismatch)";
        }
        else {
            offsetNs    = sysfsNs;
            info.source = "sysfs";
        }
        info.valid = true;
    }
    else if(sysfsOk) {
        offsetNs    = sysfsNs;
        info.source = "sysfs";
        info.valid  = true;
    }
    else if(measuredOk) {
        offsetNs    = measuredNs;
        info.source = "cntvct";
        info.valid  = true;
    }

    if(info.valid) {
        info.offsetUs = nsToUsRounded(offsetNs);
        LOG_INFO("V4L2 timestamp: TSC offset {} us (source: {}), TSC domain is confirmed per frame", info.offsetUs, info.source);
    }
    else {
        LOG_WARN("V4L2 timestamp: TSC offset unavailable (non-aarch64 or missing sysfs node), "
                 "falling back to lower-bound calibration of the V4L2 timestamp");
    }
    return info;
}

void    resetLowerBoundEstimate(V4l2TimestampCalibrator &calibrator);
int64_t updateLowerBoundEstimate(V4l2TimestampCalibrator &calibrator, int64_t rawUs, int64_t monoRawAtDqUs);

uint64_t convertTimestampToRealtimeUs(const timeval &timestamp, uint32_t bufFlags, const HostTimeUs &hostAtDq, V4l2TimestampCalibrator &calibrator,
                                      const TscClockInfo &tsc) {
    uint32_t tsType = bufFlags & kV4l2BufFlagTimestampMask;
    int64_t  rawUs  = static_cast<int64_t>(v4l2TimevalToUsec(timestamp));

    // Only driver-stamped MONOTONIC values can be calibrated. COPY and UNKNOWN
    // values fall back to the host arrival time.
    if(tsType != kV4l2BufFlagTimestampMonotonic) {
        if(tsType == kV4l2BufFlagTimestampCopy) {
            static std::atomic<bool> sCopyLogged{ false };
            bool                     expected = false;
            if(sCopyLogged.compare_exchange_strong(expected, true)) {
                LOG_WARN("V4L2 buffer timestamp is TIMESTAMP_COPY but QBUF never stamps buffers; fall back to host arrival time");
            }
        }
        else {
            static std::atomic<bool> sUnknownLogged{ false };
            bool                     expected = false;
            if(sUnknownLogged.compare_exchange_strong(expected, true)) {
                LOG_WARN("V4L2 buffer timestamp clock domain flag unknown (0x{:x}), fall back to host arrival time", tsType);
            }
        }
        calibrator.lastTscDomain      = false;
        calibrator.lastMonoRawStampUs = hostAtDq.monotonicRawUs;
        calibrator.lastDqLatencyUs    = 0;
        return static_cast<uint64_t>(hostAtDq.realtimeUs);
    }

    int64_t monoRawStampUs = 0;
    bool    tscDomain      = false;

    if(tsc.valid) {
        int64_t offsetAbs = tsc.offsetUs < 0 ? -tsc.offsetUs : tsc.offsetUs;
        int64_t tolerance = offsetAbs / 2;
        if(tolerance > kTscDomainMaxToleranceUs) {
            tolerance = kTscDomainMaxToleranceUs;
        }

        // For TSC stamps, raw - MONOTONIC_RAW - offset is the negative DQBUF latency.
        // For TSC stamps, raw - MONOTONIC_RAW - offset is the negative DQBUF latency.
        bool match = false;
        if(tolerance > kMaxFutureUs) {
            int64_t delta = rawUs - hostAtDq.monotonicRawUs - tsc.offsetUs;
            match         = (delta <= kMaxFutureUs) && (delta >= -tolerance);
        }

        if(match) {
            if(calibrator.tscMatchStreak < kTscDomainConfirmFrames) {
                ++calibrator.tscMatchStreak;
            }
            calibrator.tscMismatchStreak = 0;
        }
        else {
            calibrator.tscMatchStreak = 0;
            if(calibrator.tscMismatchStreak < kTscDomainConfirmFrames) {
                ++calibrator.tscMismatchStreak;
            }
        }
        if(calibrator.tscMatchStreak >= kTscDomainConfirmFrames) {
            calibrator.tscLocked = true;
        }
        else if(calibrator.tscMismatchStreak >= kTscDomainConfirmFrames) {
            if(calibrator.tscLocked) {
                resetLowerBoundEstimate(calibrator);
            }
            calibrator.tscLocked = false;
        }

        if(calibrator.tscLocked) {
            monoRawStampUs = rawUs - tsc.offsetUs;
            tscDomain      = true;
        }
    }

    if(!tscDomain) {
        // Prefer the documented MONOTONIC domain, then RAW, then calibrated fallback.
        // Prefer the documented MONOTONIC domain, then RAW, then calibrated fallback.
        int64_t monoResidueUs = rawUs - hostAtDq.monotonicUs;
        int64_t rawResidueUs  = rawUs - hostAtDq.monotonicRawUs;
        bool    monoValid     = monoResidueUs >= -kMaxDqLatencyUs && monoResidueUs <= kMaxFutureUs;
        bool    rawValid      = rawResidueUs >= -kMaxDqLatencyUs && rawResidueUs <= kMaxFutureUs;

        if(monoValid) {
            monoRawStampUs = rawUs + (hostAtDq.monotonicRawUs - hostAtDq.monotonicUs);
        }
        else if(rawValid) {
            monoRawStampUs = rawUs;
        }
        else if(rawUs > 0) {
            int64_t betaUs = updateLowerBoundEstimate(calibrator, rawUs, hostAtDq.monotonicRawUs);
            monoRawStampUs = rawUs - betaUs;
        }
        else {
            monoRawStampUs = hostAtDq.monotonicRawUs;
        }
    }

    calibrator.lastTscDomain      = tscDomain;
    calibrator.lastMonoRawStampUs = monoRawStampUs;
    calibrator.lastDqLatencyUs    = hostAtDq.monotonicRawUs - monoRawStampUs;
    // Convert to REALTIME using the clock difference sampled at DQBUF.
    return static_cast<uint64_t>(monoRawStampUs + (hostAtDq.realtimeUs - hostAtDq.monotonicRawUs));
}

}  // namespace

HostTimeUs readHostTimeUs() {
    struct timespec rt;
    struct timespec mt;
    struct timespec mrt;
    clock_gettime(CLOCK_REALTIME, &rt);
    clock_gettime(CLOCK_MONOTONIC, &mt);
    clock_gettime(CLOCK_MONOTONIC_RAW, &mrt);

    HostTimeUs result;
    result.realtimeUs     = static_cast<int64_t>(rt.tv_sec) * 1000000 + static_cast<int64_t>(rt.tv_nsec) / 1000;
    result.monotonicUs    = static_cast<int64_t>(mt.tv_sec) * 1000000 + static_cast<int64_t>(mt.tv_nsec) / 1000;
    result.monotonicRawUs = static_cast<int64_t>(mrt.tv_sec) * 1000000 + static_cast<int64_t>(mrt.tv_nsec) / 1000;
    return result;
}

uint64_t v4l2TimevalToUsec(const timeval &timestamp) {
    return static_cast<uint64_t>(static_cast<int64_t>(timestamp.tv_sec) * 1000000 + static_cast<int64_t>(timestamp.tv_usec));
}

namespace {

void resetLowerBoundEstimate(V4l2TimestampCalibrator &calibrator) {
    calibrator.windowInitialized = false;
    calibrator.betaUs            = 0;
    calibrator.windowCount       = 0;
    calibrator.windowIdx         = 0;
    calibrator.jumpCount         = 0;
}

int64_t updateLowerBoundEstimate(V4l2TimestampCalibrator &calibrator, int64_t rawUs, int64_t monoRawAtDqUs) {
    if(rawUs <= 0) {
        // Do not let an unset timestamp seed the offset estimate.
        return calibrator.betaUs;
    }

    int64_t est = rawUs - monoRawAtDqUs;
    if(!calibrator.windowInitialized) {
        calibrator.windowInitialized = true;
        calibrator.estWindow[0]      = est;
        calibrator.windowCount       = 1;
        calibrator.windowIdx         = 1;
        calibrator.betaUs            = est;
        return est;
    }

    // Require several confirming frames before accepting a large offset jump.
    if(est > calibrator.betaUs + kBetaJumpGuardUs) {
        if(calibrator.windowCount >= kFallbackWarmupFrames) {
            if(++calibrator.jumpCount < 3) {
                return calibrator.betaUs;
            }
        }
        calibrator.jumpCount = 0;
    }
    else {
        calibrator.jumpCount = 0;
    }

    calibrator.estWindow[calibrator.windowIdx] = est;
    calibrator.windowIdx                       = (calibrator.windowIdx + 1) % V4l2TimestampCalibrator::kEstWindowSize;
    if(calibrator.windowCount < V4l2TimestampCalibrator::kEstWindowSize) {
        ++calibrator.windowCount;
    }

    // raw - MONOTONIC_RAW = beta - dequeue latency, so the window maximum
    // estimates beta and leaves the minimum observed dequeue latency.
    int64_t windowMax = calibrator.estWindow[0];
    for(uint32_t i = 1; i < calibrator.windowCount; ++i) {
        if(calibrator.estWindow[i] > windowMax) {
            windowMax = calibrator.estWindow[i];
        }
    }
    calibrator.betaUs = windowMax;
    return windowMax;
}

}  // namespace

uint64_t v4l2BufTimestampToRealtimeUs(const timeval &timestamp, uint32_t bufFlags, const HostTimeUs &hostAtDq, V4l2TimestampCalibrator &calibrator) {
    static const TscClockInfo tsc = probeTscClockInfo();
    return convertTimestampToRealtimeUs(timestamp, bufFlags, hostAtDq, calibrator, tsc);
}

}  // namespace v4l2ts
}  // namespace libobsensor
