// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GSensorStreamStrategy.hpp"
#include "P257GVirtualProfileRegistry.hpp"
#include "IDevice.hpp"
#include "exception/ObException.hpp"
#include "logger/LoggerInterval.hpp"
#include "utils/StringUtils.hpp"

#include <algorithm>

namespace libobsensor {

namespace {

enum class P257GStreamRole {
    Other,
    ColorLeft,
    ColorRight,
    Depth,
    Confidence,
};

struct NormalizedVideoProfile {
    P257GStreamRole role                  = P257GStreamRole::Other;
    uint32_t        requestWidth          = 0;
    uint32_t        requestHeight         = 0;
    uint32_t        fps                   = 0;
    OBFormat        format                = OB_FORMAT_UNKNOWN;
    uint32_t        effectiveSourceWidth  = 0;
    uint32_t        effectiveSourceHeight = 0;
    bool            isVirtual             = false;
};

P257GStreamRole streamRoleFromType(OBStreamType streamType) {
    switch(streamType) {
    case OB_STREAM_COLOR:
    case OB_STREAM_COLOR_LEFT:
        return P257GStreamRole::ColorLeft;
    case OB_STREAM_COLOR_RIGHT:
        return P257GStreamRole::ColorRight;
    case OB_STREAM_DEPTH:
        return P257GStreamRole::Depth;
    case OB_STREAM_CONFIDENCE:
        return P257GStreamRole::Confidence;
    default:
        return P257GStreamRole::Other;
    }
}

bool isColorRole(P257GStreamRole role) {
    return role == P257GStreamRole::ColorLeft || role == P257GStreamRole::ColorRight;
}

bool isDepthRole(P257GStreamRole role) {
    return role == P257GStreamRole::Depth || role == P257GStreamRole::Confidence;
}

bool sameOutputGeometry(const NormalizedVideoProfile &a, const NormalizedVideoProfile &b) {
    return a.requestWidth == b.requestWidth && a.requestHeight == b.requestHeight && a.fps == b.fps;
}

bool sameOutputProfile(const NormalizedVideoProfile &a, const NormalizedVideoProfile &b) {
    return sameOutputGeometry(a, b) && a.format == b.format;
}

bool normalizeVideoProfile(const std::shared_ptr<const StreamProfile> &profile, NormalizedVideoProfile &normalized) {
    if(!profile || !profile->is<VideoStreamProfile>()) {
        return false;
    }
    const auto vsp = profile->as<VideoStreamProfile>();

    normalized.role                  = streamRoleFromType(profile->getType());
    normalized.requestWidth          = vsp->getWidth();
    normalized.requestHeight         = vsp->getHeight();
    normalized.fps                   = vsp->getFps();
    normalized.format                = vsp->getFormat();
    normalized.effectiveSourceWidth  = normalized.requestWidth;
    normalized.effectiveSourceHeight = normalized.requestHeight;

    P257GVirtualProfileMapping mapping;
    normalized.isVirtual = P257GVirtualProfileRegistry::tryGetVirtualProfileMapping(normalized.requestWidth, normalized.requestHeight, mapping);
    if(normalized.isVirtual) {
        normalized.effectiveSourceWidth  = mapping.sourceWidth;
        normalized.effectiveSourceHeight = mapping.sourceHeight;
    }

    return true;
}

}  // namespace

P257GSensorStreamStrategy::P257GSensorStreamStrategy(IDevice *owner) : DeviceComponentBase(owner) {}

void P257GSensorStreamStrategy::markStreamActivated(const std::shared_ptr<const StreamProfile> &profile) {
    std::lock_guard<std::mutex> lock(activatedStreamMutex_);
    auto                        streamType = profile->getType();

    auto iter = std::find_if(activatedStreamProfiles_.begin(), activatedStreamProfiles_.end(),
                             [streamType](const std::shared_ptr<const StreamProfile> &sp) { return sp->getType() == streamType; });

    if(iter != activatedStreamProfiles_.end()) {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION(utils::string::to_string() << "The " << streamType << " has already been started.");
    }

    activatedStreamProfiles_.push_back(profile);
}

void P257GSensorStreamStrategy::markStreamDeactivated(const std::shared_ptr<const StreamProfile> &profile) {
    std::lock_guard<std::mutex> lock(activatedStreamMutex_);
    auto                        streamType = profile->getType();

    auto iter = std::find_if(activatedStreamProfiles_.begin(), activatedStreamProfiles_.end(),
                             [streamType](const std::shared_ptr<const StreamProfile> &sp) { return sp->getType() == streamType; });

    if(iter == activatedStreamProfiles_.end()) {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION(utils::string::to_string() << "The " << streamType << " has not been started.");
    }

    activatedStreamProfiles_.erase(iter);
}

void P257GSensorStreamStrategy::validateStream(const std::shared_ptr<const StreamProfile> &profile) {
    validateStream(std::vector<std::shared_ptr<const StreamProfile>>{ profile });
}

void P257GSensorStreamStrategy::validateStream(const std::vector<std::shared_ptr<const StreamProfile>> &profiles) {
    {
        std::lock_guard<std::mutex> lock(activatedStreamMutex_);
        for(const auto &profile: profiles) {
            auto streamType = profile->getType();

            auto iter = std::find_if(activatedStreamProfiles_.begin(), activatedStreamProfiles_.end(),
                                     [streamType](const std::shared_ptr<const StreamProfile> &sp) { return sp->getType() == streamType; });

            if(iter != activatedStreamProfiles_.end()) {
                THROW_UNSUPPORTED_OPERATION_EXCEPTION(utils::string::to_string() << "The " << streamType << " has already been started.");
            }
        }
    }

    const bool requiresColorSettingsSync = std::any_of(profiles.begin(), profiles.end(), [](const std::shared_ptr<const StreamProfile> &profile) {
        return isDepthRole(streamRoleFromType(profile->getType()));
    });

    if(requiresColorSettingsSync) {
        auto propertyServer = getOwner()->getPropertyServer();
        if(!propertyServer->getPropertyValueT<bool>(OB_PROP_COLOR_SETTINGS_SYNC_BOOL)) {
            THROW_UNSUPPORTED_OPERATION_EXCEPTION("Enable Color Settings Sync before starting depth or confidence.");
        }
    }

    validateStereoStreamCompatibility(profiles, requiresColorSettingsSync);
}

void P257GSensorStreamStrategy::validateStereoStreamCompatibility(const std::vector<std::shared_ptr<const StreamProfile>> &profiles,
                                                                  bool                                                     colorSettingsSyncConfirmed) {
    std::lock_guard<std::mutex> lock(activatedStreamMutex_);

    auto combinedProfiles = activatedStreamProfiles_;
    combinedProfiles.insert(combinedProfiles.end(), profiles.begin(), profiles.end());

    std::vector<NormalizedVideoProfile> colorProfiles;
    std::vector<NormalizedVideoProfile> depthProfiles;

    for(const auto &sp: combinedProfiles) {
        NormalizedVideoProfile normalized;
        if(!normalizeVideoProfile(sp, normalized)) {
            continue;
        }

        if(isColorRole(normalized.role)) {
            colorProfiles.push_back(normalized);
        }
        else if(isDepthRole(normalized.role)) {
            depthProfiles.push_back(normalized);
        }
    }

    const auto leftColor  = std::find_if(colorProfiles.begin(), colorProfiles.end(),
                                         [](const NormalizedVideoProfile &profile) { return profile.role == P257GStreamRole::ColorLeft; });
    const auto rightColor = std::find_if(colorProfiles.begin(), colorProfiles.end(),
                                         [](const NormalizedVideoProfile &profile) { return profile.role == P257GStreamRole::ColorRight; });

    if(leftColor != colorProfiles.end() && rightColor != colorProfiles.end()
       && (colorSettingsSyncConfirmed || getOwner()->getPropertyServer()->getPropertyValueT<bool>(OB_PROP_COLOR_SETTINGS_SYNC_BOOL))
       && !sameOutputProfile(*leftColor, *rightColor)) {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION("Left and right color profiles must match while Color Settings Sync is enabled.");
    }

    const bool hasVirtualColor =
        std::any_of(colorProfiles.begin(), colorProfiles.end(), [](const NormalizedVideoProfile &profile) { return profile.isVirtual; });

    if(depthProfiles.empty() && !hasVirtualColor) {
        return;
    }

    if(colorProfiles.size() > 1) {
        const auto &referenceColor = colorProfiles.front();
        for(size_t i = 1; i < colorProfiles.size(); ++i) {
            if(sameOutputGeometry(referenceColor, colorProfiles[i])) {
                continue;
            }

            THROW_UNSUPPORTED_OPERATION_EXCEPTION("Active color profiles must match in output resolution and frame rate.");
        }
    }

    if(depthProfiles.empty()) {
        return;
    }

    const auto &referenceDepth = depthProfiles.front();
    for(size_t i = 1; i < depthProfiles.size(); ++i) {
        const auto &candidateDepth = depthProfiles[i];
        if(sameOutputGeometry(referenceDepth, candidateDepth)) {
            continue;
        }

        THROW_UNSUPPORTED_OPERATION_EXCEPTION("Depth and confidence profiles must match in output resolution and frame rate.");
    }

    if(colorProfiles.empty()) {
        auto owner = getOwner();
        if(!owner->isSensorExists(OB_SENSOR_COLOR_LEFT) || !owner->isSensorExists(OB_SENSOR_COLOR_RIGHT)) {
            THROW_UNSUPPORTED_OPERATION_EXCEPTION("Depth or confidence requires both color sensors.");
        }
    }
    else {
        const auto &color               = colorProfiles.front();
        const bool  matchesNativeSource = referenceDepth.isVirtual && !color.isVirtual && color.fps == referenceDepth.fps
                                         && color.requestWidth == referenceDepth.effectiveSourceWidth
                                         && color.requestHeight == referenceDepth.effectiveSourceHeight;
        if(!sameOutputGeometry(referenceDepth, color) && !matchesNativeSource) {
            THROW_UNSUPPORTED_OPERATION_EXCEPTION("Color must match the depth/confidence output or its native source resolution and frame rate.");
        }
    }

    for(const auto &depthProfile: depthProfiles) {
        const bool mainPath = (depthProfile.effectiveSourceWidth == 1920 && depthProfile.effectiveSourceHeight == 1200)
                              || (depthProfile.effectiveSourceWidth == 960 && depthProfile.effectiveSourceHeight == 600);
        if(!mainPath) {
            LOG_WARN("Untested stereo profile: {}x{}@{}", depthProfile.requestWidth, depthProfile.requestHeight, depthProfile.fps);
        }
    }
}
}  // namespace libobsensor
