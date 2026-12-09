// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GVirtualProfileRegistry.hpp"

#include "stream/StreamProfileFactory.hpp"

#include <algorithm>
#include <set>
#include <tuple>

namespace libobsensor {

namespace {

struct VirtualProfileRule {
    uint32_t outputWidth;
    uint32_t outputHeight;
    uint32_t sourceWidth;
    uint32_t sourceHeight;
};

constexpr VirtualProfileRule kVirtualProfileRules[] = {
    { 1280, 720, 1920, 1080 },
    { 848, 480, 960, 600 },
    { 640, 480, 960, 600 },
};

const VirtualProfileRule *findVirtualProfileRule(uint32_t outputWidth, uint32_t outputHeight) {
    for(const auto &rule: kVirtualProfileRules) {
        if(rule.outputWidth == outputWidth && rule.outputHeight == outputHeight) {
            return &rule;
        }
    }
    return nullptr;
}

std::shared_ptr<const StreamProfile> findPhysicalProfile(const StreamProfileList &profiles, uint32_t width, uint32_t height, uint32_t fps, OBFormat format) {
    const auto profile = std::find_if(profiles.begin(), profiles.end(), [&](const std::shared_ptr<const StreamProfile> &sp) {
        const auto videoProfile = sp->as<VideoStreamProfile>();
        return videoProfile->getWidth() == width && videoProfile->getHeight() == height && videoProfile->getFps() == fps && videoProfile->getFormat() == format;
    });
    return profile == profiles.end() ? nullptr : *profile;
}

}  // namespace

bool P257GVirtualProfileRegistry::tryGetVirtualProfileMapping(uint32_t outputWidth, uint32_t outputHeight, P257GVirtualProfileMapping &mapping) {
    mapping         = P257GVirtualProfileMapping{};
    const auto rule = findVirtualProfileRule(outputWidth, outputHeight);
    if(!rule) {
        return false;
    }

    mapping.isVirtual    = true;
    mapping.sourceWidth  = rule->sourceWidth;
    mapping.sourceHeight = rule->sourceHeight;
    return true;
}

StreamProfileList P257GVirtualProfileRegistry::buildExposedProfiles(const StreamProfileList &physicalProfiles) {
    StreamProfileList                                            result = physicalProfiles;
    std::set<std::tuple<uint32_t, uint32_t, uint32_t, OBFormat>> existingKeys;

    for(const auto &sp: result) {
        const auto vsp = sp->as<VideoStreamProfile>();
        existingKeys.emplace(vsp->getWidth(), vsp->getHeight(), vsp->getFps(), vsp->getFormat());
    }

    auto addVirtual = [&](const VideoStreamProfile &source, uint32_t outputWidth, uint32_t outputHeight) {
        auto key = std::make_tuple(outputWidth, outputHeight, source.getFps(), source.getFormat());
        if(existingKeys.count(key) != 0) {
            return;
        }

        auto virtualProfile = StreamProfileFactory::createVideoStreamProfile(source.getType(), source.getFormat(), outputWidth, outputHeight, source.getFps());
        result.push_back(virtualProfile);
        existingKeys.insert(key);
    };

    for(const auto &sp: physicalProfiles) {
        const auto vsp = sp->as<VideoStreamProfile>();
        if(vsp->getFormat() != OB_FORMAT_YUYV) {
            continue;
        }

        for(const auto &rule: kVirtualProfileRules) {
            if(vsp->getWidth() == rule.sourceWidth && vsp->getHeight() == rule.sourceHeight) {
                addVirtual(*vsp, rule.outputWidth, rule.outputHeight);
            }
        }
    }

    return result;
}

bool P257GVirtualProfileRegistry::resolveSourceProfile(const StreamProfileList &physicalProfiles, const std::shared_ptr<const StreamProfile> &requestProfile,
                                                       std::shared_ptr<const StreamProfile> &sourceProfile, P257GVirtualProfileMapping *mapping) {
    const auto requestVsp = requestProfile->as<VideoStreamProfile>();

    P257GVirtualProfileMapping resolvedMapping;
    if(tryGetVirtualProfileMapping(requestVsp->getWidth(), requestVsp->getHeight(), resolvedMapping)) {
        sourceProfile =
            findPhysicalProfile(physicalProfiles, resolvedMapping.sourceWidth, resolvedMapping.sourceHeight, requestVsp->getFps(), requestVsp->getFormat());
        if(sourceProfile) {
            if(mapping) {
                *mapping = resolvedMapping;
            }
            return true;
        }
    }

    const auto physicalProfile =
        findPhysicalProfile(physicalProfiles, requestVsp->getWidth(), requestVsp->getHeight(), requestVsp->getFps(), requestVsp->getFormat());
    if(!physicalProfile) {
        return false;
    }

    sourceProfile = physicalProfile;
    if(mapping) {
        *mapping = P257GVirtualProfileMapping{};
    }
    return true;
}

}  // namespace libobsensor
