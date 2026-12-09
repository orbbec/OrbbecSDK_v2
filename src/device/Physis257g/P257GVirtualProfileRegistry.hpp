// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include <cstdint>
#include <memory>

#include "stream/StreamProfile.hpp"

namespace libobsensor {

struct P257GVirtualProfileMapping {
    bool     isVirtual    = false;
    uint32_t sourceWidth  = 0;
    uint32_t sourceHeight = 0;
};

namespace P257GVirtualProfileRegistry {

StreamProfileList buildExposedProfiles(const StreamProfileList &physicalProfiles);

bool resolveSourceProfile(const StreamProfileList &physicalProfiles, const std::shared_ptr<const StreamProfile> &requestProfile,
                          std::shared_ptr<const StreamProfile> &sourceProfile, P257GVirtualProfileMapping *mapping = nullptr);

bool tryGetVirtualProfileMapping(uint32_t width, uint32_t height, P257GVirtualProfileMapping &mapping);

}  // namespace P257GVirtualProfileRegistry

}  // namespace libobsensor
