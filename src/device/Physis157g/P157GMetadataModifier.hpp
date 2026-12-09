// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "IFrameMetadataModifier.hpp"
#include "DeviceComponentBase.hpp"

namespace libobsensor {
class IDevice;

class P157GMetadataModifier : public IFrameMetadataModifier, public DeviceComponentBase {
public:
    P157GMetadataModifier(IDevice *owner);
    ~P157GMetadataModifier() noexcept override = default;

    void modify(std::shared_ptr<Frame> frame) override;
};

}  // namespace libobsensor
