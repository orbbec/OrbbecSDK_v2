// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "IFrameMetadataModifier.hpp"
#include "DeviceComponentBase.hpp"

namespace libobsensor {
class IDevice;
struct P257GCommonUvcMetadata;

class P257GMetadataModifier : public IFrameMetadataModifier, public DeviceComponentBase {
public:
    P257GMetadataModifier(IDevice *owner);
    void modify(std::shared_ptr<Frame> frame) override;

private:
    void fillFrameIdentity(P257GCommonUvcMetadata &metadata, const std::shared_ptr<Frame> &frame);
};

class P257GRawColorMetadataModifier : public P257GMetadataModifier {
public:
    P257GRawColorMetadataModifier(IDevice *owner);
    void modify(std::shared_ptr<Frame> frame) override;
};

}  // namespace libobsensor
