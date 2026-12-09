// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once
#include "ISensorStreamStrategy.hpp"
#include "stream/StreamProfile.hpp"
#include "DeviceComponentBase.hpp"
#include <memory>
#include <mutex>
#include <vector>

namespace libobsensor {

class P257GSensorStreamStrategy : public ISensorStreamStrategy, public DeviceComponentBase {
public:
    P257GSensorStreamStrategy(IDevice *owner);
    virtual ~P257GSensorStreamStrategy() noexcept override = default;

    void validateStream(const std::shared_ptr<const StreamProfile> &profile) override;
    void validateStream(const std::vector<std::shared_ptr<const StreamProfile>> &profiles) override;
    void markStreamActivated(const std::shared_ptr<const StreamProfile> &profile) override;
    void markStreamDeactivated(const std::shared_ptr<const StreamProfile> &profile) override;

private:
    void validateStereoStreamCompatibility(const std::vector<std::shared_ptr<const StreamProfile>> &profiles, bool colorSettingsSyncConfirmed);

private:
    std::mutex                                        activatedStreamMutex_;
    std::vector<std::shared_ptr<const StreamProfile>> activatedStreamProfiles_;
};

}  // namespace libobsensor
