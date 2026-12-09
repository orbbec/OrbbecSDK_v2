// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "component/param/AlgParamManager.hpp"

namespace libobsensor {

class P157GAlgParamManager : public AlgParamManagerBase {
public:
    explicit P157GAlgParamManager(IDevice *owner);
    ~P157GAlgParamManager() noexcept override = default;

    void bindIntrinsic(std::vector<std::shared_ptr<const StreamProfile>> streamProfileList) override;

private:
    void fetchParamFromDevice() override;
    void registerBasicExtrinsics() override;
};

}  // namespace libobsensor
