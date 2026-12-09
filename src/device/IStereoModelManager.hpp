// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "libobsensor/h/ObTypes.h"

namespace libobsensor {

class IStereoModelManager {
public:
    virtual ~IStereoModelManager() = default;

    virtual void                setStereoModel(OBStereoModelType modelType) = 0;
    virtual OBStereoModelType   getStereoModelType() const                                                = 0;
    virtual void                setStereoRectifyMode(OBStereoRectifyMode mode)                            = 0;
    virtual OBStereoRectifyMode getStereoRectifyMode() const                                              = 0;
};

}  // namespace libobsensor
