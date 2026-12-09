// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include <cstddef>
#include <cstdint>

namespace libobsensor {

class GmslUnpackedY10State {
public:
    bool configureSourceLayout(uint32_t width, uint32_t height, uint32_t bytesPerLine, uint32_t sizeImage);
    void resetSourceLayout();
    bool copyRowsWithoutPadding(uint8_t *dst, size_t dstSize, const uint8_t *src, size_t srcSize, size_t width, size_t height) const;

private:
    uint32_t sourceStrideBytes_ = 0;
};

}  // namespace libobsensor
