// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "ObV4lGmslUnpackedY10.hpp"

#include <cstring>
#include <limits>

namespace libobsensor {

bool GmslUnpackedY10State::configureSourceLayout(uint32_t width, uint32_t height, uint32_t bytesPerLine, uint32_t sizeImage) {
    resetSourceLayout();
    const uint64_t rowBytes   = static_cast<uint64_t>(width) * sizeof(uint16_t);
    const uint64_t imageBytes = static_cast<uint64_t>(bytesPerLine) * height;
    if(width == 0 || height == 0 || bytesPerLine < rowBytes || imageBytes > sizeImage) {
        return false;
    }

    sourceStrideBytes_ = bytesPerLine;
    return true;
}

void GmslUnpackedY10State::resetSourceLayout() {
    sourceStrideBytes_ = 0;
}

bool GmslUnpackedY10State::copyRowsWithoutPadding(uint8_t *dst, size_t dstSize, const uint8_t *src, size_t srcSize, size_t width, size_t height) const {
    const size_t maxSize = std::numeric_limits<size_t>::max();
    if(!dst || !src || !width || !height || width > maxSize / sizeof(uint16_t) || sourceStrideBytes_ == 0) {
        return false;
    }

    const size_t rowBytes  = width * sizeof(uint16_t);
    const size_t srcStride = sourceStrideBytes_;
    if(srcStride < rowBytes || height > maxSize / rowBytes || height - 1 > (maxSize - rowBytes) / srcStride || dstSize < rowBytes * height
       || srcSize < (height - 1) * srcStride + rowBytes) {
        return false;
    }

    for(size_t y = 0; y < height; ++y) {
        std::memcpy(dst + y * rowBytes, src + y * srcStride, rowBytes);
    }
    return true;
}

}  // namespace libobsensor
