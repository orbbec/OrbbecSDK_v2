// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "PlaybackDepthPostFilterParamsManager.hpp"
#include "exception/ObException.hpp"
#include "logger/Logger.hpp"
#include "component/property/InternalProperty.hpp"
#include "common/DeviceSeriesInfo.hpp"

namespace libobsensor {

PlaybackDepthPostFilterParamsManager::PlaybackDepthPostFilterParamsManager(IDevice *owner, std::shared_ptr<PlaybackDevicePort> port)
    : DeviceComponentBase(owner), port_(port) {
    fetchParamFromDevice();
}

PlaybackDepthPostFilterParamsManager::~PlaybackDepthPostFilterParamsManager() noexcept {}

bool PlaybackDepthPostFilterParamsManager::isSupported(IDevice *owner, const std::shared_ptr<PlaybackDevicePort> &port) {
    // Check for property 4063 first. Older SDKs may omit it even when the firmware supports it.
    // Skip this optional component so missing parameters do not prevent playback.
    if(!port->isPropertySupported(OB_RAW_DATA_DEPTH_POST_FILTER_PARAMS)) {
        return false;
    }

    // Keep the existing device and firmware restrictions for bags that contain the property.
    const auto info      = owner->getInfo();
    const auto fwVersion = owner->getFirmwareVersionInt();
    return (isDeviceInContainer(DaBaiADevPids, info->vid_, info->pid_) && fwVersion > 10800)
           || (isDeviceInContainer(G330DevPids, info->vid_, info->pid_) && fwVersion >= 10621);
}

void PlaybackDepthPostFilterParamsManager::fetchParamFromDevice() {
    std::vector<uint8_t> depthEngineParamData = port_->getRecordedStructData(OB_RAW_DATA_DEPTH_POST_FILTER_PARAMS);
    if(!depthEngineParamData.empty()) {
        uint16_t dataSize = static_cast<uint16_t>(depthEngineParamData.size());
        parseFilterParams(depthEngineParamData.data(), dataSize);
    }
    else {
        THROW_INVALID_DATA_EXCEPTION("Invalid data size for depth poster filter.");
    }
}

void PlaybackDepthPostFilterParamsManager::parseFilterParams(const uint8_t *data, const uint16_t dataSize) {
    uint16_t headerSize = static_cast<uint16_t>(sizeof(DepthPostFilterHeader));
    if(!data || dataSize < headerSize) {
        THROW_INVALID_PARAM_EXCEPTION("Filter parameter parse error: data size is too small.");
    }

    // check magic
    memcpy(&filterHeader_, data, headerSize);
    const uint8_t headerMagic[4] = { 'D', 'P', 'A', 'H' };
    if(memcmp(filterHeader_.magic, headerMagic, 4) != 0) {
        THROW_INVALID_PARAM_EXCEPTION("Filter parameter parse error: magic check failed.");
    }

    // check header size
    if(filterHeader_.header_size != sizeof(DepthPostFilterHeader)) {
        THROW_INVALID_PARAM_EXCEPTION("Filter parameter parse error: header size check failed.");
    }

    // check total size
    uint32_t totalSize = filterHeader_.header_size + filterHeader_.data_size;
    if(dataSize != totalSize) {
        THROW_INVALID_PARAM_EXCEPTION("Filter parameter parse error: data total size check failed.");
    }

    // checksum
    if(!calculateChecksum(data, &filterHeader_)) {
        THROW_INVALID_PARAM_EXCEPTION("Filter parameter parse error: checksum verification failed.");
    }

    if(filterHeader_.version == POSTFILTER_PARAMS_VERSION_0102) {
        parseFilterParamsV0102(data, dataSize);
        headerVersion_ = "v1.0.2";
    }
    else {
        THROW_INVALID_PARAM_EXCEPTION(utils::string::to_string() << "Filter params parse error, got version: " << filterHeader_.version);
    }
}

bool PlaybackDepthPostFilterParamsManager::calculateChecksum(const uint8_t *data, DepthPostFilterHeader *filterHeader) {
    const uint8_t *paramDataStart = data + filterHeader->header_size;
    uint32_t       sum            = 0;
    for(uint32_t i = 0; i < filterHeader->data_size; i++) {
        sum += paramDataStart[i];
    }
    return sum == filterHeader->checksum;
}

void PlaybackDepthPostFilterParamsManager::parseFilterParamsV0102(const uint8_t *data, const uint16_t dataSize) {
    uint16_t totalParamsSize = static_cast<uint16_t>(sizeof(DepthPostFilterParams));
    if(dataSize != totalParamsSize) {
        THROW_INVALID_PARAM_EXCEPTION("V0102 filter parameter parse error: data size mismatch.");
    }

    memcpy(&depthPostFilterParams_, data, totalParamsSize);
    fpFilterConfig_ = depthPostFilterParams_.fp_filter_params;

    TemporalFilterParams tempFilterParams = depthPostFilterParams_.temp_filter_params;
    tempFilterParams_.push_back(std::to_string(tempFilterParams.diff_scale));
    tempFilterParams_.push_back(std::to_string(tempFilterParams.weight));
    tempFilterEnable_ = tempFilterParams.enabled;

    HoleFillingFilterParams holeFilterParams = depthPostFilterParams_.hole_fill_filter_params;
    hfFilterParams_.push_back(std::to_string(holeFilterParams.hole_filling_mode));
    hfFilterEnable_ = holeFilterParams.enabled;

    SpatialFastFilterParams spatFastFilterParams = depthPostFilterParams_.spat_fast_filter_params;
    spatFastFilterParams_.push_back(std::to_string(spatFastFilterParams.win_size));
    spatFastFilterEnable_ = spatFastFilterParams.enabled;

    SpatialAdvancedFilterParams spatAdvFilterParams = depthPostFilterParams_.spat_adv_filter_params;
    spatAdvFilterParams_.push_back(std::to_string(spatAdvFilterParams.magnitude));
    spatAdvFilterParams_.push_back(std::to_string(spatAdvFilterParams.alpha));
    spatAdvFilterParams_.push_back(std::to_string(spatAdvFilterParams.disp_diff));
    spatAdvFilterParams_.push_back(std::to_string(spatAdvFilterParams.radius));
    spatAdvFilterEnable_ = spatAdvFilterParams.enabled;

    SpatialModerateFilterParams spatMdFilterParams = depthPostFilterParams_.spat_mod_filter_params;
    spatMdFilterParams_.push_back(std::to_string(spatMdFilterParams.magnitude));
    spatMdFilterParams_.push_back(std::to_string(spatMdFilterParams.disp_diff));
    spatMdFilterParams_.push_back(std::to_string(spatMdFilterParams.win_size));
    spatMdFilterEnable_ = spatMdFilterParams.enabled;

    EdgeNoiseRemoveFilterParams edgeNMFilterParams = depthPostFilterParams_.edge_noise_rem_filter_params;
    edgeNRFilterParams_.push_back(std::to_string(edgeNMFilterParams.margin_x_th));
    edgeNRFilterParams_.push_back(std::to_string(edgeNMFilterParams.margin_y_th));
    edgeNRFilterParams_.push_back(std::to_string(edgeNMFilterParams.limit_x_th));
    edgeNRFilterParams_.push_back(std::to_string(edgeNMFilterParams.limit_y_th));
    edgeNRFilterParams_.push_back(std::to_string(edgeNMFilterParams.enable_vertical_direction));
    edgeNRFilterParams_.push_back(std::to_string(edgeNMFilterParams.width));
    edgeNRFilterParams_.push_back(std::to_string(edgeNMFilterParams.height));
    edgeNRFilterEnable_ = edgeNMFilterParams.enabled;

    NoiseRemoveFilterParams noiseNMFilterParams = depthPostFilterParams_.noise_rem_params;
    noiseRemFilterParams_.push_back(static_cast<double>(noiseNMFilterParams.max_size));
    noiseRemFilterParams_.push_back(static_cast<double>(noiseNMFilterParams.min_diff));
    noiseRemFilterParams_.push_back(static_cast<double>(noiseNMFilterParams.width));
    noiseRemFilterParams_.push_back(static_cast<double>(noiseNMFilterParams.height));
    noiseRemFilterEnable_ = noiseNMFilterParams.enabled;

    FalsePositiveFilterParams fpFilterParams = depthPostFilterParams_.fp_filter_params;
    fpFilterParams_.clear();
    fpFilterParams_.push_back(std::to_string(fpFilterParams.edge_bleed_params.is_edgeBleedNoise_enable));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.edge_bleed_params.min_x_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.edge_bleed_params.max_x_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.edge_bleed_params.min_y_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.edge_bleed_params.max_y_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.edge_bleed_params.bleed_num));

    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.is_textureSparsityNoise_enable));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.min_x_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.max_x_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.min_y_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.max_y_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.max_depth));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.max_size));

    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.is_patternAmbiguityNoise_enable));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.min_x_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.max_x_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.min_y_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.max_y_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.max_depth));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.max_size));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.max_w_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.texture_sparsity_params.max_h_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.conti_ratio));
    fpFilterParams_.push_back(std::to_string(fpFilterParams.pattern_ambiguity_params.score_array[0]));

    fpFilterEnable_ = fpFilterParams.enabled;
}

}  // namespace libobsensor
