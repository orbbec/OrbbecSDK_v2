// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "component/metadata/FrameMetadataParserContainer.hpp"
#include "P157GMetadataParser.hpp"

namespace libobsensor {

class P157GFrameMetadataParserContainer : public FrameMetadataParserContainer {
public:
    explicit P157GFrameMetadataParserContainer(IDevice *owner) : FrameMetadataParserContainer(owner) {
        auto device = getOwner();

        registerParser(OB_FRAME_METADATA_TYPE_TIMESTAMP, std::make_shared<P157GMetadataTimestampParser>());
        registerParser(OB_FRAME_METADATA_TYPE_SENSOR_TIMESTAMP, std::make_shared<P157GColorMetadataSensorTimestampParser>());
        registerParser(OB_FRAME_METADATA_TYPE_FRAME_NUMBER, makeStructureMetadataParser(&P157GCommonUvcMetadata::frame_counter));
        registerParser(OB_FRAME_METADATA_TYPE_ACTUAL_FRAME_RATE,
                       std::make_shared<P157GFrameRateMetadataParser>(device->isPlaybackDevice()));

        registerParser(OB_FRAME_METADATA_TYPE_EXPOSURE, makeStructureMetadataParser(&P157GCommonUvcMetadata::exposure));
        registerParser(OB_FRAME_METADATA_TYPE_GAIN, makeStructureMetadataParser(&P157GColorUvcMetadata::gain_level));

        if(!device->isPlaybackDevice()) {
            // These settings are not stored per frame; report the live device property values only.
            registerParser(OB_FRAME_METADATA_TYPE_AUTO_EXPOSURE, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_AUTO_EXPOSURE));
            registerParser(OB_FRAME_METADATA_TYPE_AUTO_WHITE_BALANCE,
                           std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_AUTO_WHITE_BALANCE));
            registerParser(OB_FRAME_METADATA_TYPE_WHITE_BALANCE, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_WHITE_BALANCE));

            registerParser(OB_FRAME_METADATA_TYPE_BRIGHTNESS, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_BRIGHTNESS));
            registerParser(OB_FRAME_METADATA_TYPE_CONTRAST, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_CONTRAST));
            registerParser(OB_FRAME_METADATA_TYPE_SATURATION, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_SATURATION));
            registerParser(OB_FRAME_METADATA_TYPE_SHARPNESS, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_SHARPNESS));
            registerParser(OB_FRAME_METADATA_TYPE_GAMMA, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_GAMMA));
            registerParser(OB_FRAME_METADATA_TYPE_POWER_LINE_FREQUENCY,
                           std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_POWER_LINE_FREQUENCY));
            registerParser(OB_FRAME_METADATA_TYPE_BACKLIGHT_COMPENSATION,
                           std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_BACKLIGHT_COMPENSATION));
            registerParser(OB_FRAME_METADATA_TYPE_LOW_LIGHT_COMPENSATION,
                           std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_LOW_LIGHT_COMPENSATION));

            if(device->getPropertyServer()->isPropertySupported(OB_PROP_COLOR_HUE_INT, PROP_OP_READ, PROP_ACCESS_USER)) {
                registerParser(OB_FRAME_METADATA_TYPE_HUE, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_HUE));
            }

            registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_LEFT, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_LEFT));
            registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_TOP, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_TOP));
            registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_RIGHT, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_RIGHT));
            registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_BOTTOM, std::make_shared<P157GPropertyMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_BOTTOM));
        }
    }

    virtual ~P157GFrameMetadataParserContainer() override = default;
};

}  // namespace libobsensor
