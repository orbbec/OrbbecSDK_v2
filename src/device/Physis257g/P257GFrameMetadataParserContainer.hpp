// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "metadata/FrameMetadataParserContainer.hpp"
#include "P257GMetadataParser.hpp"

namespace libobsensor {

// Recorded frame fields only. Settings are registered separately for live devices.
class P257GColorFrameMetadataParserContainer : public FrameMetadataParserContainer {
public:
    explicit P257GColorFrameMetadataParserContainer(IDevice *owner) : FrameMetadataParserContainer(owner) {
        registerParser(OB_FRAME_METADATA_TYPE_TIMESTAMP, std::make_shared<P257GMetadataTimestampParser<P257GColorUvcMetadata>>());
        registerParser(OB_FRAME_METADATA_TYPE_SENSOR_TIMESTAMP, std::make_shared<P257GColorMetadataSensorTimestampParser>());
        registerParser(OB_FRAME_METADATA_TYPE_FRAME_NUMBER, makeStructureMetadataParser(&P257GCommonUvcMetadata::frame_counter));
        registerParser(OB_FRAME_METADATA_TYPE_ACTUAL_FRAME_RATE,
                       std::make_shared<P257GFrameRateMetadataParser<P257GColorUvcMetadata>>(owner->isPlaybackDevice()));
        registerParser(OB_FRAME_METADATA_TYPE_EXPOSURE, makeStructureMetadataParser(&P257GCommonUvcMetadata::exposure));
        registerParser(OB_FRAME_METADATA_TYPE_GAIN, makeStructureMetadataParser(&P257GColorUvcMetadata::gain_level));
    }

    virtual ~P257GColorFrameMetadataParserContainer() override = default;
};

class P257GLeftColorFrameMetadataParserContainer : public P257GColorFrameMetadataParserContainer {
public:
    P257GLeftColorFrameMetadataParserContainer(IDevice *owner, OBSensorType sensorType = OB_SENSOR_COLOR_LEFT) : P257GColorFrameMetadataParserContainer(owner) {
        auto device = getOwner();

        registerParser(OB_FRAME_METADATA_TYPE_AUTO_EXPOSURE,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AUTO_EXPOSURE, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_AUTO_WHITE_BALANCE,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AUTO_WHITE_BALANCE, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_WHITE_BALANCE,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_WHITE_BALANCE, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_BRIGHTNESS, std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_BRIGHTNESS, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_CONTRAST, std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_CONTRAST, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_SATURATION, std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_SATURATION, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_SHARPNESS, std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_SHARPNESS, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_BACKLIGHT_COMPENSATION,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_BACKLIGHT_COMPENSATION, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_POWER_LINE_FREQUENCY,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_POWER_LINE_FREQUENCY, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_LEFT, std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_LEFT, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_TOP, std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_TOP, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_RIGHT,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_RIGHT, sensorType));
        registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_BOTTOM,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_BOTTOM, sensorType));
    }

    virtual ~P257GLeftColorFrameMetadataParserContainer() override = default;
};

class P257GRightColorFrameMetadataParserContainer : public P257GColorFrameMetadataParserContainer {
public:
    P257GRightColorFrameMetadataParserContainer(IDevice *owner) : P257GColorFrameMetadataParserContainer(owner) {
        auto device = getOwner();

        registerParser(OB_FRAME_METADATA_TYPE_AUTO_EXPOSURE,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AUTO_EXPOSURE, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_AUTO_WHITE_BALANCE,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AUTO_WHITE_BALANCE, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_WHITE_BALANCE,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_WHITE_BALANCE, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_BRIGHTNESS,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_BRIGHTNESS, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_CONTRAST,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_CONTRAST, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_SATURATION,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_SATURATION, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_SHARPNESS,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_SHARPNESS, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_BACKLIGHT_COMPENSATION,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_BACKLIGHT_COMPENSATION, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_POWER_LINE_FREQUENCY,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_POWER_LINE_FREQUENCY, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_LEFT,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_LEFT, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_TOP,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_TOP, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_RIGHT,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_RIGHT, OB_SENSOR_COLOR_RIGHT));
        registerParser(OB_FRAME_METADATA_TYPE_AE_ROI_BOTTOM,
                       std::make_shared<P257GColorMetadataParser>(device, OB_FRAME_METADATA_TYPE_AE_ROI_BOTTOM, OB_SENSOR_COLOR_RIGHT));
    }

    virtual ~P257GRightColorFrameMetadataParserContainer() override = default;
};

// Virtual depth and confidence expose only identity, timestamps and configured frame rate.
class P257GDepthFrameMetadataParserContainer : public FrameMetadataParserContainer {
public:
    explicit P257GDepthFrameMetadataParserContainer(IDevice *owner) : FrameMetadataParserContainer(owner) {
        registerParser(OB_FRAME_METADATA_TYPE_TIMESTAMP, std::make_shared<P257GMetadataTimestampParser<P257GDepthUvcMetadata>>());
        registerParser(OB_FRAME_METADATA_TYPE_SENSOR_TIMESTAMP, std::make_shared<P257GMetadataTimestampParser<P257GDepthUvcMetadata>>());
        registerParser(OB_FRAME_METADATA_TYPE_FRAME_NUMBER, makeStructureMetadataParser(&P257GCommonUvcMetadata::frame_counter));
        registerParser(OB_FRAME_METADATA_TYPE_ACTUAL_FRAME_RATE,
                       std::make_shared<P257GFrameRateMetadataParser<P257GDepthUvcMetadata>>(owner->isPlaybackDevice()));
    }

    virtual ~P257GDepthFrameMetadataParserContainer() override = default;
};

}  // namespace libobsensor
