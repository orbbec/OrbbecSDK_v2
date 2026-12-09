// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "PublicTypeHelper.hpp"
#include "exception/ObException.hpp"

#include <algorithm>
#include <cmath>
#include <map>

namespace libobsensor {
namespace utils {

bool getBytesPerPixelNoexcept(OBFormat format, float &bytesPerPixel) {
    bytesPerPixel = 0.0f;
    switch(format) {
    case OB_FORMAT_Y8:
    case OB_FORMAT_BA81:
        bytesPerPixel = 1.f;
        break;
    case OB_FORMAT_Y10:
        bytesPerPixel = 10.f / 8.f;
        break;
    case OB_FORMAT_Y11:
        bytesPerPixel = 11.f / 8.f;
        break;
    case OB_FORMAT_Y12:
    case OB_FORMAT_NV12:
    case OB_FORMAT_YV12:
        bytesPerPixel = 12.f / 8.f;
        break;
    case OB_FORMAT_Y14:
        bytesPerPixel = 14.f / 8.f;
        break;
    case OB_FORMAT_NV21:
    case OB_FORMAT_I420:
        bytesPerPixel = 1.5f;
        break;
    case OB_FORMAT_Y16:
    case OB_FORMAT_Y12C4:
    case OB_FORMAT_Z16:
    case OB_FORMAT_YUYV:
    case OB_FORMAT_UYVY:
    case OB_FORMAT_BYR2:
    case OB_FORMAT_RW16:
    case OB_FORMAT_RW10:
        bytesPerPixel = 2.f;
        break;
    case OB_FORMAT_RGB:
    case OB_FORMAT_BGR:
        bytesPerPixel = 3.f;
        break;
    case OB_FORMAT_RGBA:
    case OB_FORMAT_BGRA:
        bytesPerPixel = 4.f;
        break;
    case OB_FORMAT_POINT:
        bytesPerPixel = 12.f;
        break;
    case OB_FORMAT_RGB_POINT:
        bytesPerPixel = 24.f;
        break;
    default:
        return false;
    }

    return true;
}

float getBytesPerPixel(OBFormat format) {
    float bytesPerPixel = 0.0f;
    if(!getBytesPerPixelNoexcept(format, bytesPerPixel)) {
        THROW_INVALID_PARAM_EXCEPTION("Unsupported image format or invalid encoding detected. Unable to determine the byte-per-pixel value.");
    }

    return bytesPerPixel;
}

uint32_t calcDefaultStrideBytes(OBFormat format, uint32_t width) {
    float bytesPerPixel = 1;

    switch(format) {
    case OB_FORMAT_MJPG:
    case OB_FORMAT_H264:
    case OB_FORMAT_H265:
    case OB_FORMAT_HEVC:
        bytesPerPixel = 1;
        break;
    case OB_FORMAT_RLE:
    case OB_FORMAT_RVL:
        bytesPerPixel = 2;
        break;
    default:  // assume planar format
        bytesPerPixel = getBytesPerPixel(format);
        break;
    }

    uint32_t stride = (uint32_t)(width * bytesPerPixel + 0.5);
    return stride;
}

uint32_t calcVideoFrameMaxDataSize(OBFormat format, uint32_t width, uint32_t height) {
    uint32_t maxFrameDataSize = height * width * 3;
    switch(format) {
    case OB_FORMAT_MJPG:
        maxFrameDataSize = height * width * 2;
        break;
    case OB_FORMAT_H264:
    case OB_FORMAT_H265:
    case OB_FORMAT_HEVC:
        maxFrameDataSize = height * width;
        break;
    case OB_FORMAT_RLE:
    case OB_FORMAT_RVL:
        maxFrameDataSize = height * width * 2;
        break;
    default:  // assume planar format
        maxFrameDataSize = height * calcDefaultStrideBytes(format, width);
        break;
    }
    return maxFrameDataSize;
}

OBFrameType mapStreamTypeToFrameType(OBStreamType type) {
    switch(type) {
    case OB_STREAM_VIDEO:
        return OB_FRAME_VIDEO;
    case OB_STREAM_IR:
        return OB_FRAME_IR;
    case OB_STREAM_COLOR:
        return OB_FRAME_COLOR;
    case OB_STREAM_COLOR_LEFT:
        return OB_FRAME_COLOR_LEFT;
    case OB_STREAM_COLOR_RIGHT:
        return OB_FRAME_COLOR_RIGHT;
    case OB_STREAM_DEPTH:
        return OB_FRAME_DEPTH;
    case OB_STREAM_ACCEL:
        return OB_FRAME_ACCEL;
    case OB_STREAM_GYRO:
        return OB_FRAME_GYRO;
    case OB_STREAM_IR_LEFT:
        return OB_FRAME_IR_LEFT;
    case OB_STREAM_IR_RIGHT:
        return OB_FRAME_IR_RIGHT;
    case OB_STREAM_RAW_PHASE:
        return OB_FRAME_RAW_PHASE;
    case OB_STREAM_CONFIDENCE:
        return OB_FRAME_CONFIDENCE;
    case OB_STREAM_LIDAR:
        return OB_FRAME_LIDAR_POINTS;
    default:
        break;
    }
    return OB_FRAME_UNKNOWN;
}

OBStreamType mapFrameTypeToStreamType(OBFrameType type) {
    switch(type) {
    case OB_FRAME_VIDEO:
        return OB_STREAM_VIDEO;
    case OB_FRAME_IR:
        return OB_STREAM_IR;
    case OB_FRAME_COLOR:
        return OB_STREAM_COLOR;
    case OB_FRAME_COLOR_LEFT:
        return OB_STREAM_COLOR_LEFT;
    case OB_FRAME_COLOR_RIGHT:
        return OB_STREAM_COLOR_RIGHT;
    case OB_FRAME_DEPTH:
        return OB_STREAM_DEPTH;
    case OB_FRAME_ACCEL:
        return OB_STREAM_ACCEL;
    case OB_FRAME_GYRO:
        return OB_STREAM_GYRO;
    case OB_FRAME_IR_LEFT:
        return OB_STREAM_IR_LEFT;
    case OB_FRAME_IR_RIGHT:
        return OB_STREAM_IR_RIGHT;
    case OB_FRAME_RAW_PHASE:
        return OB_STREAM_RAW_PHASE;
    case OB_FRAME_CONFIDENCE:
        return OB_STREAM_CONFIDENCE;
    case OB_FRAME_LIDAR_POINTS:
        return OB_STREAM_LIDAR;
    default:
        break;
    }
    return OB_STREAM_UNKNOWN;
}

OBStreamType mapSensorTypeToStreamType(OBSensorType type) {
    switch(type) {
    case OB_SENSOR_IR:
        return OB_STREAM_IR;
    case OB_SENSOR_COLOR:
        return OB_STREAM_COLOR;
    case OB_SENSOR_COLOR_LEFT:
        return OB_STREAM_COLOR_LEFT;
    case OB_SENSOR_COLOR_RIGHT:
        return OB_STREAM_COLOR_RIGHT;
    case OB_SENSOR_DEPTH:
        return OB_STREAM_DEPTH;
    case OB_SENSOR_ACCEL:
        return OB_STREAM_ACCEL;
    case OB_SENSOR_GYRO:
        return OB_STREAM_GYRO;
    case OB_SENSOR_IR_LEFT:
        return OB_STREAM_IR_LEFT;
    case OB_SENSOR_IR_RIGHT:
        return OB_STREAM_IR_RIGHT;
    case OB_SENSOR_RAW_PHASE:
        return OB_STREAM_RAW_PHASE;
    case OB_SENSOR_CONFIDENCE:
        return OB_STREAM_CONFIDENCE;
    case OB_SENSOR_LIDAR:
        return OB_STREAM_LIDAR;
    default:
        break;
    }
    return OB_STREAM_UNKNOWN;
}

OBSensorType mapStreamTypeToSensorType(OBStreamType type) {
    switch(type) {
    case OB_STREAM_IR:
        return OB_SENSOR_IR;
    case OB_STREAM_COLOR:
        return OB_SENSOR_COLOR;
    case OB_STREAM_COLOR_LEFT:
        return OB_SENSOR_COLOR_LEFT;
    case OB_STREAM_COLOR_RIGHT:
        return OB_SENSOR_COLOR_RIGHT;
    case OB_STREAM_DEPTH:
        return OB_SENSOR_DEPTH;
    case OB_STREAM_ACCEL:
        return OB_SENSOR_ACCEL;
    case OB_STREAM_GYRO:
        return OB_SENSOR_GYRO;
    case OB_STREAM_IR_LEFT:
        return OB_SENSOR_IR_LEFT;
    case OB_STREAM_IR_RIGHT:
        return OB_SENSOR_IR_RIGHT;
    case OB_STREAM_RAW_PHASE:
        return OB_SENSOR_RAW_PHASE;
    case OB_STREAM_CONFIDENCE:
        return OB_SENSOR_CONFIDENCE;
    case OB_STREAM_LIDAR:
        return OB_SENSOR_LIDAR;
    default:
        break;
    }
    return OB_SENSOR_UNKNOWN;
}

OBSensorType mapFrameTypeToSensorType(OBFrameType type) {
    switch(type) {
    case OB_FRAME_COLOR:
        return OB_SENSOR_COLOR;
    case OB_FRAME_COLOR_LEFT:
        return OB_SENSOR_COLOR_LEFT;
    case OB_FRAME_COLOR_RIGHT:
        return OB_SENSOR_COLOR_RIGHT;
    case OB_FRAME_DEPTH:
        return OB_SENSOR_DEPTH;
    case OB_FRAME_IR:
        return OB_SENSOR_IR;
    case OB_FRAME_ACCEL:
        return OB_SENSOR_ACCEL;
    case OB_FRAME_GYRO:
        return OB_SENSOR_GYRO;
    case OB_FRAME_IR_LEFT:
        return OB_SENSOR_IR_LEFT;
    case OB_FRAME_IR_RIGHT:
        return OB_SENSOR_IR_RIGHT;
    case OB_FRAME_CONFIDENCE:
        return OB_SENSOR_CONFIDENCE;
    case OB_FRAME_RAW_PHASE:
        return OB_SENSOR_RAW_PHASE;
    case OB_FRAME_LIDAR_POINTS:
        return OB_SENSOR_LIDAR;
    default:
        break;
    }
    return OB_SENSOR_UNKNOWN;
}

const std::map<uint32_t, OBFormat> fourccToOBFormat = {
    { fourCc2Int('U', 'Y', 'V', 'Y'), OB_FORMAT_UYVY }, { fourCc2Int('Y', 'U', 'Y', '2'), OB_FORMAT_YUYV },  { fourCc2Int('Y', 'U', 'Y', 'V'), OB_FORMAT_YUYV },
    { fourCc2Int('N', 'V', '1', '2'), OB_FORMAT_NV12 }, { fourCc2Int('N', 'V', '2', '1'), OB_FORMAT_NV21 },  { fourCc2Int('M', 'J', 'P', 'G'), OB_FORMAT_MJPG },
    { fourCc2Int('H', '2', '6', '4'), OB_FORMAT_H264 }, { fourCc2Int('H', '2', '6', '5'), OB_FORMAT_H265 },  { fourCc2Int('Y', '1', '2', ' '), OB_FORMAT_Y12 },
    { fourCc2Int('Y', '1', '6', ' '), OB_FORMAT_Y16 },  { fourCc2Int('G', 'R', 'A', 'Y'), OB_FORMAT_GRAY },  { fourCc2Int('Y', '1', '1', ' '), OB_FORMAT_Y11 },
    { fourCc2Int('Y', '8', ' ', ' '), OB_FORMAT_Y8 },   { fourCc2Int('Y', '1', '0', ' '), OB_FORMAT_Y10 },   { fourCc2Int('H', 'E', 'V', 'C'), OB_FORMAT_HEVC },
    { fourCc2Int('Y', '1', '4', ' '), OB_FORMAT_Y14 },  { fourCc2Int('I', '4', '2', '0'), OB_FORMAT_I420 },  { fourCc2Int('Z', '1', '6', ' '), OB_FORMAT_Z16 },
    { fourCc2Int('Y', 'V', '1', '2'), OB_FORMAT_YV12 }, { fourCc2Int('B', 'A', '8', '1'), OB_FORMAT_BA81 },  { fourCc2Int('B', 'Y', 'R', '2'), OB_FORMAT_BYR2 },
    { fourCc2Int('R', 'W', '1', '6'), OB_FORMAT_RW16 }, { fourCc2Int('Y', 'C', 'C', '4'), OB_FORMAT_Y12C4 },
};

const std::map<OBIMUSampleRate, float> IMUSampleRate_Value_Map = {
    { OB_SAMPLE_RATE_1_5625_HZ, 1.5625f }, { OB_SAMPLE_RATE_3_125_HZ, 3.125f }, { OB_SAMPLE_RATE_6_25_HZ, 6.25f }, { OB_SAMPLE_RATE_12_5_HZ, 12.5f },
    { OB_SAMPLE_RATE_25_HZ, 25.f },        { OB_SAMPLE_RATE_50_HZ, 50.f },      { OB_SAMPLE_RATE_100_HZ, 100.f },  { OB_SAMPLE_RATE_200_HZ, 200.f },
    { OB_SAMPLE_RATE_400_HZ, 400.f },      { OB_SAMPLE_RATE_500_HZ, 500.f },    { OB_SAMPLE_RATE_800_HZ, 800.f },  { OB_SAMPLE_RATE_1_KHZ, 1000.f },
    { OB_SAMPLE_RATE_2_KHZ, 2000.f },      { OB_SAMPLE_RATE_4_KHZ, 4000.f },    { OB_SAMPLE_RATE_8_KHZ, 8000.f },  { OB_SAMPLE_RATE_16_KHZ, 16000.f },
    { OB_SAMPLE_RATE_32_KHZ, 32000.f },
};

OBFormat uvcFourccToOBFormat(uint32_t fourcc) {
    auto it = fourccToOBFormat.find(fourcc);
    if(it != fourccToOBFormat.end()) {
        return it->second;
    }
    return OB_FORMAT_UNKNOWN;
}

uint32_t obFormatToUvcFourcc(OBFormat format) {
    auto it = std::find_if(fourccToOBFormat.begin(), fourccToOBFormat.end(), [format](const std::pair<uint32_t, OBFormat> &p) { return p.second == format; });
    if(it != fourccToOBFormat.end()) {
        return it->first;
    }
    return 0;
}

float mapIMUSampleRateToValue(OBIMUSampleRate rate) {
    auto it = IMUSampleRate_Value_Map.find(rate);
    if(it != IMUSampleRate_Value_Map.end()) {
        return it->second;
    }

    return 0.f;
}

OBIMUSampleRate mapValueToIMUSampleRate(float value) {
    for(const auto &entry: IMUSampleRate_Value_Map) {
        const float rateValue = entry.second;
        if(std::abs(rateValue - value) < 1e-5f) {
            return entry.first;
        }
    }

    return OB_SAMPLE_RATE_UNKNOWN;
}

float mapLiDARScanRateToValue(OBLiDARScanRate rate) {
    switch(rate) {
    case OB_LIDAR_SCAN_5HZ:
        return 5.0f;
    case OB_LIDAR_SCAN_10HZ:
        return 10.0f;
    case OB_LIDAR_SCAN_15HZ:
        return 15.0f;
    case OB_LIDAR_SCAN_20HZ:
        return 20.0f;
    case OB_LIDAR_SCAN_25HZ:
        return 25.0f;
    case OB_LIDAR_SCAN_30HZ:
        return 30.0f;
    case OB_LIDAR_SCAN_40HZ:
        return 40.0f;
    default:
        return 0.f;
    }
}

// type to string map
const std::map<OBSensorType, std::string> Sensor_Str_Map = {
    { OB_SENSOR_IR, "IR" },
    { OB_SENSOR_COLOR, "Color" },
    { OB_SENSOR_COLOR_LEFT, "LeftColor" },
    { OB_SENSOR_COLOR_RIGHT, "RightColor" },
    { OB_SENSOR_DEPTH, "Depth" },
    { OB_SENSOR_ACCEL, "Accel" },
    { OB_SENSOR_GYRO, "Gyro" },
    { OB_SENSOR_IR_LEFT, "LeftIR" },
    { OB_SENSOR_IR_RIGHT, "RightIR" },
    { OB_SENSOR_RAW_PHASE, "RawPhase" },
    { OB_SENSOR_CONFIDENCE, "Confidence" },
    { OB_SENSOR_LIDAR, "LiDAR" },
    { OB_SENSOR_UNKNOWN, "Unknown" },
};

const std::map<OBFrameType, std::string> Frame_Str_Map = { { OB_FRAME_UNKNOWN, "Unknown frame type" },
                                                           { OB_FRAME_VIDEO, "Video" },
                                                           { OB_FRAME_IR, "IR" },
                                                           { OB_FRAME_COLOR, "Color" },
                                                           { OB_FRAME_COLOR_LEFT, "Left Color" },
                                                           { OB_FRAME_COLOR_RIGHT, "Right Color" },
                                                           { OB_FRAME_DEPTH, "Depth" },
                                                           { OB_FRAME_ACCEL, "Accel" },
                                                           { OB_FRAME_SET, "SET" },
                                                           { OB_FRAME_POINTS, "Points" },
                                                           { OB_FRAME_GYRO, "Gyro" },
                                                           { OB_FRAME_IR_LEFT, "Left IR" },
                                                           { OB_FRAME_IR_RIGHT, "Right IR" },
                                                           { OB_FRAME_RAW_PHASE, "RawPhase" },
                                                           { OB_FRAME_CONFIDENCE, "Confidence" },
                                                           { OB_FRAME_LIDAR_POINTS, "LiDAR Points" } };

const std::map<OBStreamType, std::string> Stream_Str_Map = { { OB_STREAM_UNKNOWN, "Unknown" },
                                                             { OB_STREAM_VIDEO, "Video" },
                                                             { OB_STREAM_IR, "IR" },
                                                             { OB_STREAM_COLOR, "Color" },
                                                             { OB_STREAM_DEPTH, "Depth" },
                                                             { OB_STREAM_ACCEL, "Accel" },
                                                             { OB_STREAM_GYRO, "Gyro" },
                                                             { OB_STREAM_IR_LEFT, "Left IR" },
                                                             { OB_STREAM_IR_RIGHT, "Right IR" },
                                                             { OB_STREAM_RAW_PHASE, "RawPhase" },
                                                             { OB_STREAM_CONFIDENCE, "Confidence" },
                                                             { OB_STREAM_LIDAR, "LiDAR" },
                                                             { OB_STREAM_COLOR_LEFT, "Left Color" },
                                                             { OB_STREAM_COLOR_RIGHT, "Right Color" } };

const std::map<OBAlignMode, std::string> AlignMode_Str_Map = {
    { ALIGN_DISABLE, "Disable" },
    { ALIGN_D2C_HW_MODE, "D2C(HW)" },
    { ALIGN_D2C_SW_MODE, "D2C(SW)" },
    { ALIGN_C2D_SW_MODE, "C2D(SW)" },
};

const std::map<OBIMUSampleRate, std::string> ImuRate_Str_Map = {
    { OB_SAMPLE_RATE_UNKNOWN, "UNKNOWN" }, { OB_SAMPLE_RATE_1_5625_HZ, "1_5625_HZ" }, { OB_SAMPLE_RATE_3_125_HZ, "3_125_HZ" },
    { OB_SAMPLE_RATE_6_25_HZ, "6_25_HZ" }, { OB_SAMPLE_RATE_12_5_HZ, "12_5_HZ" },     { OB_SAMPLE_RATE_25_HZ, "25_HZ" },
    { OB_SAMPLE_RATE_50_HZ, "50_HZ" },     { OB_SAMPLE_RATE_100_HZ, "100_HZ" },       { OB_SAMPLE_RATE_200_HZ, "200_HZ" },
    { OB_SAMPLE_RATE_500_HZ, "500_HZ" },   { OB_SAMPLE_RATE_1_KHZ, "1_KHZ" },         { OB_SAMPLE_RATE_2_KHZ, "2_KHZ" },
    { OB_SAMPLE_RATE_4_KHZ, "4_KHZ" },     { OB_SAMPLE_RATE_8_KHZ, "8_KHZ" },         { OB_SAMPLE_RATE_16_KHZ, "16_KHZ" },
    { OB_SAMPLE_RATE_32_KHZ, "32_KHZ" },   { OB_SAMPLE_RATE_400_HZ, "400_HZ" },       { OB_SAMPLE_RATE_800_HZ, "800_HZ" }
};

const std::map<OBGyroFullScaleRange, std::string> GyroFullScaleRange_STR_MAP = {
    { OB_GYRO_FS_UNKNOWN, "Unknown" }, { OB_GYRO_FS_16dps, "16dps" },   { OB_GYRO_FS_31dps, "31dps" },   { OB_GYRO_FS_62dps, "62dps" },
    { OB_GYRO_FS_125dps, "125dps" },   { OB_GYRO_FS_250dps, "250dps" }, { OB_GYRO_FS_500dps, "500dps" }, { OB_GYRO_FS_1000dps, "1000dps" },
    { OB_GYRO_FS_2000dps, "2000dps" }, { OB_GYRO_FS_400dps, "400dps" }, { OB_GYRO_FS_800dps, "800dps" }
};

const std::map<OBAccelFullScaleRange, std::string> AccelFullScaleRange_Str_Map = {
    { OB_ACCEL_FS_UNKNOWN, "Unknown" }, { OB_ACCEL_FS_2g, "2g" }, { OB_ACCEL_FS_4g, "4g" },   { OB_ACCEL_FS_8g, "8g" },  { OB_ACCEL_FS_16g, "16g" },
    { OB_ACCEL_FS_3g, "3g" },           { OB_ACCEL_FS_6g, "6g" }, { OB_ACCEL_FS_12g, "12g" }, { OB_ACCEL_FS_24g, "24g" }
};

const std::map<OBLiDARScanRate, std::string> LiDARScanRate_Str_Map = {
    { OB_LIDAR_SCAN_UNKNOWN, "Unknown" }, { OB_LIDAR_SCAN_5HZ, "5HZ" },   { OB_LIDAR_SCAN_10HZ, "10HZ" }, { OB_LIDAR_SCAN_15HZ, "15HZ" },
    { OB_LIDAR_SCAN_20HZ, "20HZ" },       { OB_LIDAR_SCAN_25HZ, "25HZ" }, { OB_LIDAR_SCAN_30HZ, "30HZ" }, { OB_LIDAR_SCAN_40HZ, "40HZ" },
};

const std::map<OBFormat, std::string> Format_Str_Map = {
    { OB_FORMAT_YUYV, "YUYV" },
    { OB_FORMAT_YUY2, "YUY2" },
    { OB_FORMAT_UYVY, "UYVY" },
    { OB_FORMAT_NV12, "NV12" },
    { OB_FORMAT_NV21, "NV21" },
    { OB_FORMAT_MJPG, "MJPG" },
    { OB_FORMAT_H264, "H264" },
    { OB_FORMAT_H265, "H265" },
    { OB_FORMAT_Y16, "Y16" },
    { OB_FORMAT_Y8, "Y8" },
    { OB_FORMAT_Y10, "Y10" },
    { OB_FORMAT_Y11, "Y11" },
    { OB_FORMAT_Y12, "Y12" },
    { OB_FORMAT_GRAY, "GRAY" },
    { OB_FORMAT_HEVC, "HEVC" },
    { OB_FORMAT_I420, "I420" },
    { OB_FORMAT_ACCEL, "ACCEL" },
    { OB_FORMAT_GYRO, "GYRO" },
    { OB_FORMAT_POINT, "POINT" },
    { OB_FORMAT_RGB_POINT, "RGB_POINT" },
    { OB_FORMAT_RLE, "RLE" },
    { OB_FORMAT_RGB, "RGB" },
    { OB_FORMAT_BGR, "BGR" },
    { OB_FORMAT_Y14, "Y14" },
    { OB_FORMAT_BGRA, "BGRA" },
    { OB_FORMAT_COMPRESSED, "COMPRESSED" },
    { OB_FORMAT_RVL, "RVL" },
    { OB_FORMAT_Z16, "Z16" },
    { OB_FORMAT_YV12, "YV12" },
    { OB_FORMAT_BA81, "BA81" },
    { OB_FORMAT_RGBA, "RGBA" },
    { OB_FORMAT_BYR2, "BYR2" },
    { OB_FORMAT_RW16, "RW16" },
    { OB_FORMAT_Y12C4, "Y12C4" },
    { OB_FORMAT_LIDAR_POINT, "LIDAR_POINT" },
    { OB_FORMAT_LIDAR_SPHERE_POINT, "LIDAR_SPHERE_POINT" },
    { OB_FORMAT_LIDAR_SCAN, "LIDAR_SCAN" },
    { OB_FORMAT_LIDAR_CALIBRATION, "LIDAR_CALIBRATION" },
    { OB_FORMAT_RW10, "RW10" },
    { OB_FORMAT_UNKNOWN, "UNKNOWN" },
};

std::map<OBFrameMetadataType, std::string> Metadata_Str_Map = { { OB_FRAME_METADATA_TYPE_TIMESTAMP, "Timestamp" },
                                                                { OB_FRAME_METADATA_TYPE_SENSOR_TIMESTAMP, "Sensor Timestamp" },
                                                                { OB_FRAME_METADATA_TYPE_FRAME_NUMBER, "Frame Number" },
                                                                { OB_FRAME_METADATA_TYPE_AUTO_EXPOSURE, "Auto Exposure" },
                                                                { OB_FRAME_METADATA_TYPE_EXPOSURE, "Exposure" },
                                                                { OB_FRAME_METADATA_TYPE_GAIN, "Gain" },
                                                                { OB_FRAME_METADATA_TYPE_AUTO_WHITE_BALANCE, "Auto White Balance" },
                                                                { OB_FRAME_METADATA_TYPE_WHITE_BALANCE, "White Balance" },
                                                                { OB_FRAME_METADATA_TYPE_BRIGHTNESS, "Brightness" },
                                                                { OB_FRAME_METADATA_TYPE_CONTRAST, "Contrast" },
                                                                { OB_FRAME_METADATA_TYPE_SATURATION, "Saturation" },
                                                                { OB_FRAME_METADATA_TYPE_SHARPNESS, "Sharpness" },
                                                                { OB_FRAME_METADATA_TYPE_BACKLIGHT_COMPENSATION, "Backlight Compensation" },
                                                                { OB_FRAME_METADATA_TYPE_HUE, "Hue" },
                                                                { OB_FRAME_METADATA_TYPE_GAMMA, "Gamma" },
                                                                { OB_FRAME_METADATA_TYPE_POWER_LINE_FREQUENCY, "Power Line Frequency" },
                                                                { OB_FRAME_METADATA_TYPE_LOW_LIGHT_COMPENSATION, "Low Light Compensation" },
                                                                { OB_FRAME_METADATA_TYPE_MANUAL_WHITE_BALANCE, "Manual White Balance" },
                                                                { OB_FRAME_METADATA_TYPE_ACTUAL_FRAME_RATE, "Actual Frame Rate" },
                                                                { OB_FRAME_METADATA_TYPE_FRAME_RATE, "Frame Rate" },
                                                                { OB_FRAME_METADATA_TYPE_AE_ROI_LEFT, "AE ROI Left" },
                                                                { OB_FRAME_METADATA_TYPE_AE_ROI_TOP, "AE ROI Top" },
                                                                { OB_FRAME_METADATA_TYPE_AE_ROI_RIGHT, "AE ROI Right" },
                                                                { OB_FRAME_METADATA_TYPE_AE_ROI_BOTTOM, "AE ROI Bottom" },
                                                                { OB_FRAME_METADATA_TYPE_EXPOSURE_PRIORITY, "Auto Exposure Priority" },
                                                                { OB_FRAME_METADATA_TYPE_HDR_SEQUENCE_NAME, "Sequence Name" },
                                                                { OB_FRAME_METADATA_TYPE_HDR_SEQUENCE_SIZE, "Sequence Size" },
                                                                { OB_FRAME_METADATA_TYPE_HDR_SEQUENCE_INDEX, "Sequence Index" },
                                                                { OB_FRAME_METADATA_TYPE_LASER_POWER, "Laser Power" },
                                                                { OB_FRAME_METADATA_TYPE_LASER_POWER_LEVEL, "Laser Power Level" },
                                                                { OB_FRAME_METADATA_TYPE_LASER_STATUS, "Laser Status" },
                                                                { OB_FRAME_METADATA_TYPE_GPIO_INPUT_DATA, "GPIO Input Data" },
                                                                { OB_FRAME_METADATA_TYPE_DISPARITY_SEARCH_OFFSET, "Disparity Search Offset" },
                                                                { OB_FRAME_METADATA_TYPE_DISPARITY_SEARCH_RANGE, "Disparity Search Range" } };

// type to string
const std::string &obFormatToStr(OBFormat type) {
    auto it = Format_Str_Map.find(type);
    if(it == Format_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered stream type");
    }
    return it->second;
}

const std::string &obFrameToStr(OBFrameType type) {
    auto it = Frame_Str_Map.find(type);
    if(it == Frame_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered frame type");
    }
    return it->second;
}

const std::string &obStreamToStr(OBStreamType type) {
    auto it = Stream_Str_Map.find(type);
    if(it == Stream_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered stream type");
    }
    return it->second;
}

const std::string &obSensorToStr(OBSensorType type) {
    auto it = Sensor_Str_Map.find(type);
    if(it == Sensor_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered sensor type");
    }
    return it->second;
}

const std::string &obAlignModeToStr(OBAlignMode type) {
    auto it = AlignMode_Str_Map.find(type);
    if(it == AlignMode_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered align mode");
    }
    return it->second;
}

const std::string &obImuRateToStr(OBIMUSampleRate type) {
    auto it = ImuRate_Str_Map.find(type);
    if(it == ImuRate_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered imu rate type");
    }
    return it->second;
}

const std::string &GyroFullScaleRangeToStr(OBGyroFullScaleRange type) {
    auto it = GyroFullScaleRange_STR_MAP.find(type);
    if(it == GyroFullScaleRange_STR_MAP.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered gyro full scale range name");
    }
    return it->second;
}

const std::string &AccelFullScaleRangeToStr(OBAccelFullScaleRange type) {
    auto it = AccelFullScaleRange_Str_Map.find(type);
    if(it == AccelFullScaleRange_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered acc full scale range name");
    }
    return it->second;
}

const std::string &LiDARScanRateToStr(OBLiDARScanRate scanRate) {
    auto it = LiDARScanRate_Str_Map.find(scanRate);
    if(it == LiDARScanRate_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered LiDAR scan rate name");
    }
    return it->second;
}

const std::string &MetaDataToStr(OBFrameMetadataType type) {
    auto it = Metadata_Str_Map.find(type);
    if(it == Metadata_Str_Map.end()) {
        THROW_INVALID_PARAM_EXCEPTION("Unregistered metadata name");
    }
    return it->second;
}

// string to type
OBFormat strToOBFormat(const std::string str) {
    for(auto it = Format_Str_Map.begin(); it != Format_Str_Map.end(); ++it) {
        if(it->second == str) {
            return it->first;
        }
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered format type");
}

OBFrameType strToOBFrame(const std::string str) {
    for(auto it = Frame_Str_Map.begin(); it != Frame_Str_Map.end(); ++it) {
        if(it->second == str) {
            return it->first;
        }
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered frame type");
}

OBStreamType strToOBStream(const std::string str) {
    for(auto it = Stream_Str_Map.begin(); it != Stream_Str_Map.end(); ++it) {
        if(it->second == str) {
            return it->first;
        }
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered stream type");
}

OBSensorType strToOBSensor(const std::string str) {
    for(auto it = Sensor_Str_Map.begin(); it != Sensor_Str_Map.end(); ++it) {
        if(it->second == str) {
            return it->first;
        }
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered sensor type");
}

OBAlignMode strToOBAlignMode(const std::string str) {
    for(auto it = AlignMode_Str_Map.begin(); it != AlignMode_Str_Map.end(); ++it) {
        if(it->second == str) {
            return it->first;
        }
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered align mode");
}

OBIMUSampleRate strToObImuRate(const std::string str) {
    for(auto it = ImuRate_Str_Map.begin(); it != ImuRate_Str_Map.end(); ++it) {
        if(it->second == str) {
            return it->first;
        }
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered Imu rate type");
}

OBGyroFullScaleRange strToGyroFullScaleRange(const std::string str) {
    for(auto it = GyroFullScaleRange_STR_MAP.begin(); it != GyroFullScaleRange_STR_MAP.end(); ++it) {
        if(it->second == str) {
            return it->first;
        }
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered gyro full scale range type");
}

OBAccelFullScaleRange strToAccelFullScaleRange(const std::string str) {
    for(auto it = AccelFullScaleRange_Str_Map.begin(); it != AccelFullScaleRange_Str_Map.end(); ++it) {
        if(it->second == str) {
            return it->first;
        }
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered accel full scale range type");
}

float depthPrecisionLevelToUnit(OBDepthPrecisionLevel precision) {
    switch(precision) {
    case OB_PRECISION_1MM:
        return 1.0f;
    case OB_PRECISION_0MM8:
        return 0.8f;
    case OB_PRECISION_0MM4:
        return 0.4f;
    case OB_PRECISION_0MM1:
        return 0.1f;
    case OB_PRECISION_0MM2:
        return 0.2f;
    case OB_PRECISION_0MM5:
        return 0.5f;
    case OB_PRECISION_0MM05:
        return 0.05f;
    default:
        break;
    }
    THROW_INVALID_PARAM_EXCEPTION("Unregistered depth precision level");
}

bool areAlmostEqual(float a, float b, float epsilon = 1e-5f) {
    return std::abs(a - b) < epsilon;
}
OBDepthPrecisionLevel depthUnitToPrecisionLevel(float unit) {
    if(areAlmostEqual(1.0f, unit)) {
        return OB_PRECISION_1MM;
    }
    else if(areAlmostEqual(0.8f, unit)) {
        return OB_PRECISION_0MM8;
    }
    else if(areAlmostEqual(0.4f, unit)) {
        return OB_PRECISION_0MM4;
    }
    else if(areAlmostEqual(0.1f, unit)) {
        return OB_PRECISION_0MM1;
    }
    else if(areAlmostEqual(0.2f, unit)) {
        return OB_PRECISION_0MM2;
    }
    else if(areAlmostEqual(0.5f, unit)) {
        return OB_PRECISION_0MM5;
    }
    else if(areAlmostEqual(0.05f, unit)) {
        return OB_PRECISION_0MM05;
    }
    THROW_INVALID_PARAM_EXCEPTION("Unsupported unit to depth precision level");
}

}  // namespace utils
}  // namespace libobsensor

std::ostream &operator<<(std::ostream &os, const OBFormat &type) {
    os << libobsensor::utils::obFormatToStr(type);
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBFrameType &type) {
    os << libobsensor::utils::obFrameToStr(type);
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBStreamType &type) {
    os << libobsensor::utils::obStreamToStr(type);
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBSensorType &type) {
    os << libobsensor::utils::obSensorToStr(type);
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBIMUSampleRate &type) {
    os << libobsensor::utils::obImuRateToStr(type);
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBGyroFullScaleRange &type) {
    os << libobsensor::utils::GyroFullScaleRangeToStr(type);
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBAccelFullScaleRange &type) {
    os << libobsensor::utils::AccelFullScaleRangeToStr(type);
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBCameraParam &params) {
    os << "{\n"
       << "depthIntrinsic:{ fx:" << params.depthIntrinsic.fx << ",fy:" << params.depthIntrinsic.fy << ",cx:" << params.depthIntrinsic.cx
       << ",cy:" << params.depthIntrinsic.cy << ",width:" << params.depthIntrinsic.width << ",height:" << params.depthIntrinsic.height << "}\n"
       << "rgbIntrinsic:{ fx:" << params.rgbIntrinsic.fx << ",fy:" << params.rgbIntrinsic.fy << ",cx:" << params.rgbIntrinsic.cx
       << ",cy:" << params.rgbIntrinsic.cy << ",width:" << params.rgbIntrinsic.width << ",height:" << params.rgbIntrinsic.height << "}\n"
       << "depthDistortion:{ model:" << params.depthDistortion.model << ",k1:" << params.depthDistortion.k1 << ",k2:" << params.depthDistortion.k2
       << ",k3:" << params.depthDistortion.k3 << ",k4:" << params.depthDistortion.k4 << ",k5:" << params.depthDistortion.k5
       << ",k6:" << params.depthDistortion.k6 << ",p1:" << params.depthDistortion.p1 << ",p2:" << params.depthDistortion.p2 << "}\n"
       << "rgbDistortion:{ model:" << params.rgbDistortion.model << ",k1:" << params.rgbDistortion.k1 << ",k2:" << params.rgbDistortion.k2
       << ",k3:" << params.rgbDistortion.k3 << ",k4:" << params.rgbDistortion.k4 << ",k5:" << params.rgbDistortion.k5 << ",k6:" << params.rgbDistortion.k6
       << ",p1:" << params.rgbDistortion.p1 << ",p2:" << params.rgbDistortion.p2 << "}\n"
       << "transform: rot:[" << params.transform.rot[0] << "," << params.transform.rot[1] << "," << params.transform.rot[2] << "," << params.transform.rot[3]
       << "," << params.transform.rot[4] << "," << params.transform.rot[5] << "," << params.transform.rot[6] << "," << params.transform.rot[7] << ","
       << params.transform.rot[8] << "],trans:" << params.transform.trans[0] << "," << params.transform.trans[1] << "," << params.transform.trans[2] << "}\n"
       << "isMirror:" << params.isMirrored << "\n"
       << "}";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBCalibrationParam &type) {
    os << "{\n"
       << "intrinsics:[ { cx:" << type.intrinsics[0].cx << ", cy" << type.intrinsics[0].cy << ", fx" << type.intrinsics[0].fx << ", fy" << type.intrinsics[0].fy
       << ", width" << type.intrinsics[0].width << ", height" << type.intrinsics[0].height << "},\n"
       << " { cx:" << type.intrinsics[1].cx << ", cy" << type.intrinsics[1].cy << ", fx" << type.intrinsics[1].fx << ", fy" << type.intrinsics[1].fy
       << ", width" << type.intrinsics[1].width << ", height" << type.intrinsics[1].height << "},\n"
       << " { cx:" << type.intrinsics[2].cx << ", cy" << type.intrinsics[2].cy << ", fx" << type.intrinsics[2].fx << ", fy" << type.intrinsics[2].fy
       << ", width" << type.intrinsics[2].width << ", height" << type.intrinsics[2].height << "},\n"
       << " { cx:" << type.intrinsics[3].cx << ", cy" << type.intrinsics[3].cy << ", fx" << type.intrinsics[3].fx << ", fy" << type.intrinsics[3].fy
       << ", width" << type.intrinsics[3].width << ", height" << type.intrinsics[3].height << "},\n"
       << " { cx:" << type.intrinsics[4].cx << ", cy" << type.intrinsics[4].cx << ", fx" << type.intrinsics[4].fx << ", fy" << type.intrinsics[4].fy
       << ", width" << type.intrinsics[4].width << ", height" << type.intrinsics[4].height << "},\n"
       << " { cx:" << type.intrinsics[5].cx << ", cy" << type.intrinsics[5].cy << ", fx" << type.intrinsics[5].fx << ", fy" << type.intrinsics[5].fy
       << ", width" << type.intrinsics[5].width << ", height" << type.intrinsics[5].height << "},\n"
       << " { cx:" << type.intrinsics[6].cx << ", cy" << type.intrinsics[6].cy << ", fx" << type.intrinsics[6].fx << ", fy" << type.intrinsics[6].fy
       << ", width" << type.intrinsics[6].width << ", height" << type.intrinsics[6].height << "},\n"
       << " { cx:" << type.intrinsics[7].cx << ", cy" << type.intrinsics[7].cy << ", fx" << type.intrinsics[7].fx << ", fy" << type.intrinsics[7].fy
       << ", width" << type.intrinsics[7].width << ", height" << type.intrinsics[7].height << "},\n"
       << " { cx:" << type.intrinsics[8].cx << ", cy" << type.intrinsics[8].cy << ", fx" << type.intrinsics[8].fx << ", fy" << type.intrinsics[8].fy
       << ", width" << type.intrinsics[8].width << ", height" << type.intrinsics[8].height << "},\n"
       << "]\n"
       << "distortion:[ { model:" << type.distortion[0].model << ", k1:" << type.distortion[0].k1 << ", k2:" << type.distortion[0].k2
       << ", k3:" << type.distortion[0].k3 << ", k4:" << type.distortion[0].k4 << ", k5:" << type.distortion[0].k5 << ", k6:" << type.distortion[0].k6
       << ", p1:" << type.distortion[0].p1 << ", p2:" << type.distortion[0].p2 << "},\n"
       << " { model:" << type.distortion[1].model << ", k1:" << type.distortion[1].k1 << ", k2:" << type.distortion[1].k2 << ", k3:" << type.distortion[1].k3
       << ", k4:" << type.distortion[1].k4 << ", k5:" << type.distortion[1].k5 << ", k6:" << type.distortion[1].k6 << ", p1:" << type.distortion[1].p1
       << ", p2:" << type.distortion[1].p2 << "},\n"
       << " { model:" << type.distortion[2].model << ", k1:" << type.distortion[2].k1 << ", k2:" << type.distortion[2].k2 << ", k3:" << type.distortion[2].k3
       << ", k4:" << type.distortion[2].k4 << ", k5:" << type.distortion[2].k5 << ", k6:" << type.distortion[2].k6 << ", p1:" << type.distortion[2].p1
       << ", p2:" << type.distortion[2].p2 << "},\n"
       << " { model:" << type.distortion[3].model << ", k1:" << type.distortion[3].k1 << ", k2:" << type.distortion[3].k2 << ", k3:" << type.distortion[3].k3
       << ", k4:" << type.distortion[3].k4 << ", k5:" << type.distortion[3].k5 << ", k6:" << type.distortion[3].k6 << ", p1:" << type.distortion[3].p1
       << ", p2:" << type.distortion[3].p2 << "},\n"
       << " { model:" << type.distortion[4].model << ", k1:" << type.distortion[4].k1 << ", k2:" << type.distortion[4].k2 << ", k3:" << type.distortion[4].k3
       << ", k4:" << type.distortion[4].k4 << ", k5:" << type.distortion[4].k5 << ", k6:" << type.distortion[4].k6 << ", p1:" << type.distortion[4].p1
       << ", p2:" << type.distortion[4].p2 << "},\n"
       << " { model:" << type.distortion[5].model << ", k1:" << type.distortion[5].k1 << ", k2:" << type.distortion[5].k2 << ", k3:" << type.distortion[5].k3
       << ", k4:" << type.distortion[5].k4 << ", k5:" << type.distortion[5].k5 << ", k6:" << type.distortion[5].k6 << ", p1:" << type.distortion[5].p1
       << ", p2:" << type.distortion[5].p2 << "},\n"
       << " { model:" << type.distortion[6].model << ", k1:" << type.distortion[6].k1 << ", k2:" << type.distortion[6].k2 << ", k3:" << type.distortion[6].k3
       << ", k4:" << type.distortion[6].k4 << ", k5:" << type.distortion[6].k5 << ", k6:" << type.distortion[6].k6 << ", p1:" << type.distortion[6].p1
       << ", p2:" << type.distortion[6].p2 << "},\n"
       << " { model:" << type.distortion[7].model << ", k1:" << type.distortion[7].k1 << ", k2:" << type.distortion[7].k2 << ", k3:" << type.distortion[7].k3
       << ", k4:" << type.distortion[7].k4 << ", k5:" << type.distortion[7].k5 << ", k6:" << type.distortion[7].k6 << ", p1:" << type.distortion[7].p1
       << ", p2:" << type.distortion[7].p2 << "},\n"
       << " { model:" << type.distortion[8].model << ", k1:" << type.distortion[8].k1 << ", k2:" << type.distortion[8].k2 << ", k3:" << type.distortion[8].k3
       << ", k4:" << type.distortion[8].k4 << ", k5:" << type.distortion[8].k5 << ", k6:" << type.distortion[8].k6 << ", p1:" << type.distortion[8].p1
       << ", p2:" << type.distortion[8].p2 << "},\n"
       << "]\n"
       << "extrinsics:[ ]\n"
       << "}\n";

    return os;
}

std::ostream &operator<<(std::ostream &os, const OBPoint3f &type) {
    os << "{\n"
       << "x:" << type.x << ", y:" << type.y << ", z:" << type.z << "\n"
       << "}\n";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBExtrinsic &type) {
    os << "{\n"
       << "rot:[ " << type.rot[0] << ", " << type.rot[1] << ", " << type.rot[2] << ", " << type.rot[3] << ", " << type.rot[4] << ", " << type.rot[5] << ", "
       << type.rot[6] << ", " << type.rot[7] << ", " << type.rot[8] << "]\n"
       << "trans:[ " << type.trans[0] << ", " << type.trans[1] << ", " << type.trans[2] << "]\n"
       << "}\n";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBPoint2f &type) {
    os << "{\n"
       << "x:" << type.x << ", y:" << type.y << "\n"
       << "}\n";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBCameraIntrinsic &type) {
    os << "{\n"
       << "cx:" << type.cx << ", cy:" << type.cy << ", fx:" << type.fx << ", fy:" << type.fy << ", width:" << type.width << ", height:" << type.height << "\n"
       << "}\n";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBCameraDistortion &type) {
    os << "{\n"
       << "model:" << type.model << ", k1:" << type.k1 << ", k2:" << type.k2 << ", k3:" << type.k3 << ", k4:" << type.k4 << ", k5:" << type.k5
       << ", k6:" << type.k6 << ", p1:" << type.p1 << ", p2:" << type.p2 << "\n"
       << "}\n";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBFilterConfigValueType &type) {
    switch(type) {
    case OB_FILTER_CONFIG_VALUE_TYPE_INT:
        os << "INT";
        break;
    case OB_FILTER_CONFIG_VALUE_TYPE_FLOAT:
        os << "FLOAT";
        break;
    case OB_FILTER_CONFIG_VALUE_TYPE_BOOLEAN:
        os << "BOOLEAN";
        break;
    default:
        os << "INVALID";
        break;
    }
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBExceptionType &type) {
    switch(type) {
    case OB_EXCEPTION_STD_EXCEPTION:
        os << "STD_EXCEPTION";
        break;
    case OB_EXCEPTION_TYPE_CAMERA_DISCONNECTED:
        os << "CAMERA_DISCONNECTED";
        break;
    case OB_EXCEPTION_TYPE_PLATFORM:
        os << "PLATFORM";
        break;
    case OB_EXCEPTION_TYPE_INVALID_VALUE:
        os << "INVALID_VALUE";
        break;
    case OB_EXCEPTION_TYPE_WRONG_API_CALL_SEQUENCE:
        os << "WRONG_API_CALL_SEQUENCE";
        break;
    case OB_EXCEPTION_TYPE_NOT_IMPLEMENTED:
        os << "NOT_IMPLEMENTED";
        break;
    case OB_EXCEPTION_TYPE_IO:
        os << "IO";
        break;
    case OB_EXCEPTION_TYPE_MEMORY:
        os << "MEMORY";
        break;
    case OB_EXCEPTION_TYPE_UNSUPPORTED_OPERATION:
        os << "UNSUPPORTED_OPERATION";
        break;
    case OB_EXCEPTION_TYPE_ACCESS_DENIED:
        os << "ACCESS_DENIED";
        break;
    case OB_EXCEPTION_TYPE_DEVICE_UNAVAILABLE:
        os << "DEVICE_UNAVAILABLE";
        break;
    case OB_EXCEPTION_TYPE_NOT_FOUND:
        os << "NOT_FOUND";
        break;
    case OB_EXCEPTION_TYPE_RESOURCE_BUSY:
        os << "RESOURCE_BUSY";
        break;
    case OB_EXCEPTION_TYPE_LICENSE_VERIFY_FAILED:
        os << "LICENSE_VERIFY_FAILED";
        break;
    default:
        os << "UNKNOWN";
        break;
    }
    return os;
}
std::ostream &operator<<(std::ostream &os, const OBDERectifyD2CParams &params) {
    os << "{\n"
       << "  leftIntrin: { fx: " << params.leftIntrin.fx << ", fy: " << params.leftIntrin.fy << ", cx: " << params.leftIntrin.cx
       << ", cy: " << params.leftIntrin.cy << ", width: " << params.leftIntrin.width << ", height: " << params.leftIntrin.height << " },\n"

       << "  leftDisto: {  k1: " << params.leftDisto.k1 << ", k2: " << params.leftDisto.k2 << ", k3: " << params.leftDisto.k3 << ", k4: " << params.leftDisto.k4
       << ", k5: " << params.leftDisto.k5 << ", k6: " << params.leftDisto.k6 << ", p1: " << params.leftDisto.p1 << ", p2: " << params.leftDisto.p2 << " },\n"

       << "  leftRot: [ ";
    for(int i = 0; i < 9; ++i) {
        os << params.leftRot[i] << (i < 8 ? ", " : " ");
    }
    os << "],\n"

       << "  rightIntrin: { fx: " << params.rightIntrin.fx << ", fy: " << params.rightIntrin.fy << ", cx: " << params.rightIntrin.cx
       << ", cy: " << params.rightIntrin.cy << ", width: " << params.rightIntrin.width << ", height: " << params.rightIntrin.height << " },\n"

       << "  rightDisto: {  k1: " << params.rightDisto.k1 << ", k2: " << params.rightDisto.k2 << ", k3: " << params.rightDisto.k3
       << ", k4: " << params.rightDisto.k4 << ", k5: " << params.rightDisto.k5 << ", k6: " << params.rightDisto.k6 << ", p1: " << params.rightDisto.p1
       << ", p2: " << params.rightDisto.p2 << " },\n"

       << "  rightRot: [ ";
    for(int i = 0; i < 9; ++i) {
        os << params.rightRot[i] << (i < 8 ? ", " : " ");
    }
    os << "],\n"

       << "  leftVirtualIntrin: { fx: " << params.leftVirtualIntrin.fx << ", fy: " << params.leftVirtualIntrin.fy << ", cx: " << params.leftVirtualIntrin.cx
       << ", cy: " << params.leftVirtualIntrin.cy << ", width: " << params.leftVirtualIntrin.width << ", height: " << params.leftVirtualIntrin.height << " },\n"

       << "  rightVirtualIntrin: { fx: " << params.rightVirtualIntrin.fx << ", fy: " << params.rightVirtualIntrin.fy << ", cx: " << params.rightVirtualIntrin.cx
       << ", cy: " << params.rightVirtualIntrin.cy << ", width: " << params.rightVirtualIntrin.width << ", height: " << params.rightVirtualIntrin.height
       << " }\n"

       << "}";

    return os;
}

std::ostream &operator<<(std::ostream &os, const OBDEIRTransformParam &params) {
    os << "{\n"
       << "  transform_vlr: {\n"
       << "    rot: [ " << params.transform_vlr.rot[0] << ", " << params.transform_vlr.rot[1] << ", " << params.transform_vlr.rot[2] << ", "
       << params.transform_vlr.rot[3] << ", " << params.transform_vlr.rot[4] << ", " << params.transform_vlr.rot[5] << ", " << params.transform_vlr.rot[6]
       << ", " << params.transform_vlr.rot[7] << ", " << params.transform_vlr.rot[8] << " ],\n"
       << "    trans: [ " << params.transform_vlr.trans[0] << ", " << params.transform_vlr.trans[1] << ", " << params.transform_vlr.trans[2] << " ]\n"
       << "  },\n"
       << "  transform_lr: {\n"
       << "    rot(Euler): [ " << params.transform_lr.rot[0] << ", " << params.transform_lr.rot[1] << ", " << params.transform_lr.rot[2] << " ],\n"
       << "    trans: [ " << params.transform_lr.trans[0] << ", " << params.transform_lr.trans[1] << ", " << params.transform_lr.trans[2] << " ]\n"
       << "  },\n"
       << "  reserve: [ " << params.reserve[0] << ", " << params.reserve[1] << " ]\n"
       << "}";

    return os;
}

std::ostream &operator<<(std::ostream &os, const OBPlaybackStatus &status) {
    switch(status) {
    case OB_PLAYBACK_UNKNOWN:
        os << "Unknown";
        break;
    case OB_PLAYBACK_PLAYING:
        os << "Playing";
        break;
    case OB_PLAYBACK_PAUSED:
        os << "Paused";
        break;
    case OB_PLAYBACK_STOPPED:
        os << "Stopped";
        break;
    default:
        os << "Unsupported enumeration value";
        break;
    }
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBMultiDeviceSyncConfig &config) {
    os << "{" << "syncMode: ";
    switch(config.syncMode) {
    case OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN:
        os << "free run";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_STANDALONE:
        os << "standalone";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_PRIMARY:
        os << "primary";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_SECONDARY:
        os << "secondary";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_SECONDARY_SYNCED:
        os << "secondary synced";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_SOFTWARE_TRIGGERING:
        os << "software triggering";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_HARDWARE_TRIGGERING:
        os << "hardware triggering";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_IR_IMU_SYNC:
        os << "IR and IMU";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_SOFTWARE_SYNCED:
        os << "software synced";
        break;
    case OB_MULTI_DEVICE_SYNC_MODE_GROUP_ACTIONS:
        os << "group actions";
        break;
    default:
        os << "unknown(" << config.syncMode << ")";
        break;
    }
    auto enable = (config.triggerOutEnable ? "true" : "false");
    os << ", depthDelayUs: " << config.depthDelayUs << ", colorDelayUs: " << config.colorDelayUs << ", trigger2ImageDelayUs: " << config.trigger2ImageDelayUs
       << ", triggerOutEnable: " << enable << ", triggerOutDelayUs: " << config.triggerOutDelayUs << ", framesPerTrigger: " << config.framesPerTrigger << "}";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBDeviceSyncConfig &config) {
    os << "{" << "syncMode: ";
    switch(config.syncMode) {
    case OB_SYNC_MODE_CLOSE:
        os << "free run";
        break;
    case OB_SYNC_MODE_STANDALONE:
        os << "standalone";
        break;
    case OB_SYNC_MODE_PRIMARY:
        os << "primary";
        break;
    case OB_SYNC_MODE_SECONDARY:
        os << "secondary";
        break;
    case OB_SYNC_MODE_PRIMARY_MCU_TRIGGER:
        os << "mcu trigger";
        break;
    case OB_SYNC_MODE_PRIMARY_IR_TRIGGER:
        os << "ir trigger";
        break;
    case OB_SYNC_MODE_PRIMARY_SOFT_TRIGGER:
        os << "software trigger";
        break;
    case OB_SYNC_MODE_SECONDARY_SOFT_TRIGGER:
        os << "secondary software trigger";
        break;
    case OB_SYNC_MODE_IR_IMU_SYNC:
        os << "IR and IMU";
        break;
    default:
        os << "unknown(" << config.syncMode << ")";
        break;
    }
    os << ", irTriggerSignalInDelay: " << config.irTriggerSignalInDelay << ", rgbTriggerSignalInDelay: " << config.rgbTriggerSignalInDelay
       << ", deviceTriggerSignalOutDelay: " << config.deviceTriggerSignalOutDelay
       << ", deviceTriggerSignalOutPolarity: " << config.deviceTriggerSignalOutPolarity << ", mcuTriggerFrequency: " << config.mcuTriggerFrequency
       << ", deviceId: " << config.deviceId << "}";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBDeviceAccessMode &mode) {
    switch(mode) {
    case OB_DEVICE_ACCESS_DENIED:
        os << "access denied";
        break;
    case OB_DEVICE_EXCLUSIVE_ACCESS:
        os << "exclusive access";
        break;
    case OB_DEVICE_CONTROL_ACCESS:
        os << "control access";
        break;
    case OB_DEVICE_MONITOR_ACCESS:
        os << "monitor access";
        break;
    case OB_DEVICE_DEFAULT_ACCESS:
        os << "default access";
        break;
    default:
        os << "unknown access";
        break;
    }

    os << "(" << static_cast<uint32_t>(mode) << ")";
    return os;
}

std::ostream &operator<<(std::ostream &os, const OBClockType &type) {
    switch(type) {
    case OB_CLOCK_TYPE_REALTIME:
        os << "realtime";
        break;
    case OB_CLOCK_TYPE_MONOTONIC:
        os << "monotonic";
        break;
    default:
        os << "unknown type";
        break;
    }
    os << "(" << static_cast<uint32_t>(type) << ")";
    return os;
}
