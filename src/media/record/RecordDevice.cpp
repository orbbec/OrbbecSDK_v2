// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "RecordDevice.hpp"
#include "common/DevicePids.hpp"
#include "frame/FrameFactory.hpp"
#include "DeviceBase.hpp"
#include "IAlgParamManager.hpp"
#include "property/InternalProperty.hpp"
#include "utils/MediaUtils.hpp"
#include "IDeviceSyncConfigurator.hpp"
#include "openni/OpenNIDisparitySensor.hpp"
#include "openni/OpenNIDeviceBase.hpp"
#include "comprehensivefilter/DepthPostFilterParamsManager.hpp"

namespace libobsensor {

RecordDevice::RecordDevice(std::shared_ptr<IDevice> device, const std::string &filePath, bool compressionsEnabled)
    : device_(device), filePath_(filePath), isCompressionsEnabled_(compressionsEnabled), maxFrameQueueSize_(UINT16_MAX), isPaused_(false) {

    writer_ = std::make_shared<RosWriter>(filePath_, isCompressionsEnabled_);
    writeAllProperties();
}

void RecordDevice::init() {
    const auto &sensorTypeList = device_->getSensorTypeList();

    // Populate all once-flags before registering any callback, so an in-flight callback never
    // observes a partially built map.
    for(const auto &sensorType: sensorTypeList) {
        sensorOnceFlags_[sensorType] = std::unique_ptr<std::once_flag>(new std::once_flag());
    }

    // The callback captures a weak_ptr, not this. It locks it before touching any member, so the
    // RecordDevice cannot be destroyed while a callback is running, and a callback that arrives
    // during/after destruction simply drops the frame.
    std::weak_ptr<RecordDevice> weakSelf = shared_from_this();
    for(const auto &sensorType: sensorTypeList) {
        device_->getSensor(sensorType)->setFrameRecordingCallback([weakSelf](std::shared_ptr<const Frame> frame) {
            auto self = weakSelf.lock();
            if(!self) {
                return;
            }
            self->onFrameRecordingCallback(frame);
        });
    }
}

RecordDevice::~RecordDevice() {
    isPaused_                  = true;
    const auto &sensorTypeList = device_->getSensorTypeList();
    for(const auto &sensorType: sensorTypeList) {
        device_->getSensor(sensorType)->setFrameRecordingCallback(nullptr);
    }

    for(auto &item: frameQueueMap_) {
        item.second->flush();
    }

    // stop recorder and write device&frame info
    bool hasError = false;
    BEGIN_TRY_EXECUTE({ stopRecord(); })
    CATCH_EXCEPTION_AND_EXECUTE({
        LOG_DEBUG("RecordDevice Destructor: set bag state to error");
        hasError = true;
    })
    writer_->stop(hasError);
    LOG_DEBUG("RecordDevice Destructor");
}

void RecordDevice::onFrameRecordingCallback(std::shared_ptr<const Frame> frame) {
    if(isPaused_) {
        return;
    }

    auto sensorType = utils::mapFrameTypeToSensorType(frame->getType());
    initializeFrameQueueOnce(sensorType, frame);

    auto copy = FrameFactory::createFrameFromOtherFrame(frame, true);
    {
        std::unique_lock<std::mutex> lock(frameCallbackMutex_);
        if(frameQueueMap_.count(sensorType)) {
            frameQueueMap_[sensorType]->enqueue(copy);
        }
    }
}

void RecordDevice::pause() {
    LOG_DEBUG("pause record device");
    isPaused_ = true;
}

void RecordDevice::resume() {
    LOG_DEBUG("resume record device");
    isPaused_ = false;
}

void RecordDevice::initializeFrameQueueOnce(OBSensorType sensorType, std::shared_ptr<const Frame> frame) {
    // todo: change lazy initialization to eager initialization
    std::call_once(*sensorOnceFlags_[sensorType], [this, sensorType, frame]() {
        std::unique_lock<std::mutex> lock(frameQueueInitMutex_);
        frameQueueMap_[sensorType] = std::make_shared<FrameQueue<const Frame>>(maxFrameQueueSize_);
        frameQueueMap_[sensorType]->start([this, sensorType](std::shared_ptr<const Frame> frame) { writer_->writeFrame(sensorType, frame); });
    });
}

void RecordDevice::writeAllProperties() {
    writeVersionProperty();
    writeFilterProperty();
    writeFrameGeometryProperty();
    writeMetadataProperty();
    writeExposureAndGainProperty();
    writeCalibrationParamProperty();
    writeDepthWorkModeProperty();
    writeDepthPostFilterParamProperty();
    writeMultiDeviceSyncConfigProperty();
}

void RecordDevice::stopRecord() {
    writer_->writeDeviceInfo(std::dynamic_pointer_cast<DeviceBase>(device_)->getInfo());
    writer_->writeStreamProfiles();
    writeOpenNIDepthProcessorParams();
}

void RecordDevice::writeVersionProperty() {
    double               version = utils::getBagFileVersion();
    std::vector<uint8_t> data(sizeof(version));
    data.assign(reinterpret_cast<uint8_t *>(&version), reinterpret_cast<uint8_t *>(&version) + sizeof(version));
    writer_->writeProperty(versionPropertyId_, data.data(), static_cast<uint32_t>(data.size()));
}

// Depth frames of the DW/DW2 series and IR frames of the DW series are recorded after the frame processor,
// so the frame transform and the software depth filter are already applied to the recorded pixels.
static bool isDepthRecordedAfterProcessing(uint16_t vid, uint16_t pid) {
    return isDeviceInOrbbecSeries(OpenniDWPids, vid, pid) || isDeviceInOrbbecSeries(OpenniDW2Pids, vid, pid);
}

static bool isIRRecordedAfterProcessing(uint16_t vid, uint16_t pid) {
    return isDeviceInOrbbecSeries(OpenniDWPids, vid, pid);
}

void RecordDevice::writeFilterProperty() {
    auto devInfo = device_->getInfo();
    auto vid     = devInfo->vid_;
    auto pid     = devInfo->pid_;

    if(!isDeviceInOrbbecSeries(FemtoBoltDevPids, vid, pid) && !isDeviceInOrbbecSeries(FemtoMegaDevPids, vid, pid)) {
        // filter property
        writePropertyT<bool>(OB_PROP_DISPARITY_TO_DEPTH_BOOL);
        writePropertyT<bool>(OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL);
        if(isDepthRecordedAfterProcessing(vid, pid)) {
            // the filter is already applied to the recorded depth frames, record it as disabled to avoid filtering twice on playback
            writePropertyT<bool>(OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_BOOL, false);
        }
        else {
            writePropertyT<bool>(OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_BOOL);
        }
        writePropertyT<int>(OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_SPECKLE_SIZE_INT);
        writePropertyT<int>(OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_DIFF_INT);
    }

    if(isDeviceInContainer(G330DevPids, vid, pid) || isDeviceInOrbbecSeries(G305DevPids, vid, pid)) {
        writePropertyT<float>(OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT);
    }
    else {
        writePropertyT<int>(OB_PROP_DEPTH_PRECISION_LEVEL_INT);
    }

    writePropertyT<bool>(OB_PROP_HW_NOISE_REMOVE_FILTER_ENABLE_BOOL);
    writePropertyT<float>(OB_PROP_HW_NOISE_REMOVE_FILTER_THRESHOLD_FLOAT);
    writePropertyT<bool>(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL);
}

void RecordDevice::writeFrameGeometryProperty() {
    auto devInfo = device_->getInfo();
    auto vid     = devInfo->vid_;
    auto pid     = devInfo->pid_;

    writePropertyT<bool>(OB_PROP_COLOR_FLIP_BOOL);
    writePropertyT<bool>(OB_PROP_COLOR_MIRROR_BOOL);
    writePropertyT<int>(OB_PROP_COLOR_ROTATE_INT);

    writePropertyT<bool>(OB_PROP_COLOR_LEFT_FLIP_BOOL);
    writePropertyT<bool>(OB_PROP_COLOR_LEFT_MIRROR_BOOL);
    writePropertyT<int>(OB_PROP_COLOR_LEFT_ROTATE_INT);

    writePropertyT<bool>(OB_PROP_COLOR_RIGHT_FLIP_BOOL);
    writePropertyT<bool>(OB_PROP_COLOR_RIGHT_MIRROR_BOOL);
    writePropertyT<int>(OB_PROP_COLOR_RIGHT_ROTATE_INT);

    // the transform is already applied to the recorded frames, record it as identity so that playback does not apply it again
    if(isDepthRecordedAfterProcessing(vid, pid)) {
        writePropertyT<bool>(OB_PROP_DEPTH_FLIP_BOOL, false);
        writePropertyT<bool>(OB_PROP_DEPTH_MIRROR_BOOL, false);
        writePropertyT<int>(OB_PROP_DEPTH_ROTATE_INT, 0);
    }
    else {
        writePropertyT<bool>(OB_PROP_DEPTH_FLIP_BOOL);
        writePropertyT<bool>(OB_PROP_DEPTH_MIRROR_BOOL);
        writePropertyT<int>(OB_PROP_DEPTH_ROTATE_INT);
    }

    if(isIRRecordedAfterProcessing(vid, pid)) {
        writePropertyT<bool>(OB_PROP_IR_FLIP_BOOL, false);
        writePropertyT<bool>(OB_PROP_IR_MIRROR_BOOL, false);
        writePropertyT<int>(OB_PROP_IR_ROTATE_INT, 0);
    }
    else {
        writePropertyT<bool>(OB_PROP_IR_FLIP_BOOL);
        writePropertyT<bool>(OB_PROP_IR_MIRROR_BOOL);
        writePropertyT<int>(OB_PROP_IR_ROTATE_INT);
    }

    writePropertyT<bool>(OB_PROP_IR_RIGHT_FLIP_BOOL);
    writePropertyT<bool>(OB_PROP_IR_RIGHT_MIRROR_BOOL);
    writePropertyT<int>(OB_PROP_IR_RIGHT_ROTATE_INT);

    writePropertyT<bool>(OB_PROP_CONFIDENCE_FLIP_BOOL);
    writePropertyT<bool>(OB_PROP_CONFIDENCE_MIRROR_BOOL);
    writePropertyT<int>(OB_PROP_CONFIDENCE_ROTATE_INT);
}

void RecordDevice::writeMetadataProperty() {
    auto devInfo = device_->getInfo();
    auto vid     = devInfo->vid_;
    auto pid     = devInfo->pid_;

    // depth & color struct property
    {
        std::vector<std::pair<OBPropertyID, PropertyAccessType>> propertyList = { { OB_STRUCT_DEPTH_AE_ROI, PROP_ACCESS_USER },
                                                                                  { OB_STRUCT_COLOR_AE_ROI, PROP_ACCESS_USER },
                                                                                  { OB_STRUCT_DEVICE_TIME, PROP_ACCESS_INTERNAL } };

        auto server = device_->getPropertyServer();
        for(const auto &property: propertyList) {
            if(server->isPropertySupported(property.first, PROP_OP_READ, property.second)) {
                auto data = server->getStructureData(property.first, property.second);
                writer_->writeProperty(property.first, data.data(), static_cast<uint32_t>(data.size()));
            }
        }
    }

    if(isDeviceInContainer(G330DevPids, vid, pid) || isDeviceInContainer(G435LeDevPids, vid, pid) || isDeviceInOrbbecSeries(G305DevPids, vid, pid)) {
        if(device_->isComponentExists(OB_DEV_COMPONENT_FRAME_INTERLEAVE_MANAGER)) {
            writePropertyT<int>(OB_PROP_FRAME_INTERLEAVE_CONFIG_INDEX_INT);
            writePropertyT<bool>(OB_PROP_FRAME_INTERLEAVE_ENABLE_BOOL);
        }
        else {
            auto server = device_->getPropertyServer();
            if(server->isPropertySupported(OB_STRUCT_DEPTH_HDR_CONFIG, PROP_OP_READ, PROP_ACCESS_USER)) {
                auto data = server->getStructureData(OB_STRUCT_DEPTH_HDR_CONFIG, PROP_ACCESS_USER);
                writer_->writeProperty(OB_STRUCT_DEPTH_HDR_CONFIG, data.data(), static_cast<uint32_t>(data.size()));
            }
        }
    }

    writePropertyT<int>(OB_PROP_DISP_SEARCH_RANGE_MODE_INT);
    writePropertyT<int>(OB_PROP_DISP_SEARCH_OFFSET_INT);
}

void RecordDevice::writeExposureAndGainProperty() {
    // laser
    writePropertyT<int>(OB_PROP_LASER_CONTROL_INT);
    writePropertyT<int>(OB_PROP_LASER_POWER_LEVEL_CONTROL_INT);
    writePropertyT<bool>(OB_PROP_LDP_BOOL);

    // device property
    writePropertyT<int>(OB_PROP_DEVICE_AE_REFERENCE_INT);
    writePropertyT<int>(OB_PROP_DEVICE_AE_STRATEGY_INT);
    writePropertyT<int>(OB_PROP_USB_SYNC_VOLTAGE_LEVEL_INT);

    // depth property
    writePropertyT<bool>(OB_PROP_DEPTH_AUTO_EXPOSURE_BOOL);
    writePropertyT<int>(OB_PROP_DEPTH_AUTO_EXPOSURE_PRIORITY_INT);
    writePropertyT<int>(OB_PROP_DEPTH_EXPOSURE_INT);
    writePropertyT<int>(OB_PROP_DEPTH_GAIN_INT);

    // color property
    writePropertyT<bool>(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL);
    writePropertyT<bool>(OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL);
    writePropertyT<int>(OB_PROP_COLOR_POWER_LINE_FREQUENCY_INT);
    writePropertyT<int>(OB_PROP_COLOR_AE_MAX_EXPOSURE_INT);
    writePropertyT<int>(OB_PROP_COLOR_AUTO_EXPOSURE_PRIORITY_INT);
    writePropertyT<int>(OB_PROP_COLOR_EXPOSURE_INT);
    writePropertyT<int>(OB_PROP_COLOR_GAIN_INT);
    writePropertyT<int>(OB_PROP_COLOR_WHITE_BALANCE_INT);
    writePropertyT<int>(OB_PROP_COLOR_BRIGHTNESS_INT);
    writePropertyT<int>(OB_PROP_COLOR_SHARPNESS_INT);
    writePropertyT<int>(OB_PROP_COLOR_SATURATION_INT);
    writePropertyT<int>(OB_PROP_COLOR_CONTRAST_INT);
    writePropertyT<int>(OB_PROP_COLOR_GAMMA_INT);
    writePropertyT<int>(OB_PROP_COLOR_HUE_INT);
    writePropertyT<int>(OB_PROP_COLOR_BACKLIGHT_COMPENSATION_INT);
    writePropertyT<int>(OB_PROP_MJPEG_QUALITY_INT);
    writePropertyT<int>(OB_PROP_COLOR_DENOISING_LEVEL_INT);
    writePropertyT<int>(OB_PROP_COLOR_PRESET_PRIORITY_INT);
    writePropertyT<bool>(OB_PROP_COLOR_ANTI_FLICKER_BOOL);

    // ir property
    writePropertyT<bool>(OB_PROP_IR_AUTO_EXPOSURE_BOOL);
    writePropertyT<int>(OB_PROP_IR_AE_MAX_EXPOSURE_INT);
    writePropertyT<int>(OB_PROP_IR_BRIGHTNESS_INT);
    writePropertyT<int>(OB_PROP_IR_EXPOSURE_INT);
    writePropertyT<int>(OB_PROP_IR_GAIN_INT);
}

void RecordDevice::writeCalibrationParamProperty() {
    // d2c profile list
    auto algParamManager = device_->getComponentT<IAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER, false);
    if(algParamManager) {
        auto d2cProfileList = algParamManager->getD2CProfileList();
        writer_->writeProperty(OB_RAW_DATA_D2C_ALIGN_SUPPORT_PROFILE_LIST, reinterpret_cast<uint8_t *>(d2cProfileList.data()),
                               static_cast<uint32_t>(d2cProfileList.size() * sizeof(OBD2CProfile)));

        // Write the hardware D2C color pre-process profile list so playback can reconstruct the correct
        // OBD2CPreProcessParam (colorScale, alignLeft, alignTop, etc.) for each color resolution.
        // This list is parallel to the first N hardware-D2C entries of d2cProfileList by index.
        // Non-DaBaiA devices return an empty list from the default IAlgParamManager implementation,
        // so nothing is written for them and their recording files are not affected.
        const auto &colorPreProcessList = algParamManager->getD2CColorPreProcessProfileList();
        if(!colorPreProcessList.empty()) {
            writer_->writeProperty(OB_RAW_DATA_D2C_ALIGN_COLOR_PRE_PROCESS_PROFILE_LIST, reinterpret_cast<const uint8_t *>(colorPreProcessList.data()),
                                   static_cast<uint32_t>(colorPreProcessList.size() * sizeof(OBD2CColorPreProcessProfile)));
        }

        // calibration param list
        auto calibrationList = algParamManager->getCalibrationCameraParamList();
        writer_->writeProperty(OB_RAW_DATA_ALIGN_CALIB_PARAM, reinterpret_cast<uint8_t *>(calibrationList.data()),
                               static_cast<uint32_t>(calibrationList.size() * sizeof(OBCameraParam)));

        const auto &imuCalibrationParam = algParamManager->getIMUCalibrationParam();
        writer_->writeProperty(OB_RAW_DATA_IMU_CALIB_PARAM, reinterpret_cast<const uint8_t *>(&imuCalibrationParam), sizeof(OBIMUCalibrateParams));
    }
}

void RecordDevice::writeDepthWorkModeProperty() {
    // depth work mode
    auto propertyServer = device_->getComponentT<IPropertyServer>(OB_DEV_COMPONENT_PROPERTY_SERVER, false);
    if(propertyServer) {
        if(propertyServer->isPropertySupported(OB_STRUCT_CURRENT_DEPTH_ALG_MODE, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            auto depthMode = propertyServer->getStructureDataProtoV1_1_T<OBDepthWorkMode_Internal, 0>(OB_STRUCT_CURRENT_DEPTH_ALG_MODE);
            writer_->writeProperty(OB_STRUCT_CURRENT_DEPTH_ALG_MODE, reinterpret_cast<uint8_t *>(&depthMode), sizeof(OBDepthWorkMode_Internal));
        }
        if(propertyServer->isPropertySupported(OB_STRUCT_CURRENT_DEPTH_ALG_MODE_V2, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
            auto depthMode = propertyServer->getStructureDataProtoV1_1_T<OBDepthWorkModeV2_Internal, 1>(OB_STRUCT_CURRENT_DEPTH_ALG_MODE_V2);
            writer_->writeProperty(OB_STRUCT_CURRENT_DEPTH_ALG_MODE_V2, reinterpret_cast<uint8_t *>(&depthMode), sizeof(OBDepthWorkModeV2_Internal));
        }
    }
}

void RecordDevice::writeDepthPostFilterParamProperty() {
    // depth post filter param
    auto depthPostFilterParamsMgr = device_->getComponentT<DepthPostFilterParamsManager>(OB_DEV_COMPONENT_DEPTH_POST_FILTER_PARAMS_MANAGER, false);
    auto propertyServer           = device_->getComponentT<IPropertyServer>(OB_DEV_COMPONENT_PROPERTY_SERVER, false);
    if(depthPostFilterParamsMgr && propertyServer) {
        auto     rawData  = depthPostFilterParamsMgr->getRawData();
        uint32_t dataSize = static_cast<uint32_t>(rawData.size());
        writer_->writeProperty(OB_RAW_DATA_DEPTH_POST_FILTER_PARAMS, reinterpret_cast<uint8_t *>(rawData.data()), dataSize);
    }
}

void RecordDevice::writeMultiDeviceSyncConfigProperty() {
    auto configurator = device_->getComponentT<IDeviceSyncConfigurator>(OB_DEV_COMPONENT_DEVICE_SYNC_CONFIGURATOR, false);
    if(configurator) {
        OBMultiDeviceSyncConfig config = configurator->getSyncConfig();
        // The multi-device sync configuration is made up of multiple parts
        // Use OB_STRUCT_MULTI_DEVICE_SYNC_CONFIG for the property id
        writer_->writeProperty(OB_STRUCT_MULTI_DEVICE_SYNC_CONFIG, reinterpret_cast<const uint8_t *>(&config), sizeof(OBMultiDeviceSyncConfig));
    }
}

void RecordDevice::writeOpenNIDepthProcessorParams() {
    auto devInfo = device_->getInfo();
    auto vid     = devInfo->vid_;
    auto pid     = devInfo->pid_;
    if(vid == ORBBEC_DEVICE_VID) {
        if(isDeviceInOrbbecSeries(OpenniDW2Pids, vid, pid) || isDeviceInOrbbecSeries(OpenniMaxPids, vid, pid)
           || isDeviceInOrbbecSeries(OpenniDWPids, vid, pid)) {
            OpenNIFrameProcessParam processParam = std::dynamic_pointer_cast<OpenNIDeviceBase>(device_)->getFrameProcessParam();
            writer_->writeProperty(OB_OPENNI_DEPTH_PROCESSOR_PARAM, reinterpret_cast<uint8_t *>(&processParam), sizeof(OpenNIFrameProcessParam));
        }
    }
}

}  // namespace libobsensor
