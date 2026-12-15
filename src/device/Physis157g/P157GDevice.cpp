// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P157GDevice.hpp"
#include "P157GDeviceInfo.hpp"
#include "P157GAlgParamManager.hpp"
#include "common/DevicePids.hpp"
#include "P157GMetadataModifier.hpp"
#include "P157GFrameMetadataParserContainer.hpp"
#include "InternalTypes.hpp"

#include "utils/Utils.hpp"
#include "stream/StreamProfileFactory.hpp"

#include "FilterFactory.hpp"

#include "component/metadata/FrameMetadataParserContainer.hpp"
#include "sensor/video/VideoSensor.hpp"
#include "timestamp/GlobalTimestampFitter.hpp"
#include "timestamp/FrameTimestampCalculator.hpp"
#include "timestamp/DeviceClockSynchronizer.hpp"
#include "property/VendorPropertyAccessor.hpp"
#include "property/UvcPropertyAccessor.hpp"
#include "property/PropertyServer.hpp"
#include "property/CommonPropertyAccessors.hpp"
#include "monitor/DeviceMonitor.hpp"
#include "syncconfig/DeviceSyncConfigurator.hpp"
#include "firmwareupdater/FirmwareUpdater.hpp"
#include "firmwareupdater/firmwareupdateguard/FirmwareUpdateGuards.hpp"

#include "exception/ObException.hpp"

#include <algorithm>

namespace libobsensor {

constexpr uint16_t GMSL_MAX_CMD_DATA_SIZE = 232;

// P157G uses interface 4 for color sensor (single color camera)
// This must match INTERFACE_COLOR in ObV4lGmslDevicePort.cpp, which maps ORB_MUX_PAD_RGB to infIndex=4
constexpr uint8_t INTERFACE_COLOR = 4;

P157GDevice::P157GDevice(const std::shared_ptr<const IDeviceEnumInfo> &info) : DeviceBase(info) {
    init();

    // check and start heartbeat after initialization is complete
    checkAndStartHeartbeat();
}

P157GDevice::~P157GDevice() noexcept {}

void P157GDevice::init() {
    initSensorList();
    initProperties();

    fetchDeviceInfo();

    // Fetch device extension information (JSON format)
    // This may fail if firmware doesn't support it - handled gracefully in base class
    TRY_EXECUTE({ fetchExtensionInfo(); });

    auto globalTimestampFilter = std::make_shared<GlobalTimestampFitter>(this, deviceTimeFreq_);
    registerComponent(OB_DEV_COMPONENT_GLOBAL_TIMESTAMP_FILTER, globalTimestampFilter);

    auto algParamManager = std::make_shared<P157GAlgParamManager>(this);
    registerComponent(OB_DEV_COMPONENT_ALG_PARAM_MANAGER, algParamManager);

    std::vector<OBMultiDeviceSyncMode> supportedSyncModes = { OB_MULTI_DEVICE_SYNC_MODE_STANDALONE, OB_MULTI_DEVICE_SYNC_MODE_SECONDARY };
    if(getFirmwareVersionInt() >= 10102) {
        supportedSyncModes.push_back(OB_MULTI_DEVICE_SYNC_MODE_HARDWARE_TRIGGERING);
    }
    auto deviceSyncConfigurator = std::make_shared<DeviceSyncConfigurator>(this, supportedSyncModes);
    registerComponent(OB_DEV_COMPONENT_DEVICE_SYNC_CONFIGURATOR, deviceSyncConfigurator);

    // Register device clock synchronizer
    auto deviceClockSynchronizer = std::make_shared<DeviceClockSynchronizer>(this);
    registerComponent(OB_DEV_COMPONENT_DEVICE_CLOCK_SYNCHRONIZER, deviceClockSynchronizer);

    // Register firmware updater
    registerComponent(OB_DEV_COMPONENT_FIRMWARE_UPDATER, [this]() {
        std::shared_ptr<FirmwareUpdater> firmwareUpdater;
        TRY_EXECUTE({ firmwareUpdater = std::make_shared<FirmwareUpdater>(this); })
        return firmwareUpdater;
    });

    registerComponent(OB_DEV_COMPONENT_FIRMWARE_UPDATE_GUARD_FACTORY, [this]() {
        std::shared_ptr<FirmwareUpdateGuardFactory> factory;
        TRY_EXECUTE({ factory = std::make_shared<FirmwareUpdateGuardFactory>(this); })
        return factory;
    });
}

void P157GDevice::fetchDeviceInfo() {
    // For GMSL devices, the V4L2 property accessor may not be fully initialized yet
    // during init() phase, so we use TRY_EXECUTE to gracefully fall back to enumeration info
    TRY_EXECUTE({ DeviceBase::fetchDeviceInfo(); });

    // Keep the SDK-defined enum name as the stable config key (same pattern as G330).
    deviceInfo_->name_     = enumInfo_->getName();
    deviceInfo_->fullName_ = enumInfo_->getFullName();
    if(deviceInfo_->deviceSn_.empty()) {
        deviceInfo_->deviceSn_ = enumInfo_->getDeviceSn();
    }

    extensionInfo_["AllSensorsUsingSameClock"] = "true";
}

std::shared_ptr<const StreamProfile> P157GDevice::loadDefaultStreamProfile(OBSensorType sensorType) {
    const int defFps    = 30;
    const int defWidth  = 1920;
    const int defHeight = 1200;

    switch(sensorType) {
    case OB_SENSOR_COLOR:
        break;
    default:
        return StreamProfileFactory::getDefaultStreamProfileFromEnvConfig(deviceInfo_->name_, sensorType);
    }

    auto defaultStreamProfile = StreamProfileFactory::createVideoStreamProfile(OB_STREAM_COLOR, OB_FORMAT_YUYV, defWidth, defHeight, defFps);
    LOG_DEBUG("default profile StreamType:{}, Format:{}, Width:{}, Height:{}, Fps:{}", OB_STREAM_COLOR, OB_FORMAT_YUYV, defWidth, defHeight, defFps);
    return defaultStreamProfile;
}

void P157GDevice::initSensorList() {
    registerComponent(OB_DEV_COMPONENT_FRAME_PROCESSOR_FACTORY, [this]() {
        std::shared_ptr<FrameProcessorFactory> factory;
        TRY_EXECUTE({ factory = std::make_shared<FrameProcessorFactory>(this); })
        return factory;
    });

    registerComponent(OB_DEV_COMPONENT_COLOR_FRAME_METADATA_CONTAINER, [this]() {
        auto container = std::make_shared<P157GFrameMetadataParserContainer>(this);
        return std::static_pointer_cast<FrameMetadataParserContainer>(container);
    });

    const auto &sourcePortInfoList = enumInfo_->getSourcePortInfoList();

    // Find color port
    auto colorPortInfoIter = std::find_if(sourcePortInfoList.begin(), sourcePortInfoList.end(), [](const std::shared_ptr<const SourcePortInfo> &portInfo) {
        return portInfo->portType == SOURCE_PORT_USB_UVC && std::dynamic_pointer_cast<const USBSourcePortInfo>(portInfo)->infIndex == INTERFACE_COLOR;
    });

    if(colorPortInfoIter != sourcePortInfoList.end()) {
        auto colorPortInfo = *colorPortInfoIter;

        // Register Main Property Accessor for vendor commands (must be registered before sensor creation)
        registerComponent(OB_DEV_COMPONENT_MAIN_PROPERTY_ACCESSOR, [this, colorPortInfo]() {
            auto port     = getSourcePort(colorPortInfo);
            auto accessor = std::make_shared<VendorPropertyAccessor>(this, port);
            // GMSL devices have limited I2C packet size (232 bytes max)
            // Set packet size to avoid truncation of large properties
            accessor->setRawdataTransferPacketSize(GMSL_MAX_CMD_DATA_SIZE);
            accessor->setStructListDataTransferPacketSize(GMSL_MAX_CMD_DATA_SIZE);
            return accessor;
        });

        // Register Device Monitor for device monitoring (based on color port)
        registerComponent(OB_DEV_COMPONENT_DEVICE_MONITOR, [this, colorPortInfo]() {
            auto port       = getSourcePort(colorPortInfo);
            auto devMonitor = std::make_shared<DeviceMonitor>(this, port);
            return devMonitor;
        });
        registerComponent(
            OB_DEV_COMPONENT_COLOR_SENSOR,
            [this, colorPortInfo]() {
                auto port   = getSourcePort(colorPortInfo);
                auto sensor = std::make_shared<VideoSensor>(this, OB_SENSOR_COLOR, port);

                // Format filter configuration for color sensor
                std::vector<FormatFilterConfig> formatFilterConfigs = {
                    { FormatFilterPolicy::REMOVE, OB_FORMAT_NV12, OB_FORMAT_ANY, nullptr },
                };
                auto                     pixelValueShift = getSensorFrameFilter("PixelValueShift", OB_SENSOR_COLOR);
                std::vector<std::string> shiftParams     = { "6" };
                pixelValueShift->updateConfig(shiftParams);
                formatFilterConfigs.push_back({ FormatFilterPolicy::REPLACE, OB_FORMAT_BYR2, OB_FORMAT_RW10, pixelValueShift });

                auto formatConverter = getSensorFrameFilter("FormatConverter", OB_SENSOR_COLOR, false);
                if(formatConverter) {
                    formatFilterConfigs.push_back({ FormatFilterPolicy::ADD, OB_FORMAT_MJPG, OB_FORMAT_RGB, formatConverter });
                    formatFilterConfigs.push_back({ FormatFilterPolicy::ADD, OB_FORMAT_YUYV, OB_FORMAT_RGB, formatConverter });
                }

                sensor->updateFormatFilterConfig(formatFilterConfigs);

                // Set up timestamp calculator.
                // Real P157G firmware embeds a 64-bit Orbbec timestamp split across UVC SCR[0..3]
                // (high 32-bits) and dwPresentationTime (low 32-bits), so OverUvcSCR is correct.
                auto frameTimestampCalculator = std::make_shared<FrameTimestampCalculatorOverUvcSCR>(this, frameTimeFreq_);
                sensor->setFrameTimestampCalculator(frameTimestampCalculator);

                // Global timestamp calculator
                auto globalFrameTimestampCalculator = std::make_shared<PhysisGlobalTimestampCalculator>(this, deviceTimeFreq_, frameTimeFreq_);
                sensor->setGlobalTimestampCalculator(globalFrameTimestampCalculator);

                auto metadataModifier = std::make_shared<P157GMetadataModifier>(this);
                sensor->setFrameMetadataModifer(metadataModifier);

                auto colorMdParserContainer = getComponentT<IFrameMetadataParserContainer>(OB_DEV_COMPONENT_COLOR_FRAME_METADATA_CONTAINER);
                sensor->setFrameMetadataParserContainer(colorMdParserContainer.get());

                auto streamProfile = loadDefaultStreamProfile(sensor->getSensorType());
                if(streamProfile) {
                    sensor->updateDefaultStreamProfile(streamProfile);
                }

                auto profiles = sensor->getStreamProfileList();
                {
                    auto algParamManager = getComponentT<P157GAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER);
                    algParamManager->bindStreamProfileParams(profiles);
                }
                LOG_DEBUG("Sensor {} created! Found {} stream profiles.", sensor->getSensorType(), profiles.size());
                for(const auto &profile: profiles) {
                    LOG_DEBUG(" - {}", profile);
                }

                return sensor;
            },
            true);
        registerSensorPortInfo(OB_SENSOR_COLOR, colorPortInfo);

        registerComponent(OB_DEV_COMPONENT_COLOR_FRAME_PROCESSOR, [this]() {
            auto factory        = getComponentT<FrameProcessorFactory>(OB_DEV_COMPONENT_FRAME_PROCESSOR_FACTORY);
            auto frameProcessor = factory->createFrameProcessor(OB_SENSOR_COLOR);
            return frameProcessor;
        });
    }
}

void P157GDevice::initProperties() {
    auto propertyServer = std::make_shared<PropertyServer>(this);

    // Register vendor properties (using main property accessor)
    // These properties are device-level, not sensor-specific
    auto vendorPropertyAccessor = std::make_shared<LazySuperPropertyAccessor>([this]() {
        auto accessor = getComponentT<IPropertyAccessor>(OB_DEV_COMPONENT_MAIN_PROPERTY_ACCESSOR);
        return accessor.get();
    });

    // Register standard vendor properties
    propertyServer->registerProperty(OB_PROP_REBOOT_DEVICE_BOOL, "w", "w", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_COLOR_MIRROR_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_COLOR_FLIP_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_VERSION, "", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_TEMPERATURE, "r", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_TEMPERATURE_COEFF, "r", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_TIME, "", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_SERIAL_NUMBER, "r", "r", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_STRUCT_ASIC_SERIAL_NUMBER, "r", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_RAW_DATA_ALIGN_CALIB_PARAM, "", "r", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_RAW_DATA_DEVICE_EXTENSION_INFORMATION, "", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_MULTI_DEVICE_SYNC_CONFIG, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_SYNC_SIGNAL_TRIGGER_OUT_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_CAPTURE_IMAGE_SIGNAL_BOOL, "w", "w", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_CAPTURE_IMAGE_FRAME_NUMBER_INT, "rw", "rw", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_EXTERNAL_SIGNAL_RESET_BOOL, "rw", "rw", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_CHECK_PPS_SYNC_IN_SIGNAL_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_SLAVE_DEVICE_SYNC_STATUS_BOOL, "r", "r", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_STOP_COLOR_STREAM_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_DEVICE_RESET_BOOL, "", "w", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_DEVICE_REPOWER_BOOL, "w", "w", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_COLOR_EXPOSURE_INT, "rw", "rw", vendorPropertyAccessor);

    // Color AE ROI is served from the vendor command protocol (same as P257G). Registering it here
    // makes the AE ROI metadata parsers in P157GFrameMetadataParserContainer, used by P157G,
    // report a supported value.
    propertyServer->registerProperty(OB_STRUCT_COLOR_AE_ROI, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_COLOR_AE_MAX_EXPOSURE_INT, "rw", "rw", vendorPropertyAccessor);

    // Get color sensor port info
    auto sensors = getSensorTypeList();
    for(auto &sensor: sensors) {
        auto &sourcePortInfo = getSensorPortInfo(sensor);
        if(sensor == OB_SENSOR_COLOR) {
            // UVC properties for color sensor
            auto uvcPropertyAccessor = std::make_shared<LazyPropertyAccessor>([this, &sourcePortInfo]() {
                auto port     = getSourcePort(sourcePortInfo);
                auto accessor = std::make_shared<UvcPropertyAccessor>(port);
                return accessor;
            });

            // Register standard color properties
            propertyServer->registerProperty(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_EXPOSURE_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_GAIN_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_SATURATION_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_WHITE_BALANCE_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_BRIGHTNESS_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_SHARPNESS_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_CONTRAST_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_POWER_LINE_FREQUENCY_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_BACKLIGHT_COMPENSATION_INT, "rw", "rw", uvcPropertyAccessor);
            // propertyServer->registerProperty(OB_PROP_COLOR_AUTO_EXPOSURE_PRIORITY_INT, "rw", "rw", uvcPropertyAccessor);
        }
    }

    // Register heartbeat property
    auto heartbeatPropertyAccessor = std::make_shared<HeartbeatPropertyAccessor>(this);
    propertyServer->registerProperty(OB_PROP_HEARTBEAT_BOOL, "rw", "rw", heartbeatPropertyAccessor);

    registerComponent(OB_DEV_COMPONENT_PROPERTY_SERVER, propertyServer, true);
}

std::vector<std::shared_ptr<IFilter>> P157GDevice::createRecommendedPostProcessingFilters(OBSensorType type) {
    auto filterFactory = FilterFactory::getInstance();

    if(type == OB_SENSOR_COLOR) {
        getComponentT<FrameProcessor>(OB_DEV_COMPONENT_COLOR_FRAME_PROCESSOR, false);

        std::vector<std::shared_ptr<IFilter>> colorFilterList;
        if(filterFactory->isFilterCreatorExists("DecimationFilter")) {
            auto decimationFilter = filterFactory->createFilter("DecimationFilter");
            decimationFilter->enable(false);
            colorFilterList.push_back(decimationFilter);
        }

        return colorFilterList;
    }

    return {};
}

}  // namespace libobsensor
