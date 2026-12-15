// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "P257GDevice.hpp"

#include "P257GDeviceInfo.hpp"
#include "P257GDepthStreamer.hpp"
#include "P257GDepthBasedSensor.hpp"
#include "P257GAlgParamManager.hpp"
#include "P257GStereoAlgorithmManager.hpp"
#include "P257GMetadataModifier.hpp"
#include "P257GSensorStreamStrategy.hpp"
#include "P257GSharedColorStreamManager.hpp"
#include "P257GFrameMetadataParserContainer.hpp"
#include "InternalTypes.hpp"
#include "utils/StringUtils.hpp"
#include "utils/Utils.hpp"
#include "environment/EnvConfig.hpp"
#include "frame/FrameFactory.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "sensor/video/VideoSensor.hpp"
#include "sensor/imu/AccelSensor.hpp"
#include "sensor/imu/GyroSensor.hpp"
#include "sensor/imu/ImuStreamer.hpp"
#include "sensor/imu/ImuCalculator.hpp"
#include "FilterFactory.hpp"
#include "FilterDecorator.hpp"
#include "exception/ObException.hpp"

#include "component/metadata/FrameMetadataParserContainer.hpp"

#include "timestamp/GlobalTimestampFitter.hpp"
#include "timestamp/FrameTimestampCalculator.hpp"
#include "timestamp/DeviceClockSynchronizer.hpp"
#include "property/VendorPropertyAccessor.hpp"
#include "property/UvcPropertyAccessor.hpp"
#include "property/PropertyServer.hpp"
#include "property/CommonPropertyAccessors.hpp"
#include "property/FilterPropertyAccessors.hpp"
#include "monitor/DeviceMonitor.hpp"
#include "syncconfig/DeviceSyncConfigurator.hpp"
#include "firmwareupdater/FirmwareUpdater.hpp"
#include "firmwareupdater/firmwareupdateguard/FirmwareUpdateGuards.hpp"
#include "frameprocessor/FrameProcessor.hpp"

#include <algorithm>
#include <cstring>
#include <mutex>

namespace libobsensor {
namespace {

constexpr uint8_t  GMSL_INTERFACE_COLOR_LEFT  = 5;
constexpr uint8_t  GMSL_INTERFACE_COLOR_RIGHT = 6;
constexpr uint16_t GMSL_MAX_CMD_DATA_SIZE     = 232;

constexpr float P257G_DEPTH_UNIT_MM = 1.0f;

class StereoFilter : public FilterDecorator {
public:
    StereoFilter(const std::shared_ptr<IFilter> &thresholdFilter, const std::shared_ptr<P257GStereoAlgorithmManager> &stereoAlgorithm)
        : FilterDecorator(thresholdFilter->getName(), thresholdFilter), stereoAlgorithm_(stereoAlgorithm) {
        FilterDecorator::enable(thresholdFilter->isEnabled());
    }

    ~StereoFilter() noexcept override {
        reset();
    }

    const std::string &getConfigSchema() const override {
        static const std::string schema =
            FilterDecorator::getConfigSchema() + "\npost_processing_enabled, bool, false, true, 1, true, Viewer post-processing state";
        return schema;
    }

    void enable(bool enabled) override {
        std::lock_guard<std::mutex> lock(mutex_);
        applyRange(enabled, postProcessingEnabled_);
        FilterDecorator::enable(enabled);
    }

    void setConfigValue(const std::string &name, double value) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if(name == "post_processing_enabled") {
            applyRange(isEnabled(), value != 0.0);
            return;
        }
        thresholdFilter().setConfigValue(name, value);
        applyRange(isEnabled(), postProcessingEnabled_);
    }

    double getConfigValue(const std::string &name) override {
        std::lock_guard<std::mutex> lock(mutex_);
        return name == "post_processing_enabled" ? postProcessingEnabled_ : thresholdFilter().getConfigValue(name);
    }

    void updateConfig(std::vector<std::string> &params) override {
        std::lock_guard<std::mutex> lock(mutex_);
        auto                        range                 = params;
        bool                        postProcessingEnabled = postProcessingEnabled_;
        if(range.size() == 3) {
            if(!utils::string::cvt2Boolean(range.back(), postProcessingEnabled)) {
                THROW_INVALID_PARAM_EXCEPTION("Invalid post-processing state");
            }
            range.pop_back();
        }
        getBaseFilter()->updateConfig(range);
        applyRange(isEnabled(), postProcessingEnabled);
    }

    std::shared_ptr<Frame> process(std::shared_ptr<const Frame> frame) override {
        if(!isEnabled()) {
            return FrameFactory::createFrameFromOtherFrame(frame, true);
        }
        // The stereo algorithm applies the range before frames reach the filter.
        return std::const_pointer_cast<Frame>(frame);
    }

private:
    IFilter &thresholdFilter() const {
        return static_cast<IFilter &>(*getBaseFilter());
    }

    void applyRange(bool enabled, bool postProcessingEnabled) {
        const bool active = enabled && postProcessingEnabled;
        if(active || (isEnabled() && postProcessingEnabled_)) {
            const auto stereoAlgorithm = stereoAlgorithm_.lock();
            const auto minMm           = static_cast<uint16_t>(thresholdFilter().getConfigValue("min"));
            const auto maxMm           = static_cast<uint16_t>(thresholdFilter().getConfigValue("max"));
            if(!stereoAlgorithm || !stereoAlgorithm->setStereoDepthTruncation(active, minMm, maxMm)) {
                THROW_IO_EXCEPTION("Failed to apply stereo depth truncation");
            }
        }
        postProcessingEnabled_ = postProcessingEnabled;
    }

    std::weak_ptr<P257GStereoAlgorithmManager> stereoAlgorithm_;
    std::mutex                                 mutex_;
    bool                                       postProcessingEnabled_ = true;
};

class P257GStereoAlgorithmPropertyAccessor : public IBasicPropertyAccessor {
public:
    explicit P257GStereoAlgorithmPropertyAccessor(IDevice *device) : device_(device) {}
    ~P257GStereoAlgorithmPropertyAccessor() noexcept override = default;

    void setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) override {
        switch(propertyId) {
        case OB_PROP_CONFIDENCE_STREAM_FILTER_THRESHOLD_INT: {
            auto stereoAlgorithmManager = device_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
            stereoAlgorithmManager->setConfidenceThreshold(value.intValue);
            break;
        }
        case OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL: {
            if(value.intValue != 0 && value.intValue != 1) {
                THROW_INVALID_PARAM_EXCEPTION("Disparity-to-depth value must be 0 or 1.");
            }

            auto stereoAlgorithmManager = device_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
            stereoAlgorithmManager->setOutputDisparity(value.intValue == 0);
            break;
        }
        default:
            break;
        }
    }

    void getPropertyValue(uint32_t propertyId, OBPropertyValue *value) override {
        if(!value) {
            return;
        }

        switch(propertyId) {
        case OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT:
            value->floatValue = P257G_DEPTH_UNIT_MM;
            break;
        case OB_PROP_CONFIDENCE_STREAM_FILTER_THRESHOLD_INT: {
            auto stereoAlgorithmManager = device_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
            value->intValue             = stereoAlgorithmManager->getConfidenceThreshold();
            break;
        }
        case OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL: {
            auto stereoAlgorithmManager = device_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
            value->intValue             = stereoAlgorithmManager->getOutputDisparity() ? 0 : 1;
            break;
        }
        default:
            break;
        }
    }

    void getPropertyRange(uint32_t propertyId, OBPropertyRange *range) override {
        if(!range) {
            return;
        }

        std::memset(range, 0, sizeof(OBPropertyRange));
        switch(propertyId) {
        case OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT:
            range->min.floatValue  = 0.5f;
            range->max.floatValue  = 2.0f;
            range->step.floatValue = 0.1f;
            range->def.floatValue  = P257G_DEPTH_UNIT_MM;
            range->cur.floatValue  = P257G_DEPTH_UNIT_MM;
            break;
        case OB_PROP_CONFIDENCE_STREAM_FILTER_THRESHOLD_INT: {
            range->min.intValue         = 0;
            range->max.intValue         = 255;
            range->step.intValue        = 1;
            range->def.intValue         = 10;
            auto stereoAlgorithmManager = device_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
            range->cur.intValue         = stereoAlgorithmManager->getConfidenceThreshold();
            break;
        }
        case OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL: {
            range->min.intValue         = 0;
            range->max.intValue         = 1;
            range->step.intValue        = 1;
            range->def.intValue         = 1;
            auto stereoAlgorithmManager = device_->getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
            range->cur.intValue         = stereoAlgorithmManager->getOutputDisparity() ? 0 : 1;
            break;
        }
        default:
            break;
        }
    }

private:
    IDevice *device_;
};

}  // namespace

P257GDevice::P257GDevice(const std::shared_ptr<const IDeviceEnumInfo> &info) : DeviceBase(info), isGmslDevice_(info->getConnectionType() == "GMSL2") {
    init();

    // check and start heartbeat after initialization is complete
    checkAndStartHeartbeat();
}

P257GDevice::~P257GDevice() noexcept {}

void P257GDevice::init() {
    initSensorList();
    initProperties();
    fetchDeviceInfo();
    fetchExtensionInfo();

    videoFrameTimestampCalculatorCreator_ = [this]() { return std::make_shared<FrameTimestampCalculatorOverUvcSCR>(this, frameTimeFreq_); };

    auto globalTimestampFilter = std::make_shared<GlobalTimestampFitter>(this, deviceTimeFreq_);
    registerComponent(OB_DEV_COMPONENT_GLOBAL_TIMESTAMP_FILTER, globalTimestampFilter);

    auto algParamManager = std::make_shared<P257GAlgParamManager>(this);
    registerComponent(OB_DEV_COMPONENT_ALG_PARAM_MANAGER, algParamManager);

    auto stereoAlgorithmManager = std::make_shared<P257GStereoAlgorithmManager>(this);
    registerComponent(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER, stereoAlgorithmManager);

    auto sensorStreamStrategy = std::make_shared<P257GSensorStreamStrategy>(this);
    registerComponent(OB_DEV_COMPONENT_SENSOR_STREAM_STRATEGY, sensorStreamStrategy);

    std::vector<OBMultiDeviceSyncMode> supportedSyncModes = { OB_MULTI_DEVICE_SYNC_MODE_STANDALONE, OB_MULTI_DEVICE_SYNC_MODE_SECONDARY };
    if(getFirmwareVersionInt() >= 10664) {
        supportedSyncModes.push_back(OB_MULTI_DEVICE_SYNC_MODE_HARDWARE_TRIGGERING);
    }
    auto deviceSyncConfigurator = std::make_shared<DeviceSyncConfigurator>(this, supportedSyncModes);
    registerComponent(OB_DEV_COMPONENT_DEVICE_SYNC_CONFIGURATOR, deviceSyncConfigurator);

    auto deviceClockSynchronizer = std::make_shared<DeviceClockSynchronizer>(this);
    registerComponent(OB_DEV_COMPONENT_DEVICE_CLOCK_SYNCHRONIZER, deviceClockSynchronizer);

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

void P257GDevice::fetchDeviceInfo() {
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

void P257GDevice::postInitialize() {
    DeviceBase::postInitialize();

    try {
        auto stereoAlgorithmManager = getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
        stereoAlgorithmManager->initialize();
    }
    catch(const std::exception &e) {
        LOG_WARN("Stereo algorithm initialization failed: {}", e.what());
    }
}

std::shared_ptr<const StreamProfile> P257GDevice::loadDefaultStreamProfile(OBSensorType sensorType) {
    OBStreamType defStreamType = OB_STREAM_UNKNOWN;
    const int    defFps        = 30;
    const int    defWidth      = 1920;
    const int    defHeight     = 1200;
    OBFormat     defFormat     = OB_FORMAT_YUYV;

    switch(sensorType) {
    case OB_SENSOR_DEPTH:
        defStreamType = OB_STREAM_DEPTH;
        defFormat     = OB_FORMAT_Y16;
        break;
    case OB_SENSOR_CONFIDENCE:
        defStreamType = OB_STREAM_CONFIDENCE;
        defFormat     = OB_FORMAT_Y8;
        break;
    case OB_SENSOR_COLOR:
        defStreamType = OB_STREAM_COLOR;
        break;
    case OB_SENSOR_COLOR_LEFT:
        defStreamType = OB_STREAM_COLOR_LEFT;
        break;
    case OB_SENSOR_COLOR_RIGHT:
        defStreamType = OB_STREAM_COLOR_RIGHT;
        break;
    default:
        return StreamProfileFactory::getDefaultStreamProfileFromEnvConfig(deviceInfo_->name_, sensorType);
    }

    LOG_DEBUG("default profile StreamType:{}, Format:{}, Width:{}, Height:{}, Fps:{}", defStreamType, defFormat, defWidth, defHeight, defFps);
    return StreamProfileFactory::createVideoStreamProfile(defStreamType, defFormat, defWidth, defHeight, defFps);
}

void P257GDevice::initSensorStreamProfile(std::shared_ptr<ISensor> sensor) {
    auto sensorType    = sensor->getSensorType();
    auto streamProfile = loadDefaultStreamProfile(sensorType);

    if(sensorType == OB_SENSOR_CONFIDENCE) {
        std::shared_ptr<const StreamProfile> depthPreferredSp;
        if(isSensorCreated(OB_SENSOR_DEPTH)) {
            auto depthSensor = getSensor(OB_SENSOR_DEPTH);
            if(depthSensor) {
                auto depthProfiles = depthSensor->getStreamProfileList();
                if(!depthProfiles.empty()) {
                    depthPreferredSp = depthProfiles.front();
                }
            }
        }

        if(depthPreferredSp) {
            auto depthVsp = depthPreferredSp->as<VideoStreamProfile>();
            streamProfile = StreamProfileFactory::createVideoStreamProfile(OB_STREAM_CONFIDENCE, OB_FORMAT_Y8, depthVsp->getWidth(), depthVsp->getHeight(),
                                                                           depthVsp->getFps());
        }
    }

    if(streamProfile) {
        sensor->updateDefaultStreamProfile(streamProfile);
    }

    auto profiles = sensor->getStreamProfileList();

    // Bind stream profile parameters: extrinsics, intrinsics, etc.
    {
        auto algParamManager = getComponentT<P257GAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER);
        algParamManager->bindStreamProfileParams(profiles);
    }

    LOG_DEBUG("Sensor {} created! Found {} stream profiles.", sensorType, profiles.size());
    for(const auto &profile: profiles) {
        LOG_DEBUG(" - {}", profile);
    }
}

void P257GDevice::initSensorList() {
    uint8_t colorInterfaceLeft  = GMSL_INTERFACE_COLOR_LEFT;
    uint8_t colorInterfaceRight = GMSL_INTERFACE_COLOR_RIGHT;

    // Register frame processor factory
    registerComponent(OB_DEV_COMPONENT_FRAME_PROCESSOR_FACTORY, [this]() {
        std::shared_ptr<FrameProcessorFactory> factory;
        TRY_EXECUTE({ factory = std::make_shared<FrameProcessorFactory>(this); })
        return factory;
    });

    registerComponent(OB_DEV_COMPONENT_COLOR_FRAME_METADATA_CONTAINER, [this]() {
        auto container = std::make_shared<P257GLeftColorFrameMetadataParserContainer>(this, OB_SENSOR_COLOR);
        return std::static_pointer_cast<FrameMetadataParserContainer>(container);
    });

    registerComponent(OB_DEV_COMPONENT_LEFT_COLOR_FRAME_METADATA_CONTAINER, [this]() {
        return std::static_pointer_cast<FrameMetadataParserContainer>(std::make_shared<P257GLeftColorFrameMetadataParserContainer>(this));
    });
    registerComponent(OB_DEV_COMPONENT_RIGHT_COLOR_FRAME_METADATA_CONTAINER, [this]() {
        return std::static_pointer_cast<FrameMetadataParserContainer>(std::make_shared<P257GRightColorFrameMetadataParserContainer>(this));
    });

    registerComponent(OB_DEV_COMPONENT_DEPTH_FRAME_METADATA_CONTAINER, [this]() {
        auto container = std::make_shared<P257GDepthFrameMetadataParserContainer>(this);
        return std::static_pointer_cast<FrameMetadataParserContainer>(container);
    });

    const auto &sourcePortInfoList = enumInfo_->getSourcePortInfoList();

    // Find LEFT color port via std::find_if (same pattern as G305/DaBaiA)
    auto leftColorPortInfoIter =
        std::find_if(sourcePortInfoList.begin(), sourcePortInfoList.end(), [colorInterfaceLeft](const std::shared_ptr<const SourcePortInfo> &portInfo) {
            if(portInfo->portType != SOURCE_PORT_USB_UVC) {
                return false;
            }

            auto usbInfo = std::dynamic_pointer_cast<const USBSourcePortInfo>(portInfo);
            return usbInfo && usbInfo->infName.rfind("/dev/video", 0) == 0 && usbInfo->infIndex == colorInterfaceLeft;
        });

    bool                                  hasLeftColor      = (leftColorPortInfoIter != sourcePortInfoList.end());
    std::shared_ptr<const SourcePortInfo> leftColorPortInfo = hasLeftColor ? *leftColorPortInfoIter : nullptr;

    // Find RIGHT color port
    auto rightColorPortInfoIter =
        std::find_if(sourcePortInfoList.begin(), sourcePortInfoList.end(), [colorInterfaceRight](const std::shared_ptr<const SourcePortInfo> &portInfo) {
            if(portInfo->portType != SOURCE_PORT_USB_UVC) {
                return false;
            }

            auto usbInfo = std::dynamic_pointer_cast<const USBSourcePortInfo>(portInfo);
            return usbInfo && usbInfo->infName.rfind("/dev/video", 0) == 0 && usbInfo->infIndex == colorInterfaceRight;
        });

    bool                                  hasRightColor      = (rightColorPortInfoIter != sourcePortInfoList.end());
    std::shared_ptr<const SourcePortInfo> rightColorPortInfo = hasRightColor ? *rightColorPortInfoIter : nullptr;

    std::shared_ptr<P257GSharedColorStreamPort> leftColorSensorPort;
    std::shared_ptr<P257GSharedColorStreamPort> colorAliasSensorPort;
    std::shared_ptr<P257GSharedColorStreamPort> rightColorSensorPort;
    std::shared_ptr<P257GSharedColorStreamPort> leftColorDepthPort;
    std::shared_ptr<P257GSharedColorStreamPort> rightColorDepthPort;

    if(hasLeftColor && hasRightColor) {
        auto leftRawPort  = std::dynamic_pointer_cast<IVideoStreamPort>(getSourcePort(leftColorPortInfo));
        auto rightRawPort = std::dynamic_pointer_cast<IVideoStreamPort>(getSourcePort(rightColorPortInfo));
        if(!leftRawPort || !rightRawPort) {
            THROW_INVALID_PARAM_EXCEPTION("Invalid color source port.");
        }

        auto envConfig          = EnvConfig::getInstance();
        bool leftRectifyOutput  = false;
        bool rightRectifyOutput = false;
        envConfig->getBooleanValue("Device.Physis257g.LeftColor.RectifyOutput", leftRectifyOutput);
        envConfig->getBooleanValue("Device.Physis257g.RightColor.RectifyOutput", rightRectifyOutput);

        auto leftManager  = std::make_shared<P257GSharedColorStreamManager>(this, "left", leftRawPort, leftRectifyOutput);
        auto rightManager = std::make_shared<P257GSharedColorStreamManager>(this, "right", rightRawPort, rightRectifyOutput);

        auto acquireRectifiedOutput = [this](const std::shared_ptr<const StreamProfile> &profile) {
            auto streamer = getComponentT<P257GDepthStreamer>(OB_DEV_COMPONENT_RAW_PHASE_STREAMER);
            streamer->acquireRectifiedColorOutput(profile);
        };
        auto releaseRectifiedOutput = [this](const std::shared_ptr<const StreamProfile> &) {
            auto streamer = getComponentT<P257GDepthStreamer>(OB_DEV_COMPONENT_RAW_PHASE_STREAMER, false);
            if(streamer) {
                streamer->releaseRectifiedColorOutput();
            }
        };

        colorAliasSensorPort =
            std::make_shared<P257GSharedColorStreamPort>(leftManager, OB_STREAM_COLOR, false, acquireRectifiedOutput, releaseRectifiedOutput);
        leftColorSensorPort =
            std::make_shared<P257GSharedColorStreamPort>(leftManager, OB_STREAM_COLOR_LEFT, false, acquireRectifiedOutput, releaseRectifiedOutput);
        rightColorSensorPort =
            std::make_shared<P257GSharedColorStreamPort>(rightManager, OB_STREAM_COLOR_RIGHT, false, acquireRectifiedOutput, releaseRectifiedOutput);
        leftColorDepthPort  = std::make_shared<P257GSharedColorStreamPort>(leftManager, OB_STREAM_COLOR_LEFT, true);
        rightColorDepthPort = std::make_shared<P257GSharedColorStreamPort>(rightManager, OB_STREAM_COLOR_RIGHT, true);
    }

    // Create LEFT COLOR sensor
    if(hasLeftColor) {
        registerComponent(
            OB_DEV_COMPONENT_COLOR_SENSOR,
            [this, colorAliasSensorPort, leftColorPortInfo]() {
                auto backendPort = colorAliasSensorPort ? std::static_pointer_cast<ISourcePort>(colorAliasSensorPort) : getSourcePort(leftColorPortInfo);
                auto sensor      = std::make_shared<VideoSensor>(this, OB_SENSOR_COLOR, backendPort);

                auto videoFrameTimestampCalculator = videoFrameTimestampCalculatorCreator_();
                sensor->setFrameTimestampCalculator(videoFrameTimestampCalculator);

                auto globalFrameTimestampCalculator = std::make_shared<PhysisGlobalTimestampCalculator>(this, deviceTimeFreq_, frameTimeFreq_);
                sensor->setGlobalTimestampCalculator(globalFrameTimestampCalculator);

                std::shared_ptr<IFrameMetadataModifier> metadataModifier;
                if(colorAliasSensorPort) {
                    metadataModifier = std::make_shared<P257GMetadataModifier>(this);
                }
                else {
                    metadataModifier = std::make_shared<P257GRawColorMetadataModifier>(this);
                }
                sensor->setFrameMetadataModifer(metadataModifier);

                auto colorMdParserContainer = getComponentT<IFrameMetadataParserContainer>(OB_DEV_COMPONENT_COLOR_FRAME_METADATA_CONTAINER);
                sensor->setFrameMetadataParserContainer(colorMdParserContainer.get());

                std::vector<FormatFilterConfig> formatFilterConfigs = {
                    { FormatFilterPolicy::REMOVE, OB_FORMAT_NV12, OB_FORMAT_ANY, nullptr },
                };
                auto                     pixelValueShift = getSensorFrameFilter("PixelValueShift", OB_SENSOR_COLOR);
                std::vector<std::string> shiftParams     = { "6" };
                pixelValueShift->updateConfig(shiftParams);
                formatFilterConfigs.push_back({ FormatFilterPolicy::REPLACE, OB_FORMAT_BYR2, OB_FORMAT_RW10, pixelValueShift });
                auto formatConverter = getSensorFrameFilter("FormatConverter", OB_SENSOR_COLOR, false);
                if(formatConverter) {
                    formatFilterConfigs.push_back({ FormatFilterPolicy::ADD, OB_FORMAT_YUYV, OB_FORMAT_RGB, formatConverter });
                    formatFilterConfigs.push_back({ FormatFilterPolicy::ADD, OB_FORMAT_YUYV, OB_FORMAT_RGBA, formatConverter });
                }
                sensor->updateFormatFilterConfig(formatFilterConfigs);

                initSensorStreamProfile(sensor);

                return sensor;
            },
            true);
        registerSensorPortInfo(OB_SENSOR_COLOR, leftColorPortInfo);

        registerComponent(
            OB_DEV_COMPONENT_LEFT_COLOR_SENSOR,
            [this, leftColorSensorPort, leftColorPortInfo]() {
                auto backendPort = leftColorSensorPort ? std::static_pointer_cast<ISourcePort>(leftColorSensorPort) : getSourcePort(leftColorPortInfo);
                auto sensor      = std::make_shared<VideoSensor>(this, OB_SENSOR_COLOR_LEFT, backendPort);

                auto videoFrameTimestampCalculator = videoFrameTimestampCalculatorCreator_();
                sensor->setFrameTimestampCalculator(videoFrameTimestampCalculator);

                auto globalFrameTimestampCalculator = std::make_shared<PhysisGlobalTimestampCalculator>(this, deviceTimeFreq_, frameTimeFreq_);
                sensor->setGlobalTimestampCalculator(globalFrameTimestampCalculator);

                std::shared_ptr<IFrameMetadataModifier> metadataModifier;
                if(leftColorSensorPort) {
                    metadataModifier = std::make_shared<P257GMetadataModifier>(this);
                }
                else {
                    metadataModifier = std::make_shared<P257GRawColorMetadataModifier>(this);
                }
                sensor->setFrameMetadataModifer(metadataModifier);

                auto colorMdParserContainer = getComponentT<IFrameMetadataParserContainer>(OB_DEV_COMPONENT_LEFT_COLOR_FRAME_METADATA_CONTAINER);
                sensor->setFrameMetadataParserContainer(colorMdParserContainer.get());

                std::vector<FormatFilterConfig> formatFilterConfigs = {
                    { FormatFilterPolicy::REMOVE, OB_FORMAT_NV12, OB_FORMAT_ANY, nullptr },
                };
                auto                     pixelValueShift = getSensorFrameFilter("PixelValueShift", OB_SENSOR_COLOR_LEFT);
                std::vector<std::string> shiftParams     = { "6" };
                pixelValueShift->updateConfig(shiftParams);
                formatFilterConfigs.push_back({ FormatFilterPolicy::REPLACE, OB_FORMAT_BYR2, OB_FORMAT_RW10, pixelValueShift });
                auto formatConverter = getSensorFrameFilter("FormatConverter", OB_SENSOR_COLOR_LEFT, false);
                if(formatConverter) {
                    formatFilterConfigs.push_back({ FormatFilterPolicy::ADD, OB_FORMAT_YUYV, OB_FORMAT_RGB, formatConverter });
                    formatFilterConfigs.push_back({ FormatFilterPolicy::ADD, OB_FORMAT_YUYV, OB_FORMAT_RGBA, formatConverter });
                }
                sensor->updateFormatFilterConfig(formatFilterConfigs);

                initSensorStreamProfile(sensor);

                return sensor;
            },
            true);
        registerSensorPortInfo(OB_SENSOR_COLOR_LEFT, leftColorPortInfo);

        registerComponent(OB_DEV_COMPONENT_LEFT_COLOR_FRAME_PROCESSOR, [this]() {
            auto factory        = getComponentT<FrameProcessorFactory>(OB_DEV_COMPONENT_FRAME_PROCESSOR_FACTORY);
            auto frameProcessor = factory->createFrameProcessor(OB_SENSOR_COLOR_LEFT);
            return frameProcessor;
        });

        registerComponent(OB_DEV_COMPONENT_COLOR_FRAME_PROCESSOR, [this]() {
            auto factory        = getComponentT<FrameProcessorFactory>(OB_DEV_COMPONENT_FRAME_PROCESSOR_FACTORY);
            auto frameProcessor = factory->createFrameProcessor(OB_SENSOR_COLOR);
            return frameProcessor;
        });
    }

    // Create RIGHT COLOR sensor
    if(hasRightColor) {
        registerComponent(
            OB_DEV_COMPONENT_RIGHT_COLOR_SENSOR,
            [this, rightColorSensorPort, rightColorPortInfo]() {
                auto backendPort = rightColorSensorPort ? std::static_pointer_cast<ISourcePort>(rightColorSensorPort) : getSourcePort(rightColorPortInfo);
                auto sensor      = std::make_shared<VideoSensor>(this, OB_SENSOR_COLOR_RIGHT, backendPort);

                auto videoFrameTimestampCalculator = videoFrameTimestampCalculatorCreator_();
                sensor->setFrameTimestampCalculator(videoFrameTimestampCalculator);

                auto globalFrameTimestampCalculator = std::make_shared<PhysisGlobalTimestampCalculator>(this, deviceTimeFreq_, frameTimeFreq_);
                sensor->setGlobalTimestampCalculator(globalFrameTimestampCalculator);

                std::shared_ptr<IFrameMetadataModifier> metadataModifier;
                if(rightColorSensorPort) {
                    metadataModifier = std::make_shared<P257GMetadataModifier>(this);
                }
                else {
                    metadataModifier = std::make_shared<P257GRawColorMetadataModifier>(this);
                }
                sensor->setFrameMetadataModifer(metadataModifier);

                auto colorMdParserContainer = getComponentT<IFrameMetadataParserContainer>(OB_DEV_COMPONENT_RIGHT_COLOR_FRAME_METADATA_CONTAINER);
                sensor->setFrameMetadataParserContainer(colorMdParserContainer.get());

                std::vector<FormatFilterConfig> formatFilterConfigs = {
                    { FormatFilterPolicy::REMOVE, OB_FORMAT_NV12, OB_FORMAT_ANY, nullptr },
                };
                auto                     pixelValueShift = getSensorFrameFilter("PixelValueShift", OB_SENSOR_COLOR_RIGHT);
                std::vector<std::string> shiftParams     = { "6" };
                pixelValueShift->updateConfig(shiftParams);
                formatFilterConfigs.push_back({ FormatFilterPolicy::REPLACE, OB_FORMAT_BYR2, OB_FORMAT_RW10, pixelValueShift });
                auto formatConverter = getSensorFrameFilter("FormatConverter", OB_SENSOR_COLOR_RIGHT, false);
                if(formatConverter) {
                    formatFilterConfigs.push_back({ FormatFilterPolicy::ADD, OB_FORMAT_YUYV, OB_FORMAT_RGB, formatConverter });
                    formatFilterConfigs.push_back({ FormatFilterPolicy::ADD, OB_FORMAT_YUYV, OB_FORMAT_RGBA, formatConverter });
                }
                sensor->updateFormatFilterConfig(formatFilterConfigs);

                initSensorStreamProfile(sensor);

                return sensor;
            },
            true);
        registerSensorPortInfo(OB_SENSOR_COLOR_RIGHT, rightColorPortInfo);

        registerComponent(OB_DEV_COMPONENT_RIGHT_COLOR_FRAME_PROCESSOR, [this]() {
            auto factory        = getComponentT<FrameProcessorFactory>(OB_DEV_COMPONENT_FRAME_PROCESSOR_FACTORY);
            auto frameProcessor = factory->createFrameProcessor(OB_SENSOR_COLOR_RIGHT);
            return frameProcessor;
        });
    }

    // Create P257G DepthStreamer (core component that produces depth+confidence from dual color inputs)
    if(hasLeftColor && hasRightColor) {
        registerComponent(OB_DEV_COMPONENT_RAW_PHASE_STREAMER, [this, leftColorDepthPort, rightColorDepthPort]() {
            std::shared_ptr<P257GDepthStreamer> depthStreamer;
            BEGIN_TRY_EXECUTE({ depthStreamer = std::make_shared<P257GDepthStreamer>(this, leftColorDepthPort, rightColorDepthPort); })
            CATCH_EXCEPTION_AND_LOG(WARN, "Failed to create depth and confidence streamer")
            return depthStreamer;
        });

        // Create DEPTH sensor backed by P257GDepthStreamer
        registerComponent(
            OB_DEV_COMPONENT_DEPTH_SENSOR,
            [this]() {
                auto depthStreamer = getComponentT<P257GDepthStreamer>(OB_DEV_COMPONENT_RAW_PHASE_STREAMER);
                auto sensor        = std::make_shared<P257GDepthBasedSensor>(this, OB_SENSOR_DEPTH, depthStreamer.get());
                sensor->setDepthUnit(P257G_DEPTH_UNIT_MM);

                auto videoFrameTimestampCalculator = videoFrameTimestampCalculatorCreator_();
                sensor->setFrameTimestampCalculator(videoFrameTimestampCalculator);

                auto globalFrameTimestampCalculator = std::make_shared<PhysisGlobalTimestampCalculator>(this, deviceTimeFreq_, frameTimeFreq_);
                sensor->setGlobalTimestampCalculator(globalFrameTimestampCalculator);

                auto depthMdParserContainer = getComponentT<IFrameMetadataParserContainer>(OB_DEV_COMPONENT_DEPTH_FRAME_METADATA_CONTAINER);
                sensor->setFrameMetadataParserContainer(depthMdParserContainer.get());

                auto frameProcessor = getComponentT<FrameProcessor>(OB_DEV_COMPONENT_DEPTH_FRAME_PROCESSOR, false);
                if(frameProcessor) {
                    sensor->setFrameProcessor(frameProcessor.get());
                }

                initSensorStreamProfile(sensor);

                sensor->registerStreamStateChangedCallback([this](OBStreamState state, const std::shared_ptr<const StreamProfile> &sp) {
                    if(state == STREAM_STATE_STREAMING) {
                        auto algParamManager = getComponentT<P257GAlgParamManager>(OB_DEV_COMPONENT_ALG_PARAM_MANAGER);
                        algParamManager->bindDisparityParam({ sp });
                    }
                });

                return sensor;
            },
            true);

        registerSensorPortInfo(OB_SENSOR_DEPTH, leftColorPortInfo);  // Use left color port info for depth

        registerComponent(OB_DEV_COMPONENT_DEPTH_FRAME_PROCESSOR, [this]() {
            auto factory        = getComponentT<FrameProcessorFactory>(OB_DEV_COMPONENT_FRAME_PROCESSOR_FACTORY);
            auto frameProcessor = factory->createFrameProcessor(OB_SENSOR_DEPTH);
            return frameProcessor;
        });

        // Create CONFIDENCE sensor backed by P257GDepthStreamer
        registerComponent(
            OB_DEV_COMPONENT_CONFIDENCE_SENSOR,
            [this]() {
                auto depthStreamer = getComponentT<P257GDepthStreamer>(OB_DEV_COMPONENT_RAW_PHASE_STREAMER);
                auto sensor        = std::make_shared<P257GDepthBasedSensor>(this, OB_SENSOR_CONFIDENCE, depthStreamer.get());

                auto videoFrameTimestampCalculator = videoFrameTimestampCalculatorCreator_();
                sensor->setFrameTimestampCalculator(videoFrameTimestampCalculator);

                auto globalFrameTimestampCalculator = std::make_shared<PhysisGlobalTimestampCalculator>(this, deviceTimeFreq_, frameTimeFreq_);
                sensor->setGlobalTimestampCalculator(globalFrameTimestampCalculator);

                auto depthMdParserContainer = getComponentT<IFrameMetadataParserContainer>(OB_DEV_COMPONENT_DEPTH_FRAME_METADATA_CONTAINER);
                sensor->setFrameMetadataParserContainer(depthMdParserContainer.get());

                auto frameProcessor = getComponentT<FrameProcessor>(OB_DEV_COMPONENT_CONFIDENCE_FRAME_PROCESSOR, false);
                if(frameProcessor) {
                    sensor->setFrameProcessor(frameProcessor.get());
                }

                initSensorStreamProfile(sensor);
                return sensor;
            },
            true);

        registerSensorPortInfo(OB_SENSOR_CONFIDENCE, leftColorPortInfo);  // Use left color port info for confidence

        registerComponent(OB_DEV_COMPONENT_CONFIDENCE_FRAME_PROCESSOR, [this]() {
            auto factory        = getComponentT<FrameProcessorFactory>(OB_DEV_COMPONENT_FRAME_PROCESSOR_FACTORY);
            auto frameProcessor = factory->createFrameProcessor(OB_SENSOR_CONFIDENCE);
            return frameProcessor;
        });

        // the main property accessor is using the left color port(uvc xu)
        registerComponent(OB_DEV_COMPONENT_MAIN_PROPERTY_ACCESSOR, [this, leftColorPortInfo]() {
            auto port = getSourcePort(leftColorPortInfo);
            // P257G uses default OB_COMMON_XU_UNIT, no need to update xu unit
            auto accessor = std::make_shared<VendorPropertyAccessor>(this, port);
            // GMSL single-packet payload is limited to GMSL_MAX_CMD_DATA_SIZE bytes;
            // without this, default 768-byte request exceeds the firmware's max read length (232)
            // and large properties (e.g. OB_RAW_DATA_DEVICE_EXTENSION_INFORMATION, 336 bytes)
            // get truncated on the first read, breaking JSON parsing.
            accessor->setRawdataTransferPacketSize(GMSL_MAX_CMD_DATA_SIZE);
            accessor->setStructListDataTransferPacketSize(GMSL_MAX_CMD_DATA_SIZE);
            return accessor;
        });

        // The device monitor is using the left color port(uvc xu)
        registerComponent(OB_DEV_COMPONENT_DEVICE_MONITOR, [this, leftColorPortInfo]() {
            auto port = getSourcePort(leftColorPortInfo);
            // P257G uses default OB_COMMON_XU_UNIT, no need to update xu unit
            auto devMonitor = std::make_shared<DeviceMonitor>(this, port);
            return devMonitor;
        });
    }
    else {
        LOG_WARN("Stereo depth unavailable: left and right color ports are required.");
    }

    // Register IMU sensors (Accel and Gyro)
    auto imuPortInfoIter = std::find_if(sourcePortInfoList.begin(), sourcePortInfoList.end(),
                                        [](const std::shared_ptr<const SourcePortInfo> &portInfo) { return portInfo->portType == SOURCE_PORT_USB_HID; });

    if(imuPortInfoIter != sourcePortInfoList.end()) {
        auto imuPortInfo = *imuPortInfoIter;

        registerComponent(OB_DEV_COMPONENT_IMU_STREAMER, [this, imuPortInfo]() {
            // The gyro and accel are both on the same port and share the same filter
            auto port               = getSourcePort(imuPortInfo);
            auto imuCorrectorFilter = getSensorFrameFilter("IMUCorrector", OB_SENSOR_ACCEL, true);

            auto dataStreamPort = std::dynamic_pointer_cast<IDataStreamPort>(port);
            auto imuCalculator  = std::make_shared<ImuCalculatorBMI088>();
            auto imuStreamer    = std::make_shared<ImuStreamer>(this, dataStreamPort, imuCorrectorFilter, imuCalculator);
            return imuStreamer;
        });

        registerComponent(
            OB_DEV_COMPONENT_ACCEL_SENSOR,
            [this, imuPortInfo]() {
                auto port                 = getSourcePort(imuPortInfo);
                auto imuStreamer          = getComponentT<ImuStreamer>(OB_DEV_COMPONENT_IMU_STREAMER);
                auto imuStreamerSharedPtr = imuStreamer.get();
                auto sensor               = std::make_shared<AccelSensor>(this, port, imuStreamerSharedPtr);

                auto globalFrameTimestampCalculator = std::make_shared<GlobalTimestampCalculator>(this, deviceTimeFreq_, frameTimeFreq_);
                sensor->setGlobalTimestampCalculator(globalFrameTimestampCalculator);

                initSensorStreamProfile(sensor);

                return sensor;
            },
            true);
        registerSensorPortInfo(OB_SENSOR_ACCEL, imuPortInfo);

        registerComponent(
            OB_DEV_COMPONENT_GYRO_SENSOR,
            [this, imuPortInfo]() {
                auto port                 = getSourcePort(imuPortInfo);
                auto imuStreamer          = getComponentT<ImuStreamer>(OB_DEV_COMPONENT_IMU_STREAMER);
                auto imuStreamerSharedPtr = imuStreamer.get();
                auto sensor               = std::make_shared<GyroSensor>(this, port, imuStreamerSharedPtr);

                auto globalFrameTimestampCalculator = std::make_shared<GlobalTimestampCalculator>(this, deviceTimeFreq_, frameTimeFreq_);
                sensor->setGlobalTimestampCalculator(globalFrameTimestampCalculator);

                initSensorStreamProfile(sensor);

                return sensor;
            },
            true);
        registerSensorPortInfo(OB_SENSOR_GYRO, imuPortInfo);
    }
    else {
        LOG_WARN("IMU unavailable: USB HID port not found.");
    }
}

void P257GDevice::initProperties() {

    auto propertyServer = std::make_shared<PropertyServer>(this);

    // P257G virtual depth and confidence properties are backed by the stereo algorithm pipeline.
    auto stereoAlgorithmPropertyAccessor = std::make_shared<P257GStereoAlgorithmPropertyAccessor>(this);
    propertyServer->registerProperty(OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT, "r", "r", stereoAlgorithmPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL, "rw", "rw", stereoAlgorithmPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_CONFIDENCE_STREAM_FILTER_THRESHOLD_INT, "rw", "rw", stereoAlgorithmPropertyAccessor);

    // Expose the stereo baseline in millimeters through the common read-only accessor.
    auto baseLinePropertyAccessor = std::make_shared<BaselinePropertyAccessor>(this);
    propertyServer->registerProperty(OB_STRUCT_BASELINE_CALIBRATION_PARAM, "r", "r", baseLinePropertyAccessor);

    // Register vendor properties (using main property accessor)
    // These properties are device-level, not sensor-specific
    auto vendorPropertyAccessor = std::make_shared<LazySuperPropertyAccessor>([this]() {
        auto accessor = getComponentT<IPropertyAccessor>(OB_DEV_COMPONENT_MAIN_PROPERTY_ACCESSOR);
        return accessor.get();
    });

    // propertyServer->registerProperty(OB_PROP_INDICATOR_LIGHT_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_REBOOT_DEVICE_BOOL, "w", "w", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_VERSION, "", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_TEMPERATURE_COMPENSATION_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_TEMPERATURE, "r", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_RGB_TEMPERATURE, "r", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_TEMPERATURE_COEFF, "r", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_TIME, "", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_DEVICE_SERIAL_NUMBER, "r", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_RAW_DATA_CAMERA_CALIB_JSON_FILE, "r", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_RAW_DATA_ALIGN_CALIB_PARAM, "", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_RAW_DATA_DEPTH_CALIB_PARAM, "", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_RAW_DATA_D2C_ALIGN_SUPPORT_PROFILE_LIST, "", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_RAW_DATA_DEVICE_EXTENSION_INFORMATION, "", "r", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_MULTI_DEVICE_SYNC_CONFIG, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_SYNC_SIGNAL_TRIGGER_OUT_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_CAPTURE_IMAGE_SIGNAL_BOOL, "w", "w", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_CAPTURE_IMAGE_FRAME_NUMBER_INT, "rw", "rw", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_EXTERNAL_SIGNAL_RESET_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_CHECK_PPS_SYNC_IN_SIGNAL_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_SLAVE_DEVICE_SYNC_STATUS_BOOL, "r", "r", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_STOP_COLOR_STREAM_BOOL, "rw", "rw", vendorPropertyAccessor);
    // propertyServer->registerProperty(OB_PROP_STOP_DEPTH_STREAM_BOOL, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_DEVICE_RESET_BOOL, "", "w", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_DEVICE_REPOWER_BOOL, "w", "w", vendorPropertyAccessor);

    // Device-level color AE controls use the vendor property accessor.
    // propertyServer->registerProperty(OB_PROP_COLOR_EXPOSURE_INT, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_COLOR_AE_ROI, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_COLOR_AE_MAX_EXPOSURE_INT, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_AE_MAX_EXPOSURE_INT, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_STRUCT_COLOR_RIGHT_AE_ROI, "rw", "rw", vendorPropertyAccessor);
    propertyServer->registerProperty(OB_PROP_COLOR_SETTINGS_SYNC_BOOL, "rw", "rw", vendorPropertyAccessor);

    // Register IMU properties when an IMU sensor is available.
    if(isSensorExists(OB_SENSOR_ACCEL) || isSensorExists(OB_SENSOR_GYRO)) {
        propertyServer->registerProperty(OB_RAW_DATA_IMU_CALIB_PARAM, "", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_PROP_GYRO_ODR_INT, "rw", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_PROP_ACCEL_ODR_INT, "rw", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_PROP_ACCEL_SWITCH_BOOL, "", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_PROP_GYRO_SWITCH_BOOL, "", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_PROP_GYRO_FULL_SCALE_INT, "", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_PROP_ACCEL_FULL_SCALE_INT, "", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_STRUCT_GET_ACCEL_PRESETS_ODR_LIST, "", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_STRUCT_GET_ACCEL_PRESETS_FULL_SCALE_LIST, "", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_STRUCT_GET_GYRO_PRESETS_ODR_LIST, "", "rw", vendorPropertyAccessor);
        propertyServer->registerProperty(OB_STRUCT_GET_GYRO_PRESETS_FULL_SCALE_LIST, "", "rw", vendorPropertyAccessor);
    }

    // Register sensor-specific properties
    auto sensors = getSensorTypeList();
    for(auto &sensor: sensors) {
        // Skip OB_SENSOR_COLOR alias - it's handled via COLOR_LEFT mapping
        if(sensor == OB_SENSOR_COLOR) {
            continue;
        }

        auto &sourcePortInfo = getSensorPortInfo(sensor);

        // Register standard color properties on the left port and right-specific IDs on the right port.
        if(sensor == OB_SENSOR_COLOR_LEFT) {
            auto uvcPropertyAccessor = std::make_shared<LazyPropertyAccessor>([this, &sourcePortInfo]() {
                auto port     = getSourcePort(sourcePortInfo);
                auto accessor = std::make_shared<UvcPropertyAccessor>(port);
                return accessor;
            });

            // Standard UVC PU controls (aligned with DaBaiA/G330)
            propertyServer->registerProperty(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL, "rw", "rw", uvcPropertyAccessor);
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
            propertyServer->registerProperty(OB_PROP_COLOR_EXPOSURE_INT, "rw", "rw", uvcPropertyAccessor);
        }
        else if(sensor == OB_SENSOR_COLOR_RIGHT) {
            auto uvcPropertyAccessor = std::make_shared<LazyPropertyAccessor>([this, sourcePortInfo]() {
                auto port     = getSourcePort(sourcePortInfo);
                auto accessor = std::make_shared<UvcPropertyAccessor>(port);
                return accessor;
            });

            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_AUTO_EXPOSURE_BOOL, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_EXPOSURE_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_GAIN_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_AUTO_WHITE_BALANCE_BOOL, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_WHITE_BALANCE_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_BRIGHTNESS_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_SHARPNESS_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_SATURATION_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_CONTRAST_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_BACKLIGHT_COMPENSATION_INT, "rw", "rw", uvcPropertyAccessor);
            propertyServer->registerProperty(OB_PROP_COLOR_RIGHT_POWER_LINE_FREQUENCY_INT, "rw", "rw", uvcPropertyAccessor);
        }
        else if(sensor == OB_SENSOR_ACCEL) {
            auto imuCorrectorFilter = getSensorFrameFilter("IMUCorrector", sensor);
            if(imuCorrectorFilter) {
                auto filterStateProperty = std::make_shared<FilterStatePropertyAccessor>(imuCorrectorFilter);
                propertyServer->registerProperty(OB_PROP_SDK_ACCEL_FRAME_TRANSFORMED_BOOL, "rw", "rw", filterStateProperty);
            }
        }
        else if(sensor == OB_SENSOR_GYRO) {
            auto imuCorrectorFilter = getSensorFrameFilter("IMUCorrector", sensor);
            if(imuCorrectorFilter) {
                auto filterStateProperty = std::make_shared<FilterStatePropertyAccessor>(imuCorrectorFilter);
                propertyServer->registerProperty(OB_PROP_SDK_GYRO_FRAME_TRANSFORMED_BOOL, "rw", "rw", filterStateProperty);
            }
        }
    }

    auto heartbeatPropertyAccessor = std::make_shared<HeartbeatPropertyAccessor>(this);
    propertyServer->registerProperty(OB_PROP_HEARTBEAT_BOOL, "rw", "rw", heartbeatPropertyAccessor);

    registerComponent(OB_DEV_COMPONENT_PROPERTY_SERVER, propertyServer, true);
}

bool P257GDevice::isSensorExists(OBSensorType type) const {
    // Support OB_SENSOR_COLOR alias for stereo camera with left/right color sensors
    if(type == OB_SENSOR_COLOR && !DeviceBase::isSensorExists(OB_SENSOR_COLOR) && DeviceBase::isSensorExists(OB_SENSOR_COLOR_LEFT)) {
        return true;
    }
    return DeviceBase::isSensorExists(type);
}

DeviceComponentPtr<ISensor> P257GDevice::getSensor(OBSensorType type) {
    // Map OB_SENSOR_COLOR to OB_SENSOR_COLOR_LEFT for P257G stereo camera
    if(type == OB_SENSOR_COLOR && !DeviceBase::isSensorExists(OB_SENSOR_COLOR) && DeviceBase::isSensorExists(OB_SENSOR_COLOR_LEFT)) {
        type = OB_SENSOR_COLOR_LEFT;
    }
    return DeviceBase::getSensor(type);
}

std::vector<OBSensorType> P257GDevice::getSensorTypeList() const {
    auto sensorTypeList = DeviceBase::getSensorTypeList();

    // Add OB_SENSOR_COLOR alias if COLOR_LEFT exists but COLOR doesn't
    bool hasColor     = std::find(sensorTypeList.begin(), sensorTypeList.end(), OB_SENSOR_COLOR) != sensorTypeList.end();
    bool hasColorLeft = std::find(sensorTypeList.begin(), sensorTypeList.end(), OB_SENSOR_COLOR_LEFT) != sensorTypeList.end();

    if(!hasColor && hasColorLeft) {
        sensorTypeList.push_back(OB_SENSOR_COLOR);
    }

    return sensorTypeList;
}

std::vector<std::shared_ptr<IFilter>> P257GDevice::createRecommendedPostProcessingFilters(OBSensorType type) {
    auto it = recommendedPostFilters_.find(type);
    if(it != recommendedPostFilters_.end()) {
        return it->second;
    }

    auto filterFactory = FilterFactory::getInstance();
    if(type == OB_SENSOR_DEPTH) {
        // Activate depth frame processor library
        getComponentT<FrameProcessor>(OB_DEV_COMPONENT_DEPTH_FRAME_PROCESSOR, false);

        std::vector<std::shared_ptr<IFilter>> depthFilterList;

        if(filterFactory->isFilterCreatorExists("DecimationFilter")) {
            auto decimationFilter = filterFactory->createFilter("DecimationFilter");
            if(decimationFilter) {
                decimationFilter->enable(false);
                depthFilterList.push_back(decimationFilter);
            }
        }

        if(filterFactory->isFilterCreatorExists("ThresholdFilter")) {
            auto thresholdFilter = filterFactory->createFilter("ThresholdFilter");
            if(thresholdFilter) {
                thresholdFilter->enable(false);
                const auto stereoAlgorithm = getComponentT<P257GStereoAlgorithmManager>(OB_DEV_COMPONENT_STEREO_ALGORITHM_MANAGER);
                depthFilterList.push_back(std::make_shared<StereoFilter>(thresholdFilter, stereoAlgorithm.get()));
            }
        }

        if(filterFactory->isFilterCreatorExists("SpatialFastFilter")) {
            auto spatFastFilter = filterFactory->createFilter("SpatialFastFilter");
            if(spatFastFilter) {
                std::vector<std::string> params = { "3" };
                spatFastFilter->updateConfig(params);
                spatFastFilter->enable(false);
                depthFilterList.push_back(spatFastFilter);
            }
        }

        if(filterFactory->isFilterCreatorExists("SpatialModerateFilter")) {
            auto spatModerateFilter = filterFactory->createFilter("SpatialModerateFilter");
            if(spatModerateFilter) {
                // magnitude, disp_diff, radius
                std::vector<std::string> params = { "1", "160", "5" };
                spatModerateFilter->updateConfig(params);
                spatModerateFilter->enable(false);
                depthFilterList.push_back(spatModerateFilter);
            }
        }

        if(filterFactory->isFilterCreatorExists("SpatialAdvancedFilter")) {
            auto spatFilter = filterFactory->createFilter("SpatialAdvancedFilter");
            if(spatFilter) {
                // magnitude, alpha, disp_diff, radius
                std::vector<std::string> params = { "2", "0.5", "100", "5" };
                spatFilter->updateConfig(params);
                spatFilter->enable(false);
                depthFilterList.push_back(spatFilter);
            }
        }

        if(filterFactory->isFilterCreatorExists("TemporalFilter")) {
            auto tempFilter = filterFactory->createFilter("TemporalFilter");
            if(tempFilter) {
                // diff_scale, weight
                std::vector<std::string> params = { "0.1", "0.4" };
                tempFilter->updateConfig(params);
                tempFilter->enable(false);
                depthFilterList.push_back(tempFilter);
            }
        }

        if(filterFactory->isFilterCreatorExists("HoleFillingFilter")) {
            auto hfFilter = filterFactory->createFilter("HoleFillingFilter");
            if(hfFilter) {
                std::vector<std::string> params = { "2" };
                hfFilter->updateConfig(params);
                hfFilter->enable(false);
                depthFilterList.push_back(hfFilter);
            }
        }

        recommendedPostFilters_[type] = depthFilterList;
        return depthFilterList;
    }
    else if(type == OB_SENSOR_COLOR || type == OB_SENSOR_COLOR_LEFT || type == OB_SENSOR_COLOR_RIGHT) {
        if(type == OB_SENSOR_COLOR_RIGHT) {
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_RIGHT_COLOR_FRAME_PROCESSOR, false);
        }
        else {
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_LEFT_COLOR_FRAME_PROCESSOR, false);
        }

        std::vector<std::shared_ptr<IFilter>> colorFilterList;
        if(filterFactory->isFilterCreatorExists("DecimationFilter")) {
            auto decimationFilter = filterFactory->createFilter("DecimationFilter");
            if(decimationFilter) {
                decimationFilter->enable(false);
                colorFilterList.push_back(decimationFilter);
            }
        }
        recommendedPostFilters_[type] = colorFilterList;
        return colorFilterList;
    }

    return {};
}

}  // namespace libobsensor
