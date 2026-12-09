// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "DeviceBase.hpp"

#include "utils/Utils.hpp"
#include "context/Context.hpp"
#include "exception/ObException.hpp"
#include "property/InternalProperty.hpp"
#include "firmwareupdater/FirmwareUpdater.hpp"
#include "frameprocessor/FrameProcessor.hpp"
#include "InternalTypes.hpp"
#include "Platform.hpp"
#include "IDeviceMonitor.hpp"
#include "utils/DeviceTypeHelper.hpp"
#include "component/comprehensivefilter/DepthPostFilterParamsManager.hpp"
#include "component/recommended_post_filters/RecommendedPostFilterStrategy.hpp"

#ifdef __linux__
#include "usb/uvc/UvcDevicePort.hpp"
#endif

#include <json/json.h>

namespace libobsensor {

const std::map<OBSensorType, DeviceComponentId> SensorTypeToComponentIdMap = {
    { OB_SENSOR_COLOR, OB_DEV_COMPONENT_COLOR_SENSOR },
    { OB_SENSOR_COLOR_LEFT, OB_DEV_COMPONENT_LEFT_COLOR_SENSOR },
    { OB_SENSOR_COLOR_RIGHT, OB_DEV_COMPONENT_RIGHT_COLOR_SENSOR },
    { OB_SENSOR_DEPTH, OB_DEV_COMPONENT_DEPTH_SENSOR },
    { OB_SENSOR_IR, OB_DEV_COMPONENT_IR_SENSOR },
    { OB_SENSOR_IR_LEFT, OB_DEV_COMPONENT_LEFT_IR_SENSOR },
    { OB_SENSOR_IR_RIGHT, OB_DEV_COMPONENT_RIGHT_IR_SENSOR },
    { OB_SENSOR_GYRO, OB_DEV_COMPONENT_GYRO_SENSOR },
    { OB_SENSOR_ACCEL, OB_DEV_COMPONENT_ACCEL_SENSOR },
    { OB_SENSOR_CONFIDENCE, OB_DEV_COMPONENT_CONFIDENCE_SENSOR },
    { OB_SENSOR_LIDAR, OB_DEV_COMPONENT_LIDAR_SENSOR },
};

DeviceBase::DeviceBase() : ctx_(Context::getInstance()), isDeactivated_(false), isFirmwareUpdating_(false) {}

DeviceBase::DeviceBase(const std::shared_ptr<const IDeviceEnumInfo> &info, OBDeviceAccessMode accessMode)
    : enumInfo_(info), accessMode_(accessMode), ctx_(Context::getInstance()), isDeactivated_(false), isFirmwareUpdating_(false) {
    deviceInfo_                  = std::make_shared<DeviceInfo>();
    deviceInfo_->name_           = enumInfo_->getName();
    deviceInfo_->pid_            = enumInfo_->getPid();
    deviceInfo_->vid_            = enumInfo_->getVid();
    deviceInfo_->uid_            = enumInfo_->getUid();
    deviceInfo_->connectionType_ = enumInfo_->getConnectionType();
    deviceInfo_->deviceSn_       = enumInfo_->getDeviceSn();
}

void DeviceBase::postInitialize() {
    // activate device accessor
    activateDeviceAccessor();
    // load default post processing config
    loadDefaultPostProcessingConfig();
}

void DeviceBase::fetchDeviceInfo() {
    auto propServer = getPropertyServer();

    auto version                      = propServer->getStructureDataT<OBVersionInfo>(OB_STRUCT_VERSION);
    deviceInfo_->name_                = version.deviceName;
    deviceInfo_->fwVersion_           = version.firmwareVersion;
    deviceInfo_->deviceSn_            = version.serialNumber;
    deviceInfo_->asicName_            = version.depthChip;
    deviceInfo_->hwVersion_           = version.hardwareVersion;
    deviceInfo_->type_                = static_cast<uint16_t>(version.deviceType);
    deviceInfo_->supportedSdkVersion_ = version.sdkVersion;

    // remove the prefix "Orbbec " from the device name if contained
    if(deviceInfo_->name_.find("Orbbec ") == 0) {
        deviceInfo_->name_ = deviceInfo_->name_.substr(7);
    }
    deviceInfo_->fullName_ = "Orbbec " + deviceInfo_->name_;

#ifdef __linux__
    std::shared_ptr<const SourcePortInfo> uvcPortInfo;
    for(const auto &entry: sensorPortInfos_) {
        if(!entry.second || entry.second->portType != SOURCE_PORT_USB_UVC) {
            continue;
        }
        uvcPortInfo = entry.second;
        if(entry.first == OB_SENSOR_DEPTH) {
            break;
        }
    }

    deviceInfo_->backendType_ = OB_UVC_BACKEND_TYPE_AUTO;
    if(uvcPortInfo) {
        auto port                 = getSourcePort(uvcPortInfo);
        auto uvcPort              = std::dynamic_pointer_cast<UvcDevicePort>(port);
        deviceInfo_->backendType_ = uvcPort->getBackendType();
#ifdef __ANDROID__
        deviceInfo_->connectionType_ = uvcPort->getUsbConnectType();
#endif
    }
#elif defined(OS_MACOS)
    deviceInfo_->backendType_ = OB_UVC_BACKEND_TYPE_LIBUVC;
#elif defined(_WIN32)
    deviceInfo_->backendType_ = OB_UVC_BACKEND_TYPE_MSMF;
#endif

    // mark the device as a multi-sensor device with same clock at default
    extensionInfo_["AllSensorsUsingSameClock"] = "true";
}

std::shared_ptr<const DeviceInfo> DeviceBase::getInfo() const {
    return deviceInfo_;
}

bool DeviceBase::isDeactivated() const {
    return isDeactivated_.load();
}

void DeviceBase::fetchExtensionInfo() {
    auto propServer = getPropertyServer();
    if(propServer->isPropertySupported(OB_RAW_DATA_DEVICE_EXTENSION_INFORMATION, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
        uint8_t *data       = nullptr;
        uint32_t dataSize   = 0;
        int32_t  retryCount = 1;  // retry if error

        do {
            BEGIN_TRY_EXECUTE({
                propServer->getRawData(
                    OB_RAW_DATA_DEVICE_EXTENSION_INFORMATION,
                    [&](OBDataTranState state, OBDataChunk *dataChunk) {
                        if(state == DATA_TRAN_STAT_TRANSFERRING) {
                            if(data == nullptr) {
                                dataSize = dataChunk->fullDataSize;
                                data     = new uint8_t[dataSize];
                            }
                            memcpy(data + dataChunk->offset, dataChunk->data, dataChunk->size);
                        }
                    },
                    PROP_ACCESS_INTERNAL);
            })
            CATCH_EXCEPTION_AND_EXECUTE({
                // retry if empty
                --retryCount;
                continue;
            });

            if(data) {
                TRY_EXECUTE({
                    std::string jsonStr((char *)data);
                    // Returns extended info as a map:
                    //   - valid jsonStr  -> populated map
                    //   - empty jsonStr  -> empty map
                    //   - invalid jsonStr -> throws exception
                    extensionInfo_ = DeviceBase::parseExtensionInfo(jsonStr);
                })
                delete[] data;
                data = nullptr;
                if(!extensionInfo_.empty()) {
                    // ok, data is valid
                    break;
                }
                // continue to retry
            }
            else {
                LOG_ERROR("ExtensionInfo Data is null!");
            }
            // retry if empty
            --retryCount;
        } while(retryCount >= 0);
        if(extensionInfo_.empty()) {
            LOG_ERROR("Failed to get ExtensionInfo data!");
        }
    }

    extensionInfo_["AllSensorsUsingSameClock"] = "true";
}

void DeviceBase::fetchDeviceErrorState(uint64_t maxCacheAgeMs) {
    auto propServer = getPropertyServer();
    if(propServer->isPropertySupported(OB_STRUCT_DEVICE_ERROR_STATE, PROP_OP_READ, PROP_ACCESS_INTERNAL)) {
        std::lock_guard<std::mutex> lock(errorStateFetchMutex_);
        if(maxCacheAgeMs > 0) {
            auto now = utils::getSteadyTimeMs();
            if(now - lastErrorStateFetchTime_ < maxCacheAgeMs) {
                return;  // cache is still fresh enough, reuse cached value
            }
        }
        try {
            deviceErrorState_        = 0;
            auto state               = propServer->getStructureDataProtoV1_1_T<OBDeviceErrorState, 1>(OB_STRUCT_DEVICE_ERROR_STATE, PROP_ACCESS_INTERNAL);
            deviceErrorState_        = state.errorCode;
            lastErrorStateFetchTime_ = utils::getSteadyTimeMs();
        }
        CATCH_EXCEPTION
    }
    else {
        // Unsupported
        std::lock_guard<std::mutex> lock(errorStateFetchMutex_);
        deviceErrorState_ = 0;
    }
}

bool DeviceBase::isExtensionInfoExists(const std::string &infoKey) const {
    return extensionInfo_.find(infoKey) != extensionInfo_.end();
}

const std::string &DeviceBase::getExtensionInfo(const std::string &infoKey) const {
    auto it = extensionInfo_.find(infoKey);
    if(it != extensionInfo_.end()) {
        return it->second;
    }
    THROW_INVALID_PARAM_EXCEPTION(utils::string::to_string() << "Extension info " << infoKey << " not found!");
}

uint64_t DeviceBase::getDeviceErrorState() const {
    std::lock_guard<std::mutex> lock(errorStateFetchMutex_);
    return deviceErrorState_;
}

DeviceBase::~DeviceBase() noexcept {
    deactivate(false);  // deactivate() will clear all components
}

void DeviceBase::deactivate(bool forceAbortPendingIo) {
    std::lock_guard<std::mutex> guard(deactivateMutex_);
    if(isDeactivated_) {
        return;
    }

    if(hasAnySensorStreamActivated()) {
        LOG_WARN("Device is deactivated or disconnected while there are still sensors streaming!");
    }

    auto monitor = getComponentT<IDeviceMonitor>(OB_DEV_COMPONENT_DEVICE_MONITOR, false);

    std::vector<std::shared_ptr<ISourcePort>> sourcePorts;
    {
        std::lock_guard<std::mutex> lock(sourcePortsMutex_);
        sourcePortsClosing_ = true;
        for(auto it = createdSourcePorts_.begin(); it != createdSourcePorts_.end();) {
            auto port = it->lock();
            if(port) {
                sourcePorts.push_back(port);
                ++it;
            }
            else {
                it = createdSourcePorts_.erase(it);
            }
        }
    }

    auto markSourcePortsDisconnected = [&sourcePorts]() {
        for(const auto &port: sourcePorts) {
            TRY_EXECUTE(port->markDisconnected());
        }
    };

    auto abortSourcePortPendingIo = [&sourcePorts]() {
        for(const auto &port: sourcePorts) {
            TRY_EXECUTE(port->abortPendingIo());
        }
    };

    if(forceAbortPendingIo) {
        isDeactivated_ = true;
        markSourcePortsDisconnected();
        abortSourcePortPendingIo();
    }

    // CRITICAL: Stop heartbeat and firmwareLog thread before deactivating the device
    TRY_EXECUTE({
        if(monitor) {
            monitor->disableHeartbeat();
            monitor->disableFirmwareLog();
        }
    });

    if(!forceAbortPendingIo) {
        isDeactivated_ = true;
    }

    std::vector<ComponentItem> tempComponents;  // using temp to avoid deadlock when deactivating components
    {
        std::lock_guard<std::recursive_mutex> lock(componentsMutex_);
        tempComponents = components_;
        components_.clear();
    }
    while(!tempComponents.empty()) {
        // The clear order should be reversed as the order of the components are added.
        // Otherwise, the dependency between components may be broken and cause crash.
        tempComponents.erase(tempComponents.end() - 1);
    }

    if(!forceAbortPendingIo) {
        markSourcePortsDisconnected();
    }

    {
        std::lock_guard<std::mutex> lock(sourcePortsMutex_);
        createdSourcePorts_.clear();
    }
    sensorPortInfos_.clear();
}

void DeviceBase::reboot() {
    auto propServer = getPropertyServer();
    if(propServer->isPropertySupported(OB_PROP_DEVICE_RESET_BOOL, PROP_OP_WRITE, PROP_ACCESS_INTERNAL)) {
        propServer->setPropertyValueT(OB_PROP_DEVICE_RESET_BOOL, true);
    }
    else if(propServer->isPropertySupported(OB_PROP_REBOOT_DEVICE_BOOL, PROP_OP_WRITE, PROP_ACCESS_INTERNAL)) {
        propServer->setPropertyValueT(OB_PROP_REBOOT_DEVICE_BOOL, true);
    }
    else {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION("Device does not support reboot!");
    }

    // notify
    auto cb = rebootCallback_;
    if(cb && *cb) {
        (*cb)(shared_from_this());
    }

    deactivate(true);
}

void DeviceBase::reset() {
    deactivate(false);
    {
        std::lock_guard<std::mutex> lock(sourcePortsMutex_);
        isDeactivated_      = false;
        sourcePortsClosing_ = false;
    }

#ifdef OS_MACOS
    // macOS: allow time for libusb/IOKit to fully release UVC interfaces before
    // reopening the device; otherwise libusb_claim_interface may fail with
    // an access denied error.
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
#endif
    init();
}

DeviceComponentLock DeviceBase::tryLockResource() {
    if(isDeactivated_) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Device is deactivated/disconnected!");
    }
    DeviceComponentLock resLock(resourceMutex_, std::defer_lock);
    if(!resLock.try_lock_for(std::chrono::milliseconds(10000))) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Resource busy! You can try again later!");
    }
    return resLock;
}

void DeviceBase::registerComponent(DeviceComponentId compId, std::function<std::shared_ptr<IDeviceComponent>()> creator, bool lockRequired) {
    std::lock_guard<std::recursive_mutex> lock(componentsMutex_);
    ComponentItem                         item;
    item.compId       = compId;
    item.component    = nullptr;
    item.lockRequired = lockRequired;
    item.initialized  = false;
    item.creator      = creator;
    components_.emplace_back(item);
}

void DeviceBase::registerComponent(DeviceComponentId compId, std::shared_ptr<IDeviceComponent> component, bool lockRequired) {
    std::lock_guard<std::recursive_mutex> lock(componentsMutex_);
    ComponentItem                         item;
    item.compId       = compId;
    item.component    = component;
    item.lockRequired = lockRequired;
    item.initialized  = true;
    item.creator      = nullptr;
    components_.emplace_back(item);
}

void DeviceBase::deregisterComponent(DeviceComponentId compId) {
    std::lock_guard<std::recursive_mutex> lock(componentsMutex_);
    auto it = std::find_if(components_.begin(), components_.end(), [compId](const ComponentItem &item) { return item.compId == compId; });
    if(it != components_.end()) {
        components_.erase(it);
    }
}

bool DeviceBase::isComponentExists(DeviceComponentId compId) const {
    std::lock_guard<std::recursive_mutex> lock(componentsMutex_);
    auto it = std::find_if(components_.begin(), components_.end(), [compId](const ComponentItem &item) { return item.compId == compId; });
    if(it != components_.end()) {
        return true;
    }
    return false;
}

bool DeviceBase::isComponentCreated(DeviceComponentId compId) const {
    std::lock_guard<std::recursive_mutex> lock(componentsMutex_);
    auto it = std::find_if(components_.begin(), components_.end(), [compId](const ComponentItem &item) { return item.compId == compId; });
    if(it != components_.end()) {
        return it->component != nullptr;
    }
    return false;
}

DeviceComponentPtr<IDeviceComponent> DeviceBase::getComponent(DeviceComponentId compId, bool throwExIfNotFound) {
    if(isDeactivated_) {
        if(throwExIfNotFound) {
            THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Device is deactivated/disconnected! DeviceComponentId:" + std::to_string(static_cast<int>(compId)));
        }
        return DeviceComponentPtr<IDeviceComponent>();
    }

    ComponentItem item{};
    {
        std::lock_guard<std::recursive_mutex> lock(componentsMutex_);
        auto it = std::find_if(components_.begin(), components_.end(), [compId](const ComponentItem &item) { return item.compId == compId; });

        do {
            if(it == components_.end()) {
                break;
            }

            if(!it->component && (it->initialized || !it->creator)) {
                break;
            }

            if(!it->component) {
                it->initialized = true;
                BEGIN_TRY_EXECUTE({ it->component = it->creator(); })
                CATCH_EXCEPTION_AND_EXECUTE({
                    if(throwExIfNotFound) {
                        throw;
                    }
                    return DeviceComponentPtr<IDeviceComponent>();
                })
            }
            item = *it;

        } while(false);
    }

    if(item.compId != OB_DEV_COMPONENT_UNKNOWN) {
        if(item.lockRequired) {
            DeviceComponentLock resLock = tryLockResource();
            return DeviceComponentPtr<IDeviceComponent>(item.component, std::move(resLock));
        }
        return DeviceComponentPtr<IDeviceComponent>(item.component);
    }

    if(throwExIfNotFound) {
        std::ostringstream oss;

        oss << compId << " not found!";
        THROW_ITEM_NOT_FOUND_EXCEPTION(oss.str());
    }
    return DeviceComponentPtr<IDeviceComponent>();
}

DeviceComponentPtr<IPropertyServer> DeviceBase::getPropertyServer() {
    return getComponentT<IPropertyServer>(OB_DEV_COMPONENT_PROPERTY_SERVER, true);
}

void DeviceBase::registerSensorPortInfo(OBSensorType type, std::shared_ptr<const SourcePortInfo> sourcePortInfo) {
    sensorPortInfos_[type] = sourcePortInfo;
}

void DeviceBase::deregisterSensor(OBSensorType type) {
    sensorPortInfos_.erase(type);
    auto componentId = SensorTypeToComponentIdMap.at(type);
    deregisterComponent(componentId);
}

const std::shared_ptr<const SourcePortInfo> &DeviceBase::getSensorPortInfo(OBSensorType type) const {
    auto it = sensorPortInfos_.find(type);
    if(it != sensorPortInfos_.end()) {
        return it->second;
    }
    THROW_ITEM_NOT_FOUND_EXCEPTION(utils::string::to_string() << "Sensor type " << type << " not found!");
}

bool DeviceBase::isSensorExists(OBSensorType type) const {
    auto it = sensorPortInfos_.find(type);
    if(it != sensorPortInfos_.end()) {
        return true;
    }
    return false;
}

bool DeviceBase::isSensorCreated(OBSensorType type) const {
    auto compId = SensorTypeToComponentIdMap.at(type);
    return isComponentCreated(compId);
}

DeviceComponentPtr<ISensor> DeviceBase::getSensor(OBSensorType type) {
    if(type == OB_SENSOR_IR && !isSensorExists(OB_SENSOR_IR) && isSensorExists(OB_SENSOR_IR_LEFT)) {
        type = OB_SENSOR_IR_LEFT;
        LOG_WARN("For stereo camera, dose not support IR sensor, use IR left instead here.");
    }
    auto compId = SensorTypeToComponentIdMap.at(type);
    return getComponentT<ISensor>(compId, true);
}

std::vector<OBSensorType> DeviceBase::getSensorTypeList() const {
    std::vector<OBSensorType> sensorTypeList;
    for(auto &item: sensorPortInfos_) {
        sensorTypeList.push_back(item.first);
    }
    return sensorTypeList;
}

bool DeviceBase::hasAnySensorStreamActivated() {
    for(auto &item: sensorPortInfos_) {
        if(isSensorCreated(item.first)) {
            TRY_EXECUTE({
                auto sensor = getSensor(item.first);
                if(sensor && sensor->isStreamActivated()) {
                    return true;
                }
            })
        }
    }
    return false;
}

bool DeviceBase::hasAnyVideoSensorStreamActivated() {
    for(auto &item: sensorPortInfos_) {
        auto sensorType = item.first;
        if(!ob_is_video_sensor_type(sensorType)) {
            continue;
        }
        if(isSensorCreated(sensorType)) {
            TRY_EXECUTE({
                auto sensor = getSensor(sensorType);
                if(sensor && sensor->isStreamActivated()) {
                    return true;
                }
            });
        }
    }
    return false;
}

std::vector<std::shared_ptr<IFilter>> DeviceBase::createRecommendedPostProcessingFilters(OBSensorType type) {
    auto it = recommendedPostFilters_.find(type);
    if(it != recommendedPostFilters_.end()) {
        return it->second;
    }

    // The recommended list per device family is the single source of truth, resolved by vid/pid.
    // Live devices and the playback device share it through this same factory.
    std::vector<std::shared_ptr<IFilter>> filters;
    auto                                  strategy = RecommendedPostFilterStrategyFactory::create(deviceInfo_->vid_, deviceInfo_->pid_);
    if(strategy) {
        filters = strategy->createFilters(this, type);
    }
    else if(type == OB_SENSOR_DEPTH) {
        // Fallback for devices without a dedicated recommended list: a bare threshold filter.
        auto filterFactory = FilterFactory::getInstance();
        if(filterFactory->isFilterCreatorExists("ThresholdFilter")) {
            auto ThresholdFilter = filterFactory->createFilter("ThresholdFilter");
            filters.push_back(ThresholdFilter);
        }
    }
    recommendedPostFilters_[type] = filters;
    return filters;
}

std::shared_ptr<IFilter> DeviceBase::getSensorFrameFilter(const std::string &name, OBSensorType type, bool throwIfNotFound) {
    auto filterIter =
        std::find_if(sensorFrameFilters_.begin(), sensorFrameFilters_.end(), [name, type](const std::pair<OBSensorType, std::shared_ptr<IFilter>> &pair) {
            if(type == OB_SENSOR_ACCEL || type == OB_SENSOR_GYRO) {
                return (pair.first == OB_SENSOR_ACCEL || pair.first == OB_SENSOR_GYRO) && (pair.second->getName() == name);
            }
            else {
                return (pair.first == type) && (pair.second->getName() == name);
            }
        });

    if(filterIter != sensorFrameFilters_.end()) {
        return filterIter->second;
    }

    auto filterFactory = FilterFactory::getInstance();
    TRY_EXECUTE({
        auto filter               = filterFactory->createFilter(name);
        sensorFrameFilters_[type] = filter;
        return filter;
    });

    if(throwIfNotFound) {
        THROW_ITEM_NOT_FOUND_EXCEPTION(utils::string::to_string() << "Filter " << name << " not found!");
    }

    return nullptr;
}

int DeviceBase::getFirmwareVersionInt() {
    int    dotCount     = 0;
    char   buf[16]      = { 0 };
    size_t bufIndex     = 0;
    int    calFwVersion = 0;
    for(size_t i = 0; i < deviceInfo_->fwVersion_.size(); i++) {
        const char c = deviceInfo_->fwVersion_[i];
        if(isdigit(c) && bufIndex < sizeof(buf)) {
            buf[bufIndex] = c;
            bufIndex++;
        }
        if('.' == c) {
            buf[sizeof(buf) - 1] = '\0';
            if(strlen(buf) > 0) {
                int value = atoi(buf);
                // The version number has only two digits
                if(value >= 100) {
                    LOG_ERROR("bad fwVersion: {}", deviceInfo_->fwVersion_);
                    return false;
                }

                if(dotCount == 0) {  // Major version number
                    calFwVersion += 10000 * value;
                }
                else if(dotCount == 1) {  // minor version number
                    calFwVersion += 100 * value;
                }
                else if(dotCount == 2) {  // Test version number
                    calFwVersion += value;
                }
                else {
                    LOG_ERROR("bad fwVersion: {}", deviceInfo_->fwVersion_);
                    return false;
                }

                dotCount++;
                bufIndex = 0;
                memset(buf, 0, sizeof(buf));
            }
        }
    }
    buf[sizeof(buf) - 1] = '\0';
    if(strlen(buf) > 0 && strlen(buf) <= 2 && dotCount == 2) {
        int value = atoi(buf);
        calFwVersion += value;
    }
    // If the version number cannot be determined, then fix logic is given priority
    if(calFwVersion == 0 || dotCount < 2) {
        LOG_ERROR("bad fwVersion: {}, parse digital version failed", deviceInfo_->fwVersion_);
        return 0;
    }
    return calFwVersion;
}

std::shared_ptr<ISourcePort> DeviceBase::getSourcePort(std::shared_ptr<const SourcePortInfo> sourcePortInfo) const {
    {
        std::lock_guard<std::mutex> lock(sourcePortsMutex_);
        if(sourcePortsClosing_) {
            THROW_DEVICE_UNAVAILABLE_EXCEPTION("Device is deactivating; no new source ports can be created");
        }
    }

    auto                         platform = Platform::getInstance();
    std::shared_ptr<ISourcePort> port;
#if defined(__linux__) || defined(__ANDROID__)
    if(sourcePortInfo->portType == SOURCE_PORT_USB_UVC) {
        auto        envConfig = EnvConfig::getInstance();
        std::string key       = std::string("Device.") + utils::string::removeSpace(deviceInfo_->name_) + std::string(".LinuxUVCDefaultBackend");
        auto        backend   = OB_UVC_BACKEND_TYPE_AUTO;
        std::string backendStr;
        if(envConfig->getStringValue(key, backendStr)) {
            if(backendStr == "Auto") {
                backend = OB_UVC_BACKEND_TYPE_AUTO;
            }
            else if(backendStr == "LibUVC") {
                backend = OB_UVC_BACKEND_TYPE_LIBUVC;
            }
            else if(backendStr == "V4L2") {
                backend = OB_UVC_BACKEND_TYPE_V4L2;
            }
        }
        port = platform->getUvcSourcePort(sourcePortInfo, backend);
    }
    else
#endif
    {
        port = platform->getSourcePort(sourcePortInfo);
    }

    bool rejectPort = false;
    {
        std::lock_guard<std::mutex> lock(sourcePortsMutex_);
        if(sourcePortsClosing_) {
            rejectPort = true;
        }
        else {
            auto it = createdSourcePorts_.begin();
            while(it != createdSourcePorts_.end()) {
                auto existingPort = it->lock();
                if(!existingPort) {
                    it = createdSourcePorts_.erase(it);
                }
                else {
                    if(existingPort == port) {
                        return port;
                    }
                    ++it;
                }
            }
            createdSourcePorts_.push_back(port);
        }
    }

    if(rejectPort) {
        TRY_EXECUTE(port->markDisconnected());
        THROW_DEVICE_UNAVAILABLE_EXCEPTION("Device started deactivating while the source port was being created");
    }
    return port;
}

OBDeviceAccessMode DeviceBase::normalizeMode(OBDeviceAccessMode mode) {
    if(mode == OB_DEVICE_DEFAULT_ACCESS) {
        LOG_DEBUG("Convert access mode from default access to control access");
        return OB_DEVICE_CONTROL_ACCESS;
    }
    return mode;
}

bool DeviceBase::hasWriteAccess() const {
    if(!hasAccessControl_) {
        // Allowed when the device does not support access control
        return true;
    }

    if(accessMode_ == OB_DEVICE_ACCESS_DENIED || accessMode_ == OB_DEVICE_MONITOR_ACCESS) {
        return false;
    }
    return true;
}

void DeviceBase::updateFirmware(const std::vector<uint8_t> &firmware, DeviceFwUpdateCallback updateCallback, bool async) {
    if(!hasWriteAccess()) {
        std::ostringstream oss;
        oss << "The current access mode is " << accessMode_ << " and does not allow write operations";
        THROW_ACCESS_DENIED_EXCEPTION(oss.str());
    }

    if(hasAnySensorStreamActivated()) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Device is streaming, please stop all sensors before updating firmware!");
    }

    auto updater = getComponentT<FirmwareUpdater>(OB_DEV_COMPONENT_FIRMWARE_UPDATER, true);
    updater->updateFirmwareFromRawDataExt(firmware.data(), static_cast<uint32_t>(firmware.size()), updateCallback, async);
}

void DeviceBase::setFirmwareUpdateState(bool isUpdating) {
    isFirmwareUpdating_.store(isUpdating);
}

bool DeviceBase::isFirmwareUpdating() const {
    return isFirmwareUpdating_.load();
}

void DeviceBase::updateOptionalDepthPresets(const char filePathList[][OB_PATH_MAX], uint8_t pathCount, DeviceFwUpdateCallback updateCallback) {
    if(!hasWriteAccess()) {
        std::ostringstream oss;
        oss << "The current access mode is " << accessMode_ << " and does not allow write operations";
        THROW_ACCESS_DENIED_EXCEPTION(oss.str());
    }

    if(hasAnySensorStreamActivated()) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Device is streaming, please stop all sensors before updating preset!");
    }

    auto updater = getComponentT<FirmwareUpdater>(OB_DEV_COMPONENT_FIRMWARE_UPDATER, true);
    bool success = false;
    updater->updateOptionalDepthPresetsExt(filePathList, pathCount, [updateCallback, &success](OBFwUpdateState state, const char *message, uint8_t percent) {
        updateCallback(state, message, percent);
        if(state == STAT_DONE_WITH_DUPLICATES || state == STAT_DONE) {
            // success
            success = true;
        }
    });

    if(success) {
        refreshAfterOptionalDepthPresetsUpdate();
    }
}

void DeviceBase::updateOptionalDepthPresets(const OBDataView *dataList, uint8_t count, DeviceFwUpdateCallback updateCallback) {
    if(!hasWriteAccess()) {
        std::ostringstream oss;
        oss << "The current access mode is " << accessMode_ << " and does not allow write operations";
        THROW_ACCESS_DENIED_EXCEPTION(oss.str());
    }

    if(hasAnySensorStreamActivated()) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION("Device is streaming, please stop all sensors before updating preset!");
    }

    auto updater = getComponentT<FirmwareUpdater>(OB_DEV_COMPONENT_FIRMWARE_UPDATER, true);
    bool success = false;
    updater->updateOptionalDepthPresetsFromDataExt(dataList, count, [updateCallback, &success](OBFwUpdateState state, const char *message, uint8_t percent) {
        updateCallback(state, message, percent);
        if(state == STAT_DONE_WITH_DUPLICATES || state == STAT_DONE) {
            // success
            success = true;
        }
    });

    if(success) {
        refreshAfterOptionalDepthPresetsUpdate();
    }
}

void DeviceBase::refreshAfterOptionalDepthPresetsUpdate() {
    // refresh extension info, device error state and preset list
    fetchExtensionInfo();
    // device error state
    fetchDeviceErrorState();
    // update preset list
    auto presetMgr = getComponentT<libobsensor::IPresetManager>(libobsensor::OB_DEV_COMPONENT_PRESET_MANAGER, false);
    if(presetMgr) {
        presetMgr->fetchPreset();
    }
    // update depth post filter params
    auto depthPostrFilterParamsManager = getComponentT<libobsensor::DepthPostFilterParamsManager>(OB_DEV_COMPONENT_DEPTH_POST_FILTER_PARAMS_MANAGER, false);
    if(depthPostrFilterParamsManager) {
        TRY_EXECUTE({
            depthPostrFilterParamsManager->fetchParamFromDevice();
            updateDepthPostProcessingFilterList();
        });
    }
}

std::map<std::string, std::string> DeviceBase::parseExtensionInfo(std::string extensionInfo) {
    Json::Value                        root;
    Json::Reader                       reader;
    std::map<std::string, std::string> dataMap;
    bool                               parseResult = reader.parse(extensionInfo, root);
    if(!parseResult) {
        LOG_ERROR("parse extensioninfo failed");
    }
    else {
        Json::Value extensionInfos = root["ExtensionInfo"];
        for(auto const &key: extensionInfos.getMemberNames()) {
            dataMap[key] = extensionInfos[key].asString();
            LOG_INFO("key: {},value:{}", key, extensionInfos[key].asString());
        }
    }
    return dataMap;
}

void DeviceBase::activateDeviceAccessor() {
    // Activate filter accessor
    auto sensorTypeList = getSensorTypeList();
    for(const auto &sensorType: sensorTypeList) {
        switch(sensorType) {
        case OB_SENSOR_DEPTH:
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_DEPTH_FRAME_PROCESSOR, false);
            break;
        case OB_SENSOR_COLOR:
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_COLOR_FRAME_PROCESSOR, false);
            break;
        case OB_SENSOR_COLOR_LEFT:
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_LEFT_COLOR_FRAME_PROCESSOR, false);
            break;
        case OB_SENSOR_COLOR_RIGHT:
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_RIGHT_COLOR_FRAME_PROCESSOR, false);
            break;
        case OB_SENSOR_IR:
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_IR_FRAME_PROCESSOR, false);
            break;
        case OB_SENSOR_IR_LEFT:
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_LEFT_IR_FRAME_PROCESSOR, false);
            break;
        case OB_SENSOR_IR_RIGHT:
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_RIGHT_IR_FRAME_PROCESSOR, false);
            break;
        case OB_SENSOR_CONFIDENCE:
            getComponentT<FrameProcessor>(OB_DEV_COMPONENT_CONFIDENCE_FRAME_PROCESSOR, false);
            break;
        default:
            break;
        }
    }
}

void DeviceBase::loadDefaultPostProcessingConfig() {
    // To be overridden by derived device implementations
}

void DeviceBase::checkAndStartHeartbeat() {
    auto        envConfig = EnvConfig::getInstance();
    std::string key       = std::string("Device.") + utils::string::removeSpace(deviceInfo_->name_) + std::string(".DefaultHeartBeat");
    int         value     = 0;

    // read config
    envConfig->getIntValue(key, value);
    if(value != 0) {
        auto devMonitor = getComponentT<IDeviceMonitor>(OB_DEV_COMPONENT_DEVICE_MONITOR, false);
        if(devMonitor) {
            devMonitor->enableHeartbeat();
        }
    }
}

void DeviceBase::updateDepthPostProcessingFilterList() {}

void DeviceBase::registerRebootCallback(DeviceRebootCallback callback) {
    if(callback) {
        rebootCallback_ = std::make_shared<DeviceRebootCallback>(std::move(callback));
    }
    else {
        rebootCallback_.reset();
    }
}

}  // namespace libobsensor
