// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "FrameProcessor.hpp"
#include "context/DynamicLibraryManager.hpp"
#include <IFrame.hpp>
#include "environment/EnvConfig.hpp"
#include "frame/FrameFactory.hpp"
#include "utils/Utils.hpp"
#include "logger/LoggerInterval.hpp"
#include "property/InternalProperty.hpp"
#include "common/DevicePids.hpp"

namespace libobsensor {
FrameProcessorFactory::FrameProcessorFactory(IDevice *owner) : DeviceComponentBase(owner) {
    try {
        dylib_ = DynamicLibraryManager::getInstance()->getLibrary("ob_frame_processor");
        if(!dylib_) {
            dylib_ = DynamicLibraryManager::getInstance()->loadLibrary(EnvConfig::getExtensionsDirectory() + "/frameprocessor/", "ob_frame_processor");
        }

        auto dylib = dylib_;
        context_   = std::shared_ptr<FrameProcessorContext>(new FrameProcessorContext(), [dylib](FrameProcessorContext *context) {
            if(context->destroy_context) {
                ob_error *error = nullptr;
                context->destroy_context(context->context, &error);
                delete error;
            }
            delete context;
        });

        if(dylib_) {
            context_->create_context = dylib_->get_function<ob_frame_processor_context *(ob_device *, ob_error **)>("ob_create_frame_processor_context");
            context_->create_processor =
                dylib_->get_function<ob_frame_processor *(ob_frame_processor_context *, ob_sensor_type type, ob_error **)>("ob_create_frame_processor");
            context_->get_config_schema = dylib_->get_function<const char *(ob_frame_processor *, ob_error **)>("ob_frame_processor_get_config_schema");
            context_->update_config = dylib_->get_function<void(ob_frame_processor *, size_t, const char **, ob_error **)>("ob_frame_processor_update_config");
            context_->process_frame = dylib_->get_function<ob_frame *(ob_frame_processor *, ob_frame *, ob_error **)>("ob_frame_processor_process_frame");
            context_->destroy_processor       = dylib_->get_function<void(ob_frame_processor *, ob_error **)>("ob_destroy_frame_processor");
            context_->destroy_context         = dylib_->get_function<void(ob_frame_processor_context *, ob_error **)>("ob_destroy_frame_processor_context");
            context_->set_hardware_d2c_params = dylib->get_function<void(ob_frame_processor *, ob_camera_intrinsic, uint8_t, float, int16_t, int16_t, int16_t,
                                                                         int16_t, bool, bool, ob_error **error)>("ob_frame_processor_set_hardware_d2c_params");
            TRY_EXECUTE(context_->set_pre_process_param =
                            dylib->get_function<void(ob_frame_processor *, ob_d2c_pre_process_param, ob_error **)>("ob_frame_processor_set_pre_process_param"));
            if(!context_->set_pre_process_param) {
                LOG_WARN("ob_frame_processor_set_pre_process_param not found in dylib, pre-process param setting is not supported by this plugin version");
            }
            TRY_EXECUTE(context_->process_frame_with_stages =
                            dylib->get_function<ob_frame *(ob_frame_processor *, ob_frame *, pfunc_ob_frame_processor_stage_callback, void *, ob_error **)>(
                                "ob_frame_processor_process_frame_with_stages"));
        }
        if(context_->create_context && !context_->context) {
            auto cDevice      = new ob_device;
            cDevice->device   = owner->shared_from_this();
            ob_error *error   = nullptr;
            context_->context = context_->create_context(cDevice, &error);
            if(error) {
                delete cDevice;
                THROW_STANDARD_EXCEPTION("create frame processor context failed");
            }

            if(cDevice) {
                delete cDevice;
                cDevice = nullptr;
            }
        }
    }
    catch(const std::exception &e) {
        LOG_WARN("Failed to load frame processor library: {}", e.what());
        THROW_STANDARD_EXCEPTION(e.what());
    }
}

FrameProcessorFactory::~FrameProcessorFactory() noexcept {}

std::shared_ptr<FrameProcessor> FrameProcessorFactory::createFrameProcessor(OBSensorType sensorType) {
    if(context_ && (!context_->context || context_->create_processor == nullptr)) {
        return nullptr;
    }

    auto iter = frameProcessors_.find(sensorType);
    if(iter != frameProcessors_.end()) {
        return iter->second;
    }

    auto                            owner = getOwner();
    std::shared_ptr<FrameProcessor> processor;
    TRY_EXECUTE({
        switch(sensorType) {
        case OB_SENSOR_DEPTH: {
            processor = std::make_shared<DepthFrameProcessor>(owner, context_);
        } break;
        case OB_SENSOR_COLOR: {
            processor = std::make_shared<ColorFrameProcessor>(owner, context_);
        } break;
        case OB_SENSOR_COLOR_LEFT: {
            processor = std::make_shared<ColorLeftFrameProcessor>(owner, context_);
        } break;
        case OB_SENSOR_COLOR_RIGHT: {
            processor = std::make_shared<ColorRightFrameProcessor>(owner, context_);
        } break;
        case OB_SENSOR_IR:
        case OB_SENSOR_IR_LEFT: {
            processor = std::make_shared<IRFrameProcessor>(owner, context_, sensorType);
        } break;
        case OB_SENSOR_IR_RIGHT: {
            processor = std::make_shared<IRRightFrameProcessor>(owner, context_);
        } break;
        case OB_SENSOR_CONFIDENCE: {
            processor = std::make_shared<ConfidenceFrameProcessor>(owner, context_);
        } break;
        default: {
            THROW_INVALID_PARAM_EXCEPTION("unsupported sensor type");
        }
        }
    })
    frameProcessors_.insert({ sensorType, processor });
    return processor;
}

FrameProcessor::FrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context, OBSensorType sensorType)
    : FilterExtension("FrameProcessor"), DeviceComponentBase(owner), context_(context), privateProcessor_(nullptr), sensorType_(sensorType) {
    if(context_->context && context_->create_processor) {
        ob_error *error   = nullptr;
        privateProcessor_ = context_->create_processor(context_->context, sensorType, &error);
        if(error) {
            auto msg = std::string(error->message);
            delete error;
            THROW_STANDARD_EXCEPTION(msg);
        }
    }

    if(context_->context && context_->get_config_schema) {
        ob_error   *error  = nullptr;
        const char *schema = context_->get_config_schema(privateProcessor_, &error);
        if(error) {
            delete error;
        }
        if(schema) {
            configSchema_ = std::string(schema);
        }
    }
}

FrameProcessor::~FrameProcessor() noexcept {
    if(context_->destroy_processor) {
        ob_error *error = nullptr;
        context_->destroy_processor(privateProcessor_, &error);
        if(error) {
            delete error;
        }
    }
}

std::shared_ptr<Frame> FrameProcessor::process(std::shared_ptr<const Frame> frame) {
    std::shared_ptr<Frame> resultFrame;
    auto                   stageCallback = stageCallback_.load();

    if(!context_->process_frame || !privateProcessor_) {
        resultFrame = FrameFactory::createFrameFromOtherFrame(frame, true);
    }
    else {
        checkAndUpdateConfig();

        ob_frame *c_frame = new ob_frame();
        ob_error *error   = nullptr;
        c_frame->frame    = std::const_pointer_cast<Frame>(frame);

        auto rst_frame = stageCallback
                             ? context_->process_frame_with_stages(privateProcessor_, c_frame, &FrameProcessor::onStageCallback, stageCallback.get(), &error)
                             : context_->process_frame(privateProcessor_, c_frame, &error);
        if(rst_frame) {
            resultFrame = rst_frame->frame;
            delete rst_frame;
        }
        delete c_frame;

        if(error) {
            if(stageCallback) {
                LOG_WARN_INTVL("Frame processing failed: {}", error->message);
            }
            delete error;
            resultFrame = stageCallback ? nullptr : FrameFactory::createFrameFromOtherFrame(frame, true);
        }
    }

    if(!resultFrame) {
        return nullptr;
    }

    return resultFrame;
}

void FrameProcessor::setStageCallback(StageCallback callback) {
    if(!context_->process_frame_with_stages || !privateProcessor_) {
        THROW_UNSUPPORTED_OPERATION_EXCEPTION("The frame processor library does not support the required OpenNI processing stages");
    }
    stageCallback_.store(std::make_shared<StageCallback>(std::move(callback)));
}

void FrameProcessor::clearStageCallback() {
    stageCallback_.store(nullptr);
}

bool FrameProcessor::onStageCallback(ob_frame *frame, FrameProcessorStage stage, bool hardwareD2CApplied, void *userData) {
    try {
        return (*static_cast<StageCallback *>(userData))(frame->frame, stage, hardwareD2CApplied);
    }
    catch(const std::exception &e) {
        LOG_WARN_INTVL_THREAD("Frame processing stage failed: {}", e.what());
    }
    catch(...) {
        LOG_WARN_INTVL_THREAD("Frame processing stage failed with an unknown error");
    }
    return false;
}

const std::string &FrameProcessor::getConfigSchema() const {
    return configSchema_;
}

void FrameProcessor::updateConfig(std::vector<std::string> &params) {
    ob_error                 *error = nullptr;
    std::vector<const char *> c_params;
    for(auto &p: params) {
        c_params.push_back(p.c_str());
    }
    context_->update_config(privateProcessor_, params.size(), c_params.data(), &error);
    if(error) {
        delete error;
        auto depthProcessor = dynamic_cast<DepthFrameProcessor *>(this);
        if(depthProcessor && depthProcessor->usesOpenNIHardwareD2C()) {
            THROW_INVALID_PARAM_EXCEPTION("Failed to apply the OpenNI Depth FrameProcessor configuration");
        }
    }
}

void FrameProcessor::setConfigData(void *data, uint32_t size) {
    utils::unusedVar(data);
    utils::unusedVar(size);
}

void FrameProcessor::getPropertyRange(const std::string &configName, OBPropertyRange *range) {
    double                   value = getConfigValue(configName);
    OBFilterConfigSchemaItem item  = getConfigSchemaItem(configName);

    if(item.type == OB_FILTER_CONFIG_VALUE_TYPE_FLOAT) {
        range->cur.floatValue  = static_cast<float>(value);
        range->def.floatValue  = static_cast<float>(item.def);
        range->max.floatValue  = static_cast<float>(item.max);
        range->min.floatValue  = static_cast<float>(item.min);
        range->step.floatValue = static_cast<float>(item.step);
    }
    else {
        range->cur.intValue  = static_cast<int32_t>(value);
        range->def.intValue  = static_cast<int32_t>(item.def);
        range->max.intValue  = static_cast<int32_t>(item.max);
        range->min.intValue  = static_cast<int32_t>(item.min);
        range->step.intValue = static_cast<int32_t>(item.step);
    }
}

// Depth frame processor
DepthFrameProcessor::DepthFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context) : FrameProcessor(owner, context, OB_SENSOR_DEPTH) {}

DepthFrameProcessor::~DepthFrameProcessor() noexcept {}

void DepthFrameProcessor::setHardwareD2CProcessParams(std::shared_ptr<const VideoStreamProfile> colorVideoStreamProfile,
                                                      std::shared_ptr<const VideoStreamProfile> depthVideoStreamProfile,
                                                      std::vector<OBCameraParam> calibrationCameraParams, std::vector<OBD2CProfile> d2cProfiles,
                                                      bool matchTargetResolution) {
    const bool openNI = usesOpenNIHardwareD2C();
    if(openNI) {
        openNIHardwareD2CParamsReady_ = false;
        if(!context_->set_hardware_d2c_params || !context_->process_frame_with_stages || !privateProcessor_) {
            THROW_UNSUPPORTED_OPERATION_EXCEPTION("The FrameProcessor plugin does not support OpenNI hardware D2C");
        }
    }
    uint32_t colorWidth  = colorVideoStreamProfile->getWidth();
    uint32_t colorHeight = colorVideoStreamProfile->getHeight();
    uint32_t depthWidth  = depthVideoStreamProfile->getWidth();
    uint32_t depthHeight = depthVideoStreamProfile->getHeight();

    OBCameraParam currentCameraParam = {};
    OBD2CProfile  d2cProfile         = {};
    for(const auto &profile: d2cProfiles) {
        if(profile.colorWidth == colorWidth && profile.colorHeight == colorHeight && profile.depthWidth == depthWidth && profile.depthHeight == depthHeight
           && (profile.alignType & ALIGN_D2C_HW)) {
            d2cProfile = profile;
            break;
        }
    }

    bool valid = d2cProfile.colorWidth != 0 && d2cProfile.colorHeight != 0 && d2cProfile.depthWidth != 0 && d2cProfile.depthHeight != 0;
    if(!valid || static_cast<size_t>(d2cProfile.paramIndex) + 1 > calibrationCameraParams.size()) {
        THROW_INVALID_PARAM_EXCEPTION("Current stream profile is not support hardware d2c process");
    }
    if(openNI && (!std::isfinite(d2cProfile.postProcessParam.depthScale) || d2cProfile.postProcessParam.depthScale <= 0)) {
        THROW_INVALID_PARAM_EXCEPTION("Invalid OpenNI hardware D2C depth scale");
    }

    currentCameraParam                = calibrationCameraParams.at(d2cProfile.paramIndex);
    currentD2CProfile_                = d2cProfile;
    matchHardwareD2CTargetResolution_ = matchTargetResolution;
    if(context_->set_hardware_d2c_params) {
        // get module mirror status
        bool moduleMirrorStatus = false;
        auto owner              = getOwner();
        auto propertyServer     = owner->getPropertyServer();
        auto isSupported        = propertyServer->isPropertySupported(OB_PROP_DEPTH_MIRROR_MODULE_STATUS_BOOL, PROP_OP_READ, PROP_ACCESS_INTERNAL);
        if(isSupported) {
            moduleMirrorStatus = propertyServer->getPropertyValueT<bool>(OB_PROP_DEPTH_MIRROR_MODULE_STATUS_BOOL);
        }

        // get target intrinsic
        auto targetIntrinsic = colorVideoStreamProfile->getIntrinsic();

        ob_error *error = nullptr;
        context_->set_hardware_d2c_params(privateProcessor_, targetIntrinsic, d2cProfile.paramIndex, d2cProfile.postProcessParam.depthScale,
                                          d2cProfile.postProcessParam.alignLeft, d2cProfile.postProcessParam.alignTop, d2cProfile.postProcessParam.alignRight,
                                          d2cProfile.postProcessParam.alignBottom, matchTargetResolution, moduleMirrorStatus, &error);
        if(error) {
            LOG_ERROR("set hardware d2c params failed");
            delete error;
            if(openNI) {
                THROW_INVALID_PARAM_EXCEPTION("Failed to configure OpenNI hardware D2C for the selected Depth and Color profiles");
            }
        }
    }
    openNIHardwareD2CParamsReady_ = openNI;
}

void DepthFrameProcessor::enableHardwareD2CProcess(bool enable) {
    auto owner          = getOwner();
    auto propertyServer = owner->getPropertyServer();
    if(usesOpenNIHardwareD2C()) {
        const auto *filterEnable = "HardwareD2CProcessor#255";
        if(!enable) {
            const auto deviceEnabled = isHardwareD2CProcessEnabled();
            if(deviceEnabled) {
                propertyServer->setPropertyValueT(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL, false);
            }
            if(openNIHardwareD2CParamsReady_ || isOpenNIHardwareD2CFilterEnabled()) {
                setConfigValueSync(filterEnable, 0);
            }
            openNIHardwareD2CParamsReady_ = false;
            return;
        }

        if(!openNIHardwareD2CParamsReady_
           || !propertyServer->isPropertySupported(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL, PROP_OP_READ_WRITE, PROP_ACCESS_INTERNAL)) {
            THROW_INVALID_PARAM_EXCEPTION("OpenNI hardware D2C requires a supported Depth and Color profile pair");
        }
        try {
            if(propertyServer->isPropertySupported(OB_PROP_DEPTH_ALIGN_HARDWARE_MODE_INT, PROP_OP_WRITE, PROP_ACCESS_INTERNAL)) {
                propertyServer->setPropertyValueT(OB_PROP_DEPTH_ALIGN_HARDWARE_MODE_INT, currentD2CProfile_.paramIndex);
            }
            propertyServer->setPropertyValueT(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL, true);
            setConfigValueSync(filterEnable, 1);
            if(!isHardwareD2CProcessEnabled() || !isOpenNIHardwareD2CFilterEnabled()) {
                THROW_UNSUPPORTED_OPERATION_EXCEPTION("Failed to enable OpenNI hardware D2C on the device and in the FrameProcessor");
            }
        }
        catch(...) {
            TRY_EXECUTE(propertyServer->setPropertyValueT(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL, false));
            TRY_EXECUTE(setConfigValueSync(filterEnable, 0));
            openNIHardwareD2CParamsReady_ = false;
            throw;
        }
        return;
    }

    bool isSupported = propertyServer->isPropertySupported(OB_PROP_DEPTH_ALIGN_HARDWARE_MODE_INT, PROP_OP_WRITE, PROP_ACCESS_INTERNAL);
    if(isSupported && enable) {
        propertyServer->setPropertyValueT(OB_PROP_DEPTH_ALIGN_HARDWARE_MODE_INT, currentD2CProfile_.paramIndex);
    }

    isSupported = propertyServer->isPropertySupported(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL, PROP_OP_WRITE, PROP_ACCESS_INTERNAL);
    if(isSupported) {
        propertyServer->setPropertyValueT(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL, enable);
        TRY_EXECUTE(setConfigValueSync("HardwareD2CProcessor#255", static_cast<double>(enable)));
    }
}

bool DepthFrameProcessor::isHardwareD2CProcessEnabled() const {
    auto owner          = getOwner();
    auto propertyServer = owner->getPropertyServer();
    bool isSupported    = propertyServer->isPropertySupported(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL, PROP_OP_READ, PROP_ACCESS_INTERNAL);
    if(isSupported) {
        return propertyServer->getPropertyValueT<bool>(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL);
    }
    return false;
}

bool DepthFrameProcessor::usesOpenNIHardwareD2C() const {
    auto owner = getOwner();
    auto info  = owner->getInfo();
    return !owner->isPlaybackDevice() && isOpenNIDWSeries(info->vid_, info->pid_);
}

bool DepthFrameProcessor::isOpenNIHardwareD2CFilterEnabled() {
    const auto *filterEnable = "HardwareD2CProcessor#255";
    return getConfigSchemaItem(filterEnable).name != nullptr && getConfigValue(filterEnable) != 0;
}

bool DepthFrameProcessor::validateOpenNIHardwareD2C(const VideoStreamProfile &depthProfile) {
    const auto deviceEnabled = isHardwareD2CProcessEnabled();
    const auto filterEnabled = isOpenNIHardwareD2CFilterEnabled();
    if(!deviceEnabled && !filterEnabled) {
        return false;
    }
    if(!deviceEnabled || !filterEnabled || !openNIHardwareD2CParamsReady_ || currentD2CProfile_.depthWidth != depthProfile.getWidth()
       || currentD2CProfile_.depthHeight != depthProfile.getHeight()) {
        THROW_WRONG_API_CALL_SEQUENCE_EXCEPTION(
            "OpenNI hardware D2C requires a configured Depth and Color profile pair. Start a Pipeline with hardware D2C or disable the hardware D2C property");
    }
    return true;
}

void DepthFrameProcessor::setPreProcessParam(const OBD2CPreProcessParam &param) {
    if(!context_->set_pre_process_param) {
        LOG_WARN("setPreProcessParam skipped: set_pre_process_param not supported by current plugin");
        return;
    }
    if(!privateProcessor_) {
        LOG_WARN("setPreProcessParam skipped: privateProcessor_ is null");
        return;
    }
    ob_error *error = nullptr;
    context_->set_pre_process_param(privateProcessor_, param, &error);
    if(error) {
        LOG_ERROR("set pre process param failed");
        delete error;
    }
}

void DepthFrameProcessor::setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) {
    std::string configSchemaName = "";
    double      configValue      = 0.0;
    switch(propertyId) {
    case OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL: {
        configSchemaName = "DisparityTransform#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DEPTH_PRECISION_LEVEL_INT: {
        auto level       = static_cast<OBDepthPrecisionLevel>(value.intValue);
        auto depthUnit   = utils::depthPrecisionLevelToUnit(level);
        configSchemaName = "DisparityTransform#2";
        configValue      = static_cast<double>(depthUnit);
    } break;
    case OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT: {
        configSchemaName = "DisparityTransform#2";
        configValue      = static_cast<double>(value.floatValue);
    } break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_BOOL: {
        configSchemaName = "NoiseRemovalFilter#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_SPECKLE_SIZE_INT: {
        configSchemaName = "NoiseRemovalFilter#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_DIFF_INT: {
        configSchemaName = "NoiseRemovalFilter#1";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DEPTH_OUTLIERS_FILTER_BOOL: {
        configSchemaName = "DispOutliersFilter#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DEPTH_OUTLIERS_FILTER_SEARCH_MODE_INT: {
        configSchemaName = "DispOutliersFilter#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DISPARITY_TO_DEPTH_BOOL: {
        configSchemaName = "HardwareD2DCorrectionFilter#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DEPTH_MIRROR_BOOL: {
        configSchemaName = "FrameMirror#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DEPTH_FLIP_BOOL: {
        configSchemaName = "FrameFlip#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_DEPTH_ROTATE_INT: {
        configSchemaName = "FrameRotate#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    default: {
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
    }

    // check config schema supported
    try {
        getConfigValue(configSchemaName);
    }
    catch(...) {
        return;
    }

    setConfigValue(configSchemaName, configValue);
}

void DepthFrameProcessor::getPropertyValue(uint32_t propertyId, OBPropertyValue *value) {
    switch(propertyId) {
    case OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL: {
        auto getValue   = getConfigValue("DisparityTransform#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_DEPTH_PRECISION_LEVEL_INT: {
        auto getValue       = getConfigValue("DisparityTransform#2");
        auto precisionLevel = utils::depthUnitToPrecisionLevel(static_cast<float>(getValue));
        value->intValue     = static_cast<int32_t>(precisionLevel);
    } break;
    case OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT: {
        auto getValue     = getConfigValue("DisparityTransform#2");
        value->floatValue = static_cast<float>(getValue);
    } break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_BOOL: {
        auto getValue   = getConfigValue("NoiseRemovalFilter#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_SPECKLE_SIZE_INT: {
        auto getValue   = getConfigValue("NoiseRemovalFilter#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_DIFF_INT: {
        auto getValue   = getConfigValue("NoiseRemovalFilter#1");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_DEPTH_OUTLIERS_FILTER_BOOL: {
        auto getValue   = getConfigValue("DispOutliersFilter#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_DEPTH_OUTLIERS_FILTER_SEARCH_MODE_INT: {
        auto getValue   = getConfigValue("DispOutliersFilter#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_DEPTH_MIRROR_BOOL: {
        auto getValue   = getConfigValue("FrameMirror#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_DEPTH_FLIP_BOOL: {
        auto getValue   = getConfigValue("FrameFlip#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_DEPTH_ROTATE_INT: {
        auto getValue   = getConfigValue("FrameRotate#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
}

void DepthFrameProcessor::getPropertyRange(uint32_t propertyId, OBPropertyRange *range) {
    if(!range) {
        THROW_INVALID_PARAM_EXCEPTION("Range point is null");
    }

    std::string configName = "";

    switch(propertyId) {
    case OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL:
        configName = "DisparityTransform#255";
        break;
    case OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT:
        configName = "DisparityTransform#2";
        break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_BOOL:
        configName = "NoiseRemovalFilter#255";
        break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_SPECKLE_SIZE_INT:
        configName = "NoiseRemovalFilter#0";
        break;
    case OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_DIFF_INT:
        configName = "NoiseRemovalFilter#1";
        break;
    case OB_PROP_DEPTH_OUTLIERS_FILTER_BOOL:
        configName = "DispOutliersFilter#255";
        break;
    case OB_PROP_DEPTH_OUTLIERS_FILTER_SEARCH_MODE_INT:
        configName = "DispOutliersFilter#0";
        break;
    case OB_PROP_DEPTH_ROTATE_INT:
        configName = "FrameRotate#0";
        break;
    case OB_PROP_DEPTH_FLIP_BOOL:
        configName = "FrameFlip#255";
        break;
    case OB_PROP_DEPTH_MIRROR_BOOL:
        configName = "FrameMirror#255";
        break;
    case OB_PROP_DEPTH_PRECISION_LEVEL_INT:
        OBPropertyValue cur;
        getPropertyValue(OB_PROP_DEPTH_PRECISION_LEVEL_INT, &cur);

        range->cur.intValue  = cur.intValue;
        range->def.intValue  = static_cast<int32_t>(OB_PRECISION_1MM);
        range->max.intValue  = static_cast<int32_t>(OB_PRECISION_1MM);
        range->min.intValue  = static_cast<int32_t>(OB_PRECISION_0MM05);
        range->step.intValue = 1;
        return;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    FrameProcessor::getPropertyRange(configName, range);
}

ColorFrameProcessor::ColorFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context) : FrameProcessor(owner, context, OB_SENSOR_COLOR) {}

void ColorFrameProcessor::setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) {
    std::string configSchemaName = "";
    double      configValue      = 0.0;

    switch(propertyId) {
    case OB_PROP_COLOR_MIRROR_BOOL: {
        configSchemaName = "FrameMirror#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_COLOR_FLIP_BOOL: {
        configSchemaName = "FrameFlip#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_COLOR_ROTATE_INT: {
        configSchemaName = "FrameRotate#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    try {
        getConfigValue(configSchemaName);
    }
    catch(...) {
        return;
    }

    setConfigValue(configSchemaName, configValue);
}

void ColorFrameProcessor::getPropertyValue(uint32_t propertyId, OBPropertyValue *value) {
    switch(propertyId) {
    case OB_PROP_COLOR_MIRROR_BOOL: {
        auto getValue   = getConfigValue("FrameMirror#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_COLOR_FLIP_BOOL: {
        auto getValue   = getConfigValue("FrameFlip#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_COLOR_ROTATE_INT: {
        auto getValue   = getConfigValue("FrameRotate#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
}

void ColorFrameProcessor::getPropertyRange(uint32_t propertyId, OBPropertyRange *range) {
    if(!range) {
        THROW_INVALID_PARAM_EXCEPTION("Range point is null");
    }

    std::string configName = "";
    switch(propertyId) {
    case OB_PROP_COLOR_ROTATE_INT: {
        configName = "FrameRotate#0";
    } break;
    case OB_PROP_COLOR_FLIP_BOOL: {
        configName = "FrameFlip#255";
    } break;
    case OB_PROP_COLOR_MIRROR_BOOL: {
        configName = "FrameMirror#255";
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    FrameProcessor::getPropertyRange(configName, range);
}

ColorLeftFrameProcessor::ColorLeftFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context)
    : FrameProcessor(owner, context, OB_SENSOR_COLOR_LEFT) {}

void ColorLeftFrameProcessor::setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) {
    std::string configSchemaName = "";
    double      configValue      = 0.0;

    switch(propertyId) {
    case OB_PROP_COLOR_LEFT_MIRROR_BOOL: {
        configSchemaName = "FrameMirror#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_COLOR_LEFT_FLIP_BOOL: {
        configSchemaName = "FrameFlip#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_COLOR_LEFT_ROTATE_INT: {
        configSchemaName = "FrameRotate#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    try {
        getConfigValue(configSchemaName);
    }
    catch(...) {
        return;
    }

    setConfigValue(configSchemaName, configValue);
}

void ColorLeftFrameProcessor::getPropertyValue(uint32_t propertyId, OBPropertyValue *value) {
    switch(propertyId) {
    case OB_PROP_COLOR_LEFT_MIRROR_BOOL: {
        auto getValue   = getConfigValue("FrameMirror#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_COLOR_LEFT_FLIP_BOOL: {
        auto getValue   = getConfigValue("FrameFlip#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_COLOR_LEFT_ROTATE_INT: {
        auto getValue   = getConfigValue("FrameRotate#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
}

void ColorLeftFrameProcessor::getPropertyRange(uint32_t propertyId, OBPropertyRange *range) {
    if(!range) {
        THROW_INVALID_PARAM_EXCEPTION("Range point is null");
    }

    std::string configName = "";
    switch(propertyId) {
    case OB_PROP_COLOR_LEFT_ROTATE_INT: {
        configName = "FrameRotate#0";
    } break;
    case OB_PROP_COLOR_LEFT_FLIP_BOOL: {
        configName = "FrameFlip#255";
    } break;
    case OB_PROP_COLOR_LEFT_MIRROR_BOOL: {
        configName = "FrameMirror#255";
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    FrameProcessor::getPropertyRange(configName, range);
}

ColorRightFrameProcessor::ColorRightFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context)
    : FrameProcessor(owner, context, OB_SENSOR_COLOR_RIGHT) {}

void ColorRightFrameProcessor::setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) {
    std::string configSchemaName = "";
    double      configValue      = 0.0;

    switch(propertyId) {
    case OB_PROP_COLOR_RIGHT_MIRROR_BOOL: {
        configSchemaName = "FrameMirror#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_COLOR_RIGHT_FLIP_BOOL: {
        configSchemaName = "FrameFlip#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_COLOR_RIGHT_ROTATE_INT: {
        configSchemaName = "FrameRotate#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    try {
        getConfigValue(configSchemaName);
    }
    catch(...) {
        return;
    }

    setConfigValue(configSchemaName, configValue);
}

void ColorRightFrameProcessor::getPropertyValue(uint32_t propertyId, OBPropertyValue *value) {
    switch(propertyId) {
    case OB_PROP_COLOR_RIGHT_MIRROR_BOOL: {
        auto getValue   = getConfigValue("FrameMirror#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_COLOR_RIGHT_FLIP_BOOL: {
        auto getValue   = getConfigValue("FrameFlip#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_COLOR_RIGHT_ROTATE_INT: {
        auto getValue   = getConfigValue("FrameRotate#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
}

void ColorRightFrameProcessor::getPropertyRange(uint32_t propertyId, OBPropertyRange *range) {
    if(!range) {
        THROW_INVALID_PARAM_EXCEPTION("Range point is null");
    }

    std::string configName = "";
    switch(propertyId) {
    case OB_PROP_COLOR_RIGHT_ROTATE_INT: {
        configName = "FrameRotate#0";
    } break;
    case OB_PROP_COLOR_RIGHT_FLIP_BOOL: {
        configName = "FrameFlip#255";
    } break;
    case OB_PROP_COLOR_RIGHT_MIRROR_BOOL: {
        configName = "FrameMirror#255";
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    FrameProcessor::getPropertyRange(configName, range);
}

IRFrameProcessor::IRFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context, OBSensorType sensorType)
    : FrameProcessor(owner, context, sensorType) {}

void IRFrameProcessor::setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) {
    std::string configSchemaName = "";
    double      configValue      = 0.0;

    switch(propertyId) {
    case OB_PROP_IR_MIRROR_BOOL: {
        configSchemaName = "FrameMirror#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_IR_FLIP_BOOL: {
        configSchemaName = "FrameFlip#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_IR_ROTATE_INT: {
        configSchemaName = "FrameRotate#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    default: {
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
    }

    try {
        getConfigValue(configSchemaName);
    }
    catch(...) {
        return;
    }

    setConfigValue(configSchemaName, configValue);
}

void IRFrameProcessor::getPropertyValue(uint32_t propertyId, OBPropertyValue *value) {
    switch(propertyId) {
    case OB_PROP_IR_MIRROR_BOOL: {
        auto getValue   = getConfigValue("FrameMirror#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_IR_FLIP_BOOL: {
        auto getValue   = getConfigValue("FrameFlip#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_IR_ROTATE_INT: {
        auto getValue   = getConfigValue("FrameRotate#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
}

void IRFrameProcessor::getPropertyRange(uint32_t propertyId, OBPropertyRange *range) {
    if(!range) {
        THROW_INVALID_PARAM_EXCEPTION("Range point is null");
    }

    std::string configName = "";
    switch(propertyId) {
    case OB_PROP_IR_ROTATE_INT: {
        configName = "FrameRotate#0";
    } break;
    case OB_PROP_IR_FLIP_BOOL: {
        configName = "FrameFlip#255";
    } break;
    case OB_PROP_IR_MIRROR_BOOL: {
        configName = "FrameMirror#255";
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    FrameProcessor::getPropertyRange(configName, range);
}

IRRightFrameProcessor::IRRightFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context)
    : FrameProcessor(owner, context, OB_SENSOR_IR_RIGHT) {}

void IRRightFrameProcessor::setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) {
    std::string configSchemaName = "";
    double      configValue      = 0.0;

    switch(propertyId) {
    case OB_PROP_IR_RIGHT_MIRROR_BOOL: {
        configSchemaName = "FrameMirror#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_IR_RIGHT_FLIP_BOOL: {
        configSchemaName = "FrameFlip#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_IR_RIGHT_ROTATE_INT: {
        configSchemaName = "FrameRotate#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    default: {
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
    }

    try {
        getConfigValue(configSchemaName);
    }
    catch(...) {
        return;
    }

    setConfigValue(configSchemaName, configValue);
}

void IRRightFrameProcessor::getPropertyValue(uint32_t propertyId, OBPropertyValue *value) {
    switch(propertyId) {
    case OB_PROP_IR_RIGHT_MIRROR_BOOL: {
        auto getValue   = getConfigValue("FrameMirror#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_IR_RIGHT_FLIP_BOOL: {
        auto getValue   = getConfigValue("FrameFlip#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_IR_RIGHT_ROTATE_INT: {
        auto getValue   = getConfigValue("FrameRotate#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    default: {
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
    }
}

void IRRightFrameProcessor::getPropertyRange(uint32_t propertyId, OBPropertyRange *range) {
    if(!range) {
        THROW_INVALID_PARAM_EXCEPTION("Range point is null");
    }

    std::string configName = "";
    switch(propertyId) {
    case OB_PROP_IR_RIGHT_ROTATE_INT: {
        configName = "FrameRotate#0";
    } break;
    case OB_PROP_IR_RIGHT_FLIP_BOOL: {
        configName = "FrameFlip#255";
    } break;
    case OB_PROP_IR_RIGHT_MIRROR_BOOL: {
        configName = "FrameMirror#255";
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    FrameProcessor::getPropertyRange(configName, range);
}

ConfidenceFrameProcessor::ConfidenceFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context)
    : FrameProcessor(owner, context, OB_SENSOR_CONFIDENCE) {}

void ConfidenceFrameProcessor::setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) {
    std::string configSchemaName = "";
    double      configValue      = 0.0;

    switch(propertyId) {
    case OB_PROP_CONFIDENCE_MIRROR_BOOL: {
        configSchemaName = "FrameMirror#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_CONFIDENCE_FLIP_BOOL: {
        configSchemaName = "FrameFlip#255";
        configValue      = static_cast<double>(value.intValue);
    } break;
    case OB_PROP_CONFIDENCE_ROTATE_INT: {
        configSchemaName = "FrameRotate#0";
        configValue      = static_cast<double>(value.intValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    try {
        getConfigValue(configSchemaName);
    }
    catch(...) {
        return;
    }

    setConfigValue(configSchemaName, configValue);
}

void ConfidenceFrameProcessor::getPropertyValue(uint32_t propertyId, OBPropertyValue *value) {
    switch(propertyId) {
    case OB_PROP_CONFIDENCE_MIRROR_BOOL: {
        auto getValue   = getConfigValue("FrameMirror#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_CONFIDENCE_FLIP_BOOL: {
        auto getValue   = getConfigValue("FrameFlip#255");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    case OB_PROP_CONFIDENCE_ROTATE_INT: {
        auto getValue   = getConfigValue("FrameRotate#0");
        value->intValue = static_cast<int32_t>(getValue);
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }
}

void ConfidenceFrameProcessor::getPropertyRange(uint32_t propertyId, OBPropertyRange *range) {
    if(!range) {
        THROW_INVALID_PARAM_EXCEPTION("Range point is null");
    }

    std::string configName = "";
    switch(propertyId) {
    case OB_PROP_CONFIDENCE_MIRROR_BOOL: {
        configName = "FrameRotate#0";
    } break;
    case OB_PROP_CONFIDENCE_FLIP_BOOL: {
        configName = "FrameFlip#255";
    } break;
    case OB_PROP_CONFIDENCE_ROTATE_INT: {
        configName = "FrameMirror#255";
    } break;
    default:
        THROW_INVALID_PARAM_EXCEPTION("Invalid property id");
    }

    FrameProcessor::getPropertyRange(configName, range);
}

}  // namespace libobsensor
