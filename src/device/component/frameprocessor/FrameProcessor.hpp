// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once
#include "IDevice.hpp"
#include "FilterDecorator.hpp"
#include "InternalTypes.hpp"
#include "PrivFrameProcessorTypes.h"
#include "DeviceComponentBase.hpp"
#include "utils/AtomicSharedPtr.hpp"
#include <dylib.hpp>
#include <functional>
#include <map>

namespace libobsensor {
class FrameProcessor;

// Callback invoked with the frame at a stage boundary of the frame processing chain, the frame can be modified in place
typedef std::function<bool(const std::shared_ptr<Frame> &, FrameProcessorStage, bool)> StageCallback;

struct FrameProcessorContext {
    ob_frame_processor_context *context = nullptr;

    pfunc_ob_create_frame_processor_context            create_context            = nullptr;
    pfunc_ob_create_frame_processor                    create_processor          = nullptr;
    pfunc_ob_frame_processor_get_config_schema         get_config_schema         = nullptr;
    pfunc_ob_frame_processor_update_config             update_config             = nullptr;
    pfunc_ob_frame_processor_process_frame             process_frame             = nullptr;
    pfunc_ob_destroy_frame_processor                   destroy_processor         = nullptr;
    pfunc_ob_destroy_frame_processor_context           destroy_context           = nullptr;
    pfunc_ob_frame_processor_set_hardware_d2c_params   set_hardware_d2c_params   = nullptr;
    pfunc_ob_frame_processor_set_pre_process_param     set_pre_process_param     = nullptr;
    pfunc_ob_frame_processor_process_frame_with_stages process_frame_with_stages = nullptr;
};

class FrameProcessorFactory : public DeviceComponentBase {
public:
    explicit FrameProcessorFactory(IDevice *owner);
    ~FrameProcessorFactory() noexcept override;

    std::shared_ptr<FrameProcessor> createFrameProcessor(OBSensorType sensorType);

private:
    std::shared_ptr<dylib> dylib_;

    std::shared_ptr<FrameProcessorContext> context_;

    std::map<OBSensorType, std::shared_ptr<FrameProcessor>> frameProcessors_;
};

class FrameProcessor : public FilterExtension, public IBasicPropertyAccessor, public DeviceComponentBase {
public:
    using IBasicPropertyAccessor::getPropertyRange;

    FrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context, OBSensorType sensorType);
    virtual ~FrameProcessor() noexcept override;

    const std::string &getConfigSchema() const override;
    void               updateConfig(std::vector<std::string> &params) override;
    void               setConfigData(void *data, uint32_t size) override;

    OBSensorType getSensorType() {
        return sensorType_;
    }

    virtual void getPropertyRange(const std::string &configName, OBPropertyRange *range);

    std::shared_ptr<Frame> process(std::shared_ptr<const Frame> frame) override;

    void setStageCallback(StageCallback callback);
    void clearStageCallback();

protected:
    std::shared_ptr<FrameProcessorContext> context_;

    ob_frame_processor *privateProcessor_;

private:
    static bool onStageCallback(ob_frame *frame, FrameProcessorStage stage, bool hardwareD2CApplied, void *userData);

    OBSensorType sensorType_;

    std::string configSchema_;

    AtomicSharedPtr<StageCallback> stageCallback_;
};

class DepthFrameProcessor : public FrameProcessor {
public:
    using FrameProcessor::getPropertyRange;

    DepthFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context);
    virtual ~DepthFrameProcessor() noexcept override;

    void setHardwareD2CProcessParams(std::shared_ptr<const VideoStreamProfile> colorVideoStreamProfile,
                                     std::shared_ptr<const VideoStreamProfile> depthVideoStreamProfile, std::vector<OBCameraParam> calibrationCameraParams,
                                     std::vector<OBD2CProfile> d2cProfiles, bool matchTargetResolution);

    void                enableHardwareD2CProcess(bool enable);
    bool                isHardwareD2CProcessEnabled() const;
    bool                usesOpenNIHardwareD2C() const;
    bool                validateOpenNIHardwareD2C(const VideoStreamProfile &depthProfile);
    const OBD2CProfile &getHardwareD2CProfile() const {
        return currentD2CProfile_;
    }
    bool usesHardwareD2CTargetResolution() const {
        return matchHardwareD2CTargetResolution_;
    }

    void setPreProcessParam(const OBD2CPreProcessParam &param);

private:
    bool isOpenNIHardwareD2CFilterEnabled();

    OBD2CProfile currentD2CProfile_                = {};
    bool         matchHardwareD2CTargetResolution_ = false;
    bool         openNIHardwareD2CParamsReady_     = false;

    virtual void setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) override;
    virtual void getPropertyValue(uint32_t propertyId, OBPropertyValue *value) override;
    virtual void getPropertyRange(uint32_t propertyId, OBPropertyRange *range) override;
};

class ColorFrameProcessor : public FrameProcessor {
public:
    using FrameProcessor::getPropertyRange;

    ColorFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context);
    virtual ~ColorFrameProcessor() noexcept override = default;

    virtual void setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) override;
    virtual void getPropertyValue(uint32_t propertyId, OBPropertyValue *value) override;
    virtual void getPropertyRange(uint32_t propertyId, OBPropertyRange *range) override;
};

class ColorLeftFrameProcessor : public FrameProcessor {
public:
    using FrameProcessor::getPropertyRange;

    ColorLeftFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context);
    virtual ~ColorLeftFrameProcessor() noexcept override = default;

    virtual void setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) override;
    virtual void getPropertyValue(uint32_t propertyId, OBPropertyValue *value) override;
    virtual void getPropertyRange(uint32_t propertyId, OBPropertyRange *range) override;
};

class ColorRightFrameProcessor : public FrameProcessor {
public:
    using FrameProcessor::getPropertyRange;

    ColorRightFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context);
    virtual ~ColorRightFrameProcessor() noexcept override = default;

    virtual void setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) override;
    virtual void getPropertyValue(uint32_t propertyId, OBPropertyValue *value) override;
    virtual void getPropertyRange(uint32_t propertyId, OBPropertyRange *range) override;
};

class IRFrameProcessor : public FrameProcessor {
public:
    using FrameProcessor::getPropertyRange;

    IRFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context, OBSensorType sensorType = OB_SENSOR_IR);
    virtual ~IRFrameProcessor() noexcept override = default;

    virtual void setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) override;
    virtual void getPropertyValue(uint32_t propertyId, OBPropertyValue *value) override;
    virtual void getPropertyRange(uint32_t propertyId, OBPropertyRange *range) override;
};

class IRRightFrameProcessor : public FrameProcessor {
public:
    using FrameProcessor::getPropertyRange;

    IRRightFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context);
    virtual ~IRRightFrameProcessor() noexcept override = default;

    virtual void setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) override;
    virtual void getPropertyValue(uint32_t propertyId, OBPropertyValue *value) override;
    virtual void getPropertyRange(uint32_t propertyId, OBPropertyRange *range) override;
};

class ConfidenceFrameProcessor : public FrameProcessor {
public:
    using FrameProcessor::getPropertyRange;

    ConfidenceFrameProcessor(IDevice *owner, std::shared_ptr<FrameProcessorContext> context);
    virtual ~ConfidenceFrameProcessor() noexcept override = default;

    virtual void setPropertyValue(uint32_t propertyId, const OBPropertyValue &value) override;
    virtual void getPropertyValue(uint32_t propertyId, OBPropertyValue *value) override;
    virtual void getPropertyRange(uint32_t propertyId, OBPropertyRange *range) override;
};
}  // namespace libobsensor
