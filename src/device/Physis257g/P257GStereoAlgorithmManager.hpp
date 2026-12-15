// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "IDeviceComponent.hpp"
#include "IStreamProfile.hpp"
#include "IStereoModelManager.hpp"
#include "libobsensor/h/ObTypes.h"

#include <map>
#include <memory>
#include <mutex>
#include <vector>

namespace libobsensor {

class IFilter;
class Frame;
class StreamProfile;
class P257GAlgParamManager;

class P257GStereoAlgorithmManager : public IDeviceComponent, public IStereoModelManager {
public:
    explicit P257GStereoAlgorithmManager(IDevice *owner);
    ~P257GStereoAlgorithmManager() noexcept override = default;

    IDevice *getOwner() const override;

    void initialize();

    void                setStereoModel(OBStereoModelType modelType) override;
    OBStereoModelType   getStereoModelType() const override;
    void                setStereoRectifyMode(OBStereoRectifyMode mode) override;
    OBStereoRectifyMode getStereoRectifyMode() const override;

    bool setStereoDepthTruncation(bool enable, uint16_t minMm, uint16_t maxMm);
    void setConfidenceThreshold(int threshold);
    int  getConfidenceThreshold() const;
    void setOutputDisparity(bool enabled);
    bool getOutputDisparity() const;
    void setDepthOutputEnabled(bool enabled);
    void setColorOutputEnabled(bool enabled);

    bool                   prepareForProfile(uint32_t sourceWidth, uint32_t sourceHeight, const std::shared_ptr<const StreamProfile> &outputProfile);
    bool                   startSession(uint32_t sourceWidth, uint32_t sourceHeight);
    void                   stopSession();
    std::shared_ptr<Frame> processStereoModel(const std::shared_ptr<Frame> &leftFrame, const std::shared_ptr<Frame> &rightFrame);

private:
    void loadConfiguration();
    bool createStereoModel();
    bool prepareAlgorithm(uint32_t sourceWidth, uint32_t sourceHeight, uint32_t outputWidth, uint32_t outputHeight,
                          const std::shared_ptr<const StreamProfile> &outputProfile = nullptr);
    bool bindPreRectifiedColorProfiles(const std::shared_ptr<const StreamProfile> &outputProfile = nullptr);
    void bindProfileCalibrations(const StreamProfileList &depthProfiles, const StreamProfileList &confidenceProfiles,
                                 const StreamProfileList &rawLeftColorProfiles);

private:
    IDevice                                               *owner_;
    mutable std::mutex                                     stereoModelMutex_;
    std::shared_ptr<IFilter>                               stereoModelFilter_;
    StreamProfileList                                      basicStreamProfileList_;
    bool                                                   stereoModelPrepared_ = false;
    bool                                                   sessionActive_       = false;
    std::map<std::pair<uint32_t, uint32_t>, OBCameraParam> d2cCalibrations_;

    OBStereoModelType   stereoModelType_        = OB_STEREO_MODEL_MEDIUM;
    OBStereoRectifyMode stereoModelRectifyMode_ = OB_STEREO_RECTIFY_MODE_CROP;

    float stereoModelConfidenceThreshold_  = 10.0f;

    bool leftRectifyOutput_  = false;
    bool rightRectifyOutput_ = false;

    uint32_t sourceWidth_     = 0;
    uint32_t sourceHeight_    = 0;
    uint32_t outputWidth_     = 0;
    uint32_t outputHeight_    = 0;
    bool     outputDisparity_ = false;
};

}  // namespace libobsensor
