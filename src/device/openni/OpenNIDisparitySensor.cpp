// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "OpenNIDisparitySensor.hpp"
#include "stream/StreamProfileFactory.hpp"
#include "stream/StreamIntrinsicsManager.hpp"
#include "stream/StreamExtrinsicsManager.hpp"
#include "frame/Frame.hpp"
#include "IProperty.hpp"
#include <cmath>
#include <utility>

namespace libobsensor {
OpenNIDisparitySensor::OpenNIDisparitySensor(IDevice *owner, OBSensorType sensorType, const std::shared_ptr<ISourcePort> &backend)
    : VideoSensor(owner, sensorType, backend) {
    convertProfileAsDisparityBasedProfile();
}

OpenNIDisparitySensor::~OpenNIDisparitySensor() noexcept {}

void OpenNIDisparitySensor::start(std::shared_ptr<const StreamProfile> sp, FrameCallback callback) {
    VideoSensor::start(sp, callback);
}

void OpenNIDisparitySensor::updateFormatFilterConfig(const std::vector<FormatFilterConfig> &configs) {
    VideoSensor::updateFormatFilterConfig(configs);
    convertProfileAsDisparityBasedProfile();
}

void OpenNIDisparitySensor::convertProfileAsDisparityBasedProfile() {
    auto oldSpList = streamProfileList_;
    streamProfileList_.clear();
    for(auto &sp: oldSpList) {
        auto vsp   = sp->as<const VideoStreamProfile>();
        auto newSp = StreamProfileFactory::createDisparityBasedStreamProfile(vsp);
        auto iter = streamProfileBackendMap_.find(sp);
        streamProfileBackendMap_.insert({newSp,{iter->second.first, iter->second.second}});
        streamProfileList_.push_back(newSp);
    }
}

void OpenNIDisparitySensor::markOutputDisparityFrame(bool enable) {
    outputDisparityFrame_ = enable;
}

void OpenNIDisparitySensor::setDepthUnit(float unit) {
    depthUnit_ = unit;
}

void OpenNIDisparitySensor::outputFrame(std::shared_ptr<Frame> frame) {
    if(outputDisparityFrame_) {
        auto vsp = frame->as<VideoFrame>();
        vsp->setPixelType(OB_PIXEL_DISPARITY);
    }

    auto depthFrame = frame->as<DepthFrame>();
    if(depthFrame) {
        depthFrame->setValueScale(depthUnit_);
        depthFrame->setMaxValidDepthValue(65535);
    }

    VideoSensor::outputFrame(frame);
}

void OpenNIDisparitySensor::setFrameProcessor(std::shared_ptr<FrameProcessor> frameProcessor) {
    VideoSensor::setFrameProcessor(frameProcessor);
}

namespace {
enum class GeometricTransformType : size_t {
    None = 0,
    Mirror,
    Flip,
    Rotate180,
    Rotate90,
    Rotate270,
    MirrorRotate90,
    MirrorRotate270,
};

bool isNearValue(float value, float target) {
    return std::fabs(value - target) < 1e-3f;
}

bool classifyGeometricTransform(const OBExtrinsic &ext, GeometricTransformType &type, bool &swapsDimensions) {
    if(!isNearValue(ext.rot[2], 0.0f) || !isNearValue(ext.rot[5], 0.0f) || !isNearValue(ext.rot[6], 0.0f) || !isNearValue(ext.rot[7], 0.0f)
       || !isNearValue(ext.rot[8], 1.0f) || !isNearValue(ext.trans[0], 0.0f) || !isNearValue(ext.trans[1], 0.0f) || !isNearValue(ext.trans[2], 0.0f)) {
        return false;
    }

    const float r00 = ext.rot[0];
    const float r01 = ext.rot[1];
    const float r10 = ext.rot[3];
    const float r11 = ext.rot[4];

    if(isNearValue(r00, 1.0f) && isNearValue(r01, 0.0f) && isNearValue(r10, 0.0f) && isNearValue(r11, 1.0f)) {
        type            = GeometricTransformType::None;
        swapsDimensions = false;
        return true;
    }
    if(isNearValue(r00, -1.0f) && isNearValue(r01, 0.0f) && isNearValue(r10, 0.0f) && isNearValue(r11, 1.0f)) {
        type            = GeometricTransformType::Mirror;
        swapsDimensions = false;
        return true;
    }
    if(isNearValue(r00, 1.0f) && isNearValue(r01, 0.0f) && isNearValue(r10, 0.0f) && isNearValue(r11, -1.0f)) {
        type            = GeometricTransformType::Flip;
        swapsDimensions = false;
        return true;
    }
    if(isNearValue(r00, -1.0f) && isNearValue(r01, 0.0f) && isNearValue(r10, 0.0f) && isNearValue(r11, -1.0f)) {
        type            = GeometricTransformType::Rotate180;
        swapsDimensions = false;
        return true;
    }
    if(isNearValue(r00, 0.0f) && isNearValue(r01, 1.0f) && isNearValue(r10, -1.0f) && isNearValue(r11, 0.0f)) {
        type            = GeometricTransformType::Rotate90;
        swapsDimensions = true;
        return true;
    }
    if(isNearValue(r00, 0.0f) && isNearValue(r01, -1.0f) && isNearValue(r10, 1.0f) && isNearValue(r11, 0.0f)) {
        type            = GeometricTransformType::Rotate270;
        swapsDimensions = true;
        return true;
    }
    if(isNearValue(r00, 0.0f) && isNearValue(r01, -1.0f) && isNearValue(r10, -1.0f) && isNearValue(r11, 0.0f)) {
        type            = GeometricTransformType::MirrorRotate90;
        swapsDimensions = true;
        return true;
    }
    if(isNearValue(r00, 0.0f) && isNearValue(r01, 1.0f) && isNearValue(r10, 1.0f) && isNearValue(r11, 0.0f)) {
        type            = GeometricTransformType::MirrorRotate270;
        swapsDimensions = true;
        return true;
    }
    return false;
}

bool normalizeRotationTransform(const OBExtrinsic &ext, OBExtrinsic &normalized) {
    // A frame that went through hardware D2C is expressed in the color coordinate system, so its extrinsic to the played profile
    // carries the calibrated inter-camera rotation and translation. The pixels still only went through a 2D transform, so snap the
    // rotation to the nearest axis-aligned one and drop the translation
    constexpr float tolerance = 0.05f;
    normalized                = IdentityExtrinsics;
    for(size_t i = 0; i < 9; i++) {
        const float snapped = std::round(ext.rot[i]);
        if(std::fabs(ext.rot[i] - snapped) > tolerance) {
            return false;
        }
        normalized.rot[i] = snapped;
    }
    return true;
}

void mirrorIntrinsic(OBCameraIntrinsic &intrinsic) {
    intrinsic.cx = static_cast<float>(intrinsic.width) - intrinsic.cx - 1.0f;
}

void flipIntrinsic(OBCameraIntrinsic &intrinsic) {
    intrinsic.cy = static_cast<float>(intrinsic.height) - intrinsic.cy - 1.0f;
}

void rotateIntrinsic90(OBCameraIntrinsic &intrinsic) {
    std::swap(intrinsic.fx, intrinsic.fy);
    const float prevCx = intrinsic.cx;
    intrinsic.cx       = static_cast<float>(intrinsic.height) - intrinsic.cy - 1.0f;
    intrinsic.cy       = prevCx;
    std::swap(intrinsic.width, intrinsic.height);
}

void rotateIntrinsic270(OBCameraIntrinsic &intrinsic) {
    std::swap(intrinsic.fx, intrinsic.fy);
    const float prevCy = intrinsic.cy;
    intrinsic.cy       = static_cast<float>(intrinsic.width) - intrinsic.cx - 1.0f;
    intrinsic.cx       = prevCy;
    std::swap(intrinsic.width, intrinsic.height);
}

void applyIntrinsicTransform(OBCameraIntrinsic &intrinsic, GeometricTransformType type) {
    switch(type) {
    case GeometricTransformType::None:
        break;
    case GeometricTransformType::Mirror:
        mirrorIntrinsic(intrinsic);
        break;
    case GeometricTransformType::Flip:
        flipIntrinsic(intrinsic);
        break;
    case GeometricTransformType::Rotate180:
        mirrorIntrinsic(intrinsic);
        flipIntrinsic(intrinsic);
        break;
    case GeometricTransformType::Rotate90:
        rotateIntrinsic90(intrinsic);
        break;
    case GeometricTransformType::Rotate270:
        rotateIntrinsic270(intrinsic);
        break;
    case GeometricTransformType::MirrorRotate90:
        mirrorIntrinsic(intrinsic);
        rotateIntrinsic90(intrinsic);
        break;
    case GeometricTransformType::MirrorRotate270:
        mirrorIntrinsic(intrinsic);
        rotateIntrinsic270(intrinsic);
        break;
    default:
        break;
    }
}

void mirrorDistortion(OBCameraDistortion &distortion) {
    distortion.p2 *= -1.0f;
}

void flipDistortion(OBCameraDistortion &distortion) {
    distortion.p1 *= -1.0f;
}

void rotateDistortion90(OBCameraDistortion &distortion) {
    const float prevP1 = distortion.p1;
    distortion.p1      = distortion.p2;
    distortion.p2      = -1.0f * prevP1;
}

void rotateDistortion270(OBCameraDistortion &distortion) {
    const float prevP1 = distortion.p1;
    distortion.p1      = -1.0f * distortion.p2;
    distortion.p2      = prevP1;
}

void applyDistortionTransform(OBCameraDistortion &distortion, GeometricTransformType type) {
    switch(type) {
    case GeometricTransformType::None:
        break;
    case GeometricTransformType::Mirror:
        mirrorDistortion(distortion);
        break;
    case GeometricTransformType::Flip:
        flipDistortion(distortion);
        break;
    case GeometricTransformType::Rotate180:
        mirrorDistortion(distortion);
        flipDistortion(distortion);
        break;
    case GeometricTransformType::Rotate90:
        rotateDistortion90(distortion);
        break;
    case GeometricTransformType::Rotate270:
        rotateDistortion270(distortion);
        break;
    case GeometricTransformType::MirrorRotate90:
        mirrorDistortion(distortion);
        rotateDistortion90(distortion);
        break;
    case GeometricTransformType::MirrorRotate270:
        mirrorDistortion(distortion);
        rotateDistortion270(distortion);
        break;
    default:
        break;
    }
}
}  // namespace

OpenNIVirtualProfileAdapter::OpenNIVirtualProfileAdapter(std::shared_ptr<const StreamProfile> playProfile, std::shared_ptr<const StreamProfile> outputProfile)
    : playProfile_(std::move(playProfile)), baseOutputProfile_(std::move(outputProfile)) {}

void OpenNIVirtualProfileAdapter::applyToFrame(const std::shared_ptr<const Frame> &frame) {
    if(!frame || !baseOutputProfile_ || !frame->is<VideoFrame>()) {
        return;
    }

    auto videoFrame = std::const_pointer_cast<Frame>(frame)->as<VideoFrame>();
    auto frameSp    = videoFrame->getStreamProfile();
    if(!frameSp) {
        return;
    }

    GeometricTransformType transformType   = GeometricTransformType::None;
    bool                   swapsDimensions = false;
    OBExtrinsic            extrinsic       = IdentityExtrinsics;

    if(playProfile_ && frameSp != playProfile_) {
        auto extrinsicsMgr = StreamExtrinsicsManager::getInstance();
        bool isGeometric   = extrinsicsMgr->hasExtrinsics(frameSp, playProfile_);
        if(isGeometric) {
            extrinsic   = extrinsicsMgr->getExtrinsics(frameSp, playProfile_);
            isGeometric = classifyGeometricTransform(extrinsic, transformType, swapsDimensions);
            if(!isGeometric) {
                OBExtrinsic rotationOnly;
                if(normalizeRotationTransform(extrinsic, rotationOnly) && classifyGeometricTransform(rotationOnly, transformType, swapsDimensions)) {
                    // Keep only the 2D rotation: the output profile already carries the calibrated transform to the color frame
                    extrinsic   = rotationOnly;
                    isGeometric = true;
                }
            }
        }
        if(!isGeometric) {
            // Not a plain 2D transform of the played profile (hardware D2C output, or no registered relation): the frame keeps the
            // output profile itself, so the extrinsics attached to it are still the calibrated ones instead of the identity
            transformType   = GeometricTransformType::None;
            swapsDimensions = false;
            extrinsic       = IdentityExtrinsics;
        }
    }

    auto           baseVsp        = baseOutputProfile_->as<const VideoStreamProfile>();
    const uint32_t expectedWidth  = swapsDimensions ? baseVsp->getHeight() : baseVsp->getWidth();
    const uint32_t expectedHeight = swapsDimensions ? baseVsp->getWidth() : baseVsp->getHeight();
    if(videoFrame->getWidth() != expectedWidth || videoFrame->getHeight() != expectedHeight) {
        return;
    }

    auto targetProfile = getTransformedProfile(static_cast<size_t>(transformType), extrinsic);
    if(targetProfile) {
        videoFrame->setStreamProfile(targetProfile);
    }
}

std::shared_ptr<const StreamProfile> OpenNIVirtualProfileAdapter::getTransformedProfile(size_t index, const OBExtrinsic &extrinsic) {
    if(index >= cachedProfiles_.size()) {
        return nullptr;
    }
    if(cachedProfiles_[index]) {
        return cachedProfiles_[index];
    }

    const auto transformType = static_cast<GeometricTransformType>(index);
    if(transformType == GeometricTransformType::None) {
        cachedProfiles_[index] = baseOutputProfile_;
        return cachedProfiles_[index];
    }

    auto transformedVsp = baseOutputProfile_->clone()->as<VideoStreamProfile>();
    auto intrinsicsMgr  = StreamIntrinsicsManager::getInstance();

    if(intrinsicsMgr->containsVideoStreamIntrinsics(baseOutputProfile_)) {
        auto intrinsic = intrinsicsMgr->getVideoStreamIntrinsics(baseOutputProfile_);
        applyIntrinsicTransform(intrinsic, transformType);
        transformedVsp->bindIntrinsic(intrinsic);
    }

    if(intrinsicsMgr->containsVideoStreamDistortion(baseOutputProfile_)) {
        auto distortion = intrinsicsMgr->getVideoStreamDistortion(baseOutputProfile_);
        applyDistortionTransform(distortion, transformType);
        transformedVsp->bindDistortion(distortion);
    }

    if(transformType == GeometricTransformType::Rotate90 || transformType == GeometricTransformType::Rotate270
       || transformType == GeometricTransformType::MirrorRotate90 || transformType == GeometricTransformType::MirrorRotate270) {
        auto baseVsp = baseOutputProfile_->as<const VideoStreamProfile>();
        transformedVsp->setWidth(baseVsp->getHeight());
        transformedVsp->setHeight(baseVsp->getWidth());
    }

    transformedVsp->bindExtrinsicTo(baseOutputProfile_, extrinsic);
    cachedProfiles_[index] = transformedVsp;
    return cachedProfiles_[index];
}

}  // namespace libobsensor
