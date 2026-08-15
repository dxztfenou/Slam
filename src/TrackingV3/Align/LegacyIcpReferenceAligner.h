#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingResult.h"

#include <Eigen/Core>

#include <memory>

class IcpBaseOnCam;

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

struct LegacyIcpReferenceAlignerOptions {
    int iterations = 15;
    int fixedIterations = 1;
    int codeNum = 1;
    Eigen::Vector2f distanceMm = Eigen::Vector2f(5.0F, 5.0F);
    float residualThresholdMm = 0.6F;
    float residualThresholdMaxMm = 0.06F;
    Eigen::Vector2f rataRay = Eigen::Vector2f(0.2F, 0.4F);
    float rataRayMax = 0.5F;
    Eigen::Vector2f corrDeleteRatio = Eigen::Vector2f(0.85F, 0.85F);
    Eigen::Vector2f viewBoxMm = Eigen::Vector2f(90.0F, 115.0F);
    bool useBoxDepth = true;
    Eigen::Vector2f leftUpCoor = Eigen::Vector2f(-0.5F, -0.5F);
};

struct LegacyIcpReferenceAlignmentRequest {
    int frameId = -1;
    const SurfaceFrame* currentFrame = nullptr;
    const SurfaceFrame* referenceFrame = nullptr;
    Eigen::Matrix4f referencePose = Eigen::Matrix4f::Identity();
    bool referencePoseValid = false;
    Eigen::Matrix4f initialPose = Eigen::Matrix4f::Identity();
    bool initialPoseValid = false;
    const void* nativeReferenceView = nullptr;
    ReferenceNativeViewKind nativeReferenceViewKind =
        ReferenceNativeViewKind::None;
};

struct LegacyIcpReferenceAlignmentResult {
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f initialCurrentToReferencePose = Eigen::Matrix4f::Identity();
    bool initialCurrentToReferencePoseValid = false;
    Eigen::Matrix4f refinedCurrentToReferencePose = Eigen::Matrix4f::Identity();
    bool refinedCurrentToReferencePoseValid = false;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int firstIterationCorrespondenceCount = -1;
    int finalCorrespondenceCount = 0;
    int iterationCount = 0;
    int fixedValidCount = 0;
    int movingValidCount = 0;
    int movingBoxDepthValidCount = 0;
    double initialStepTranslationMm = 0.0;
    double initialStepRotationRad = 0.0;
    int retVal = 0;
    int coreRetVal = -1;
    int postCheckRetVal = -1;
    bool coreInvoked = false;
    bool stable = false;
    bool candidateValid = false;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    double fixedPointImageSeconds = 0.0;
    double movingPointImageSeconds = 0.0;
    double icpCoreSeconds = 0.0;
    double resultReadSeconds = 0.0;
};

class LegacyIcpReferenceAligner final {
public:
    explicit LegacyIcpReferenceAligner(LegacyIcpReferenceAlignerOptions options);
    ~LegacyIcpReferenceAligner();

    TrackingResult<LegacyIcpReferenceAlignmentResult> align(
        const LegacyIcpReferenceAlignmentRequest& request);

private:
    LegacyIcpReferenceAlignerOptions options_{};
    std::unique_ptr<IcpBaseOnCam> icp_{};
};

} // namespace aidite::slam::tracking_v3
