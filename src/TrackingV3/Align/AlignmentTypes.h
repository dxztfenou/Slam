#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/TrackingStatusCode.h"

#include <Eigen/Core>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

enum class AlignmentCandidateDecision : int {
    None = 0,
    Disabled = 1,
    Adopted = 2,
    CandidateFailed = 3,
    ResidualNotImproved = 4,
    PoseUpdateTooLarge = 5,
    PoseUpdateRegressed = 6,
    OverlapRegressed = 7,
    CorrespondenceRegressed = 8,
    InternalUnavailable = 9,
};

struct AlignmentRequest {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    ReferenceResult reference{};
    Eigen::Matrix4f initialPose = Eigen::Matrix4f::Identity();
    bool initialPoseValid = false;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    double initialConfidence = 0.0;
    double initialResidual = 0.0;
    double initialOverlap = 0.0;
    int initialCorrespondenceCount = 0;
};

struct AlignmentResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int iterationCount = 0;
    double confidence = 0.0;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    bool stable = false;
    bool pointToPlaneUsed = false;
    bool pointToPointFallbackUsed = false;
    bool pclGicpAttempted = false;
    bool pclGicpUsed = false;
    bool pclGicpFallbackUsed = false;
    bool pclGicpFailed = false;
    AlignmentCandidateDecision pclGicpDecision = AlignmentCandidateDecision::None;
    bool internalIcpValid = false;
    double internalIcpResidual = 0.0;
    double internalIcpOverlap = 0.0;
    int internalIcpCorrespondenceCount = 0;
    double internalIcpPoseUpdateTranslationMm = 0.0;
    double internalIcpPoseUpdateRotationRad = 0.0;
    bool pclGicpCandidateValid = false;
    double pclGicpCandidateResidual = 0.0;
    double pclGicpCandidateOverlap = 0.0;
    int pclGicpCandidateCorrespondenceCount = 0;
    double pclGicpCandidatePoseUpdateTranslationMm = 0.0;
    double pclGicpCandidatePoseUpdateRotationRad = 0.0;
    double pclGicpResidualRatio = 0.0;
    double pclGicpExtraPoseUpdateTranslationMm = 0.0;
    double pclGicpExtraPoseUpdateRotationRad = 0.0;
};

} // namespace aidite::slam::tracking_v3
