#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <Eigen/Core>

#include <cstdint>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

struct CoarseAlignmentRequest {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    ReferenceResult reference{};
    Eigen::Matrix4f predictedPose = Eigen::Matrix4f::Identity();
    bool predictedPoseValid = false;
    MotionPriorSource predictedPoseSource = MotionPriorSource::None;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
};

enum class CoarseAlignmentSource : uint8_t {
    None,
    ReferenceParticle,
    GpuNdt,
    GpuFcgf,
    GpuNdtThenFcgf,
};

inline bool isMapReferenceCoarseAlignmentSource(CoarseAlignmentSource source) noexcept
{
    return source != CoarseAlignmentSource::None;
}

// 运行时粗配准统计快照（供各实现与日志汇总统一读取）
struct CoarseAlignerStats {
    int attemptCount = 0;
    int successCount = 0;
    int failedCount = 0;
    int skippedInputCount = 0;
    int ndtSuccessCount = 0;
    int ndtFallbackCount = 0;
    int fcgfSuccessCount = 0;
    double totalAlignSeconds = 0.0;
    double lastResidual = 0.0;
    int lastSupportCount = 0;
    double lastInlierRatio = 0.0;
};

struct CoarseAlignmentResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    CoarseAlignmentSource source = CoarseAlignmentSource::None;
    bool attempted = false;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double confidence = 0.0;
    double roughResidual = 0.0;
    int correspondenceCount = 0;
    ReferenceSource referenceSource = ReferenceSource::None;
    int referenceFrameId = -1;
    bool nativeReferenceUsed = false;
    int fixedValidCount = 0;
    int movingValidCount = 0;
    int fixedPointImageSlotCount = 0;
    int fixedParticleValidCount = 0;
    uint64_t fixedPointImageMetadataFingerprint = 0;
    uint64_t fixedPointImagePositionFingerprint = 0;
    uint64_t fixedPointImageNormalFingerprint = 0;
    uint64_t fixedPointImageWeightFingerprint = 0;
    uint64_t fixedPointImageFingerprint = 0;
    int movingPointImageSlotCount = 0;
    int movingParticleValidCount = 0;
    uint64_t movingPointImageMetadataFingerprint = 0;
    uint64_t movingPointImagePositionFingerprint = 0;
    uint64_t movingPointImageNormalFingerprint = 0;
    uint64_t movingPointImageWeightFingerprint = 0;
    uint64_t movingPointImageFingerprint = 0;
    bool predictedSearchCenterUsed = false;
    MotionPriorSource predictedSearchCenterSource = MotionPriorSource::None;
    double predictedSearchCenterStepMm = 0.0;
    double predictedSearchCenterStepRad = 0.0;
};

} // namespace aidite::slam::tracking_v3
