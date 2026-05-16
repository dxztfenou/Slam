#pragma once

#include "TrackingV3/Pose/SurfacePoseProvider.h"

namespace aidite::slam::tracking_v3 {

struct SequentialSurfacePoseProviderOptions {
    int maxLkFeatures = 1600;
    double lkQualityLevel = 0.01;
    double lkMinDistancePx = 5.0;
    int lkWindowSizePx = 21;
    int lkMaxLevel = 3;
    double maxForwardBackwardErrorPx = 2.0;
    int minCorrespondences = 16;
    double maxRawPairDistanceMm = 35.0;
    bool enableOrderedRigidFallback = false;
    int orderedFallbackStridePx = 8;
    int maxOrderedFallbackPairs = 5000;
    double trimResidualPercentile = 0.70;
    double minTrimResidualMm = 1.0;
    double maxTrimResidualMm = 8.0;
    double maxAcceptedResidualMm = 12.0;
    double minAcceptedConfidence = 0.02;
    double maxAcceptedStepTranslationMm = 8.0;
    double maxAcceptedStepRotationRad = 0.35;
    double constantVelocityFallbackConfidence = 0.08;
};

struct SequentialSurfacePoseProviderSummary {
    int processedFrameCount = 0;
    int identityFrameCount = 0;
    int lkAcceptedFrameCount = 0;
    int orderedRigidFallbackFrameCount = 0;
    int constantVelocityFallbackFrameCount = 0;
    int centroidFallbackFrameCount = 0;
    int failedFrameCount = 0;
    int rejectedMotionFrameCount = 0;
    int lastCorrespondenceCount = 0;
    int lastLkTrackedCount = 0;
    int lastLkInlierCount = 0;
    double lastResidual = 0.0;
    double lastConfidence = 0.0;
    MotionPriorSource lastPriorSource = MotionPriorSource::None;
};

class SequentialSurfacePoseProvider final : public SurfacePoseProvider {
public:
    SequentialSurfacePoseProvider() = default;
    explicit SequentialSurfacePoseProvider(SequentialSurfacePoseProviderOptions options);

    TrackingResult<SurfacePoseResult> estimate(const SurfacePoseRequest& request) override;
    const char* modeName() const noexcept override;

    const SequentialSurfacePoseProviderSummary& summary() const noexcept;
    void reset() noexcept;

private:
    TrackingResult<SurfacePoseResult> estimateFirstFrame(const SurfaceFrame& frame);
    TrackingResult<SurfacePoseResult> estimateFromPrevious(const SurfaceFrame& frame);
    TrackingResult<SurfacePoseResult> estimateOrderedRigidFallback(const SurfaceFrame& frame);
    TrackingResult<SurfacePoseResult> estimateConstantVelocityFallback(const SurfaceFrame& frame,
                                                                       const char* reason);
    TrackingResult<SurfacePoseResult> estimateCentroidFallback(const SurfaceFrame& frame,
                                                               const char* reason);
    bool isAcceptedRelativeMotion(const Eigen::Matrix4f& currentToPrevious) const noexcept;
    void acceptFrame(const SurfaceFrame& frame, const SurfacePoseResult& result);
    void recordFailure() noexcept;

    SequentialSurfacePoseProviderOptions options_{};
    SequentialSurfacePoseProviderSummary summary_{};
    bool hasPreviousFrame_ = false;
    bool hasPreviousCentroid_ = false;
    SurfaceFrame previousFrame_{};
    Eigen::Matrix4f previousFrameToMapPose_ = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f lastAcceptedCurrentToPrevious_ = Eigen::Matrix4f::Identity();
    bool hasLastAcceptedRelativeMotion_ = false;
    Eigen::Vector3f previousCentroid_ = Eigen::Vector3f::Zero();
};

} // namespace aidite::slam::tracking_v3
