#pragma once

#include "TrackingV3/Pose/SurfacePoseProvider.h"
#include "TrackingV3/Surface/RetainedSurfaceFrame.h"

#include <memory>
#include <optional>
#include <vector>

namespace aidite::slam::tracking_v3 {

class LegacyParticlePoseAdapter;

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
    double forcedParticleRecoveryMaxStepTranslationMm = 35.0;
    double forcedParticleRecoveryMaxStepRotationRad = 0.75;
    double constantVelocityFallbackConfidence = 0.08;
    bool enableLegacyParticleFallback = false;
    double largeLkStepParticleFallbackThresholdMm = 0.0;
    int legacyParticlePointSampleCount = 1500;
    float legacyParticleInterDistanceMm = 200.0F;
    int legacyParticleInterNum = 4;
    int legacyParticleCodeNum = 1;
    float legacyParticleCorrRatio = 0.20F;
    float legacyParticleCorrDeleteRatio = 0.50F;
    int legacyParticleSampleX = 2;
    int legacyParticleSampleY = 2;
    Eigen::Vector2f legacyParticleLeftUpCoor = Eigen::Vector2f(-0.5F, -0.5F);
    bool enableTrackingOnlyPriorChain = false;
    bool advanceTransientStateOnEstimate = false;
};

struct SequentialSurfacePoseProviderSummary {
    int processedFrameCount = 0;
    int identityFrameCount = 0;
    int lkAcceptedFrameCount = 0;
    int orderedRigidFallbackFrameCount = 0;
    int legacyParticleFallbackFrameCount = 0;
    int trackingOnlyPriorChainFrameCount = 0;
    int constantVelocityFallbackFrameCount = 0;
    int centroidFallbackFrameCount = 0;
    int failedFrameCount = 0;
    int rejectedMotionFrameCount = 0;
    int lastCorrespondenceCount = 0;
    int lastLkTrackedCount = 0;
    int lastLkInlierCount = 0;
    double lastParticleResidual = 0.0;
    double lastResidual = 0.0;
    double lastConfidence = 0.0;
    MotionPriorSource lastPriorSource = MotionPriorSource::None;
};

class SequentialSurfacePoseProvider final : public SurfacePoseProvider {
public:
    SequentialSurfacePoseProvider() = default;
    explicit SequentialSurfacePoseProvider(SequentialSurfacePoseProviderOptions options);
    ~SequentialSurfacePoseProvider() override;

    TrackingResult<SurfacePoseResult> estimate(const SurfacePoseRequest& request) override;
    TrackingResult<std::vector<SurfacePoseResult>> estimateCandidates(
        const SurfacePoseRequest& request) override;
    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override;
    TrackingStatusCode notifyFrameAccepted(const RetainedSurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override;
    const char* modeName() const noexcept override;

    const SequentialSurfacePoseProviderSummary& summary() const noexcept;
    void reset() noexcept;

private:
    TrackingResult<SurfacePoseResult> estimatePrimary(const SurfacePoseRequest& request,
                                                      bool countProcessed);
    TrackingResult<SurfacePoseResult> estimateFirstFrame(const SurfaceFrame& frame);
    TrackingResult<SurfacePoseResult> estimateFromPrevious(
        const SurfaceFrame& frame,
        bool enableLkCandidate,
        bool allowLargeStepParticleFallback,
        bool allowLowConfidenceParticleFallback);
    TrackingResult<SurfacePoseResult> estimateFromAnchor(
        const SurfaceFrame& frame,
        const SurfaceFrame& previousFrame,
        const Eigen::Matrix4f& previousFrameToMapPose,
        const Eigen::Vector3f* previousCentroid,
        bool enableLkCandidate,
        bool allowLargeStepParticleFallback,
        bool allowLowConfidenceParticleFallback,
        bool recordSummary);
    TrackingResult<SurfacePoseResult> estimateOrderedRigidFallback(const SurfaceFrame& frame);
    TrackingResult<SurfacePoseResult> estimateOrderedRigidFallback(
        const SurfaceFrame& frame,
        const SurfaceFrame& previousFrame,
        const Eigen::Matrix4f& previousFrameToMapPose,
        bool recordSummary);
    TrackingResult<SurfacePoseResult> estimateLegacyParticleFallback(const SurfaceFrame& frame,
                                                                     const char* reason,
                                                                     bool forcedRecovery);
    TrackingResult<SurfacePoseResult> estimateLegacyParticleFallback(
        const SurfaceFrame& frame,
        const SurfaceFrame& previousFrame,
        const Eigen::Matrix4f& previousFrameToMapPose,
        const char* reason,
        bool forcedRecovery,
        bool recordSummary);
    TrackingResult<SurfacePoseResult> estimateConstantVelocityFallback(const SurfaceFrame& frame,
                                                                       const char* reason);
    TrackingResult<SurfacePoseResult> estimateConstantVelocityFallback(
        const SurfaceFrame& frame,
        const Eigen::Matrix4f& previousFrameToMapPose,
        const char* reason,
        bool recordSummary);
    TrackingResult<SurfacePoseResult> estimateCentroidFallback(const SurfaceFrame& frame,
                                                               const char* reason);
    TrackingResult<SurfacePoseResult> estimateCentroidFallback(
        const SurfaceFrame& frame,
        const Eigen::Vector3f& previousCentroid,
        const Eigen::Matrix4f& previousFrameToMapPose,
        const char* reason,
        bool recordSummary);
    bool isAcceptedRelativeMotion(const Eigen::Matrix4f& currentToPrevious) const noexcept;
    void recordEstimateResult(const SurfaceFrame& frame,
                              const SurfacePoseResult& result);
    void advanceTransientFrame(const SurfaceFrame& frame,
                               const Eigen::Matrix4f& frameToMapPose);
    void advanceTransientFrame(RetainedSurfaceFrame frame,
                               const Eigen::Matrix4f& frameToMapPose);
    void advanceTrackingOnlyFrame(const SurfaceFrame& frame,
                                  const Eigen::Matrix4f& frameToMapPose);
    void advanceTrackingOnlyFrame(const RetainedSurfaceFrame& frame,
                                  const Eigen::Matrix4f& frameToMapPose);
    void commitAcceptedFrame(const SurfaceFrame& frame,
                             const Eigen::Matrix4f& frameToMapPose);
    void commitAcceptedFrame(const RetainedSurfaceFrame& frame,
                             const Eigen::Matrix4f& frameToMapPose);
    void recordFailure() noexcept;

    SequentialSurfacePoseProviderOptions options_{};
    SequentialSurfacePoseProviderSummary summary_{};
    bool hasPreviousFrame_ = false;
    bool hasPreviousCentroid_ = false;
    std::optional<RetainedSurfaceFrame> previousFrame_{};
    Eigen::Matrix4f previousFrameToMapPose_ = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f lastAcceptedFrameToMapPose_ = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f lastAcceptedCurrentToPrevious_ = Eigen::Matrix4f::Identity();
    bool hasLastAcceptedRelativeMotion_ = false;
    bool hasAcceptedFrame_ = false;
    Eigen::Vector3f previousCentroid_ = Eigen::Vector3f::Zero();
    bool hasTrackingOnlyPreviousFrame_ = false;
    bool hasTrackingOnlyPreviousCentroid_ = false;
    std::optional<RetainedSurfaceFrame> trackingOnlyPreviousFrame_{};
    Eigen::Matrix4f trackingOnlyPreviousFrameToMapPose_ = Eigen::Matrix4f::Identity();
    Eigen::Vector3f trackingOnlyPreviousCentroid_ = Eigen::Vector3f::Zero();
    std::unique_ptr<LegacyParticlePoseAdapter> legacyParticleAdapter_;
};

} // namespace aidite::slam::tracking_v3
