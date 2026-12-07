#pragma once

#include "TrackingV3/Coarse/CoarseAligner.h"

#include <Eigen/Core>

#include <memory>

class ParticleTrack;

namespace aidite::slam::tracking_v3 {

struct LegacyRaycastParticleCoarseAlignerOptions {
    int pointSampleCount = 1500;
    float interDistanceMm = 200.0F;
    int interNum = 4;
    int codeNum = 1;
    float corrRatio = 0.20F;
    float corrDeleteRatio = 0.50F;
    int sampleX = 2;
    int sampleY = 2;
    Eigen::Vector2f leftUpCoor = Eigen::Vector2f(-0.5F, -0.5F);
    double residualConfidenceScaleMm = 12.0;
    bool usePredictedPoseSearchCenter = false;
    bool allowParticleFallbackPredictedPoseSearchCenter = true;
    bool allowNonContiguousParticleFallbackPredictedPoseSearchCenter = true;
};

struct LegacyRaycastParticleCoarseAlignerSummary {
    int attemptCount = 0;
    int successCount = 0;
    int failedCount = 0;
    int skippedInputCount = 0;
    double lastResidual = 0.0;
    int lastSupportCount = 0;
    ReferenceSource lastReferenceSource = ReferenceSource::None;
    int lastReferenceFrameId = -1;
    int predictedPoseSearchCenterCount = 0;
    int particleFallbackPredictedPoseSearchCenterSkipCount = 0;
    int nonContiguousParticleFallbackPredictedPoseSearchCenterSkipCount = 0;
    MotionPriorSource lastPredictedPoseSource = MotionPriorSource::None;
    double lastPredictedPoseStepMm = 0.0;
    double lastPredictedPoseStepRad = 0.0;
    double totalAlignSeconds = 0.0;
    double buildPointImageSeconds = 0.0;
    double particleTrackSeconds = 0.0;
    double particleDataPrepareSeconds = 0.0;
    double particleSeedSeconds = 0.0;
    double particleRoughSearchSeconds = 0.0;
    double particleRoughSelectSeconds = 0.0;
    double particleResampleGenerateSeconds = 0.0;
    double particleResampleSearchSeconds = 0.0;
    double particleResampleSelectSeconds = 0.0;
    double particleFineSearchSeconds = 0.0;
    double particleFinalSelectSeconds = 0.0;
    int lastParticleMovingSampleCount = 0;
    int lastParticleInitialCount = 0;
    int lastParticleRoughSelectedCount = 0;
    int lastParticleResampleCount = 0;
    int lastParticleResampleSelectedCount = 0;
    int lastParticleFineCount = 0;
};

class LegacyRaycastParticleCoarseAligner final : public CoarseAligner {
public:
    LegacyRaycastParticleCoarseAligner();
    explicit LegacyRaycastParticleCoarseAligner(
        LegacyRaycastParticleCoarseAlignerOptions options);
    ~LegacyRaycastParticleCoarseAligner() override;

    LegacyRaycastParticleCoarseAligner(const LegacyRaycastParticleCoarseAligner&) = delete;
    LegacyRaycastParticleCoarseAligner& operator=(const LegacyRaycastParticleCoarseAligner&) = delete;

    TrackingResult<CoarseAlignmentResult> align(
        const CoarseAlignmentRequest& request) override;
    CoarseAlignerStats coarseStats() const noexcept override;

    const LegacyRaycastParticleCoarseAlignerOptions& options() const noexcept;
    const LegacyRaycastParticleCoarseAlignerSummary& summary() const noexcept;

private:
    std::unique_ptr<ParticleTrack> particleTrack_;
    LegacyRaycastParticleCoarseAlignerOptions options_{};
    LegacyRaycastParticleCoarseAlignerSummary summary_{};
};

} // namespace aidite::slam::tracking_v3
