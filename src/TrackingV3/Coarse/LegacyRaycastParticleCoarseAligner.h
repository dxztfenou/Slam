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

    const LegacyRaycastParticleCoarseAlignerOptions& options() const noexcept;
    const LegacyRaycastParticleCoarseAlignerSummary& summary() const noexcept;

private:
    std::unique_ptr<ParticleTrack> particleTrack_;
    LegacyRaycastParticleCoarseAlignerOptions options_{};
    LegacyRaycastParticleCoarseAlignerSummary summary_{};
};

} // namespace aidite::slam::tracking_v3
