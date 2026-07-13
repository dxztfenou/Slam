#pragma once

#include "TrackingV3/Pose/SurfacePoseProvider.h"

#include <Eigen/Core>

#include <memory>

class ParticleTrack;

namespace aidite::slam::tracking_v3 {

struct LegacyParticlePoseAdapterOptions {
    int pointSampleCount = 1500;
    float interDistanceMm = 200.0F;
    int interNum = 4;
    int codeNum = 1;
    float corrRatio = 0.20F;
    float corrDeleteRatio = 0.50F;
    int sampleX = 2;
    int sampleY = 2;
    Eigen::Vector2f leftUpCoor = Eigen::Vector2f(-0.5F, -0.5F);
    double maxAcceptedStepTranslationMm = 8.0;
    double maxAcceptedStepRotationRad = 0.35;
    double forcedRecoveryMaxStepTranslationMm = 35.0;
    double forcedRecoveryMaxStepRotationRad = 0.75;
    double maxAcceptedResidualMm = 12.0;
    double minAcceptedConfidence = 0.02;
};

struct LegacyParticlePoseRequest {
    int frameId = -1;
    const SurfaceFrame* currentFrame = nullptr;
    const SurfaceFrame* previousFrame = nullptr;
    Eigen::Matrix4f previousFrameToMapPose = Eigen::Matrix4f::Identity();
    bool forcedRecovery = false;
};

struct LegacyParticlePoseAdapterSummary {
    int attemptCount = 0;
    int successCount = 0;
    int failedCount = 0;
    double fixedPointImageSeconds = 0.0;
    double movingPointImageSeconds = 0.0;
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
};

class LegacyParticlePoseAdapter final {
public:
    explicit LegacyParticlePoseAdapter(LegacyParticlePoseAdapterOptions options);
    ~LegacyParticlePoseAdapter();

    TrackingResult<SurfacePoseResult> estimate(
        const LegacyParticlePoseRequest& request);

    const LegacyParticlePoseAdapterSummary& summary() const noexcept;

private:
    LegacyParticlePoseAdapterOptions options_{};
    std::unique_ptr<ParticleTrack> particleTrack_{};
    LegacyParticlePoseAdapterSummary summary_{};
};

} // namespace aidite::slam::tracking_v3
