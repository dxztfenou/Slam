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

class LegacyParticlePoseAdapter final {
public:
    explicit LegacyParticlePoseAdapter(LegacyParticlePoseAdapterOptions options);
    ~LegacyParticlePoseAdapter();

    TrackingResult<SurfacePoseResult> estimate(
        const LegacyParticlePoseRequest& request);

private:
    LegacyParticlePoseAdapterOptions options_{};
    std::unique_ptr<ParticleTrack> particleTrack_{};
};

} // namespace aidite::slam::tracking_v3
