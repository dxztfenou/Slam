#include "TrackingV3/Pose/LegacyParticlePoseAdapter.h"

#include "DataStructures/RigidMatrix.h"
#include "Tracking/ParticleTrack.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"
#include "TrackingV3/Surface/SurfaceFrame.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LegacyParticlePoseAdapter";

struct ScopedSeconds {
    explicit ScopedSeconds(double& targetSeconds)
        : target(targetSeconds)
        , start(std::chrono::steady_clock::now())
    {
    }

    ~ScopedSeconds()
    {
        target += std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - start)
                      .count();
    }

    double& target;
    std::chrono::steady_clock::time_point start;
};

LegacyPointImageTensorBuildOptions pointImageBuildOptions(
    const LegacyParticlePoseAdapterOptions& options)
{
    LegacyPointImageTensorBuildOptions buildOptions;
    buildOptions.sampleX = options.sampleX;
    buildOptions.sampleY = options.sampleY;
    buildOptions.leftUpCoor = options.leftUpCoor;
    buildOptions.noValidPointsReason =
        "legacy particle fallback frame has no valid points";
    return buildOptions;
}

std::unique_ptr<ParticleTrack> makeLegacyParticleTrack(
    const LegacyParticlePoseAdapterOptions& options)
{
    const int codeNum = options.codeNum > 0
        ? options.codeNum
        : static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));
    return std::make_unique<ParticleTrack>(
        options.interDistanceMm,
        std::max(options.interNum, 1),
        std::string{},
        std::max(options.pointSampleCount, 1),
        Eigen::Vector3i(7, 7, 3),
        Eigen::Vector3f(2.0F, 2.0F, 0.1F),
        options.corrRatio,
        options.corrDeleteRatio,
        codeNum,
        false);
}

double rotationAngleRad(const Eigen::Matrix3f& rotation) noexcept
{
    const double trace = static_cast<double>(rotation.trace());
    const double cosAngle = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cosAngle);
}

bool isMotionWithinBounds(const Eigen::Matrix4f& currentToPrevious,
                          double maxTranslationMm,
                          double maxRotationRad) noexcept
{
    const double translationMm = static_cast<double>(
        currentToPrevious.block<3, 1>(0, 3).norm());
    const double rotationRad =
        rotationAngleRad(currentToPrevious.block<3, 3>(0, 0));
    return translationMm <= maxTranslationMm && rotationRad <= maxRotationRad;
}

std::string motionBoundsFailureReason(const char* prefix,
                                      const Eigen::Matrix4f& currentToPrevious,
                                      double maxTranslationMm,
                                      double maxRotationRad,
                                      int currentFrameId,
                                      int previousFrameId,
                                      double residual,
                                      int fixedValidPointCount,
                                      int movingValidPointCount)
{
    const double translationMm = static_cast<double>(
        currentToPrevious.block<3, 1>(0, 3).norm());
    const double rotationRad =
        rotationAngleRad(currentToPrevious.block<3, 3>(0, 0));
    return std::string(prefix) + " currentFrameId=" +
           std::to_string(currentFrameId) + " previousFrameId=" +
           std::to_string(previousFrameId) + " residual=" +
           std::to_string(residual) + " fixedValid=" +
           std::to_string(fixedValidPointCount) + " movingValid=" +
           std::to_string(movingValidPointCount) + " translationMm=" +
           std::to_string(translationMm) + " maxTranslationMm=" +
           std::to_string(maxTranslationMm) + " rotationRad=" +
           std::to_string(rotationRad) + " maxRotationRad=" +
           std::to_string(maxRotationRad);
}

} // namespace

LegacyParticlePoseAdapter::LegacyParticlePoseAdapter(
    LegacyParticlePoseAdapterOptions options)
    : options_(options)
{
}

LegacyParticlePoseAdapter::~LegacyParticlePoseAdapter() = default;

const LegacyParticlePoseAdapterSummary&
LegacyParticlePoseAdapter::summary() const noexcept
{
    return summary_;
}

TrackingResult<SurfacePoseResult> LegacyParticlePoseAdapter::estimate(
    const LegacyParticlePoseRequest& request)
{
    ++summary_.attemptCount;
    SurfacePoseResult result;
    result.frameId = request.frameId;
    result.priorSource = MotionPriorSource::ParticleFallback;
    result.referenceSource = ReferenceSource::Cached;

    if (request.currentFrame == nullptr || request.previousFrame == nullptr) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "legacy particle fallback requires current and previous frames");
        ++summary_.failedCount;
        return failure;
    }
    if (request.previousFrame->frameId() < 0) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "legacy particle fallback has no previous accepted frame");
        ++summary_.failedCount;
        return failure;
    }

    const LegacyPointImageTensorBuildOptions buildOptions =
        pointImageBuildOptions(options_);
    LegacyPointImageTensorBuild fixedPointImage;
    {
        ScopedSeconds timer(summary_.fixedPointImageSeconds);
        auto builtFixedPointImage =
            buildLegacyPointImageFromSurfaceFrame(*request.previousFrame,
                                                  buildOptions);
        if (!builtFixedPointImage) {
            auto failure = TrackingResult<SurfacePoseResult>::failure(
                builtFixedPointImage.code,
                kModule,
                builtFixedPointImage.error.reason,
                builtFixedPointImage.error.legacyCode);
            ++summary_.failedCount;
            return failure;
        }
        fixedPointImage = std::move(builtFixedPointImage.value);
    }
    LegacyPointImageTensorBuild movingPointImage;
    {
        ScopedSeconds timer(summary_.movingPointImageSeconds);
        auto builtMovingPointImage =
            buildLegacyPointImageFromSurfaceFrame(*request.currentFrame,
                                                  buildOptions);
        if (!builtMovingPointImage) {
            auto failure = TrackingResult<SurfacePoseResult>::failure(
                builtMovingPointImage.code,
                kModule,
                builtMovingPointImage.error.reason,
                builtMovingPointImage.error.legacyCode);
            ++summary_.failedCount;
            return failure;
        }
        movingPointImage = std::move(builtMovingPointImage.value);
    }

    if (!particleTrack_) {
        particleTrack_ = makeLegacyParticleTrack(options_);
    }

    RigidMatrix currentToPreviousRt;
    currentToPreviousRt.set_identity();
    {
        ScopedSeconds timer(summary_.particleTrackSeconds);
        particleTrack_->partical_track_teeth(fixedPointImage.pointImage,
                                             movingPointImage.pointImage,
                                             currentToPreviousRt,
                                             request.frameId);
    }
    Eigen::Matrix4f currentToPrevious = Eigen::Matrix4f::Identity();
    double residual = 0.0;
    {
        ScopedSeconds timer(summary_.particleFinalSelectSeconds);
        currentToPrevious = currentToPreviousRt.matrixf();
        residual = static_cast<double>(particleTrack_->get_the_min_residual());
    }
    if (!std::isfinite(residual) ||
        (residual <= 0.0 &&
         currentToPrevious.isApprox(Eigen::Matrix4f::Identity(), 1.0e-6F))) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "legacy particle fallback did not produce a valid pose");
        ++summary_.failedCount;
        return failure;
    }

    const double maxTranslationMm = request.forcedRecovery
        ? options_.forcedRecoveryMaxStepTranslationMm
        : options_.maxAcceptedStepTranslationMm;
    const double maxRotationRad = request.forcedRecovery
        ? options_.forcedRecoveryMaxStepRotationRad
        : options_.maxAcceptedStepRotationRad;
    if (!isMotionWithinBounds(currentToPrevious,
                              maxTranslationMm,
                              maxRotationRad)) {
        const char* failurePrefix = request.forcedRecovery
            ? "forced legacy particle fallback motion exceeds recovery bounds"
            : "legacy particle fallback motion exceeds frame-to-frame prior bounds";
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            motionBoundsFailureReason(failurePrefix,
                                      currentToPrevious,
                                      maxTranslationMm,
                                      maxRotationRad,
                                      request.frameId,
                                      request.previousFrame->frameId(),
                                      residual,
                                      fixedPointImage.validPointCount,
                                      movingPointImage.validPointCount));
        ++summary_.failedCount;
        return failure;
    }

    const double residualScore =
        std::clamp(1.0 -
                       residual / std::max(options_.maxAcceptedResidualMm, 1.0),
                   0.0,
                   1.0);

    result.frameToMapPose = request.previousFrameToMapPose * currentToPrevious;
    result.poseValid = true;
    result.confidence = std::max(options_.minAcceptedConfidence, residualScore);
    result.residual = residual;
    result.overlap = 0.0;
    result.correspondenceCount = std::min(fixedPointImage.validPointCount,
                                          movingPointImage.validPointCount);
    result.lkTrackedCount = 0;
    result.lkInlierCount = 0;

    ++summary_.successCount;
    return TrackingResult<SurfacePoseResult>::success(result);
}

} // namespace aidite::slam::tracking_v3
