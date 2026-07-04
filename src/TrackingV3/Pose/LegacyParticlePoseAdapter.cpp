#include "TrackingV3/Pose/LegacyParticlePoseAdapter.h"

#include "DataStructures/RigidMatrix.h"
#include "Tracking/ParticleTrack.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"
#include "TrackingV3/Surface/SurfaceFrame.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <thread>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LegacyParticlePoseAdapter";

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
                                      double maxRotationRad)
{
    const double translationMm = static_cast<double>(
        currentToPrevious.block<3, 1>(0, 3).norm());
    const double rotationRad =
        rotationAngleRad(currentToPrevious.block<3, 3>(0, 0));
    return std::string(prefix) + " translationMm=" +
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

TrackingResult<SurfacePoseResult> LegacyParticlePoseAdapter::estimate(
    const LegacyParticlePoseRequest& request)
{
    SurfacePoseResult result;
    result.frameId = request.frameId;
    result.priorSource = MotionPriorSource::ParticleFallback;
    result.referenceSource = ReferenceSource::Cached;

    if (request.currentFrame == nullptr || request.previousFrame == nullptr) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "legacy particle fallback requires current and previous frames");
        failure.value = result;
        return failure;
    }
    if (request.previousFrame->frameId() < 0) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "legacy particle fallback has no previous accepted frame");
        failure.value = result;
        return failure;
    }

    const LegacyPointImageTensorBuildOptions buildOptions =
        pointImageBuildOptions(options_);
    auto fixedPointImage =
        buildLegacyPointImageFromSurfaceFrame(*request.previousFrame,
                                              buildOptions);
    if (!fixedPointImage) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            fixedPointImage.code,
            kModule,
            fixedPointImage.error.reason,
            fixedPointImage.error.legacyCode);
        failure.value = result;
        return failure;
    }
    auto movingPointImage =
        buildLegacyPointImageFromSurfaceFrame(*request.currentFrame,
                                              buildOptions);
    if (!movingPointImage) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            movingPointImage.code,
            kModule,
            movingPointImage.error.reason,
            movingPointImage.error.legacyCode);
        failure.value = result;
        return failure;
    }

    if (!particleTrack_) {
        particleTrack_ = makeLegacyParticleTrack(options_);
    }

    RigidMatrix currentToPreviousRt;
    currentToPreviousRt.set_identity();
    particleTrack_->partical_track_teeth(fixedPointImage.value.pointImage,
                                         movingPointImage.value.pointImage,
                                         currentToPreviousRt,
                                         request.frameId);
    const Eigen::Matrix4f currentToPrevious = currentToPreviousRt.matrixf();
    const double residual =
        static_cast<double>(particleTrack_->get_the_min_residual());
    if (!std::isfinite(residual) ||
        (residual <= 0.0 &&
         currentToPrevious.isApprox(Eigen::Matrix4f::Identity(), 1.0e-6F))) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "legacy particle fallback did not produce a valid pose");
        failure.value = result;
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
                                      maxRotationRad));
        failure.value = result;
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
    result.correspondenceCount = std::min(fixedPointImage.value.validPointCount,
                                          movingPointImage.value.validPointCount);
    result.lkTrackedCount = 0;
    result.lkInlierCount = 0;

    return TrackingResult<SurfacePoseResult>::success(result);
}

} // namespace aidite::slam::tracking_v3
