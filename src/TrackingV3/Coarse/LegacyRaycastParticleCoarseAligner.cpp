#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"

#include "DataStructures/PointImage.h"
#include "Tracking/ParticleTrack.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LegacyRaycastParticleCoarseAligner";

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
    const LegacyRaycastParticleCoarseAlignerOptions& options)
{
    LegacyPointImageTensorBuildOptions buildOptions;
    buildOptions.sampleX = options.sampleX;
    buildOptions.sampleY = options.sampleY;
    buildOptions.leftUpCoor = options.leftUpCoor;
    buildOptions.noValidPointsReason =
        "coarse particle alignment frame has no valid points";
    return buildOptions;
}

std::unique_ptr<ParticleTrack> makeLegacyParticleTrack(
    const LegacyRaycastParticleCoarseAlignerOptions& options)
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

const PointImage* nativeLegacyPointImageReference(
    const ReferenceResult& reference) noexcept
{
    if (reference.nativeReferenceViewKind !=
            ReferenceNativeViewKind::LegacyPointImage ||
        reference.nativeReferenceView == nullptr) {
        return nullptr;
    }
    return static_cast<const PointImage*>(reference.nativeReferenceView);
}

bool poseFinite(const Eigen::Matrix4f& pose) noexcept
{
    return pose.array().isFinite().all();
}

double rotationAngleRad(const Eigen::Matrix3f& rotation) noexcept
{
    const double trace = static_cast<double>(rotation.trace());
    const double cosAngle = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cosAngle);
}

RigidMatrix rigidFromEigen(const Eigen::Matrix4f& pose)
{
    RigidMatrix rt;
    rt.set_rotation(pose.block<3, 3>(0, 0).cast<double>());
    rt.set_translation(pose.block<3, 1>(0, 3).cast<double>());
    return rt;
}

TrackingResult<CoarseAlignmentResult> failWithValue(
    CoarseAlignmentResult value,
    TrackingStatusCode code,
    const char* reason)
{
    auto failure = TrackingResult<CoarseAlignmentResult>::failure(
        code,
        kModule,
        reason);
    failure.value = std::move(value);
    return failure;
}

} // namespace

LegacyRaycastParticleCoarseAligner::LegacyRaycastParticleCoarseAligner() = default;

LegacyRaycastParticleCoarseAligner::LegacyRaycastParticleCoarseAligner(
    LegacyRaycastParticleCoarseAlignerOptions options)
    : options_(std::move(options))
{
}

LegacyRaycastParticleCoarseAligner::~LegacyRaycastParticleCoarseAligner() = default;

TrackingResult<CoarseAlignmentResult> LegacyRaycastParticleCoarseAligner::align(
    const CoarseAlignmentRequest& request)
{
    ScopedSeconds totalTimer(summary_.totalAlignSeconds);
    CoarseAlignmentResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::InvalidInput;
    result.source = CoarseAlignmentSource::ReferenceParticle;
    result.referenceSource = request.reference.source;
    result.referenceFrameId = request.reference.frameId;

    ++summary_.attemptCount;
    summary_.lastReferenceSource = request.reference.source;
    summary_.lastReferenceFrameId = request.reference.frameId;
    summary_.lastResidual = 0.0;
    summary_.lastSupportCount = 0;
    summary_.lastPredictedPoseSource = request.predictedPoseSource;
    summary_.lastPredictedPoseStepMm = 0.0;
    summary_.lastPredictedPoseStepRad = 0.0;

    const PointImage* nativeFixedReference =
        nativeLegacyPointImageReference(request.reference);
    if (nativeFixedReference != nullptr &&
        nativeFixedReference->count_vaildNum() <= 0) {
        nativeFixedReference = nullptr;
    }

    if (request.frame == nullptr ||
        (nativeFixedReference == nullptr &&
         request.reference.orderedReferenceFrame == nullptr) ||
        !request.reference.orderedReferencePoseValid ||
        request.reference.source != ReferenceSource::TsdfRaycast) {
        ++summary_.skippedInputCount;
        return failWithValue(
            result,
            TrackingStatusCode::InvalidInput,
            "coarse particle alignment requires a TSDF raycast ordered reference");
    }
    result.attempted = true;

    LegacyPointImageTensorBuild fixedPointImage;
    const PointImage* fixedReference = nativeFixedReference;
    int fixedValidPointCount = 0;
    if (fixedReference != nullptr) {
        fixedValidPointCount = fixedReference->count_vaildNum();
    } else {
        TrackingResult<LegacyPointImageTensorBuild> builtFixedPointImage;
        {
            ScopedSeconds timer(summary_.buildPointImageSeconds);
            builtFixedPointImage =
                buildLegacyPointImageFromSurfaceFrame(
                    *request.reference.orderedReferenceFrame,
                    pointImageBuildOptions(options_));
        }
        if (!builtFixedPointImage) {
            ++summary_.failedCount;
            return failWithValue(result,
                                 builtFixedPointImage.code,
                                 builtFixedPointImage.error.reason.c_str());
        }
        fixedPointImage = std::move(builtFixedPointImage.value);
        fixedReference = &fixedPointImage.pointImage;
        fixedValidPointCount = fixedPointImage.validPointCount;
    }
    LegacyPointImageTensorBuild movingPointImage;
    const PointImage* movingFrame = nullptr;
    int movingValidPointCount = 0;
    TrackingResult<LegacyPointImageTensorBuild> builtMovingPointImage;
    {
        ScopedSeconds timer(summary_.buildPointImageSeconds);
        builtMovingPointImage =
            buildLegacyPointImageFromSurfaceFrame(
                *request.frame,
                pointImageBuildOptions(options_));
    }
    if (!builtMovingPointImage) {
        ++summary_.failedCount;
        return failWithValue(result,
                             builtMovingPointImage.code,
                             builtMovingPointImage.error.reason.c_str());
    }
    movingPointImage = std::move(builtMovingPointImage.value);
    movingFrame = &movingPointImage.pointImage;
    movingValidPointCount = movingPointImage.validPointCount;

    if (!particleTrack_) {
        particleTrack_ = makeLegacyParticleTrack(options_);
    }

    std::optional<RigidMatrix> predictedSearchCenter;
    std::vector<RigidMatrix> predictedGuideParticles;
    if (options_.enablePredictedPoseSearchCenter &&
        request.predictedPoseValid &&
        poseFinite(request.predictedPose) &&
        poseFinite(request.reference.orderedReferencePose)) {
        const bool particleFallbackPredictedPose =
            request.predictedPoseSource == MotionPriorSource::ParticleFallback;
        const bool contiguousFromLastAccepted =
            request.lastAcceptedFrameId >= 0 &&
            request.lastAcceptedFrameId + 1 == request.frameId;
        if (!options_.allowParticleFallbackPredictedPoseSearchCenter &&
            particleFallbackPredictedPose) {
            ++summary_.particleFallbackPredictedPoseSearchCenterSkipCount;
        } else if (!options_
                        .allowNonContiguousParticleFallbackPredictedPoseSearchCenter &&
                   particleFallbackPredictedPose &&
                   !contiguousFromLastAccepted) {
            ++summary_
                  .nonContiguousParticleFallbackPredictedPoseSearchCenterSkipCount;
        } else {
            const Eigen::Matrix4f currentToReference =
                request.reference.orderedReferencePose.inverse() *
                request.predictedPose;
            if (poseFinite(currentToReference)) {
                summary_.lastPredictedPoseStepMm =
                    static_cast<double>(
                        currentToReference.block<3, 1>(0, 3).norm());
                summary_.lastPredictedPoseStepRad =
                    rotationAngleRad(currentToReference.block<3, 3>(0, 0));
                predictedSearchCenter = rigidFromEigen(currentToReference);
                predictedGuideParticles.push_back(*predictedSearchCenter);
                ++summary_.predictedPoseSearchCenterCount;
            }
        }
    }

    RigidMatrix currentToReferenceRt;
    currentToReferenceRt.set_identity();
    {
        ScopedSeconds timer(summary_.particleTrackSeconds);
        particleTrack_->partical_track_teeth(*fixedReference,
                                             *movingFrame,
                                             currentToReferenceRt,
                                             request.frameId,
                                             predictedGuideParticles.empty()
                                                 ? nullptr
                                                 : &predictedGuideParticles,
                                             predictedSearchCenter
                                                 ? &*predictedSearchCenter
                                                 : nullptr);
    }
    const auto& particleTiming = particleTrack_->timing_summary();
    summary_.particleDataPrepareSeconds += particleTiming.dataPrepareSeconds;
    summary_.particleSeedSeconds += particleTiming.seedParticleSeconds;
    summary_.particleRoughSearchSeconds += particleTiming.roughSearchSeconds;
    summary_.particleRoughSelectSeconds += particleTiming.roughSelectSeconds;
    summary_.particleResampleGenerateSeconds +=
        particleTiming.resampleGenerateSeconds;
    summary_.particleResampleSearchSeconds +=
        particleTiming.resampleSearchSeconds;
    summary_.particleResampleSelectSeconds +=
        particleTiming.resampleSelectSeconds;
    summary_.particleFineSearchSeconds += particleTiming.fineSearchSeconds;
    summary_.particleFinalSelectSeconds += particleTiming.finalSelectSeconds;
    summary_.lastParticleMovingSampleCount =
        particleTiming.movingSampleCount;
    summary_.lastParticleInitialCount =
        particleTiming.initialParticleCount;
    summary_.lastParticleRoughSelectedCount =
        particleTiming.roughSelectedParticleCount;
    summary_.lastParticleResampleCount =
        particleTiming.resampleParticleCount;
    summary_.lastParticleResampleSelectedCount =
        particleTiming.resampleSelectedParticleCount;
    summary_.lastParticleFineCount =
        particleTiming.fineParticleCount;

    const Eigen::Matrix4f currentToReference = currentToReferenceRt.matrixf();
    const double residual =
        static_cast<double>(particleTrack_->get_the_min_residual());
    result.roughResidual = residual;
    result.correspondenceCount =
        std::min(fixedValidPointCount,
                 movingValidPointCount);
    summary_.lastResidual = residual;
    summary_.lastSupportCount = result.correspondenceCount;

    if (!std::isfinite(residual) ||
        (residual <= 0.0 &&
         currentToReference.isApprox(Eigen::Matrix4f::Identity(), 1.0e-6F))) {
        ++summary_.failedCount;
        return failWithValue(
            result,
            TrackingStatusCode::ComputeFailed,
            "coarse particle alignment did not produce a valid pose");
    }

    result.status = TrackingStatusCode::Ok;
    result.pose = request.reference.orderedReferencePose * currentToReference;
    result.poseValid = true;
    result.confidence = std::clamp(
        1.0 - residual / std::max(options_.residualConfidenceScaleMm, 1.0e-6),
        0.0,
        1.0);
    ++summary_.successCount;
    return TrackingResult<CoarseAlignmentResult>::success(result);
}

const LegacyRaycastParticleCoarseAlignerOptions&
LegacyRaycastParticleCoarseAligner::options() const noexcept
{
    return options_;
}

const LegacyRaycastParticleCoarseAlignerSummary&
LegacyRaycastParticleCoarseAligner::summary() const noexcept
{
    return summary_;
}

} // namespace aidite::slam::tracking_v3
