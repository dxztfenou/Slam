#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"

#include "DataStructures/PointImage.h"
#include "Tracking/ParticleTrack.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <thread>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LegacyRaycastParticleCoarseAligner";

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
        auto builtFixedPointImage =
            buildLegacyPointImageFromSurfaceTensor(
                *request.reference.orderedReferenceFrame,
                pointImageBuildOptions(options_));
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
    auto builtMovingPointImage =
        buildLegacyPointImageFromSurfaceTensor(
            *request.frame,
            pointImageBuildOptions(options_));
    if (!builtMovingPointImage) {
        ++summary_.failedCount;
        return failWithValue(result,
                             builtMovingPointImage.code,
                             builtMovingPointImage.error.reason.c_str());
    }
    LegacyPointImageTensorBuild movingPointImage =
        std::move(builtMovingPointImage.value);
    const PointImage* movingFrame = &movingPointImage.pointImage;
    const int movingValidPointCount = movingPointImage.validPointCount;

    if (!particleTrack_) {
        particleTrack_ = makeLegacyParticleTrack(options_);
    }

    RigidMatrix currentToReferenceRt;
    currentToReferenceRt.set_identity();
    particleTrack_->partical_track_teeth(*fixedReference,
                                         *movingFrame,
                                         currentToReferenceRt,
                                         request.frameId);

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
