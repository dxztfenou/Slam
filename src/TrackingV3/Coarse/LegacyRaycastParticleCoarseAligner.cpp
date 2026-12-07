#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"

#include "DataStructures/PointImage.h"
#include "Tracking/ParticleTrack.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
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

struct PointImageFingerprint {
    int slotCount = 0;
    int particleValidCount = 0;
    uint64_t metadata = 0;
    uint64_t positions = 0;
    uint64_t normals = 0;
    uint64_t weights = 0;
    uint64_t combined = 0;
};

uint64_t appendFingerprint(uint64_t hash, uint64_t value) noexcept
{
    constexpr uint64_t kPrime = 1099511628211ULL;
    for (int byte = 0; byte < 8; ++byte) {
        hash ^= (value >> (byte * 8)) & 0xffULL;
        hash *= kPrime;
    }
    return hash;
}

uint64_t floatBits(float value) noexcept
{
    uint32_t bits = 0U;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

uint64_t doubleBits(double value) noexcept
{
    uint64_t bits = 0U;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

uint64_t appendVector3Fingerprint(uint64_t hash,
                                  const Eigen::Vector3f& value) noexcept
{
    hash = appendFingerprint(hash, floatBits(value.x()));
    hash = appendFingerprint(hash, floatBits(value.y()));
    return appendFingerprint(hash, floatBits(value.z()));
}

PointImageFingerprint pointImageFingerprint(const PointImage& pointImage,
                                            bool movingInput) noexcept
{
    constexpr uint64_t kOffset = 1469598103934665603ULL;
    PointImageFingerprint result;
    result.slotCount = static_cast<int>(pointImage.get_vn());

    result.metadata = kOffset;
    result.metadata = appendFingerprint(
        result.metadata, static_cast<uint64_t>(pointImage.get_image_width()));
    result.metadata = appendFingerprint(
        result.metadata, static_cast<uint64_t>(pointImage.get_image_height()));
    result.metadata = appendFingerprint(
        result.metadata, static_cast<uint64_t>(pointImage.get_sampleX()));
    result.metadata = appendFingerprint(
        result.metadata, static_cast<uint64_t>(pointImage.get_sampleY()));
    const Eigen::Vector2f& leftUp = pointImage.get_leftupcoor();
    result.metadata = appendFingerprint(result.metadata, floatBits(leftUp.x()));
    result.metadata = appendFingerprint(result.metadata, floatBits(leftUp.y()));
    const CameraInParam& camera = pointImage.get_camPar();
    result.metadata = appendFingerprint(result.metadata,
                                        doubleBits(camera.get_fx()));
    result.metadata = appendFingerprint(result.metadata,
                                        doubleBits(camera.get_fy()));
    result.metadata = appendFingerprint(result.metadata,
                                        doubleBits(camera.get_cx()));
    result.metadata = appendFingerprint(result.metadata,
                                        doubleBits(camera.get_cy()));

    result.positions = kOffset;
    result.normals = kOffset;
    result.weights = kOffset;
    const auto& positions = pointImage.get_vCoords();
    const auto& normals = pointImage.get_vNrvs();
    const auto& weights = pointImage.get_vWeights();
    for (int index = 0; index < result.slotCount; ++index) {
        const std::size_t slot = static_cast<std::size_t>(index);
        const Eigen::Vector3f& point = positions[slot];
        const Eigen::Vector3f normal = slot < normals.size()
            ? normals[slot]
            : Eigen::Vector3f::Zero();
        const float weight = slot < weights.size() ? weights[slot] : 0.0F;
        result.positions = appendVector3Fingerprint(result.positions, point);
        result.normals = appendVector3Fingerprint(result.normals, normal);
        result.weights = appendFingerprint(result.weights, floatBits(weight));

        const bool valid = std::abs(point.z()) >= 1.0e-5F &&
            !std::isnan(point.z()) &&
            std::abs(normal.z()) >= 1.0e-5F &&
            !std::isnan(normal.z()) &&
            (!movingInput || !std::isnan(weight));
        if (valid) {
            ++result.particleValidCount;
        }
    }

    result.combined = kOffset;
    result.combined = appendFingerprint(result.combined, result.metadata);
    result.combined = appendFingerprint(result.combined, result.positions);
    result.combined = appendFingerprint(result.combined, result.normals);
    result.combined = appendFingerprint(result.combined, result.weights);
    result.combined = appendFingerprint(
        result.combined, static_cast<uint64_t>(result.particleValidCount));
    return result;
}

void capturePointImageFingerprint(const PointImageFingerprint& fixed,
                                  const PointImageFingerprint& moving,
                                  CoarseAlignmentResult& result) noexcept
{
    result.fixedPointImageSlotCount = fixed.slotCount;
    result.fixedParticleValidCount = fixed.particleValidCount;
    result.fixedPointImageMetadataFingerprint = fixed.metadata;
    result.fixedPointImagePositionFingerprint = fixed.positions;
    result.fixedPointImageNormalFingerprint = fixed.normals;
    result.fixedPointImageWeightFingerprint = fixed.weights;
    result.fixedPointImageFingerprint = fixed.combined;
    result.movingPointImageSlotCount = moving.slotCount;
    result.movingParticleValidCount = moving.particleValidCount;
    result.movingPointImageMetadataFingerprint = moving.metadata;
    result.movingPointImagePositionFingerprint = moving.positions;
    result.movingPointImageNormalFingerprint = moving.normals;
    result.movingPointImageWeightFingerprint = moving.weights;
    result.movingPointImageFingerprint = moving.combined;
}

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

    const bool orderedReferenceSource =
        request.reference.source == ReferenceSource::TsdfRaycast ||
        request.reference.source == ReferenceSource::Cached;
    if (request.frame == nullptr ||
        (nativeFixedReference == nullptr &&
         request.reference.orderedReferenceFrame == nullptr) ||
        !request.reference.orderedReferencePoseValid ||
        !orderedReferenceSource) {
        ++summary_.skippedInputCount;
        return failWithValue(
            result,
            TrackingStatusCode::InvalidInput,
            "coarse particle alignment requires an ordered reference");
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
    result.nativeReferenceUsed = nativeFixedReference != nullptr;
    result.fixedValidCount = fixedValidPointCount;
    result.movingValidCount = movingValidPointCount;
    capturePointImageFingerprint(pointImageFingerprint(*fixedReference, false),
                                 pointImageFingerprint(*movingFrame, true),
                                 result);

    if (!particleTrack_) {
        particleTrack_ = makeLegacyParticleTrack(options_);
    }

    std::optional<RigidMatrix> predictedSearchCenter;
    std::vector<RigidMatrix> predictedGuideParticles;
    if (options_.usePredictedPoseSearchCenter &&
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
                result.predictedSearchCenterUsed = true;
                result.predictedSearchCenterSource =
                    request.predictedPoseSource;
                result.predictedSearchCenterStepMm =
                    summary_.lastPredictedPoseStepMm;
                result.predictedSearchCenterStepRad =
                    summary_.lastPredictedPoseStepRad;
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

CoarseAlignerStats LegacyRaycastParticleCoarseAligner::coarseStats() const noexcept
{
    CoarseAlignerStats stats;
    stats.attemptCount = summary_.attemptCount;
    stats.successCount = summary_.successCount;
    stats.failedCount = summary_.failedCount;
    stats.skippedInputCount = summary_.skippedInputCount;
    stats.totalAlignSeconds = summary_.totalAlignSeconds;
    stats.lastResidual = summary_.lastResidual;
    stats.lastSupportCount = summary_.lastSupportCount;
    return stats;
}

} // namespace aidite::slam::tracking_v3
