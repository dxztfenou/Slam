#include "TrackingV3/Coarse/GpuCoarseAligners.h"

#include "TrackingV3/Coarse/CoarsePointCloudExtractor.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "GpuCoarseAligner";

bool poseFinite(const Eigen::Matrix4f& pose) noexcept
{
    return pose.array().isFinite().all();
}

Eigen::Matrix4f invertRigidPose(const Eigen::Matrix4f& pose) noexcept
{
    Eigen::Matrix4f inv = Eigen::Matrix4f::Identity();
    const Eigen::Matrix3f rt = pose.block<3, 3>(0, 0).transpose();
    inv.block<3, 3>(0, 0) = rt;
    inv.block<3, 1>(0, 3) = -(rt * pose.block<3, 1>(0, 3));
    return inv;
}

Eigen::Matrix4f orthonormalizeRigidPose(const Eigen::Matrix4f& pose) noexcept
{
    Eigen::Matrix3d R = pose.block<3, 3>(0, 0).cast<double>();
    Eigen::Quaterniond q(R);
    if (q.coeffs().allFinite() && q.norm() > 1.0e-9) {
        q.normalize();
        R = q.toRotationMatrix();
    } else {
        R = Eigen::Matrix3d::Identity();
    }
    Eigen::Matrix4f out = Eigen::Matrix4f::Identity();
    out.block<3, 3>(0, 0) = R.cast<float>();
    out.block<3, 1>(0, 3) = pose.block<3, 1>(0, 3);
    return out;
}

double rotationAngleRad(const Eigen::Matrix3f& rotation) noexcept
{
    const double trace = static_cast<double>(rotation.trace());
    const double cosAngle = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cosAngle);
}

TrackingResult<CoarseAlignmentResult> failWithValue(
    CoarseAlignmentResult value,
    TrackingStatusCode code,
    const char* reason)
{
    auto failure = TrackingResult<CoarseAlignmentResult>::failure(code, kModule, reason);
    failure.value = std::move(value);
    return failure;
}

} // namespace

const char* coarseAlignerModeName(CoarseAlignerMode mode) noexcept
{
    switch (mode) {
    case CoarseAlignerMode::GpuNdt:
        return "ndt";
    case CoarseAlignerMode::GpuFcgf:
        return "fcgf";
    case CoarseAlignerMode::GpuNdtThenFcgf:
        return "ndtThenFcgf";
    case CoarseAlignerMode::LegacyParticle:
    default:
        return "legacyParticle";
    }
}

GpuCoarseAligner::GpuCoarseAligner(GpuCoarseAlignerOptions options)
    : options_(std::move(options))
{
    if (options_.mode == CoarseAlignerMode::GpuNdt ||
        options_.mode == CoarseAlignerMode::GpuNdtThenFcgf) {
        ndtSolver_ = std::make_unique<CudaNdtSolver>(options_.ndt);
    }
    if (options_.mode == CoarseAlignerMode::GpuFcgf ||
        options_.mode == CoarseAlignerMode::GpuNdtThenFcgf) {
        fcgfRegistrator_ = std::make_unique<FcgfPairRegistrator>(options_.fcgf);
    }
}

GpuCoarseAligner::~GpuCoarseAligner() = default;

const char* GpuCoarseAligner::modeName() const noexcept
{
    return coarseAlignerModeName(options_.mode);
}

void GpuCoarseAligner::warmUp()
{
    if (ndtSolver_) {
        (void)ndtSolver_->ensureAllocated();
    }
}

TrackingResult<CoarseAlignmentResult> GpuCoarseAligner::align(
    const CoarseAlignmentRequest& request)
{
    const auto tStart = std::chrono::steady_clock::now();
    const auto finishTiming = [&]() noexcept {
        stats_.totalAlignSeconds +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count();
    };

    CoarseAlignmentResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::InvalidInput;
    result.referenceSource = request.reference.source;
    result.referenceFrameId = request.reference.frameId;
    switch (options_.mode) {
    case CoarseAlignerMode::GpuNdt:
        result.source = CoarseAlignmentSource::GpuNdt;
        break;
    case CoarseAlignerMode::GpuFcgf:
        result.source = CoarseAlignmentSource::GpuFcgf;
        break;
    case CoarseAlignerMode::GpuNdtThenFcgf:
    default:
        result.source = CoarseAlignmentSource::GpuNdtThenFcgf;
        break;
    }

    ++stats_.attemptCount;
    stats_.lastResidual = 0.0;
    stats_.lastSupportCount = 0;
    stats_.lastInlierRatio = 0.0;

    const bool orderedReferenceSource =
        request.reference.source == ReferenceSource::TsdfRaycast ||
        request.reference.source == ReferenceSource::Cached;
    if (request.frame == nullptr ||
        !request.reference.orderedReferencePoseValid ||
        !poseFinite(request.reference.orderedReferencePose) ||
        !orderedReferenceSource) {
        ++stats_.skippedInputCount;
        finishTiming();
        return failWithValue(
            std::move(result),
            TrackingStatusCode::InvalidInput,
            "gpu coarse alignment requires an ordered reference");
    }

    const bool preferNdtFirst =
        ndtSolver_ != nullptr &&
        (options_.mode == CoarseAlignerMode::GpuNdt ||
         options_.mode == CoarseAlignerMode::GpuNdtThenFcgf);
    const int maxTargetExtract = preferNdtFirst
        ? options_.ndt.maxTargetPoints
        : options_.fcgf.maxPointsPerCloud;
    const int maxSourceExtract = preferNdtFirst
        ? options_.ndt.maxSourcePoints
        : options_.fcgf.maxPointsPerCloud;

    auto fixedCloudRes = extractCoarsePointCloudFromReference(request.reference, maxTargetExtract);
    if (!fixedCloudRes) {
        ++stats_.skippedInputCount;
        finishTiming();
        return failWithValue(
            std::move(result),
            fixedCloudRes.code,
            fixedCloudRes.error.reason.c_str());
    }
    auto movingCloudRes = extractCoarsePointCloudFromFrame(*request.frame, maxSourceExtract);
    if (!movingCloudRes) {
        ++stats_.skippedInputCount;
        finishTiming();
        return failWithValue(
            std::move(result),
            movingCloudRes.code,
            movingCloudRes.error.reason.c_str());
    }

    const ExtractedPointCloud& fixedCloud = fixedCloudRes.value;
    const ExtractedPointCloud& movingCloud = movingCloudRes.value;
    result.attempted = true;
    result.nativeReferenceUsed = fixedCloud.usedNativeReference;
    result.fixedValidCount = fixedCloud.validPointCount;
    result.movingValidCount = movingCloud.validPointCount;

    // 按 predictedPose 计算 initial_currentToReference 初值（仅在有连续先验时注入）。
    Eigen::Matrix4f predictedCurrentToRef = Eigen::Matrix4f::Identity();
    bool hasPredictedGuess = false;
    if (request.predictedPoseValid && poseFinite(request.predictedPose)) {
        const Eigen::Matrix4f rel =
            invertRigidPose(request.reference.orderedReferencePose) * request.predictedPose;
        if (poseFinite(rel)) {
            predictedCurrentToRef = rel;
            hasPredictedGuess = true;
            result.predictedSearchCenterUsed = true;
            result.predictedSearchCenterSource = request.predictedPoseSource;
            result.predictedSearchCenterStepMm = static_cast<double>(rel.block<3, 1>(0, 3).norm());
            result.predictedSearchCenterStepRad = rotationAngleRad(rel.block<3, 3>(0, 0));
        }
    }

    const auto acceptTransform = [&](const Eigen::Matrix4f& currentToRef,
                                     CoarseAlignmentSource usedSource,
                                     double residualMm,
                                     int correspondences,
                                     double inlierRatio,
                                     double confidence) {
        result.status = TrackingStatusCode::Ok;
        result.source = usedSource;
        result.pose = orthonormalizeRigidPose(request.reference.orderedReferencePose * currentToRef);
        result.poseValid = poseFinite(result.pose);
        result.roughResidual = residualMm;
        result.correspondenceCount = correspondences;
        result.confidence = std::clamp(confidence, 0.0, 0.99);
        stats_.lastResidual = residualMm;
        stats_.lastSupportCount = correspondences;
        stats_.lastInlierRatio = inlierRatio;
        ++stats_.successCount;
        finishTiming();
        return TrackingResult<CoarseAlignmentResult>::success(std::move(result));
    };

    const bool tryNdtFirst =
        ndtSolver_ != nullptr &&
        (options_.mode == CoarseAlignerMode::GpuNdt ||
         (options_.mode == CoarseAlignerMode::GpuNdtThenFcgf &&
          (!hasPredictedGuess ||
           result.predictedSearchCenterStepMm <= options_.cascadeFcgfFallbackMaxPredictedStepMm)));

    if (tryNdtFirst) {
        CudaNdtRequest ndtReq;
        ndtReq.targetXyz = fixedCloud.xyz.data();
        ndtReq.targetCount = fixedCloud.validPointCount;
        ndtReq.sourceXyz = movingCloud.xyz.data();
        ndtReq.sourceCount = movingCloud.validPointCount;
        ndtReq.initialCurrentToTarget = predictedCurrentToRef;
        ndtReq.hasInitialGuess = hasPredictedGuess;
        ndtReq.targetCentroid = fixedCloud.centroid;
        ndtReq.sourceCentroid = movingCloud.centroid;

        const CudaNdtResult ndtRes = ndtSolver_->align(ndtReq);
        const bool ndtAccepted =
            ndtRes.status == TrackingStatusCode::Ok &&
            ndtRes.inlierRatio >= options_.ndt.minInlierRatio &&
            ndtRes.meanResidualMm <= options_.ndt.maxMeanResidualMm;

        if (ndtAccepted) {
            const double scale = std::max(options_.residualConfidenceScaleMm, 0.5);
            const double conf =
                ndtRes.inlierRatio * std::max(0.05, 1.0 - ndtRes.meanResidualMm / scale);
            if (options_.mode == CoarseAlignerMode::GpuNdt || conf >= options_.cascadeNdtMinConfidence) {
                ++stats_.ndtSuccessCount;
                return acceptTransform(
                    ndtRes.currentToTarget,
                    CoarseAlignmentSource::GpuNdt,
                    ndtRes.meanResidualMm,
                    ndtRes.inlierCount,
                    ndtRes.inlierRatio,
                    conf);
            }
        }
        if (options_.mode == CoarseAlignerMode::GpuNdt) {
            result.roughResidual = ndtRes.meanResidualMm;
            result.correspondenceCount = ndtRes.inlierCount;
            stats_.lastResidual = ndtRes.meanResidualMm;
            stats_.lastSupportCount = ndtRes.inlierCount;
            stats_.lastInlierRatio = ndtRes.inlierRatio;
            ++stats_.failedCount;
            finishTiming();
            return failWithValue(
                std::move(result),
                ndtRes.status == TrackingStatusCode::DeviceUnavailable
                    ? TrackingStatusCode::DeviceUnavailable
                    : TrackingStatusCode::ComputeFailed,
                "gpu NDT coarse alignment did not meet inlier/residual threshold");
        }
        ++stats_.ndtFallbackCount;
    }

    if (fcgfRegistrator_ != nullptr) {
        if (!fcgfRegistrator_->available()) {
            ++stats_.failedCount;
            finishTiming();
            return failWithValue(
                std::move(result),
                TrackingStatusCode::DeviceUnavailable,
                fcgfRegistrator_->error().empty()
                    ? "gpu FCGF coarse aligner unavailable"
                    : fcgfRegistrator_->error().c_str());
        }
        // 若仅按 NDT 上限抽样且需要回退 FCGF，则按需懒提取高密度点云供 FCGF+FGR 使用。
        const ExtractedPointCloud* fcgfFixedPtr = &fixedCloud;
        const ExtractedPointCloud* fcgfMovingPtr = &movingCloud;
        ExtractedPointCloud denseFixedCloud;
        ExtractedPointCloud denseMovingCloud;
        if (options_.fcgf.maxPointsPerCloud > maxTargetExtract) {
            auto denseFixedRes = extractCoarsePointCloudFromReference(
                request.reference, options_.fcgf.maxPointsPerCloud);
            if (denseFixedRes) {
                denseFixedCloud = std::move(denseFixedRes.value);
                fcgfFixedPtr = &denseFixedCloud;
            }
        }
        if (options_.fcgf.maxPointsPerCloud > maxSourceExtract) {
            auto denseMovingRes = extractCoarsePointCloudFromFrame(
                *request.frame, options_.fcgf.maxPointsPerCloud);
            if (denseMovingRes) {
                denseMovingCloud = std::move(denseMovingRes.value);
                fcgfMovingPtr = &denseMovingCloud;
            }
        }
        const int refKey = request.reference.frameId >= 0 ? request.reference.frameId : -1;
        const FcgfPairMatchResult fcgfRes = fcgfRegistrator_->align(
            refKey,
            fcgfFixedPtr->xyz.data(),
            static_cast<std::size_t>(fcgfFixedPtr->validPointCount),
            fcgfMovingPtr->xyz.data(),
            static_cast<std::size_t>(fcgfMovingPtr->validPointCount));
        if (fcgfRes.ok) {
            const double scale = std::max(options_.residualConfidenceScaleMm, 0.5);
            const double ratio = std::min(
                1.0,
                static_cast<double>(fcgfRes.correspondences) /
                    static_cast<double>(std::max(1, options_.fcgf.minCorrespondences * 3)));
            const double conf =
                std::max(0.15, (1.0 - static_cast<double>(fcgfRes.residualMm) / scale) * (0.5 + 0.5 * ratio));
            ++stats_.fcgfSuccessCount;
            return acceptTransform(
                fcgfRes.targetFromQuery,
                options_.mode == CoarseAlignerMode::GpuFcgf
                    ? CoarseAlignmentSource::GpuFcgf
                    : CoarseAlignmentSource::GpuNdtThenFcgf,
                static_cast<double>(fcgfRes.residualMm),
                fcgfRes.correspondences,
                ratio,
                conf);
        }
        result.roughResidual = static_cast<double>(fcgfRes.residualMm);
        result.correspondenceCount = fcgfRes.correspondences;
        stats_.lastResidual = result.roughResidual;
        stats_.lastSupportCount = result.correspondenceCount;
        ++stats_.failedCount;
        finishTiming();
        return failWithValue(
            std::move(result),
            TrackingStatusCode::ComputeFailed,
            fcgfRes.error.empty()
                ? "gpu FCGF+FGR coarse alignment failed"
                : fcgfRes.error.c_str());
    }

    ++stats_.failedCount;
    finishTiming();
    return failWithValue(
        std::move(result),
        TrackingStatusCode::ComputeFailed,
        "no GPU coarse alignment strategy available");
}

} // namespace aidite::slam::tracking_v3
