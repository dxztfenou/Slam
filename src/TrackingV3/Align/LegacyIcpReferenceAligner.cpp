#include "TrackingV3/Align/LegacyIcpReferenceAligner.h"

#include "DataStructures/PointImage.h"
#include "Tracking/IcpBaseOnCam.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"
#include "TrackingV3/Surface/SurfaceFrame.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LegacyIcpReferenceAligner";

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

double rotationAngleRad(const Eigen::Matrix3f& rotation)
{
    Eigen::AngleAxisf angleAxis(rotation);
    return static_cast<double>(std::abs(angleAxis.angle()));
}

bool finitePose(const Eigen::Matrix4f& pose) noexcept
{
    return pose.allFinite();
}

RigidMatrix rigidFromEigen(const Eigen::Matrix4f& pose)
{
    RigidMatrix rt;
    rt.set_rotation(pose.block<3, 3>(0, 0).cast<double>());
    rt.set_translation(pose.block<3, 1>(0, 3).cast<double>());
    return rt;
}

struct PoseUpdateMetrics {
    double translationMm = 0.0;
    double rotationRad = 0.0;
};

PoseUpdateMetrics poseUpdateMetricsFromInitial(
    const Eigen::Matrix4f& refinedPose,
    const Eigen::Matrix4f& initialPose)
{
    PoseUpdateMetrics metrics;
    const Eigen::Matrix4f update = refinedPose * initialPose.inverse();
    metrics.translationMm =
        static_cast<double>(update.block<3, 1>(0, 3).norm());
    metrics.rotationRad = rotationAngleRad(update.block<3, 3>(0, 0));
    return metrics;
}

LegacyPointImageTensorBuildOptions pointImageBuildOptions(
    const LegacyIcpReferenceAlignerOptions& options)
{
    LegacyPointImageTensorBuildOptions buildOptions;
    buildOptions.sampleX = 1;
    buildOptions.sampleY = 1;
    buildOptions.leftUpCoor = options.leftUpCoor;
    buildOptions.noValidPointsReason =
        "legacy ICP reference frame has no valid points";
    return buildOptions;
}

const PointImage* nativeLegacyPointImageReference(
    const LegacyIcpReferenceAlignmentRequest& request) noexcept
{
    if (request.nativeReferenceViewKind !=
            ReferenceNativeViewKind::LegacyPointImage ||
        request.nativeReferenceView == nullptr) {
        return nullptr;
    }
    return static_cast<const PointImage*>(request.nativeReferenceView);
}

int countBoxDepthValidPoints(const PointImage& pointImage,
                             const Eigen::Vector2f& boxDepth,
                             bool useBoxDepth)
{
    if (!useBoxDepth) {
        return std::max(pointImage.count_vaildNum(), 0);
    }
    if (boxDepth(1) < 0.0F || boxDepth(1) < boxDepth(0)) {
        return 0;
    }

    int count = 0;
    const std::size_t pointCount = pointImage.get_vn();
    for (std::size_t pointIndex = 0; pointIndex < pointCount; ++pointIndex) {
        const Eigen::Vector3f& point = pointImage.get_vCoord(pointIndex);
        if (point.z() > 1.0e-6F &&
            point.z() >= boxDepth(0) &&
            point.z() <= boxDepth(1)) {
            ++count;
        }
    }
    return count;
}

} // namespace

LegacyIcpReferenceAligner::LegacyIcpReferenceAligner(
    LegacyIcpReferenceAlignerOptions options)
    : options_(options)
{
}

LegacyIcpReferenceAligner::~LegacyIcpReferenceAligner() = default;

TrackingResult<LegacyIcpReferenceAlignmentResult>
LegacyIcpReferenceAligner::align(
    const LegacyIcpReferenceAlignmentRequest& request)
{
    LegacyIcpReferenceAlignmentResult result;
    result.pose = request.initialPose;

    const PointImage* nativeFixedReference =
        nativeLegacyPointImageReference(request);
    if (request.currentFrame == nullptr ||
        (request.referenceFrame == nullptr && nativeFixedReference == nullptr) ||
        !request.referencePoseValid ||
        !request.initialPoseValid) {
        auto failure =
            TrackingResult<LegacyIcpReferenceAlignmentResult>::failure(
                TrackingStatusCode::InvalidInput,
                kModule,
                "legacy ICP reference alignment requires current, reference, and initial poses");
        failure.value = result;
        return failure;
    }

    const LegacyPointImageTensorBuildOptions buildOptions =
        pointImageBuildOptions(options_);
    LegacyPointImageTensorBuild fixedPointImage;
    const PointImage* fixedPointImageForIcp = nullptr;
    {
        ScopedSeconds timer(result.fixedPointImageSeconds);
        if (nativeFixedReference != nullptr) {
            fixedPointImage.validPointCount =
                std::max(nativeFixedReference->count_vaildNum(), 0);
            if (fixedPointImage.validPointCount <= 0) {
                auto failure =
                    TrackingResult<LegacyIcpReferenceAlignmentResult>::failure(
                        TrackingStatusCode::InvalidInput,
                        kModule,
                        "native legacy ICP reference frame has no valid points");
                failure.value = result;
                return failure;
            }
            fixedPointImageForIcp = nativeFixedReference;
        } else {
            auto builtFixedPointImage =
                buildLegacyPointImageFromSurfaceFrame(*request.referenceFrame,
                                                      buildOptions);
            if (!builtFixedPointImage) {
                auto failure =
                    TrackingResult<LegacyIcpReferenceAlignmentResult>::failure(
                        builtFixedPointImage.code,
                        kModule,
                        builtFixedPointImage.error.reason,
                        builtFixedPointImage.error.legacyCode);
                failure.value = result;
                return failure;
            }
            fixedPointImage = std::move(builtFixedPointImage.value);
            fixedPointImageForIcp = &fixedPointImage.pointImage;
        }
    }

    LegacyPointImageTensorBuild movingPointImage;
    {
        ScopedSeconds timer(result.movingPointImageSeconds);
        auto builtMovingPointImage =
            buildLegacyPointImageFromSurfaceFrame(*request.currentFrame,
                                                  buildOptions);
        if (!builtMovingPointImage) {
            auto failure =
                TrackingResult<LegacyIcpReferenceAlignmentResult>::failure(
                    builtMovingPointImage.code,
                    kModule,
                    builtMovingPointImage.error.reason,
                    builtMovingPointImage.error.legacyCode);
            failure.value = result;
            return failure;
        }
        movingPointImage = std::move(builtMovingPointImage.value);
    }

    if (!icp_) {
        icp_ = std::make_unique<IcpBaseOnCam>(
            std::max(options_.iterations, 1),
            std::max(options_.fixedIterations, 0),
            options_.distanceMm,
            options_.residualThresholdMm,
            options_.rataRay,
            std::string{},
            options_.corrDeleteRatio,
            std::max(options_.codeNum, 1),
            options_.residualThresholdMaxMm,
            options_.rataRayMax);
    }

    RigidMatrix initialCurrentToReference =
        rigidFromEigen(request.referencePose.inverse() * request.initialPose);
    const Eigen::Matrix4f initialCurrentToReferencePose =
        initialCurrentToReference.matrixf();
    result.initialCurrentToReferencePose = initialCurrentToReferencePose;
    result.initialCurrentToReferencePoseValid = finitePose(
        initialCurrentToReferencePose);
    result.fixedValidCount = fixedPointImage.validPointCount;
    result.movingValidCount = movingPointImage.validPointCount;
    result.movingBoxDepthValidCount =
        countBoxDepthValidPoints(movingPointImage.pointImage,
                                 options_.viewBoxMm,
                                 options_.useBoxDepth);
    result.initialStepTranslationMm =
        static_cast<double>(
            initialCurrentToReferencePose.block<3, 1>(0, 3).norm());
    result.initialStepRotationRad =
        rotationAngleRad(initialCurrentToReferencePose.block<3, 3>(0, 0));

    RigidMatrix refinedCurrentToReference;
    refinedCurrentToReference.set_identity();
    RetVal ret = RetVal_OK;
    {
        ScopedSeconds timer(result.icpCoreSeconds);
        ret = icp_->realTime_icp_and_check_teeth(
            *fixedPointImageForIcp,
            movingPointImage.pointImage,
            refinedCurrentToReference,
            initialCurrentToReference,
            request.frameId,
            options_.viewBoxMm,
            false,
            options_.useBoxDepth,
            false);
    }
    result.coreInvoked = true;
    result.coreRetVal = static_cast<int>(icp_->get_last_teeth_core_ret());
    result.postCheckRetVal =
        static_cast<int>(icp_->get_last_teeth_post_check_ret());
    result.firstIterationCorrespondenceCount =
        icp_->get_first_iteration_correspondence_count();
    result.refinedCurrentToReferencePose =
        refinedCurrentToReference.matrixf();
    result.refinedCurrentToReferencePoseValid = finitePose(
        result.refinedCurrentToReferencePose);

    {
        ScopedSeconds timer(result.resultReadSeconds);
        const Eigen::Vector3f corrPar = icp_->get_corr_par();
        const int corrCount =
            std::max(0, static_cast<int>(std::lround(corrPar[0])));
        const double residual = static_cast<double>(icp_->get_residual());
        const bool stable = icp_->get_isStable_icp();
        result.pose =
            request.referencePose * refinedCurrentToReference.matrixf();
        result.residual = std::isfinite(residual) ? residual : 1.0e6;
        result.correspondenceCount = corrCount;
        result.finalCorrespondenceCount = corrCount;
        result.overlap = movingPointImage.validPointCount > 0
            ? static_cast<double>(corrCount) /
                  static_cast<double>(movingPointImage.validPointCount)
            : 0.0;
        result.iterationCount = std::max(options_.iterations, 1);
        result.candidateValid = ret == RetVal_OK && stable;
        result.retVal = static_cast<int>(ret);
        result.stable = stable;
        const PoseUpdateMetrics update =
            poseUpdateMetricsFromInitial(result.pose, request.initialPose);
        result.poseUpdateTranslationMm = update.translationMm;
        result.poseUpdateRotationRad = update.rotationRad;
    }

    if (ret != RetVal_OK || !result.stable) {
        auto failure =
            TrackingResult<LegacyIcpReferenceAlignmentResult>::failure(
                TrackingStatusCode::ComputeFailed,
                kModule,
                "legacy ICP reference alignment failed legacy quality checks",
                static_cast<int>(ret));
        failure.value = result;
        return failure;
    }

    return TrackingResult<LegacyIcpReferenceAlignmentResult>::success(result);
}

} // namespace aidite::slam::tracking_v3
