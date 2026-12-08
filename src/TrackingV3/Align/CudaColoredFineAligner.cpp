#include "TrackingV3/Align/CudaColoredFineAligner.h"
#include "TrackingV3/Coarse/CudaNdtCoarseAligner.h"

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
#include "TrackingV3/Align/CudaColoredFineKernelApi.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Reference/MatureSurfaceAnchorIndex.h"
#include "TrackingV3/Surface/SurfaceFrame.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#endif

namespace aidite::slam::tracking_v3 {

CudaColoredFineAligner::CudaColoredFineAligner(const CudaTsdfSurfaceState* state) noexcept
    : state_(state)
{
}

CudaColoredFineAligner::~CudaColoredFineAligner()
{
#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    cuda_colored_detail::destroyWorkspace(workspace_);
#endif
}

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
namespace {
using namespace cuda_colored_detail;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Fit = std::array<double, MetricCount>;

FrameView makeView(const SurfaceFrame* frame)
{
    FrameView view;
    if (!frame) {
        return view;
    }
    const auto& storage = frame->storage();
    const auto positions = storage.tensor(SurfaceAttributeKey::Positions);
    if (!positions || positions.value->rank() != 3 ||
        positions.value->scalarType() != SurfaceScalarType::Float32 ||
        positions.value->dim(2) < 3 ||
        positions.value->dim(2) > std::numeric_limits<int>::max()) {
        return view;
    }
    const auto& xyz = *positions.value;
    if (xyz.dim(0) < 1 || xyz.dim(1) < 1 ||
        xyz.dim(0) > std::numeric_limits<int>::max() / xyz.dim(1)) {
        return view;
    }
    view.xyz = static_cast<const float*>(xyz.data());
    view.width = static_cast<int>(xyz.dim(1));
    view.height = static_cast<int>(xyz.dim(0));
    view.count = view.width * view.height;
    view.xyzStride = static_cast<int>(xyz.dim(2));
    const auto aligned = [&](SurfaceAttributeKey key, SurfaceScalarType type,
                             int channels) -> const SurfaceTensor* {
        const auto t = storage.tensor(key);
        return t && t.value->rank() == 3 && t.value->scalarType() == type &&
            t.value->dim(0) == view.height && t.value->dim(1) == view.width &&
            t.value->dim(2) == channels ? t.value : nullptr;
    };
    if (const auto* n = aligned(SurfaceAttributeKey::Normals, SurfaceScalarType::Float32, 3)) {
        view.normals = static_cast<const float*>(n->data());
        view.normalStride = 3;
    }
    if (const auto* v = aligned(SurfaceAttributeKey::Validity, SurfaceScalarType::UInt8, 1)) {
        view.validity = static_cast<const unsigned char*>(v->data());
    }
    if (const auto* c = aligned(SurfaceAttributeKey::Colors, SurfaceScalarType::UInt8, 3)) {
        view.colors = static_cast<const unsigned char*>(c->data());
    }
    if (frame->camera().valid) {
        view.fx = static_cast<float>(frame->camera().fx);
        view.fy = static_cast<float>(frame->camera().fy);
        view.cx = static_cast<float>(frame->camera().cx);
        view.cy = static_cast<float>(frame->camera().cy);
    }
    return view;
}

Eigen::Isometry3d rigidPose(const Eigen::Matrix4f& input)
{
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = Eigen::Quaterniond(input.block<3, 3>(0, 0).cast<double>())
                        .normalized().toRotationMatrix();
    pose.translation() = input.block<3, 1>(0, 3).cast<double>();
    return pose;
}

Eigen::Isometry3d invertRigidPose(const Eigen::Isometry3d& pose)
{
    Eigen::Isometry3d inv = Eigen::Isometry3d::Identity();
    inv.linear() = pose.linear().transpose();
    inv.translation() = -(inv.linear() * pose.translation());
    return inv;
}

bool supportsProjection(const FrameView& target)
{
    return target.xyz && target.normals && target.fx > 0.0F && target.fy > 0.0F;
}

Eigen::Isometry3d applyCenteredStep(const Eigen::Isometry3d& pose,
                                    const Eigen::Vector3d& localCenter,
                                    const Vector6& delta)
{
    Eigen::Isometry3d updated = pose;
    const double angle = delta.tail<3>().norm();
    if (angle > 1.0e-12) {
        const Eigen::Quaterniond change(Eigen::AngleAxisd(angle, delta.tail<3>() / angle));
        updated.linear() = (change * Eigen::Quaterniond(pose.linear())).normalized().toRotationMatrix();
    }
    updated.translation() = pose * localCenter + delta.head<3>() - updated.linear() * localCenter;
    return updated;
}

template<std::size_t N>
std::array<double, N> sumBlocks(const std::array<double, N * kBlocks>& blocks)
{
    std::array<double, N> result{};
    for (int block = 0; block < kBlocks; ++block) {
        for (std::size_t column = 0; column < N; ++column) {
            result[column] += blocks[block * N + column];
        }
    }
    return result;
}

bool evaluateFit(Workspace* workspace, const Eigen::Isometry3d& pose,
                 const Eigen::Vector3d& center, Evaluation input, Fit& fit)
{
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 4; ++c) {
            input.pose[r * 4 + c] = static_cast<float>(pose.matrix()(r, c));
        }
        input.center[r] = static_cast<float>(center[r]);
    }
    std::array<double, kBlocks * MetricCount> blocks;
    if (!evaluate(workspace, input, blocks.data())) {
        return false;
    }
    fit = sumBlocks<MetricCount>(blocks);
    return true;
}

double overlapOf(const Fit& fit)
{
    return fit[GeometryCount] / std::max(1.0, fit[SourceCount]);
}

bool sufficient(const Fit& fit, int minCount)
{
    return fit[GeometryCount] >= minCount && overlapOf(fit) >= 0.35 &&
        std::isfinite(fit[Cost]);
}

double geometricRms(const Fit& fit)
{
    return std::sqrt(fit[GeometrySquared] / std::max(1.0, fit[GeometryCount]));
}

Matrix6 poseHessian(const Fit& fit)
{
    Matrix6 h;
    int k = 0;
    for (int r = 0; r < 6; ++r) {
        for (int c = r; c < 6; ++c) {
            h(c, r) = h(r, c) = fit[k++];
        }
    }
    return h;
}

TrackingStatusCode optimize(Workspace* workspace, Evaluation input,
                            const PriorPoseFineAlignerOptions& options,
                            const Eigen::Vector3d& center, Eigen::Isometry3d& pose,
                            Fit& fit, int& steps)
{
    steps = 1; // A stationary but verified solution has one evaluation.
    const int minCount = std::max(64, options.minCorrespondences);
    if (!evaluateFit(workspace, pose, pose * center, input, fit)) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    if (!sufficient(fit, minCount)) {
        return TrackingStatusCode::ComputeFailed;
    }
    const double initialSupport = fit[GeometryCount];
    double lambda = 0.004;
    for (int iter = 0; iter < options.coloredIterations; ++iter) {
        Matrix6 h = poseHessian(fit);
        Vector6 g = Eigen::Map<const Vector6>(fit.data() + Gradient);
        Eigen::Matrix<double, 6, 2> cross;
        for (int i = 0; i < 6; ++i) {
            cross(i, 0) = fit[ExposureCross + i];
            cross(i, 1) = fit[GainCross + i];
        }
        const double gainPrior = 0.008 * fit[PhotoCount] * input.photoScale * input.photoScale;
        Eigen::Vector2d affineGradient(fit[ExposureGradient],
                                      fit[GainGradient] + gainPrior * input.gain);
        Eigen::Matrix2d affineHessian;
        affineHessian << fit[ExposureHessian], fit[ExposureGain],
                         fit[ExposureGain], fit[GainHessian] + gainPrior;
        Eigen::LDLT<Eigen::Matrix2d> affine;
        const bool optimizeExposure = fit[PhotoCount] > 0.0;
        if (optimizeExposure) {
            affine.compute(affineHessian);
            if (affine.info() != Eigen::Success || !affine.isPositive()) {
                return TrackingStatusCode::ComputeFailed;
            }
            h.noalias() -= cross * affine.solve(cross.transpose());
            g.noalias() -= cross * affine.solve(affineGradient);
        }
        for (int i = 0; i < 6; ++i) {
            const double floor = fit[GeometryCount] * (i < 3 ? 0.01 : 0.20);
            h(i, i) += lambda * std::max(h(i, i), floor);
        }
        Eigen::LDLT<Matrix6> ldlt(h);
        if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
            return TrackingStatusCode::ComputeFailed;
        }
        Vector6 delta = ldlt.solve(-g);
        if (!delta.allFinite()) {
            return TrackingStatusCode::ComputeFailed;
        }
        const double mm = delta.head<3>().norm();
        const double rad = delta.tail<3>().norm();
        delta *= std::min({1.0, 0.65 / std::max(mm, 1.0e-9), 0.045 / std::max(rad, 1.0e-9)});
        auto trial = input;
        if (optimizeExposure) {
            const Eigen::Vector2d update = affine.solve(-affineGradient - cross.transpose() * delta);
            trial.exposure = static_cast<float>(std::clamp(input.exposure + update[0],
                -0.25 * input.photoScale, 0.25 * input.photoScale));
            trial.gain = static_cast<float>(std::clamp(input.gain + update[1], -0.30, 0.30));
        }
        if (mm < options.convergenceTranslationMm && rad < options.convergenceRotationRad &&
            std::abs(trial.exposure - input.exposure) < 0.001 * input.photoScale + 1.0e-8 &&
            std::abs(trial.gain - input.gain) < 0.002) {
            break;
        }
        const auto proposal = applyCenteredStep(pose, center, delta);
        Fit next{};
        if (!evaluateFit(workspace, proposal, proposal * center, trial, next)) {
            return TrackingStatusCode::DeviceUnavailable;
        }
        const auto score = [&](const Fit& value, float gain) {
            return value[Cost] + 0.015 * (value[SourceCount] - value[GeometryCount]) +
                0.5 * gainPrior * gain * gain;
        };
        if (sufficient(next, minCount) && next[GeometryCount] >= 0.90 * initialSupport &&
            next[PhotoCount] >= 0.85 * fit[PhotoCount] &&
            score(next, trial.gain) < score(fit, input.gain)) {
            fit = next;
            pose = proposal;
            input = trial;
            ++steps;
            lambda = std::max(0.003, lambda * 0.5);
        } else {
            lambda *= 8.0;
            if (lambda > 10.0) {
                break;
            }
        }
    }
    return geometricRms(fit) <= 0.20
        ? TrackingStatusCode::Ok : TrackingStatusCode::ComputeFailed;
}

FrameView sampledView(const AnchorSurfaceSamples& samples)
{
    FrameView view;
    view.xyz = samples.xyz.data();
    view.normals = samples.normals.data();
    view.count = samples.size();
    view.xyzStride = view.normalStride = 3;
    return view;
}

bool uploadAnchorGrid(Workspace* workspace, const AnchorSurfaceSamples& target)
{
    NearestGrid grid;
    grid.inverseCellMm = 1.0F / 1.2F;
    Eigen::AlignedBox3f bounds;
    for (int i = 0; i < target.size(); ++i) {
        bounds.extend(Eigen::Map<const Eigen::Vector3f>(target.xyz.data() + 3 * i));
    }
    for (int k = 0; k < 3; ++k) {
        if (!std::isfinite(bounds.sizes()[k]) || bounds.sizes()[k] > 90.0F) return false;
        grid.origin[k] = bounds.min()[k];
        grid.dims[k] = 1 + static_cast<int>(bounds.sizes()[k] * grid.inverseCellMm);
    }
    const int cells = grid.dims[0] * grid.dims[1] * grid.dims[2];
    const auto cellFor = [&](int index) {
        int cell[3];
        for (int axis = 0; axis < 3; ++axis) {
            cell[axis] = std::clamp(static_cast<int>((target.xyz[3 * index + axis] -
                grid.origin[axis]) * grid.inverseCellMm), 0, grid.dims[axis] - 1);
        }
        return (cell[2] * grid.dims[1] + cell[1]) * grid.dims[0] + cell[0];
    };
    std::vector<int> offsets(cells + 1, 0);
    for (int i = 0; i < target.size(); ++i) ++offsets[cellFor(i) + 1];
    for (int i = 1; i <= cells; ++i) offsets[i] += offsets[i - 1];
    auto position = offsets;
    AnchorSurfaceSamples sorted;
    sorted.xyz.resize(target.xyz.size());
    sorted.normals.resize(target.normals.size());
    for (int i = 0; i < target.size(); ++i) {
        const int dst = 3 * position[cellFor(i)]++;
        std::copy_n(target.xyz.data() + 3 * i, 3, sorted.xyz.data() + dst);
        std::copy_n(target.normals.data() + 3 * i, 3, sorted.normals.data() + dst);
    }
    grid.offsets = offsets.data();
    return upload(workspace, sampledView(sorted), true) && uploadGrid(workspace, grid, cells + 1);
}
} // namespace
#endif

bool CudaColoredFineAligner::refineMatureSurface(const MatureSurfaceQuery& query,
                                               const PriorPoseFineAlignerOptions& options,
                                               AlignmentResult& result)
{
#ifndef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    (void)query;
    (void)options;
    (void)result;
    return false;
#else
    if (!state_ || !state_->stats().available || query.targets.empty() || query.source.size() < 128) {
        return false;
    }
    const int device = state_->stats().selectedDevice;
    if (!workspace_) workspace_ = createWorkspace(device);
    if (!workspace_) return false;
    if (!anchorNdt_) {
        CudaNdtOptions ndt;
        ndt.requestedDevice = device;
        ndt.maxSourcePoints = 1536;
        ndt.maxTargetPoints = 4608;
        ndt.maxIterationsPerLevel = 8;
        ndt.minPointsPerVoxel = 3;
        anchorNdt_ = std::make_unique<CudaNdtSolver>(std::move(ndt));
    }

    const auto fixedPose = rigidPose(query.targets.front()->pose);
    const auto worldToFixed = invertRigidPose(fixedPose);
    AnchorSurfaceSamples target;
    for (const auto* anchor : query.targets) {
        const Eigen::Isometry3d transform = worldToFixed * rigidPose(anchor->pose);
        for (int i = 0; i < anchor->surface.size(); ++i) {
            const Eigen::Map<const Eigen::Vector3f> p(anchor->surface.xyz.data() + 3 * i);
            const Eigen::Map<const Eigen::Vector3f> n(anchor->surface.normals.data() + 3 * i);
            if (n.squaredNorm() < 0.1F) continue;
            const Eigen::Vector3f q = (transform * p.cast<double>()).cast<float>();
            const Eigen::Vector3f normal = (transform.linear() * n.cast<double>()).cast<float>();
            target.xyz.insert(target.xyz.end(), q.data(), q.data() + 3);
            target.normals.insert(target.normals.end(), normal.data(), normal.data() + 3);
            target.center += q;
        }
    }
    if (target.size() < 128) return false;
    target.center /= static_cast<float>(target.size());

    const Eigen::Isometry3d seed = worldToFixed * rigidPose(query.seed);
    const Eigen::Vector3d center = query.source.center.cast<double>();
    CudaNdtRequest coarse;
    coarse.targetXyz = target.xyz.data();
    coarse.sourceXyz = query.source.xyz.data();
    coarse.targetCount = target.size();
    coarse.sourceCount = query.source.size();
    coarse.targetCentroid = target.center;
    coarse.sourceCentroid = query.source.center;
    coarse.initialCurrentToTarget = seed.matrix().cast<float>();
    coarse.hasInitialGuess = true;
    const auto ndt = anchorNdt_->align(coarse);
    if (ndt.status == TrackingStatusCode::DeviceUnavailable) return false;
    const bool coarseSupported = isOk(ndt.status) && ndt.inlierRatio >= 0.40 && ndt.meanResidualMm <= 1.0;
    auto pose = coarseSupported ? rigidPose(ndt.currentToTarget) : seed;
    if (!upload(workspace_, sampledView(query.source), false) || !uploadAnchorGrid(workspace_, target)) {
        return false;
    }
    Evaluation evaluation;
    evaluation.useNearestGrid = true;
    evaluation.maxDistance = 1.2F;
    auto anchorOptions = options;
    anchorOptions.minCorrespondences = 96;
    anchorOptions.coloredIterations = 8;
    Fit fit{};
    int steps = 0;
    double radius2 = 0.0;
    for (int i = 0; i < query.source.size(); ++i) {
        const Eigen::Map<const Eigen::Vector3f> p(query.source.xyz.data() + 3 * i);
        radius2 += (p.cast<double>() - center).squaredNorm();
    }
    const double scale = 1.0 / std::max(1.0, std::sqrt(radius2 / query.source.size()));
    Matrix6 normalization = Matrix6::Identity();
    normalization.diagonal().tail<3>().setConstant(scale);
    double rankRatio = 0.0;
    const auto verify = [&]() {
        auto finalEvaluation = evaluation;
        finalEvaluation.maxDistance = 0.65F;
        if (!isOk(optimize(workspace_, evaluation, anchorOptions, center, pose, fit, steps)) ||
            !evaluateFit(workspace_, pose, pose * center, finalEvaluation, fit) ||
            fit[GeometryCount] < 128 || overlapOf(fit) < 0.45 || geometricRms(fit) > 0.15) {
            return false;
        }
        const Matrix6 h = normalization * poseHessian(fit) * normalization;
        const Eigen::SelfAdjointEigenSolver<Matrix6> eigen(h, Eigen::EigenvaluesOnly);
        if (eigen.info() != Eigen::Success || eigen.eigenvalues()[5] <= 0.0) return false;
        rankRatio = eigen.eigenvalues()[0] / eigen.eigenvalues()[5];
        return rankRatio >= 0.004;
    };
    if (!verify()) {
        if (!coarseSupported) return false;
        pose = seed;
        if (!verify()) return false;
    }
    const double correction = (pose * center - seed * center).norm();
    const double rotation = Eigen::AngleAxisd(
        Eigen::Quaterniond(pose.linear() * seed.linear().transpose()).normalized()).angle();
    if (correction > 8.0 || rotation > 0.32) return false;
    result.pose = (fixedPose * pose).matrix().cast<float>();
    result.poseValid = result.pose.allFinite();
    if (!result.poseValid) return false;
    result.status = TrackingStatusCode::Ok;
    result.stable = true;
    result.candidateSource = AlignmentCandidateSource::CudaMatureSurfaceAnchor;
    result.overlap = overlapOf(fit);
    result.residual = geometricRms(fit);
    result.correspondenceCount = static_cast<int>(fit[GeometryCount]);
    result.iterationCount = steps;
    result.pointToPlaneUsed = true;
    result.poseUpdateTranslationMm = correction;
    result.poseUpdateRotationRad = rotation;
    result.matureAnchorFrameId = query.targets.front()->frameId;
    result.matureAnchorRankRatio = rankRatio;
    result.confidence = std::clamp(0.12 + result.overlap * (1.0 - result.residual), 0.0, 1.0);
    return true;
#endif
}

TrackingStatusCode CudaColoredFineAligner::refine(const AlignmentRequest& request,
                                                 const PriorPoseFineAlignerOptions& options,
                                                 AlignmentResult& result)
{
#ifndef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    (void)request;
    (void)options;
    (void)result;
    return TrackingStatusCode::DeviceUnavailable;
#else
    const auto source = makeView(request.frame);
    if (!source.xyz || !request.initialPose.allFinite()) {
        return TrackingStatusCode::InvalidInput;
    }
    if (!state_ || !state_->stats().available) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    if (!workspace_) {
        workspace_ = createWorkspace(state_->stats().selectedDevice);
    }
    std::array<double, kBlocks * 4> blocks;
    if (!workspace_ || !upload(workspace_, source, false) ||
        !centroid(workspace_, blocks.data())) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    const auto moments = sumBlocks<4>(blocks);
    if (moments[3] < options.minCorrespondences) {
        return TrackingStatusCode::ComputeFailed;
    }
    const Eigen::Vector3d center = Eigen::Vector3d(moments[0], moments[1], moments[2]) / moments[3];
    const auto initial = rigidPose(request.initialPose);
    if (!initial.matrix().allFinite()) {
        return TrackingStatusCode::InvalidInput;
    }
    auto pose = initial;
    Evaluation evaluation;
    evaluation.volume = state_->directVolume();
    evaluation.useVolume = evaluation.volume.tsdf != nullptr;
    evaluation.photoScale = static_cast<float>(options.coloredPhotoScale);
    const auto target = makeView(request.lastAcceptedFrame);
    const bool targetValid = supportsProjection(target) && request.lastAcceptedPoseValid && request.lastAcceptedPose.allFinite();
    Fit fit{};
    int steps = 0;
    TrackingStatusCode status = TrackingStatusCode::ComputeFailed;
    if (evaluation.useVolume) {
        evaluation.maxDistance = std::min(0.75F, evaluation.volume.truncationDistanceMm * 0.8F);
        // The TSDF stores blended brightness without per-voxel view directions.
        // Use the recent camera as a proxy and keep its photometric influence conservative.
        if (targetValid) {
            for (int i = 0; i < 3; ++i) {
                evaluation.photoReferenceOrigin[i] = request.lastAcceptedPose(i, 3);
            }
        }
        evaluation.photoReferenceValid = targetValid;
        status = optimize(workspace_, evaluation, options, center, pose, fit, steps);
    }
    auto candidate = AlignmentCandidateSource::CudaColoredDirectTsdf;
    if (status == TrackingStatusCode::ComputeFailed) {
        if (!targetValid) {
            return status;
        }
        if (!upload(workspace_, target, true)) {
            return TrackingStatusCode::DeviceUnavailable;
        }
        const auto targetPose = rigidPose(request.lastAcceptedPose);
        pose = invertRigidPose(targetPose) * initial;
        evaluation.useVolume = false;
        evaluation.photoReferenceValid = true;
        for (auto& coordinate : evaluation.photoReferenceOrigin) {
            coordinate = 0.0F;
        }
        evaluation.maxDistance = static_cast<float>(options.maxCorrespondenceDistanceMm);
        status = optimize(workspace_, evaluation, options, center, pose, fit, steps);
        if (isOk(status)) {
            // Large projective search is for acquisition; qualify only nearby surface pairs.
            evaluation.maxDistance = std::min(evaluation.maxDistance, 0.90F);
            if (!evaluateFit(workspace_, pose, pose * center, evaluation, fit)) {
                status = TrackingStatusCode::DeviceUnavailable;
            } else if (!sufficient(fit, std::max(64, options.minCorrespondences)) ||
                       geometricRms(fit) > 0.20) {
                status = TrackingStatusCode::ComputeFailed;
            }
        }
        pose = targetPose * pose;
        candidate = AlignmentCandidateSource::CudaColoredPointToPlane;
    }
    result.candidateSource = candidate;
    result.correspondenceCount = static_cast<int>(fit[GeometryCount]);
    result.cudaPhotoCount = static_cast<int>(fit[PhotoCount]);
    result.overlap = overlapOf(fit);
    result.residual = geometricRms(fit);
    result.iterationCount = steps;
    if (!isOk(status)) {
        return status;
    }
    result.poseUpdateTranslationMm = (pose * center - initial * center).norm();
    const Eigen::Quaterniond rotation(initial.linear().transpose() * pose.linear());
    result.poseUpdateRotationRad = Eigen::AngleAxisd(rotation).angle();
    if (result.poseUpdateTranslationMm > options.maxPoseUpdateTranslationMm ||
        result.poseUpdateRotationRad > options.maxPoseUpdateRotationRad) {
        return TrackingStatusCode::ComputeFailed;
    }
    result.pose = pose.matrix().cast<float>();
    result.poseValid = result.pose.allFinite();
    if (!result.poseValid) {
        return TrackingStatusCode::ComputeFailed;
    }
    result.confidence = std::clamp(0.10 + result.overlap * (1.0 - result.residual), 0.0, 1.0);
    result.cudaWorkCenter = center.cast<float>();
    result.pointToPlaneUsed = candidate == AlignmentCandidateSource::CudaColoredPointToPlane;
    result.stable = true;
    return TrackingStatusCode::Ok;
#endif
}

} // namespace aidite::slam::tracking_v3
