#include "TrackingV3/Coarse/CudaNdtCoarseAligner.h"

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
#include "TrackingV3/Coarse/CudaNdtKernelApi.h"
#include <cuda_runtime_api.h>
#endif

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
namespace {

cuda_ndt_detail::PoseMatrixParam toPoseParam(const Eigen::Matrix4f& m) noexcept
{
    return cuda_ndt_detail::PoseMatrixParam{
        m(0, 0), m(0, 1), m(0, 2), m(0, 3),
        m(1, 0), m(1, 1), m(1, 2), m(1, 3),
        m(2, 0), m(2, 1), m(2, 2), m(2, 3),
    };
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

Eigen::Matrix4f applyLeftTwistUpdate(
    const Eigen::Matrix4f& pose,
    const Eigen::Matrix<double, 6, 1>& delta) noexcept
{
    const Eigen::Vector3d tDelta = delta.head<3>();
    const Eigen::Vector3d w = delta.tail<3>();
    const double angle = w.norm();
    Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
    if (angle > 1.0e-12) {
        dR = Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
    }
    Eigen::Matrix4f updated = Eigen::Matrix4f::Identity();
    const Eigen::Matrix3d oldR = pose.block<3, 3>(0, 0).cast<double>();
    const Eigen::Vector3d oldT = pose.block<3, 1>(0, 3).cast<double>();
    updated.block<3, 3>(0, 0) = (dR * oldR).cast<float>();
    updated.block<3, 1>(0, 3) = (dR * oldT + tDelta).cast<float>();
    return orthonormalizeRigidPose(updated);
}

Eigen::Matrix<double, 6, 1> clampStep(Eigen::Matrix<double, 6, 1> step) noexcept
{
    const double tNorm = step.head<3>().norm();
    if (tNorm > 4.0) {
        step.head<3>() *= (4.0 / tNorm);
    }
    const double wNorm = step.tail<3>().norm();
    if (wNorm > 0.18) {
        step.tail<3>() *= (0.18 / wNorm);
    }
    return step;
}

struct EvalResult {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    double score = 0.0;
    double meanDistMm = 0.0;
    int inliers = 0;
    bool ok = false;
};

} // namespace

struct CudaNdtSolver::Impl {
    int deviceId = 0;
    cuda_ndt_detail::CudaNdtWorkspaceState* ws = nullptr;
    std::vector<double> hostReductions;

    ~Impl()
    {
        if (ws != nullptr) {
            cuda_ndt_detail::destroyWorkspace(ws);
            ws = nullptr;
        }
    }

    bool allocate(int maxTarget, int maxSource, int requestedDevice) noexcept
    {
        if (ws != nullptr) {
            return true;
        }
        ws = cuda_ndt_detail::createWorkspace(maxTarget, maxSource, requestedDevice, deviceId);
        if (ws == nullptr) {
            return false;
        }
        hostReductions.resize(static_cast<std::size_t>(
            cuda_ndt_detail::kReduceBlocks * cuda_ndt_detail::kReduceValuesPerBlock));
        return true;
    }

    EvalResult evalPose(
        int sourceCount,
        float voxelSize,
        float d1,
        float d2,
        const Eigen::Matrix4f& pose,
        bool computeDerivatives) noexcept
    {
        EvalResult res;
        if (!cuda_ndt_detail::evalAndAccumulate(
                ws,
                sourceCount,
                voxelSize,
                d1,
                d2,
                toPoseParam(pose),
                computeDerivatives,
                hostReductions.data())) {
            return res;
        }

        std::array<double, cuda_ndt_detail::kReduceValuesPerBlock> sum{};
        // 按固定 Block 顺序 0..kReduceBlocks-1 严格累加，确保数值结果 100% 可复现。
        for (int b = 0; b < cuda_ndt_detail::kReduceBlocks; ++b) {
            const double* blk =
                hostReductions.data() + b * cuda_ndt_detail::kReduceValuesPerBlock;
            for (int i = 0; i < cuda_ndt_detail::kReduceValuesPerBlock; ++i) {
                sum[i] += blk[i];
            }
        }

        if (computeDerivatives) {
            int pos = 0;
            for (int r = 0; r < 6; ++r) {
                for (int c = r; c < 6; ++c) {
                    const double v = sum[pos++];
                    res.H(r, c) = v;
                    res.H(c, r) = v;
                }
            }
            for (int r = 0; r < 6; ++r) {
                res.g(r) = sum[21 + r];
            }
        }
        res.score = sum[27];
        res.inliers = static_cast<int>(std::llround(sum[29]));
        res.meanDistMm = res.inliers > 0 ? (sum[28] / static_cast<double>(res.inliers)) : 0.0;
        res.ok = true;
        return res;
    }
};

CudaNdtSolver::CudaNdtSolver(CudaNdtOptions options)
    : options_(std::move(options))
    , impl_(std::make_unique<Impl>())
{
}

CudaNdtSolver::~CudaNdtSolver() = default;

TrackingStatusCode CudaNdtSolver::ensureAllocated() noexcept
{
    if (impl_->allocate(options_.maxTargetPoints, options_.maxSourcePoints, options_.requestedDevice)) {
        return TrackingStatusCode::Ok;
    }
    return TrackingStatusCode::DeviceUnavailable;
}

CudaNdtResult CudaNdtSolver::align(const CudaNdtRequest& request) noexcept
{
    const auto tStart = std::chrono::steady_clock::now();
    CudaNdtResult result;
    if (request.targetXyz == nullptr || request.targetCount < 16 ||
        request.sourceXyz == nullptr || request.sourceCount < 16) {
        result.status = TrackingStatusCode::InvalidInput;
        return result;
    }
    if (ensureAllocated() != TrackingStatusCode::Ok) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        return result;
    }

    int prevDevice = -1;
    const bool restoreDevice =
        cudaGetDevice(&prevDevice) == cudaSuccess &&
        prevDevice != impl_->deviceId &&
        cudaSetDevice(impl_->deviceId) == cudaSuccess;
    struct DeviceGuard {
        bool restore = false;
        int prev = -1;
        ~DeviceGuard()
        {
            if (restore && prev >= 0) {
                cudaSetDevice(prev);
            }
        }
    } guard{restoreDevice, prevDevice};

    if (prevDevice != impl_->deviceId && !restoreDevice) {
        if (cudaSetDevice(impl_->deviceId) != cudaSuccess) {
            result.status = TrackingStatusCode::DeviceUnavailable;
            return result;
        }
    }

    const int uploadTargetCount = std::min(request.targetCount, options_.maxTargetPoints);
    const int uploadSourceCount = std::min(request.sourceCount, options_.maxSourcePoints);
    result.evaluatedSourceCount = uploadSourceCount;

    // 围绕目标与源点云质心去中心化，消除口腔相机 z=100mm 工作距离导致的平移-旋转病态杠杆耦合。
    // 若输入点数超出上限，必须在全域均匀步长抽样（绝不可截断头部，否则只覆盖图像顶部窄条）。
    const Eigen::Vector3f tc = request.targetCentroid.array().isFinite().all()
        ? request.targetCentroid
        : Eigen::Vector3f::Zero();
    const Eigen::Vector3f sc = request.sourceCentroid.array().isFinite().all()
        ? request.sourceCentroid
        : Eigen::Vector3f::Zero();
    std::vector<float> centeredTarget(static_cast<std::size_t>(uploadTargetCount) * 3U);
    for (int i = 0; i < uploadTargetCount; ++i) {
        const std::size_t srcIdx = (uploadTargetCount < request.targetCount)
            ? (static_cast<std::size_t>(i) * static_cast<std::size_t>(request.targetCount)) /
                  static_cast<std::size_t>(uploadTargetCount)
            : static_cast<std::size_t>(i);
        centeredTarget[i * 3 + 0] = request.targetXyz[srcIdx * 3 + 0] - tc.x();
        centeredTarget[i * 3 + 1] = request.targetXyz[srcIdx * 3 + 1] - tc.y();
        centeredTarget[i * 3 + 2] = request.targetXyz[srcIdx * 3 + 2] - tc.z();
    }
    std::vector<float> centeredSource(static_cast<std::size_t>(uploadSourceCount) * 3U);
    for (int i = 0; i < uploadSourceCount; ++i) {
        const std::size_t srcIdx = (uploadSourceCount < request.sourceCount)
            ? (static_cast<std::size_t>(i) * static_cast<std::size_t>(request.sourceCount)) /
                  static_cast<std::size_t>(uploadSourceCount)
            : static_cast<std::size_t>(i);
        centeredSource[i * 3 + 0] = request.sourceXyz[srcIdx * 3 + 0] - sc.x();
        centeredSource[i * 3 + 1] = request.sourceXyz[srcIdx * 3 + 1] - sc.y();
        centeredSource[i * 3 + 2] = request.sourceXyz[srcIdx * 3 + 2] - sc.z();
    }

    if (!cuda_ndt_detail::uploadPointClouds(
            impl_->ws, centeredTarget.data(), uploadTargetCount,
            centeredSource.data(), uploadSourceCount)) {
        result.status = TrackingStatusCode::ComputeFailed;
        return result;
    }

    std::vector<float> levels = options_.voxelSizesMm;
    if (levels.empty()) {
        levels = {2.5F, 1.2F};
    }

    const float d1 = std::clamp(1.0F - options_.outlierRatio * 0.5F, 0.25F, 0.95F);
    const float d2 = 0.5F;

    Eigen::Matrix4f currentPose = Eigen::Matrix4f::Identity();
    if (request.hasInitialGuess && options_.usePredictedPoseInitialGuess &&
        request.initialCurrentToTarget.array().isFinite().all()) {
        // 转换初值到去中心化坐标系：t_c = R * sc + t - tc .
        currentPose.block<3, 3>(0, 0) = request.initialCurrentToTarget.block<3, 3>(0, 0);
        currentPose.block<3, 1>(0, 3) =
            currentPose.block<3, 3>(0, 0) * sc +
            request.initialCurrentToTarget.block<3, 1>(0, 3) - tc;
        currentPose = orthonormalizeRigidPose(currentPose);
    }

    const Eigen::Matrix4f initialPose = currentPose;
    const bool trackInitialPrior =
        request.hasInitialGuess && options_.usePredictedPoseInitialGuess;
    auto exceedsTrustRegion = [&](const Eigen::Matrix4f& candidate) noexcept {
        if (!trackInitialPrior) {
            return false;
        }
        const float transDiff =
            (candidate.block<3, 1>(0, 3) - initialPose.block<3, 1>(0, 3)).norm();
        if (options_.trustRegionTranslationMm > 0.0 &&
            static_cast<double>(transDiff) > options_.trustRegionTranslationMm) {
            return true;
        }
        const double tr = static_cast<double>(
            (candidate.block<3, 3>(0, 0).transpose() *
             initialPose.block<3, 3>(0, 0)).trace());
        const double rotDiff = std::acos(std::clamp((tr - 1.0) * 0.5, -1.0, 1.0));
        return options_.trustRegionRotationRad > 0.0 &&
               rotDiff > options_.trustRegionRotationRad;
    };
    // 计算 currentPose 相对于 initialPose 的左扰动偏离量 xi = [dt, domega]，用于阻止退化平面切向滑移。
    auto leftDeviationFromInitial = [&](const Eigen::Matrix4f& pose) noexcept {
        Eigen::Matrix<double, 6, 1> xi = Eigen::Matrix<double, 6, 1>::Zero();
        if (!trackInitialPrior) {
            return xi;
        }
        const Eigen::Matrix3d dR =
            pose.block<3, 3>(0, 0).cast<double>() *
            initialPose.block<3, 3>(0, 0).cast<double>().transpose();
        Eigen::Quaterniond q(dR);
        q.normalize();
        Eigen::AngleAxisd aa(q);
        Eigen::Vector3d w = Eigen::Vector3d::Zero();
        if (std::isfinite(aa.angle()) && aa.axis().allFinite()) {
            w = aa.axis() * aa.angle();
        }
        xi.head<3>() = pose.block<3, 1>(0, 3).cast<double>() -
                       dR * initialPose.block<3, 1>(0, 3).cast<double>();
        xi.tail<3>() = w;
        return xi;
    };

    int totalIters = 0;
    int lastValidVoxels = 0;
    EvalResult finalEval;

    for (std::size_t lvl = 0; lvl < levels.size(); ++lvl) {
        const float voxelSize = std::max(0.4F, levels[lvl]);
        int validVoxels = 0;
        if (!cuda_ndt_detail::buildVoxelMap(
                impl_->ws, uploadTargetCount, voxelSize, options_.minPointsPerVoxel, validVoxels)) {
            result.status = TrackingStatusCode::ComputeFailed;
            return result;
        }
        if (validVoxels < options_.minValidTargetVoxels && options_.minPointsPerVoxel > 3) {
            cuda_ndt_detail::buildVoxelMap(
                impl_->ws, uploadTargetCount, voxelSize, 3, validVoxels);
        }
        lastValidVoxels = validVoxels;
        if (validVoxels < options_.minValidTargetVoxels) {
            continue;
        }

        if (lvl == 0U && !trackInitialPrior) {
            // 在去中心化坐标系下，质心已重合于原点，直接使用 Identity 与微小先验对比即可。
            const Eigen::Matrix4f identityPose = Eigen::Matrix4f::Identity();
            const auto evalId = impl_->evalPose(uploadSourceCount, voxelSize, d1, d2, currentPose, false);
            const auto evalOrig = impl_->evalPose(uploadSourceCount, voxelSize, d1, d2, identityPose, false);
            if (evalOrig.ok && (!evalId.ok || evalOrig.score > evalId.score)) {
                currentPose = identityPose;
            }
        }

        double damping = 1.0e-3;
        const Eigen::Matrix4f levelStartPose = currentPose;
        auto curEval = impl_->evalPose(uploadSourceCount, voxelSize, d1, d2, currentPose, true);
        if (!curEval.ok) {
            result.status = TrackingStatusCode::ComputeFailed;
            return result;
        }
        const auto initLevelEval = curEval;
        // 细网格下仅施加极弱固定地板先验阻尼：防止纯退化平面零空间自由飘移，同时绝不将正常几何拖拽回有误差的预测初值。
        const bool fineLevel = (lvl + 1U == levels.size());
        const double wtPrior = trackInitialPrior ? std::max(0.0, options_.priorTranslationReg) : 0.0;
        const double wrPrior = trackInitialPrior ? std::max(0.0, options_.priorRotationReg) : 0.0;

        for (int iter = 0; iter < options_.maxIterationsPerLevel; ++iter) {
            if (curEval.inliers < 8) {
                break;
            }
            const Eigen::Matrix<double, 6, 1> dev = leftDeviationFromInitial(currentPose);
            const double curObj = curEval.score -
                0.5 * (wtPrior * dev.head<3>().squaredNorm() +
                       wrPrior * dev.tail<3>().squaredNorm());
            bool stepAccepted = false;
            for (int lmTry = 0; lmTry < 3; ++lmTry) {
                Eigen::Matrix<double, 6, 6> H = curEval.H;
                Eigen::Matrix<double, 6, 1> g = curEval.g;
                for (int d = 0; d < 3; ++d) {
                    H(d, d) += wtPrior;
                    g(d) += wtPrior * dev(d);
                }
                for (int d = 3; d < 6; ++d) {
                    H(d, d) += wrPrior;
                    g(d) += wrPrior * dev(d);
                }
                for (int d = 0; d < 6; ++d) {
                    H(d, d) += damping * std::max(1.0, H(d, d));
                }
                const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(H);
                if (solver.info() != Eigen::Success) {
                    damping *= 10.0;
                    continue;
                }
                Eigen::Matrix<double, 6, 1> delta = solver.solve(-g);
                if (!delta.array().isFinite().all()) {
                    damping *= 10.0;
                    continue;
                }
                delta = clampStep(delta);
                const Eigen::Matrix4f candidate = applyLeftTwistUpdate(currentPose, delta);
                if (exceedsTrustRegion(candidate)) {
                    damping *= 5.0;
                    continue;
                }
                const bool lastIter = (iter + 1 == options_.maxIterationsPerLevel);
                const auto candEval = impl_->evalPose(
                    uploadSourceCount, voxelSize, d1, d2, candidate, !lastIter);
                if (candEval.ok) {
                    const Eigen::Matrix<double, 6, 1> candDev = leftDeviationFromInitial(candidate);
                    const double candObj = candEval.score -
                        0.5 * (wtPrior * candDev.head<3>().squaredNorm() +
                               wrPrior * candDev.tail<3>().squaredNorm());
                    if (candObj >= curObj - 1.0e-6) {
                        currentPose = candidate;
                        curEval = candEval;
                        damping = std::max(1.0e-6, damping * 0.3);
                        stepAccepted = true;
                        ++totalIters;
                        if (delta.head<3>().norm() < options_.stepStopTranslationMm &&
                            delta.tail<3>().norm() < options_.stepStopRotationRad) {
                            iter = options_.maxIterationsPerLevel;
                        }
                        break;
                    }
                }
                damping *= 5.0;
            }
            if (!stepAccepted) {
                break;
            }
        }
        // 在细粒度层级，若优化后的位姿明显不如本级进入前稳定（内点明显减少），保留本级入口位姿。
        if (trackInitialPrior && fineLevel &&
            initLevelEval.inliers > 0 &&
            curEval.inliers + 32 < initLevelEval.inliers &&
            curEval.meanDistMm > initLevelEval.meanDistMm) {
            currentPose = levelStartPose;
            curEval = initLevelEval;
        }
        finalEval = curEval;
    }

    if (!finalEval.ok || lastValidVoxels < options_.minValidTargetVoxels ||
        !currentPose.array().isFinite().all()) {
        result.status = TrackingStatusCode::ComputeFailed;
        return result;
    }

    // 将去中心化结果还原到原始坐标系：t = t_c + tc - R * sc .
    Eigen::Matrix4f worldPose = Eigen::Matrix4f::Identity();
    worldPose.block<3, 3>(0, 0) = currentPose.block<3, 3>(0, 0);
    worldPose.block<3, 1>(0, 3) =
        currentPose.block<3, 1>(0, 3) + tc - currentPose.block<3, 3>(0, 0) * sc;
    result.status = TrackingStatusCode::Ok;
    result.currentToTarget = orthonormalizeRigidPose(worldPose);
    result.totalScore = finalEval.score;
    result.inlierCount = finalEval.inliers;
    result.meanResidualMm = finalEval.meanDistMm;
    result.inlierRatio = uploadSourceCount > 0
        ? static_cast<double>(finalEval.inliers) / static_cast<double>(uploadSourceCount)
        : 0.0;
    result.validVoxelCount = lastValidVoxels;
    result.totalIterations = totalIters;
    result.alignSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count();
    return result;
}

#else

struct CudaNdtSolver::Impl {
};

CudaNdtSolver::CudaNdtSolver(CudaNdtOptions options)
    : options_(std::move(options))
    , impl_(std::make_unique<Impl>())
{
}

CudaNdtSolver::~CudaNdtSolver() = default;

TrackingStatusCode CudaNdtSolver::ensureAllocated() noexcept
{
    return TrackingStatusCode::DeviceUnavailable;
}

CudaNdtResult CudaNdtSolver::align(const CudaNdtRequest& /*request*/) noexcept
{
    CudaNdtResult result;
    result.status = TrackingStatusCode::DeviceUnavailable;
    return result;
}

#endif

} // namespace aidite::slam::tracking_v3
