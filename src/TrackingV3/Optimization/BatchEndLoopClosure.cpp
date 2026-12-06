#include "TrackingV3/Optimization/BatchEndLoopClosure.h"

#include "Log.h"
#include "TrackingV3/Optimization/FcgfRevisitProposer.h"
#include "TrackingV3/Optimization/RevisitSubmaps.h"
#include "TrackingV3/Optimization/SubmapRevisitVerifier.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

// 里程计连续帧与断口（拒帧/重定位）标准差配置
constexpr double kOdomContSigmaTransMm = 0.25;
constexpr double kOdomContSigmaRotRad = 0.005;
constexpr double kOdomGapSigmaTransMm = 1.50;
constexpr double kOdomGapSigmaRotRad = 0.030;

// 经独立奇帧验边准入的子图回环边标准差（表面质心位移与旋转）
constexpr double kLoopSigmaSurfMm = 0.15;
constexpr double kLoopSigmaRotRad = 0.004;
constexpr double kLoopHuberDelta = 12.0; // 白化残差门限，防止极端异常边拉崩全局图

// 优化后合法性门控
constexpr double kMaxAcceptedPostLoopSurfErrMm = 1.0;
constexpr double kMaxAcceptedPostLoopRotErrDeg = 2.0;

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

double elapsedSec(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
}

Eigen::Matrix3d skew(const Eigen::Vector3d& v) noexcept
{
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

Eigen::Matrix3d so3Exp(const Eigen::Vector3d& w) noexcept
{
    const double theta = w.norm();
    if (theta < 1.0e-12) {
        return Eigen::Matrix3d::Identity() + skew(w);
    }
    const Eigen::Vector3d axis = w / theta;
    const Eigen::Matrix3d K = skew(axis);
    return Eigen::Matrix3d::Identity() +
           std::sin(theta) * K +
           (1.0 - std::cos(theta)) * (K * K);
}

Eigen::Vector3d so3Log(const Eigen::Matrix3d& R) noexcept
{
    Eigen::Quaterniond q(R);
    if (!q.coeffs().allFinite() || q.norm() <= 0.0) {
        return Eigen::Vector3d::Zero();
    }
    q.normalize();
    Eigen::AngleAxisd aa(q);
    if (!std::isfinite(aa.angle()) || !aa.axis().allFinite()) {
        return Eigen::Vector3d::Zero();
    }
    return aa.axis() * aa.angle();
}

// SO(3) 右雅可比逆矩阵 J_r^{-1}(phi)
Eigen::Matrix3d so3RightJacobianInverse(const Eigen::Vector3d& phi) noexcept
{
    const double theta = phi.norm();
    const Eigen::Matrix3d K = skew(phi);
    if (theta < 1.0e-6) {
        return Eigen::Matrix3d::Identity() + 0.5 * K + (1.0 / 12.0) * (K * K);
    }
    const double half = 0.5 * theta;
    const double cotHalf = std::cos(half) / std::sin(half);
    const double factor = (1.0 - 0.5 * theta * cotHalf) / (theta * theta);
    return Eigen::Matrix3d::Identity() + 0.5 * K + factor * (K * K);
}

// SE(3) 右扰动伴随矩阵 Ad(M)，变量顺序 [wx, wy, wz, vx, vy, vz]
Matrix6d se3Adjoint(const Eigen::Matrix4d& M) noexcept
{
    const Eigen::Matrix3d R = M.block<3, 3>(0, 0);
    const Eigen::Vector3d p = M.block<3, 1>(0, 3);
    Matrix6d adj = Matrix6d::Zero();
    adj.block<3, 3>(0, 0) = R;
    adj.block<3, 3>(3, 0) = skew(p) * R;
    adj.block<3, 3>(3, 3) = R;
    return adj;
}

Eigen::Matrix4d invertRigid(const Eigen::Matrix4d& T) noexcept
{
    Eigen::Matrix4d inv = Eigen::Matrix4d::Identity();
    const Eigen::Matrix3d Rt = T.block<3, 3>(0, 0).transpose();
    inv.block<3, 3>(0, 0) = Rt;
    inv.block<3, 1>(0, 3) = -Rt * T.block<3, 1>(0, 3);
    return inv;
}

Eigen::Matrix4d applyRightIncrement(const Eigen::Matrix4d& T,
                                    const Vector6d& xi) noexcept
{
    const Eigen::Matrix3d dR = so3Exp(xi.head<3>());
    const Eigen::Vector3d dt = xi.tail<3>();
    Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
    out.block<3, 3>(0, 0) = T.block<3, 3>(0, 0) * dR;
    out.block<3, 1>(0, 3) = T.block<3, 3>(0, 0) * dt + T.block<3, 1>(0, 3);
    // 重新正交化旋转矩阵，防止浮点累积漂移
    Eigen::Quaterniond q(out.block<3, 3>(0, 0));
    q.normalize();
    out.block<3, 3>(0, 0) = q.toRotationMatrix();
    return out;
}

bool isValidRigid(const Eigen::Matrix4d& T) noexcept
{
    if (!T.allFinite()) {
        return false;
    }
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    if ((R.transpose() * R - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > 1.0e-3) {
        return false;
    }
    if (std::abs(R.determinant() - 1.0) > 1.0e-3) {
        return false;
    }
    return (T.row(3) - Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0)).cwiseAbs().maxCoeff() <= 1.0e-4;
}

// 从 SurfaceFrame 提取相机坐标系下的有效有限 XYZ 点云
std::vector<Eigen::Vector3f> extractCameraXyzPoints(const SurfaceFrame& frame)
{
    std::vector<Eigen::Vector3f> points;
    const auto view = frame.view(FrameResidency::HostOnly);
    const auto posResult = view.tensor(SurfaceAttributeKey::Positions);
    if (!posResult || posResult.value == nullptr || posResult.value->data() == nullptr ||
        posResult.value->scalarType() != SurfaceScalarType::Float32) {
        return points;
    }
    const SurfaceTensor& posTensor = *posResult.value;
    const int rank = posTensor.rank();
    std::size_t count = 0;
    int channels = 0;
    if (rank == 3) {
        count = static_cast<std::size_t>(posTensor.dim(0)) *
                static_cast<std::size_t>(posTensor.dim(1));
        channels = posTensor.dim(2);
    } else if (rank == 2) {
        count = static_cast<std::size_t>(posTensor.dim(0));
        channels = posTensor.dim(1);
    } else {
        return points;
    }
    if (channels < 3 || count == 0U) {
        return points;
    }

    const uint8_t* validity = nullptr;
    const auto valResult = view.tensor(SurfaceAttributeKey::Validity);
    if (valResult && valResult.value != nullptr && valResult.value->data() != nullptr &&
        valResult.value->scalarType() == SurfaceScalarType::UInt8 &&
        valResult.value->elementCount() >= count) {
        validity = static_cast<const uint8_t*>(valResult.value->data());
    }

    const float* xyz = static_cast<const float*>(posTensor.data());
    points.reserve(count / 2U);
    for (std::size_t i = 0; i < count; ++i) {
        if (validity != nullptr && validity[i] == 0U) {
            continue;
        }
        const float x = xyz[i * static_cast<std::size_t>(channels) + 0U];
        const float y = xyz[i * static_cast<std::size_t>(channels) + 1U];
        const float z = xyz[i * static_cast<std::size_t>(channels) + 2U];
        if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && z > 0.0F) {
            points.emplace_back(x, y, z);
        }
    }
    return points;
}

Eigen::Vector3d computeCentroid(const std::vector<Eigen::Vector3f>& pts) noexcept
{
    if (pts.empty()) {
        return Eigen::Vector3d(0.0, 0.0, 100.0);
    }
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto& p : pts) {
        sum += p.cast<double>();
    }
    return sum / static_cast<double>(pts.size());
}

struct PoseGraphFactor {
    std::size_t idxI = 0;
    std::size_t idxJ = 0;
    Eigen::Matrix4d Z_i_from_j = Eigen::Matrix4d::Identity();
    Eigen::Vector3d pivotInJ = Eigen::Vector3d::Zero(); // 残差度量参考点（子图牙面质心或局部参考中心）
    double invSigmaRot = 1.0;
    double invSigmaTrans = 1.0;
    double huberDelta = 0.0; // <=0 表示使用 L2 损失
    bool isLoop = false;
};

// 计算单条因子在局部参考点 pivotInJ 处的 6 维残差与精确右扰动雅可比
void evaluateFactor(const PoseGraphFactor& f,
                    const Eigen::Matrix4d& Ti,
                    const Eigen::Matrix4d& Tj,
                    Vector6d& residual,
                    Matrix6d& Ji,
                    Matrix6d& Jj)
{
    const Eigen::Matrix4d TiInvTj = invertRigid(Ti) * Tj;
    const Eigen::Matrix4d E = invertRigid(f.Z_i_from_j) * TiInvTj;
    const Eigen::Matrix3d Re = E.block<3, 3>(0, 0);
    const Eigen::Vector3d te = E.block<3, 1>(0, 3);

    const Eigen::Vector3d ew = so3Log(Re);
    // 在参考点 pivotInJ 处的表面位移残差：(Re * c + te) - c
    const Eigen::Vector3d es = (Re * f.pivotInJ + te) - f.pivotInJ;

    residual.head<3>() = ew;
    residual.tail<3>() = es;

    Matrix6d De = Matrix6d::Zero();
    De.block<3, 3>(0, 0) = so3RightJacobianInverse(ew);
    De.block<3, 3>(3, 0) = -Re * skew(f.pivotInJ);
    De.block<3, 3>(3, 3) = Re;

    Jj = De;
    Ji = -De * se3Adjoint(invertRigid(TiInvTj));
}

double computeTotalCost(const std::vector<Eigen::Matrix4d>& poses,
                        const std::vector<PoseGraphFactor>& factors)
{
    double cost = 0.0;
    Vector6d r;
    Matrix6d Ji, Jj;
    for (const auto& f : factors) {
        evaluateFactor(f, poses[f.idxI], poses[f.idxJ], r, Ji, Jj);
        Vector6d rw;
        rw.head<3>() = r.head<3>() * f.invSigmaRot;
        rw.tail<3>() = r.tail<3>() * f.invSigmaTrans;
        const double norm = rw.norm();
        if (f.huberDelta > 0.0 && norm > f.huberDelta) {
            cost += f.huberDelta * (norm - 0.5 * f.huberDelta);
        } else {
            cost += 0.5 * norm * norm;
        }
    }
    return cost;
}

// 纯 Eigen 稀疏 6-DoF SE(3) Levenberg-Marquardt 求解器（固定首节点 poses[0]）
bool solveSe3PoseGraphLM(std::vector<Eigen::Matrix4d>& poses,
                         const std::vector<PoseGraphFactor>& factors,
                         int maxIterations = 30)
{
    const std::size_t n = poses.size();
    if (n < 2U || factors.empty()) {
        return false;
    }
    const int dim = static_cast<int>((n - 1U) * 6U);
    double lambda = 1.0e-3;
    double currentCost = computeTotalCost(poses, factors);

    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(factors.size() * 144U + static_cast<std::size_t>(dim));

    for (int iter = 0; iter < maxIterations; ++iter) {
        triplets.clear();
        Eigen::VectorXd g = Eigen::VectorXd::Zero(dim);
        Eigen::VectorXd diag = Eigen::VectorXd::Zero(dim);

        Vector6d r;
        Matrix6d Ji, Jj;
        for (const auto& f : factors) {
            evaluateFactor(f, poses[f.idxI], poses[f.idxJ], r, Ji, Jj);
            Vector6d w;
            w.head<3>().setConstant(f.invSigmaRot);
            w.tail<3>().setConstant(f.invSigmaTrans);
            Vector6d rw = r.cwiseProduct(w);
            double huberScale = 1.0;
            if (f.huberDelta > 0.0) {
                const double norm = rw.norm();
                if (norm > f.huberDelta) {
                    huberScale = f.huberDelta / norm;
                }
            }
            const double sqrtScale = std::sqrt(huberScale);
            const Vector6d wEff = w * sqrtScale;
            const Vector6d bEff = r.cwiseProduct(wEff);
            const Matrix6d JiW = wEff.asDiagonal() * Ji;
            const Matrix6d JjW = wEff.asDiagonal() * Jj;

            auto addBlock = [&](std::size_t nodeRow, std::size_t nodeCol, const Matrix6d& B) {
                if (nodeRow == 0U || nodeCol == 0U) {
                    return;
                }
                const int r0 = static_cast<int>((nodeRow - 1U) * 6U);
                const int c0 = static_cast<int>((nodeCol - 1U) * 6U);
                for (int rr = 0; rr < 6; ++rr) {
                    for (int cc = 0; cc < 6; ++cc) {
                        const double val = B(rr, cc);
                        if (val != 0.0) {
                            triplets.emplace_back(r0 + rr, c0 + cc, val);
                        }
                    }
                }
            };

            if (f.idxI > 0U) {
                const Matrix6d Hii = JiW.transpose() * JiW;
                addBlock(f.idxI, f.idxI, Hii);
                const int base = static_cast<int>((f.idxI - 1U) * 6U);
                g.segment<6>(base) += JiW.transpose() * bEff;
                diag.segment<6>(base) += Hii.diagonal();
            }
            if (f.idxJ > 0U) {
                const Matrix6d Hjj = JjW.transpose() * JjW;
                addBlock(f.idxJ, f.idxJ, Hjj);
                const int base = static_cast<int>((f.idxJ - 1U) * 6U);
                g.segment<6>(base) += JjW.transpose() * bEff;
                diag.segment<6>(base) += Hjj.diagonal();
            }
            if (f.idxI > 0U && f.idxJ > 0U) {
                const Matrix6d Hij = JiW.transpose() * JjW;
                addBlock(f.idxI, f.idxJ, Hij);
                addBlock(f.idxJ, f.idxI, Hij.transpose());
            }
        }

        // Levenberg-Marquardt 阻尼试步
        bool acceptedStep = false;
        double maxUpdate = 0.0;
        for (int attempt = 0; attempt < 6; ++attempt) {
            std::vector<Eigen::Triplet<double>> damped = triplets;
            for (int k = 0; k < dim; ++k) {
                const double d = std::max(diag[k], 1.0);
                damped.emplace_back(k, k, lambda * d + 1.0e-9);
            }
            Eigen::SparseMatrix<double> H(dim, dim);
            H.setFromTriplets(damped.begin(), damped.end());

            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
            solver.compute(H);
            if (solver.info() != Eigen::Success) {
                lambda = std::min(lambda * 10.0, 1.0e8);
                continue;
            }
            const Eigen::VectorXd dx = solver.solve(-g);
            if (solver.info() != Eigen::Success || !dx.allFinite()) {
                lambda = std::min(lambda * 10.0, 1.0e8);
                continue;
            }

            std::vector<Eigen::Matrix4d> trial = poses;
            maxUpdate = 0.0;
            for (std::size_t idx = 1U; idx < n; ++idx) {
                const Vector6d xi = dx.segment<6>(static_cast<int>((idx - 1U) * 6U));
                trial[idx] = applyRightIncrement(poses[idx], xi);
                maxUpdate = std::max(maxUpdate, xi.norm());
            }
            const double trialCost = computeTotalCost(trial, factors);
            if (std::isfinite(trialCost) && trialCost <= currentCost) {
                const double relImprove =
                    (currentCost - trialCost) / std::max(currentCost, 1.0e-12);
                poses = std::move(trial);
                currentCost = trialCost;
                lambda = std::max(lambda * 0.3, 1.0e-7);
                acceptedStep = true;
                if (maxUpdate < 1.0e-5 || relImprove < 1.0e-7) {
                    return true;
                }
                break;
            }
            lambda = std::min(lambda * 5.0, 1.0e8);
        }
        if (!acceptedStep) {
            break;
        }
    }
    return true;
}

struct LoopGraphNode {
    uint64_t ordinal;
    int sourceId;
    uint64_t recoveryEpisode;
    Eigen::Matrix4d trackingPose;
    Eigen::Matrix4d publishedPose;
    Eigen::Vector3d centroid;
};

struct VerifiedLoop {
    BatchEndLoopEdgeSummary summary;
    Eigen::Matrix4d measured;
    Eigen::Vector3d currentPivot;
};

using VerifiedLoops = std::map<std::pair<int, int>, VerifiedLoop>;

std::string packedPose(const Eigen::Matrix4d& pose)
{
    const Eigen::Quaterniond q(pose.topLeftCorner<3, 3>());
    const auto t = pose.topRightCorner<3, 1>();
    return fmt::format("{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},{:.9f}",
        t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w());
}

// Record which raw frames were held out, so the external audit can compare
// the original XYZ without using either side's fit points or correspondences.
void logHoldoutWindow(const char* route, const RevisitSubmap& submap, std::unordered_set<int>& logged)
{
    if (!logged.emplace(submap.id).second) return;
    std::string members;
    for (const auto& member : submap.members) {
        if (!member.holdout) continue;
        if (!members.empty()) members.push_back(';');
        members += fmt::format("{}:{}", member.sourceId, packedPose(member.submapFromFrame.cast<double>()));
    }
    LogInfo("TRACKING_V3_LOOP_HOLDOUT_WINDOW route={} anchorFrame={} frames={}",
        route, submap.members.front().sourceId, members);
}

VerifiedLoop makeVerifiedLoop(const RevisitCandidateResult& candidate,
                              const RevisitSubmap& anchor, const RevisitSubmap& current)
{
    BatchEndLoopEdgeSummary edge;
    edge.anchorSubmapId = anchor.id;
    edge.currentSubmapId = current.id;
    edge.anchorFrameId = anchor.members.front().sourceId;
    edge.currentFrameId = current.members.front().sourceId;
    edge.anchorCommitOrdinal = anchor.members.front().commitOrdinal;
    edge.currentCommitOrdinal = current.members.front().commitOrdinal;
    edge.anchorCentroidFrame = computeCentroid(anchor.fitPoints).cast<float>();
    const Eigen::Vector3d currentPivot = computeCentroid(current.fitPoints);
    edge.currentCentroidFrame = currentPivot.cast<float>();
    edge.seedSource = candidate.seedSource ? candidate.seedSource : "unknown";
    edge.holdoutForwardP95Mm = candidate.forward.p95MatchedMm;
    edge.holdoutReverseP95Mm = candidate.reverse.p95MatchedMm;
    edge.observableDof = candidate.observableDof;
    return {std::move(edge), candidate.anchorFromCurrent, currentPivot};
}

std::pair<double, double> measureError(const Eigen::Matrix4d& measured, const Eigen::Matrix4d& predicted,
                                       const Eigen::Vector3d& pivot)
{
    const Eigen::Matrix4d e = invertRigid(measured) * predicted;
    return {(e.block<3, 3>(0, 0) * pivot + e.block<3, 1>(0, 3) - pivot).norm(),
            so3Log(e.block<3, 3>(0, 0)).norm() * kRadToDeg};
}

bool contiguous(const LoopGraphNode& left, const LoopGraphNode& right)
{
    return right.sourceId - left.sourceId == 1 && right.recoveryEpisode == left.recoveryEpisode;
}

void solveLoopGraph(const std::vector<LoopGraphNode>& nodes, const VerifiedLoops& loops,
                    BatchEndLoopClosureResult& summary, bool online)
{
    if (loops.empty()) {
        summary.statusReason = "no_admitted_submap_loop_edges";
        return;
    }
    const auto start = std::chrono::steady_clock::now();
    std::vector<Eigen::Matrix4d> solvedPoses;
    solvedPoses.reserve(nodes.size());
    std::unordered_map<uint64_t, std::size_t> index;
    index.reserve(nodes.size());
    std::vector<PoseGraphFactor> factors;
    factors.reserve(nodes.size() + loops.size());
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        const auto& node = nodes[i];
        index.emplace(node.ordinal, i);
        solvedPoses.push_back(node.publishedPose);
        if (i == 0) continue;
        const auto& prev = nodes[i - 1U];
        const bool consecutive = contiguous(prev, node);
        PoseGraphFactor odom;
        odom.idxI = i - 1U;
        odom.idxJ = i;
        odom.Z_i_from_j = invertRigid(prev.trackingPose) * node.trackingPose;
        odom.pivotInJ = node.centroid;
        odom.invSigmaRot = 1.0 / (consecutive ? kOdomContSigmaRotRad : kOdomGapSigmaRotRad);
        odom.invSigmaTrans = 1.0 / (consecutive ? kOdomContSigmaTransMm : kOdomGapSigmaTransMm);
        factors.push_back(odom);
    }

    const auto odomCount = factors.size();
    std::vector<BatchEndLoopEdgeSummary> edges;
    edges.reserve(loops.size());
    for (const auto& entry : loops) {
        const auto& edge = entry.second.summary;
        const auto a = index.find(edge.anchorCommitOrdinal);
        const auto c = index.find(edge.currentCommitOrdinal);
        if (a == index.end() || c == index.end() || a == c || !isValidRigid(entry.second.measured)) continue;
        PoseGraphFactor loop;
        loop.idxI = a->second;
        loop.idxJ = c->second;
        loop.Z_i_from_j = entry.second.measured;
        loop.pivotInJ = entry.second.currentPivot;
        loop.invSigmaRot = 1.0 / kLoopSigmaRotRad;
        loop.invSigmaTrans = 1.0 / kLoopSigmaSurfMm;
        loop.huberDelta = kLoopHuberDelta;
        loop.isLoop = true;
        factors.push_back(loop);
        edges.push_back(edge);
        summary.maxLoopFrameGap = std::max(summary.maxLoopFrameGap, edge.currentFrameId - edge.anchorFrameId);
    }
    if (edges.empty()) {
        summary.statusReason = "no_mappable_loop_factors";
        return;
    }
    const bool solved = solveSe3PoseGraphLM(solvedPoses, factors, 35);
    summary.solveSeconds = elapsedSec(start);
    if (!solved) {
        summary.statusReason = "se3_lm_solver_failed";
        return;
    }
    for (const auto& pose : solvedPoses) {
        if (!isValidRigid(pose)) {
            summary.statusReason = "invalid_se3_pose_after_solve";
            return;
        }
    }

    for (std::size_t i = 0; i < edges.size(); ++i) {
        auto& edge = edges[i];
        const auto& f = factors[odomCount + i];
        const Eigen::Matrix4d prePose = invertRigid(nodes[f.idxI].publishedPose) * nodes[f.idxJ].publishedPose;
        const Eigen::Matrix4d postPose = invertRigid(solvedPoses[f.idxI]) * solvedPoses[f.idxJ];
        const auto pre = measureError(f.Z_i_from_j, prePose, f.pivotInJ);
        const auto post = measureError(f.Z_i_from_j, postPose, f.pivotInJ);
        edge.preSurfaceErrorMm = pre.first;
        edge.preRotationErrorDeg = pre.second;
        edge.postSurfaceErrorMm = post.first;
        edge.postRotationErrorDeg = post.second;
        summary.preLoopSurfaceErrorMaxMm = std::max(summary.preLoopSurfaceErrorMaxMm, pre.first);
        summary.postLoopSurfaceErrorMaxMm = std::max(summary.postLoopSurfaceErrorMaxMm, post.first);
        summary.preLoopRotationErrorMaxDeg = std::max(summary.preLoopRotationErrorMaxDeg, pre.second);
        summary.postLoopRotationErrorMaxDeg = std::max(summary.postLoopRotationErrorMaxDeg, post.second);
        LogInfo("TRACKING_V3_LOOP_HOLDOUT_POSES route={} cursor={} anchorFrame={} currentFrame={} "
                "measured={} before={} after={}", online ? "online" : "batch", nodes.back().ordinal,
            edge.anchorFrameId, edge.currentFrameId, packedPose(f.Z_i_from_j),
            packedPose(prePose), packedPose(postPose));
        if (!online) {
            LogInfo("TRACKING_V3_BATCH_END_LOOP_EDGE anchorSubmap={} currentSubmap={} "
                    "anchorFrame={} currentFrame={} seed={} dof={} holdoutFwdP95Mm={:.4f} holdoutRevP95Mm={:.4f} "
                    "preSurfErrMm={:.3f} postSurfErrMm={:.3f} preRotErrDeg={:.2f} postRotErrDeg={:.2f} "
                    "anchorFromCurrent={}",
                edge.anchorSubmapId, edge.currentSubmapId, edge.anchorFrameId, edge.currentFrameId, edge.seedSource,
                edge.observableDof, edge.holdoutForwardP95Mm, edge.holdoutReverseP95Mm,
                pre.first, post.first, pre.second, post.second, packedPose(f.Z_i_from_j));
        }
    }
    summary.admittedEdges = std::move(edges);

    const double surfaceGate = online ? 0.5 : kMaxAcceptedPostLoopSurfErrMm;
    if (summary.postLoopSurfaceErrorMaxMm > surfaceGate ||
        summary.postLoopRotationErrorMaxDeg > kMaxAcceptedPostLoopRotErrDeg) {
        summary.statusReason = "post_loop_residual_above_gate";
        return;
    }
    if (online) {
        if (summary.postLoopSurfaceErrorMaxMm + 1.e-6 >= summary.preLoopSurfaceErrorMaxMm) {
            summary.statusReason = "no_loop_surface_improvement";
            return;
        }
        // Relative corrections must not introduce a discontinuity between
        // consecutive observations. Real tracking gaps have separate priors.
        for (std::size_t i = 0; i < odomCount; ++i) {
            const auto& f = factors[i];
            if (!contiguous(nodes[f.idxI], nodes[f.idxJ])) continue;
            const auto jump = measureError(invertRigid(nodes[f.idxI].publishedPose) * nodes[f.idxJ].publishedPose,
                invertRigid(solvedPoses[f.idxI]) * solvedPoses[f.idxJ], f.pivotInJ);
            if (jump.first > 1.0 || jump.second > 3.0) {
                summary.statusReason = "discontinuous_online_pose_correction";
                return;
            }
        }
    }

    double sumDelta = 0.0;
    summary.optimizedPoses.reserve(nodes.size());
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        const auto& node = nodes[i];
        const auto delta = measureError(node.publishedPose, solvedPoses[i], node.centroid);
        sumDelta += delta.first;
        summary.maxPoseTranslationDeltaMm = std::max(summary.maxPoseTranslationDeltaMm, delta.first);
        summary.maxPoseRotationDeltaDeg = std::max(summary.maxPoseRotationDeltaDeg, delta.second);
        summary.optimizedPoses.emplace_back(node.ordinal, solvedPoses[i].cast<float>());
    }
    summary.avgPoseTranslationDeltaMm = sumDelta / static_cast<double>(nodes.size());
    summary.optimized = true;
    summary.statusReason = "optimized";
}

} // namespace

BatchEndLoopClosureResult runBatchEndLoopClosure(
    const std::vector<AcceptedFrameRecord>& committedRecords,
    const BatchEndLoopClosureOptions& options)
{
    BatchEndLoopClosureResult summary;
    summary.executed = true;
    summary.inputFrames = committedRecords.size();

    if (committedRecords.size() < 24U) {
        summary.statusReason = "too_few_committed_frames";
        return summary;
    }

    // 1. 提取已提交帧的点云并封存子图（严格沿用偶帧拟合 / 奇帧留出隔离）
    const auto tSubmap = std::chrono::steady_clock::now();
    std::vector<RevisitFrame> revisitFrames;
    revisitFrames.reserve(committedRecords.size());
    std::vector<std::size_t> validRecordIndices;
    validRecordIndices.reserve(committedRecords.size());

    int prevFrameId = -1;
    for (std::size_t i = 0; i < committedRecords.size(); ++i) {
        const auto& rec = committedRecords[i];
        if (rec.state != AcceptedFrameRecordState::Committed || !rec.decision.poseValid ||
            rec.frameId <= prevFrameId) {
            continue;
        }
        const Eigen::Matrix4d poseD = rec.pose.cast<double>();
        if (!isValidRigid(poseD)) {
            continue;
        }
        auto pts = extractCameraXyzPoints(rec.frame);
        if (pts.size() < 64U) {
            continue;
        }
        prevFrameId = rec.frameId;
        validRecordIndices.push_back(i);

        RevisitFrame rf;
        rf.sourceId = rec.frameId;
        rf.commitOrdinal = rec.commitOrdinal;
        rf.worldFromFrame = rec.pose;
        rf.points = std::move(pts);
        revisitFrames.push_back(std::move(rf));
    }

    if (revisitFrames.size() < 24U) {
        summary.statusReason = "too_few_valid_revisit_frames";
        return summary;
    }

    std::vector<RevisitSubmap> submaps;
    try {
        submaps = sealRevisitSubmaps(revisitFrames, options.framesPerSubmap, options.submapVoxelMm);
    } catch (const std::exception& e) {
        summary.statusReason = std::string("seal_submaps_failed:") + e.what();
        LogWarn("TRACKING_V3_BATCH_END_LOOP_ABORT reason={}", summary.statusReason);
        return summary;
    }
    summary.submapSeconds = elapsedSec(tSubmap);
    summary.submapCount = submaps.size();
    for (const auto& sm : submaps) {
        if (sm.members.size() >= 4U && !sm.fitPoints.empty() && !sm.holdoutPoints.empty()) {
            ++summary.eligibleSubmapCount;
        }
    }
    LogInfo("TRACKING_V3_BATCH_END_LOOP_SUBMAPS frames={} submaps={} eligibleSubmaps={} sec={:.3f}",
        revisitFrames.size(), summary.submapCount, summary.eligibleSubmapCount, summary.submapSeconds);

    if (summary.eligibleSubmapCount < 3U) {
        summary.statusReason = "too_few_eligible_submaps";
        return summary;
    }

    // 2. 双路回环召回 + 同一套 SubmapRevisitVerifier 独立奇帧留出验边
    const auto tVerify = std::chrono::steady_clock::now();
    std::map<std::pair<int, int>, RevisitCandidateResult> admittedByPair;
    auto collectAdmitted = [&](const RevisitCandidateResult& cand) {
        if (!cand.admittedFactor || cand.anchorId < 0 || cand.currentId < 0 ||
            cand.anchorId >= static_cast<int>(submaps.size()) ||
            cand.currentId >= static_cast<int>(submaps.size())) {
            return;
        }
        const auto key = std::make_pair(cand.anchorId, cand.currentId);
        const auto it = admittedByPair.find(key);
        const double candScore = std::max(cand.forward.p95MatchedMm, cand.reverse.p95MatchedMm);
        if (it == admittedByPair.end()) {
            admittedByPair.emplace(key, cand);
        } else {
            const double prevScore = std::max(it->second.forward.p95MatchedMm,
                                              it->second.reverse.p95MatchedMm);
            if (candScore < prevScore) {
                it->second = cand;
            }
        }
    };

    // 路径 A：优先执行 FCGF + VLAD + FGR 无位姿依赖召回（耗时短、无位姿漂移依赖）
    if (options.fcgfOptions.has_value()) {
        try {
            const auto fcgf = proposeFcgfRevisits(submaps, *options.fcgfOptions);
            summary.fcgfAvailable = fcgf.available;
            summary.fcgfProposals = fcgf.proposals.size();
            if (fcgf.available && !fcgf.proposals.empty()) {
                const auto fcgfResults = evaluateRevisitProposals(submaps, fcgf.proposals);
                for (const auto& r : fcgfResults) {
                    if (r.accepted) ++summary.fcgfAccepted;
                    if (r.admittedFactor) {
                        ++summary.fcgfAdmitted;
                        collectAdmitted(r);
                    }
                }
            }
        } catch (const std::exception& e) {
            LogWarn("TRACKING_V3_BATCH_END_LOOP_FCGF_ERROR reason={}", e.what());
        }
    }

    // 路径 B：当 FCGF 不可用或未准入回环边时，回退至纯 CPU 跟踪预测 + intrinsic_xyz_relief 召回
    if (admittedByPair.empty()) {
        try {
            const auto baseResults = evaluateRevisitCandidates(submaps);
            summary.baselineCandidates = baseResults.size();
            for (const auto& r : baseResults) {
                if (r.accepted) ++summary.baselineAccepted;
                if (r.admittedFactor) {
                    ++summary.baselineAdmitted;
                    collectAdmitted(r);
                }
            }
        } catch (const std::exception& e) {
            LogWarn("TRACKING_V3_BATCH_END_LOOP_BASELINE_ERROR reason={}", e.what());
        }
    }
    summary.verifySeconds = elapsedSec(tVerify);
    summary.mergedAdmittedEdges = admittedByPair.size();

    LogInfo("TRACKING_V3_BATCH_END_LOOP_CANDIDATES baselineCandidates={} baselineAccepted={} baselineAdmitted={} "
            "fcgfAvailable={} fcgfProposals={} fcgfAccepted={} fcgfAdmitted={} mergedAdmitted={} sec={:.3f}",
        summary.baselineCandidates, summary.baselineAccepted, summary.baselineAdmitted,
        summary.fcgfAvailable, summary.fcgfProposals, summary.fcgfAccepted, summary.fcgfAdmitted,
        summary.mergedAdmittedEdges, summary.verifySeconds);

    if (admittedByPair.empty()) {
        summary.statusReason = "no_admitted_submap_loop_edges";
        return summary;
    }

    // 3. Build the same sparse graph used by the incremental worker.
    std::vector<LoopGraphNode> nodes;
    nodes.reserve(validRecordIndices.size());
    for (std::size_t i = 0; i < validRecordIndices.size(); ++i) {
        const auto& rec = committedRecords[validRecordIndices[i]];
        const Eigen::Matrix4d pose = rec.pose.cast<double>();
        nodes.push_back({rec.commitOrdinal, rec.frameId, rec.recoveryEpisodeId, pose, pose,
            computeCentroid(revisitFrames[i].points)});
    }
    VerifiedLoops loops;
    std::unordered_set<int> loggedHoldouts;
    for (const auto& [pair, candidate] : admittedByPair) {
        const auto& anchor = submaps[static_cast<std::size_t>(candidate.anchorId)];
        const auto& current = submaps[static_cast<std::size_t>(candidate.currentId)];
        if (!anchor.members.empty() && !current.members.empty()) {
            loops.emplace(pair, makeVerifiedLoop(candidate, anchor, current));
            logHoldoutWindow("batch", anchor, loggedHoldouts);
            logHoldoutWindow("batch", current, loggedHoldouts);
        }
    }
    solveLoopGraph(nodes, loops, summary, false);
    if (!summary.optimized) {
        LogWarn("TRACKING_V3_BATCH_END_LOOP_ABORT reason={}", summary.statusReason);
        return summary;
    }
    if (options.enableRefusion) {
        refusionFromCommittedPoses(committedRecords, options.refusionOctreeOptions, summary);
    }

    LogInfo("TRACKING_V3_BATCH_END_LOOP_SUMMARY status={} nodes={} admittedEdges={} maxLoopGap={} "
            "preSurfMaxMm={:.3f} postSurfMaxMm={:.3f} preRotMaxDeg={:.2f} postRotMaxDeg={:.2f} "
            "avgSurfDeltaMm={:.3f} maxSurfDeltaMm={:.3f} maxRotDeltaDeg={:.2f} "
            "refusionOk={} fusedFrames={} skippedNoValid={} skippedOther={} "
            "meshVertices={} meshFaces={} submapSec={:.3f} verifySec={:.3f} solveSec={:.3f} refusionSec={:.3f}",
        summary.statusReason,
        nodes.size(),
        summary.admittedEdges.size(),
        summary.maxLoopFrameGap,
        summary.preLoopSurfaceErrorMaxMm,
        summary.postLoopSurfaceErrorMaxMm,
        summary.preLoopRotationErrorMaxDeg,
        summary.postLoopRotationErrorMaxDeg,
        summary.avgPoseTranslationDeltaMm,
        summary.maxPoseTranslationDeltaMm,
        summary.maxPoseRotationDeltaDeg,
        summary.refusionSucceeded,
        summary.fusedFrames,
        summary.skippedNoValidFrames,
        summary.skippedOtherFrames,
        summary.refusedMesh ? summary.refusedMesh->vertices.size() : 0U,
        summary.refusedMesh ? summary.refusedMesh->faces.size() : 0U,
        summary.submapSeconds,
        summary.verifySeconds,
        summary.solveSeconds,
        summary.refusionSeconds);

    return summary;
}

void refusionFromCommittedPoses(const std::vector<AcceptedFrameRecord>& committedRecords,
                               const LegacyOctreeTsdfBackendOptions& options,
                               BatchEndLoopClosureResult& result)
{
    const auto start = std::chrono::steady_clock::now();
    try {
        std::unordered_map<uint64_t, const Eigen::Matrix4f*> poses;
        poses.reserve(result.optimizedPoses.size());
        for (const auto& [ordinal, pose] : result.optimizedPoses) poses.emplace(ordinal, &pose);
        LegacyOctreeTsdfBackend refusionMap(options);
        for (const auto& rec : committedRecords) {
            const auto pose = poses.find(rec.commitOrdinal);
            if (rec.state != AcceptedFrameRecordState::Committed || pose == poses.end()) continue;
            if (rec.mapRequest.integrationMode == SurfaceMapIntegrationMode::ReferenceOnlyProvisional) {
                ++result.skippedOtherFrames;
                continue;
            }
            SurfaceMapIntegrationRequest req = rec.mapRequest;
            req.frame = &rec.frame;
            req.frameToMapPose = *pose->second;
            req.poseValid = true;
            req.orderedReferenceFrame = nullptr;
            const auto update = refusionMap.integrate(req);
            if (update && update.value.integrated) ++result.fusedFrames;
            else if (isEmptySurfaceMapInput(update)) ++result.skippedNoValidFrames;
            else ++result.skippedOtherFrames;
        }
        auto mesh = refusionMap.extractMesh();
        if (mesh && !mesh.value.vertices.empty() && !mesh.value.faces.empty()) {
            result.refusedMesh = std::move(mesh.value);
            result.refusionSucceeded = true;
            result.statusReason = "optimized_and_refused";
        } else {
            result.statusReason = "refusion_mesh_empty";
        }
    } catch (const std::exception& e) {
        result.statusReason = std::string("refusion_exception:") + e.what();
        LogWarn("TRACKING_V3_BATCH_END_LOOP_REFUSION_FAILED reason={}", result.statusReason);
    }
    result.refusionSeconds = elapsedSec(start);
}

class IncrementalLoopClosureWorker::Impl {
public:
    struct VerifyJob {
        std::size_t index;
        int postRelocBeforeSource;
    };

    explicit Impl(BatchEndLoopClosureOptions settings)
        : options(std::move(settings)), verifier(submaps)
    {
        if (options.framesPerSubmap < 4U || !std::isfinite(options.submapVoxelMm) ||
            options.submapVoxelMm <= 0.0) {
            throw std::invalid_argument("Invalid incremental revisit submap settings");
        }
        if (options.fcgfOptions) {
            auto fcgfOptions = *options.fcgfOptions;
            fcgfOptions.preferHighPriority = false;
            proposer.emplace(std::move(fcgfOptions));
        }
    }

    bool sealPending(int postRelocBeforeSource = -1)
    {
        if (pending.empty()) return false;
        auto sealed = sealRevisitSubmaps(pending, options.framesPerSubmap, options.submapVoxelMm);
        pending.clear();
        auto& submap = submaps.emplace_back(std::move(sealed.front()));
        submap.id = static_cast<int>(submaps.size() - 1U);
        if (submap.members.size() < 4U || submap.fitPoints.empty() || submap.holdoutPoints.empty()) return false;
        ++eligibleSubmaps;
        verifyJobs.push_back({submaps.size() - 1U, postRelocBeforeSource});
        return postRelocBeforeSource >= 0;
    }

    std::optional<OnlineRevisitWindow> verifyPending(bool driftProbe, std::size_t queued)
    {
        if (verifyJobs.empty() || FcgfRecoveryActivity::active()) return std::nullopt;
        // Recovery gets first pick. Otherwise, do not make the live closure
        // wait behind a long line of older queries. T6 reads the original records
        // and does its own chronological sweep, including these skipped windows.
        const auto recovery = std::find_if(verifyJobs.begin(), verifyJobs.end(),
            [](const auto& job) { return job.postRelocBeforeSource >= 0; });
        // Even one older query can add a whole verification cycle. Keep
        // recovery queries in order; only discard routine queries ahead of them.
        const auto job = recovery != verifyJobs.end() ? recovery : std::prev(verifyJobs.end());
        const auto& submap = submaps[job->index];
        const auto& last = submap.members.back();
        const auto submitted = submissionTimes[nodeByOrdinal.at(last.commitOrdinal)];
        OnlineRevisitWindow window;
        window.submapIndex = job->index;
        window.sealOrdinal = last.commitOrdinal;
        window.sealFrame = last.sourceId;
        window.submitted = submitted;
        window.postRelocBeforeSource = job->postRelocBeforeSource;
        window.driftProbe = driftProbe && window.postRelocBeforeSource < 0 &&
            submap.members.front().sourceId - submaps.front().members.back().sourceId > kRevisitMinInterveningSources;
        window.skippedWindows = static_cast<std::size_t>(job - verifyJobs.begin());
        if (!verifyWindow(submap, window, queued)) return std::nullopt;
        verifyJobs.erase(verifyJobs.begin(), std::next(job));
        if (window.skippedWindows && submitted != std::chrono::steady_clock::time_point{}) {
            LogInfo("TRACKING_V3_ONLINE_VERIFY status=skipped_history submap={} sealOrdinal={} skippedWindows={} "
                    "remainingWindows={} detectQueued={}", submap.id, last.commitOrdinal, window.skippedWindows,
                verifyJobs.size(), queued);
        }
        return window;
    }

    bool verifyWindow(const RevisitSubmap& submap, OnlineRevisitWindow& window, std::size_t queued)
    {
        const auto submitted = window.submitted;
        const bool trace = submitted != std::chrono::steady_clock::time_point{};
        const auto started = std::chrono::steady_clock::now();
        const RevisitRecallOptions recall{window.postRelocBeforeSource, window.driftProbe};
        if (trace) {
            LogInfo("TRACKING_V3_ONLINE_VERIFY status=started submap={} sealOrdinal={} sealFrame={} submitToStartMs={:.3f} "
                    "detectQueued={} verifyQueued={} postRelocBefore={} driftProbe={} coarseLimit={} spatialRadiusMm={}",
                submap.id, window.sealOrdinal, window.sealFrame, 1000.0 * elapsedSec(submitted), queued,
                verifyJobs.size(), recall.anchorBeforeSource, recall.boosted, recall.proposalLimit(), recall.spatialRadiusMm());
        }
        FcgfRevisitProposals fcgf;
        if (proposer) {
            // Even if an old query is skipped, index its fit geometry before a
            // newer window can search for anchors. Never index with holdout points.
            while (nextFcgfIndex < window.submapIndex) {
                if (!proposer->indexOnly(submaps[nextFcgfIndex])) return false;
                ++nextFcgfIndex;
            }
            if (!proposer->append(submap, fcgf, true, recall)) {
                if (trace) LogInfo("TRACKING_V3_ONLINE_VERIFY status=deferred submap={} sealOrdinal={} ms={:.3f}",
                    submap.id, window.sealOrdinal, 1000.0 * elapsedSec(started));
                return false;
            }
            nextFcgfIndex = std::max(nextFcgfIndex, window.submapIndex + 1U);
            if (!fcgf.available && !reportedFcgfUnavailable) {
                LogWarn("TRACKING_V3_ONLINE_LOOP_FCGF_UNAVAILABLE reason={}", fcgf.error);
                reportedFcgfUnavailable = true;
            }
        }
        if (FcgfRecoveryActivity::active()) return false;
        fcgfAvailable = fcgf.available;
        const auto geometryStarted = std::chrono::steady_clock::now();
        const auto candidates = verifier.verifyWindow(window.submapIndex, fcgf.proposals, !fcgf.available, recall);
        std::map<std::pair<int, int>, const RevisitCandidateResult*> accepted;
        for (const auto& candidate : candidates) {
            if (!candidate.admittedFactor || candidate.anchorId < 0 || candidate.anchorId >= submap.id ||
                candidate.currentId != submap.id || !isValidRigid(candidate.anchorFromCurrent)) continue;
            const auto key = std::make_pair(candidate.anchorId, candidate.currentId);
            const auto [it, inserted] = accepted.try_emplace(key, &candidate);
            if (!inserted && std::max(candidate.forward.p95MatchedMm, candidate.reverse.p95MatchedMm) <
                std::max(it->second->forward.p95MatchedMm, it->second->reverse.p95MatchedMm)) {
                it->second = &candidate;
            }
        }
        for (const auto& [key, candidate] : accepted) {
            const auto& anchor = submaps[static_cast<std::size_t>(candidate->anchorId)];
            auto verified = makeVerifiedLoop(*candidate, anchor, submap);
            const auto& a = nodes[nodeByOrdinal.at(verified.summary.anchorCommitOrdinal)];
            const auto& c = nodes[nodeByOrdinal.at(verified.summary.currentCommitOrdinal)];
            const auto pre = measureError(verified.measured, invertRigid(a.publishedPose) * c.publishedPose,
                verified.currentPivot);
            verified.summary.preSurfaceErrorMm = pre.first;
            verified.summary.preRotationErrorDeg = pre.second;
            const auto [it, inserted] = loops.try_emplace(key, std::move(verified));
            if (inserted) {
                window.edges.push_back(it->second.summary);
                if (trace) {
                    logHoldoutWindow("online", anchor, loggedHoldouts);
                    logHoldoutWindow("online", submap, loggedHoldouts);
                    LogInfo("TRACKING_V3_ONLINE_EDGE anchorFrame={} currentFrame={} sealOrdinal={} source={} "
                            "holdoutForwardMm={:.6f} holdoutReverseMm={:.6f} dof={} anchorFromCurrent={}",
                        a.sourceId, c.sourceId, window.sealOrdinal, it->second.summary.seedSource,
                        it->second.summary.holdoutForwardP95Mm, it->second.summary.holdoutReverseP95Mm,
                        it->second.summary.observableDof, packedPose(it->second.measured));
                }
            }
        }
        if (trace) {
            LogInfo("TRACKING_V3_ONLINE_VERIFY status=completed submap={} sealOrdinal={} sealFrame={} "
                    "fcgfMs={:.3f} geometryMs={:.3f} submitToEndMs={:.3f} newEdges={} detectQueued={}",
                submap.id, window.sealOrdinal, window.sealFrame,
                std::chrono::duration<double, std::milli>(geometryStarted - started).count(),
                1000.0 * elapsedSec(geometryStarted), 1000.0 * elapsedSec(submitted), window.edges.size(), queued);
        }
        return true;
    }

    BatchEndLoopClosureOptions options;
    std::vector<RevisitFrame> pending;
    std::deque<RevisitSubmap> submaps;
    IncrementalRevisitVerifier verifier;
    std::optional<FcgfRevisitProposer> proposer;
    std::vector<LoopGraphNode> nodes;
    std::vector<std::chrono::steady_clock::time_point> submissionTimes;
    std::unordered_map<uint64_t, std::size_t> nodeByOrdinal;
    VerifiedLoops loops;
    std::unordered_set<int> loggedHoldouts;
    std::deque<VerifyJob> verifyJobs;
    std::size_t eligibleSubmaps = 0;
    std::size_t nextFcgfIndex = 0;
    bool fcgfAvailable = false;
    bool reportedFcgfUnavailable = false;
};

IncrementalLoopClosureWorker::IncrementalLoopClosureWorker(BatchEndLoopClosureOptions options)
    : impl_(std::make_unique<Impl>(std::move(options))) {}

IncrementalLoopClosureWorker::~IncrementalLoopClosureWorker() = default;

OnlineRevisitIngest IncrementalLoopClosureWorker::ingest(
    const AcceptedFrameRecord& record, const Eigen::Matrix4f& publishedPose,
    std::chrono::steady_clock::time_point submitted, bool beginRecoveryWindow, int postRelocBeforeSource)
{
    auto& p = *impl_;
    if (record.state != AcceptedFrameRecordState::Committed || !record.decision.poseValid ||
        record.commitOrdinal == 0 || record.frameId < 0 ||
        (!p.nodes.empty() && (record.commitOrdinal <= p.nodes.back().ordinal ||
                            record.frameId <= p.nodes.back().sourceId))) return {};
    const Eigen::Matrix4d tracking = record.pose.cast<double>();
    const Eigen::Matrix4d published = publishedPose.cast<double>();
    if (!isValidRigid(tracking) || !isValidRigid(published)) return {};

    auto points = extractCameraXyzPoints(record.frame);
    p.nodeByOrdinal.emplace(record.commitOrdinal, p.nodes.size());
    p.nodes.push_back({record.commitOrdinal, record.frameId, record.recoveryEpisodeId,
        tracking, published, computeCentroid(points)});
    p.submissionTimes.push_back(submitted);

    if (!p.pending.empty() &&
        (beginRecoveryWindow || record.frameId - p.pending.back().sourceId != 1 || points.size() < 64U)) {
        p.sealPending();
    }
    bool recoveryWindowQueued = false;
    if (points.size() >= 64U) {
        p.pending.push_back({record.frameId, record.commitOrdinal, record.pose, std::move(points)});
        if (p.pending.size() == p.options.framesPerSubmap ||
            (postRelocBeforeSource >= 0 && p.pending.size() >= 4U)) {
            // Only the window wholly after the break can carry the T2 hint.
            const auto cutoff = p.pending.front().sourceId > postRelocBeforeSource ? postRelocBeforeSource : -1;
            recoveryWindowQueued = p.sealPending(cutoff);
        }
    }
    return {true, recoveryWindowQueued};
}

bool IncrementalLoopClosureWorker::hasPendingVerification() const noexcept
{
    return !impl_->verifyJobs.empty();
}

std::optional<OnlineRevisitWindow> IncrementalLoopClosureWorker::verifyPending(bool driftProbe, std::size_t detectQueued)
{
    return impl_->verifyPending(driftProbe, detectQueued);
}

BatchEndLoopClosureResult IncrementalLoopClosureWorker::solve() const
{
    const auto& p = *impl_;
    BatchEndLoopClosureResult result;
    result.executed = true;
    result.inputFrames = p.nodes.size();
    result.submapCount = p.submaps.size();
    result.eligibleSubmapCount = p.eligibleSubmaps;
    result.fcgfAvailable = p.fcgfAvailable;
    result.mergedAdmittedEdges = p.loops.size();
    solveLoopGraph(p.nodes, p.loops, result, true);
    return result;
}

void IncrementalLoopClosureWorker::updatePoses(const std::vector<std::pair<uint64_t, Eigen::Matrix4f>>& poses)
{
    auto& p = *impl_;
    for (const auto& [ordinal, pose] : poses) {
        const auto node = p.nodeByOrdinal.find(ordinal);
        if (node != p.nodeByOrdinal.end()) p.nodes[node->second].publishedPose = pose.cast<double>();
    }
}

std::size_t IncrementalLoopClosureWorker::sealedSubmapCount() const noexcept
{
    return impl_->submaps.size();
}

} // namespace aidite::slam::tracking_v3
