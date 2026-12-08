#include "TrackingV3/Optimization/SubmapRevisitVerifier.h"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <tbb/parallel_for.h>
#include <tbb/parallel_invoke.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <cstdint>
#include <future>
#include <iterator>
#include <limits>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

using Vec = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;
using Twist = Eigen::Matrix<double, 6, 1>;
using NormalMatrix = Eigen::Matrix<double, 6, 6>;
using Points = std::vector<Eigen::Vector3f>;
using Cell = std::array<int, 3>;
constexpr std::size_t kMissing = (std::numeric_limits<std::size_t>::max)();
constexpr int kMinInterveningSources = kRevisitMinInterveningSources;
constexpr std::size_t kMinPairs = 80;
constexpr double kCoarseRadius = 2.0;
constexpr double kCheckRadius = 0.50;
constexpr double kFitFootprintRadius = 0.75;
constexpr double kMinCoverage = 0.75;
constexpr double kMinPartialWindowCoverage = 0.50;
constexpr double kMinCommonFootprintCoverage = 0.88;
constexpr double kMaxPartialHoldoutP95Mm = 0.43;
constexpr double kMaxCommonFootprintP95Mm = 0.42;
constexpr double kMinDepartureSurfaceExcursionMm = 15.0;
constexpr double kMinDepartureCombinedExcursionMm = 10.0;
constexpr double kMinDepartureAngleDeg = 25.0;
constexpr double kMaxAwayWitnessCoverage = 0.05;
constexpr double kMinVisibleWitnessCoverage = 0.40;
constexpr double kCellMm = 1.25;
constexpr double kRankFraction = 0.02;

struct CellHash {
    std::size_t operator()(const Cell& cell) const noexcept
    {
        std::size_t hash = 0;
        for (const int i : cell) {
            hash ^= std::hash<int>{}(i) + 0x9e3779b9U + (hash << 6U) + (hash >> 2U);
        }
        return hash;
    }
};

Cell cellOf(const Vec& p)
{
    return {static_cast<int>(std::floor(p.x() / kCellMm)),
            static_cast<int>(std::floor(p.y() / kCellMm)),
            static_cast<int>(std::floor(p.z() / kCellMm))};
}

bool insideIndex(const Vec& p)
{
    // More than enough for a jaw scan; bound casts and neighbor-cell arithmetic.
    return p.allFinite() && p.cwiseAbs().maxCoeff() < 1.e6;
}

class PointIndex {
public:
    explicit PointIndex(const Points& points, std::vector<Vec> planes = {})
        : points_(points), planes_(std::move(planes))
    {
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (!insideIndex(point(i))) throw std::invalid_argument("Revisit sample outside usable index range");
            const auto cell = cellOf(point(i));
            buckets_[cell].push_back(i);
            for (std::size_t axis = 0; axis < cell.size(); ++axis) {
                minCell_[axis] = std::min(minCell_[axis], cell[axis]);
                maxCell_[axis] = std::max(maxCell_[axis], cell[axis]);
            }
        }
        if (buckets_.empty()) return;
        const auto width = static_cast<std::uint64_t>(maxCell_[0] - minCell_[0] + 1);
        const auto height = static_cast<std::uint64_t>(maxCell_[1] - minCell_[1] + 1);
        const auto depth = static_cast<std::uint64_t>(maxCell_[2] - minCell_[2] + 1);
        const auto volume = width * height * depth;
        // Most scanner windows are compact. Keep the hash for sparse or very
        // wide observations so an outlier cannot allocate a huge grid.
        if (volume > 128U * 1024U || volume > 16U * buckets_.size()) return;
        rowStride_ = static_cast<std::size_t>(width);
        planeStride_ = static_cast<std::size_t>(width * height);
        offsets_.resize(static_cast<std::size_t>(volume) + 1U);
        for (const auto& [cell, ids] : buckets_) offsets_[flat(cell[0], cell[1], cell[2]) + 1U] = ids.size();
        std::partial_sum(offsets_.begin(), offsets_.end(), offsets_.begin());
        indices_.resize(points.size());
        for (const auto& [cell, ids] : buckets_) {
            std::copy(ids.begin(), ids.end(), indices_.begin() + offsets_[flat(cell[0], cell[1], cell[2])]);
        }
        decltype(buckets_){}.swap(buckets_);
    }

    Vec point(std::size_t i) const { return points_[i].cast<double>(); }
    const Vec& plane(std::size_t i) const { return planes_[i]; }

    std::size_t nearest(const Vec& p, double radius) const
    {
        auto best = kMissing;
        double distance = radius * radius;
        visit(p, radius, [&](std::size_t i, double squared) {
            if (squared < distance || (squared == distance && i < best)) {
                best = i;
                distance = squared;
            }
        });
        return best;
    }

    bool contains(const Vec& p, double radius) const
    {
        return visitUntil(p, radius, [](std::size_t, double) { return true; });
    }

    bool mayOverlap(const Eigen::AlignedBox3d& bounds, const Pose& pose, double radius) const
    {
        if (offsets_.empty() && buckets_.empty()) return false;
        const Vec center = pose * bounds.center();
        const Vec halfSize = pose.linear().cwiseAbs() * (bounds.sizes() * 0.5);
        // Expand conservatively at cell and floating-point boundaries.
        const Vec pad = halfSize.array() + radius + 1e-6;
        for (int axis = 0; axis < 3; ++axis) {
            if (center[axis] + pad[axis] < minCell_[axis] * kCellMm ||
                center[axis] - pad[axis] > (maxCell_[axis] + 1.0) * kCellMm) return false;
        }
        return true;
    }

    Vec estimatePlane(std::size_t i) const
    {
        // Estimate only from a same-source fit observation, not the blended
        // submap, so two layers cannot together define one target normal.
        constexpr std::size_t support = 16;
        const Vec p = point(i);
        std::vector<std::pair<double, std::size_t>> neighbors;
        visit(p, 0.8, [&](std::size_t index, double distance) { neighbors.emplace_back(distance, index); });
        if (neighbors.size() < support) return Vec::Zero();
        if (neighbors.size() > support) {
            std::nth_element(neighbors.begin(), neighbors.begin() + support, neighbors.end());
        }
        Vec sum = Vec::Zero();
        Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
        for (std::size_t k = 0; k < support; ++k) {
            const Vec v = point(neighbors[k].second) - p;
            sum += v;
            second.noalias() += v * v.transpose();
        }
        const Vec mean = sum / static_cast<double>(support);
        const Eigen::Matrix3d covariance = second / static_cast<double>(support) - mean * mean.transpose();
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance);
        if (eigen.info() != Eigen::Success) return Vec::Zero();
        const auto& values = eigen.eigenvalues();
        if (values[1] < 0.025 || values[1] < 0.13 * values[2] || values[0] > 0.10 * values[1]) {
            return Vec::Zero();
        }
        return eigen.eigenvectors().col(0);
    }

    template<class Visit>
    void visit(const Vec& p, double radius, Visit visitPoint) const
    {
        visitUntil(p, radius, [&](std::size_t i, double squared) {
            visitPoint(i, squared);
            return false;
        });
    }

private:
    std::size_t flat(int x, int y, int z) const noexcept
    {
        return static_cast<std::size_t>(x - minCell_[0]) +
            rowStride_ * static_cast<std::size_t>(y - minCell_[1]) +
            planeStride_ * static_cast<std::size_t>(z - minCell_[2]);
    }

    template<class Visit>
    bool visitUntil(const Vec& p, double radius, Visit visitPoint) const
    {
        if ((offsets_.empty() && buckets_.empty()) || !insideIndex(p)) return false;
        auto low = cellOf(p.array() - radius);
        auto high = cellOf(p.array() + radius);
        for (std::size_t axis = 0; axis < low.size(); ++axis) {
            low[axis] = std::max(low[axis], minCell_[axis]);
            high[axis] = std::min(high[axis], maxCell_[axis]);
            if (low[axis] > high[axis]) return false;
        }
        const double radiusSquared = radius * radius;
        if (!offsets_.empty()) {
            for (int z = low[2]; z <= high[2]; ++z) {
                for (int y = low[1]; y <= high[1]; ++y) {
                    const auto bin = flat(low[0], y, z);
                    const auto end = bin + static_cast<std::size_t>(high[0] - low[0] + 1);
                    // Adjacent x buckets are a single contiguous index range.
                    for (auto k = offsets_[bin]; k < offsets_[end]; ++k) {
                        const auto i = indices_[k];
                        const double squared = (point(i) - p).squaredNorm();
                        if (squared <= radiusSquared && visitPoint(i, squared)) return true;
                    }
                }
            }
            return false;
        }
        for (int z = low[2]; z <= high[2]; ++z) {
            for (int y = low[1]; y <= high[1]; ++y) {
                for (int x = low[0]; x <= high[0]; ++x) {
                    const auto it = buckets_.find({x, y, z});
                    if (it == buckets_.end()) continue;
                    for (const auto i : it->second) {
                        const double squared = (point(i) - p).squaredNorm();
                        if (squared <= radiusSquared && visitPoint(i, squared)) return true;
                    }
                }
            }
        }
        return false;
    }

    const Points& points_;
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> buckets_;
    std::vector<std::size_t> offsets_, indices_;
    std::size_t rowStride_ = 0, planeStride_ = 0;
    std::vector<Vec> planes_;
    Cell minCell_ = {INT_MAX, INT_MAX, INT_MAX};
    Cell maxCell_ = {INT_MIN, INT_MIN, INT_MIN};
};

void appendPlanarSamples(const Points& observation, Points& points, std::vector<Vec>& normals)
{
    const PointIndex index(observation);
    for (std::size_t i = 0; i < observation.size(); ++i) {
        const auto normal = index.estimatePlane(i);
        if (normal.squaredNorm() > 0.0) {
            points.push_back(observation[i]);
            normals.push_back(normal);
        }
    }
}

PointIndex makeFitTarget(const RevisitSubmap& submap, Points& points)
{
    std::vector<Vec> normals;
    for (const auto& observation : submap.fitObservations) appendPlanarSamples(observation, points, normals);
    return PointIndex(points, std::move(normals));
}

struct Pair {
    Vec sourceLocal, sourceInTarget, target, normal;
    double squaredDistance = 0.0;
};

std::vector<Pair> fitPairs(const Points& source, const PointIndex& target, const Pose& pose, double radius)
{
    std::vector<Pair> pairs;
    pairs.reserve(source.size());
    for (const auto& p : source) {
        const Vec q = p.cast<double>();
        const Vec current = pose * q;
        const auto i = target.nearest(current, radius);
        if (i != kMissing) {
            const Vec point = target.point(i);
            pairs.push_back({q, current, point, target.plane(i), (current - point).squaredNorm()});
        }
    }
    const auto kept = std::max(kMinPairs, pairs.size() * 4U / 5U);
    if (kept < pairs.size()) {
        std::nth_element(pairs.begin(), pairs.begin() + kept, pairs.end(), [](const Pair& a, const Pair& b) {
            return a.squaredDistance < b.squaredDistance;
        });
        pairs.resize(kept);
    }
    return pairs;
}

struct PlaneSystem {
    NormalMatrix scaled = NormalMatrix::Zero();
    Twist gradient = Twist::Zero();
    Vec focus = Vec::Zero();
    double radius = 1.0;
};

PlaneSystem buildSystem(const std::vector<Pair>& pairs)
{
    PlaneSystem system;
    if (pairs.empty()) return system;
    for (const auto& pair : pairs) system.focus += pair.sourceInTarget;
    system.focus /= static_cast<double>(pairs.size());
    double radiusSquared = 0.0;
    for (const auto& pair : pairs) radiusSquared += (pair.sourceInTarget - system.focus).squaredNorm();
    system.radius = std::max(1.0, std::sqrt(radiusSquared / static_cast<double>(pairs.size())));
    for (const auto& pair : pairs) {
        Twist j;
        j.head<3>() = ((pair.sourceInTarget - system.focus) / system.radius).cross(pair.normal);
        j.tail<3>() = pair.normal;
        const auto residual = pair.normal.dot(pair.sourceInTarget - pair.target);
        const auto weight = std::min(1.0, 0.18 / std::max(1e-8, std::abs(residual)));
        system.scaled.noalias() += weight * j * j.transpose();
        system.gradient.noalias() += weight * j * residual;
    }
    return system;
}

struct Fit {
    Pose pose = Pose::Identity();
    bool measured = false;
    bool weak = false;
    int dof = 0;
    Twist spectrum = Twist::Zero();
};

Fit refine(const Points& source, const PointIndex& target, Pose initial, bool online = false)
{
    Fit fit;
    fit.pose = initial;
    Points seedPoints;
    constexpr std::size_t seedBudget = 480;
    if (online && source.size() > seedBudget) {
        seedPoints.reserve(seedBudget);
        for (std::size_t i = 0; i < seedBudget; ++i)
            seedPoints.push_back(source[(i * source.size() + source.size() / 2) / seedBudget]);
    }
    const int midIteration = online ? 4 : 9;
    const int fineIteration = online ? 7 : 18;
    const int lastIteration = online ? 10 : 30;
    for (int iter = 0; iter <= lastIteration; ++iter) {
        const double radius = iter < midIteration ? 1.50 : iter < fineIteration ? 0.90 : 0.60;
        const auto& stagePoints = !seedPoints.empty() && iter < fineIteration ? seedPoints : source;
        const auto pairs = fitPairs(stagePoints, target, fit.pose, radius);
        if (pairs.size() < kMinPairs) return fit;
        const auto system = buildSystem(pairs);
        const Eigen::SelfAdjointEigenSolver<NormalMatrix> eigen(system.scaled);
        if (eigen.info() != Eigen::Success || eigen.eigenvalues()[5] <= 0.0) return fit;
        fit.spectrum = eigen.eigenvalues() / eigen.eigenvalues()[5];
        fit.dof = static_cast<int>((fit.spectrum.array() >= kRankFraction).count());
        if (iter == lastIteration) {
            fit.weak = fit.dof < 6;
            fit.measured = !fit.weak;
            return fit;
        }
        // Weak coarse correspondences cannot justify a step along their null
        // directions. Allow the supported motion to reveal additional geometry
        // at the fine radius; an underconstrained final fit is still rejected.
        Twist step = Twist::Zero();
        for (int i = 0; i < 6; ++i) {
            if (fit.spectrum[i] < kRankFraction) continue;
            const auto axis = eigen.eigenvectors().col(i);
            step.noalias() -= (axis.dot(system.gradient) / eigen.eigenvalues()[i]) * axis;
        }
        if (!step.allFinite() || step.tail<3>().norm() > 2.0) return fit;
        if (iter >= fineIteration && step.norm() < 0.002) {
            fit.weak = fit.dof < 6;
            fit.measured = !fit.weak;
            return fit;
        }
        const Vec omega = step.head<3>() / system.radius;
        const auto angle = omega.norm();
        if (angle > 0.25) return fit;
        const Eigen::Matrix3d rotation = angle > 1e-12
            ? Eigen::AngleAxisd(angle, omega / angle).toRotationMatrix()
            : Eigen::Matrix3d::Identity();
        Pose delta = Pose::Identity();
        delta.linear() = rotation;
        delta.translation() = system.focus - rotation * system.focus + step.tail<3>();
        fit.pose = delta * fit.pose;
    }
    return fit;
}

Vec center(const Points& points)
{
    Vec mean = Vec::Zero();
    for (const auto& p : points) mean += p.cast<double>();
    return mean / static_cast<double>(points.size());
}

Pose midpoint(const Pose& forward, const Pose& inverseReverse, const Vec& sourceCenter)
{
    Pose midpointPose = Pose::Identity();
    const Eigen::Quaterniond q(forward.linear()), back(inverseReverse.linear());
    midpointPose.linear() = q.slerp(0.5, back).normalized().toRotationMatrix();
    midpointPose.translation() = 0.5 * (forward * sourceCenter + inverseReverse * sourceCenter) -
        midpointPose.linear() * sourceCenter;
    return midpointPose;
}

double coarseCoverage(const Points& source, const PointIndex& target, const Pose& pose)
{
    std::size_t count = 0;
    std::size_t hits = 0;
    const std::size_t stride = std::max(std::size_t{1}, (source.size() + 255U) / 256U);
    for (std::size_t i = 0; i < source.size(); i += stride) {
        ++count;
        hits += target.contains(pose * source[i].cast<double>(), kCoarseRadius);
    }
    return static_cast<double>(hits) / static_cast<double>(count);
}

template<bool MeasureResidual = true>
RevisitDirectionStats checkHoldout(const Points& source, const PointIndex& target, const Pose& pose)
{
    RevisitDirectionStats stats;
    stats.samples = source.size();
    if (source.empty()) return stats;
    std::vector<double> distances;
    const Vec origin = source.front().cast<double>();
    Vec sum = Vec::Zero();
    Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
    for (const auto& p : source) {
        const Vec local = p.cast<double>();
        const Vec transformed = pose * local;
        if constexpr (MeasureResidual) {
            const auto i = target.nearest(transformed, kCheckRadius);
            if (i == kMissing) continue;
            distances.push_back((target.point(i) - transformed).norm());
        } else if (!target.contains(transformed, kCheckRadius)) {
            continue;
        }
        ++stats.correspondences;
        const Vec centered = local - origin;
        sum += centered;
        second.noalias() += centered * centered.transpose();
    }
    stats.coverage = static_cast<double>(stats.correspondences) / static_cast<double>(stats.samples);
    if constexpr (MeasureResidual) {
        if (distances.empty()) return stats;
        const auto position = static_cast<std::size_t>(std::ceil(0.95 * distances.size())) - 1U;
        std::nth_element(distances.begin(), distances.begin() + position, distances.end());
        stats.p95MatchedMm = distances[position];
    } else if (stats.correspondences < kMinPairs || stats.coverage < kMinVisibleWitnessCoverage) {
        return stats;
    }
    const Vec mean = sum / static_cast<double>(stats.correspondences);
    const Eigen::Matrix3d covariance = second / static_cast<double>(stats.correspondences) - mean * mean.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance, Eigen::EigenvaluesOnly);
    if (eigen.info() == Eigen::Success) {
        stats.spanMajorMm = std::sqrt(std::max(0.0, eigen.eigenvalues()[2]));
        stats.spanMinorMm = std::sqrt(std::max(0.0, eigen.eigenvalues()[1]));
    }
    return stats;
}

bool sufficientHoldout(const RevisitDirectionStats& stats)
{
    return stats.correspondences >= kMinPairs && stats.coverage >= kMinCoverage &&
        stats.p95MatchedMm <= 0.45 &&
        stats.spanMajorMm >= 1.5 && stats.spanMinorMm >= 1.0;
}

bool sufficientHoldout(const RevisitDirectionStats& stats, const RevisitDirectionStats& seed)
{
    return sufficientHoldout(stats) && stats.coverage + 0.06 >= seed.coverage;
}

// 允许重访时存在部分视野偏移裁切，但要求整窗有充足有效重叠，且在两侧偶帧共同可见脚印内.
// 独立奇帧留出具备高覆盖率、低残差和二维空间跨度，防止异牙局部小片巧合匹配.
template<class CommonSupport>
bool sufficientCovisibleHoldout(const RevisitSubmap& anchor, const RevisitSubmap& current,
                                const RevisitDirectionStats& forward, const RevisitDirectionStats& reverse,
                                const RevisitDirectionStats& predictedForward,
                                const RevisitDirectionStats& predictedReverse,
                                double cycleAtTargetMm, double cycleAngleDeg,
                                CommonSupport getCommonSupport)
{
    if (sufficientHoldout(forward, predictedForward) && sufficientHoldout(reverse, predictedReverse)) {
        return true;
    }
    const std::size_t minSites = std::min<std::size_t>(
        200U, std::max<std::size_t>(60U, std::min(anchor.fitPoints.size(), current.fitPoints.size()) / 3U));

    const auto partialDirOk = [](const RevisitDirectionStats& stats, const RevisitDirectionStats& seed) {
        return stats.correspondences >= kMinPairs && stats.coverage >= kMinPartialWindowCoverage &&
            stats.p95MatchedMm <= kMaxPartialHoldoutP95Mm &&
            stats.spanMajorMm >= 1.5 && stats.spanMinorMm >= 1.0 &&
            stats.coverage + 0.06 >= seed.coverage;
    };
    const auto commonDirOk = [](const RevisitDirectionStats& stats) {
        return stats.correspondences >= kMinPairs && stats.coverage >= kMinCommonFootprintCoverage &&
            stats.p95MatchedMm <= kMaxCommonFootprintP95Mm &&
            stats.spanMajorMm >= 1.5 && stats.spanMinorMm >= 1.0;
    };
    if (partialDirOk(forward, predictedForward) && partialDirOk(reverse, predictedReverse)) {
        const auto& commonSupport = getCommonSupport();
        if (commonSupport.fitPairedSites >= minSites &&
            commonDirOk(commonSupport.forward) && commonDirOk(commonSupport.reverse)) {
            return true;
        }
    }

    // 跨视角斜交重访（如咬合面扫完后倾斜扫颊侧/舌侧）：全窗重叠约 30%~50%，但双方偶帧互惠复现公共点充沛且双向对称拟合极度自洽.
    const auto obliqueWindowDirOk = [](const RevisitDirectionStats& stats, const RevisitDirectionStats& seed) {
        return stats.correspondences >= kMinPairs && stats.coverage >= 0.30 &&
            stats.p95MatchedMm <= 0.48 &&
            stats.spanMajorMm >= 2.0 && stats.spanMinorMm >= 1.2 &&
            stats.coverage + 0.06 >= seed.coverage;
    };
    const auto obliqueCommonDirOk = [](const RevisitDirectionStats& stats) {
        return stats.correspondences >= kMinPairs && stats.coverage >= 0.82 &&
            stats.p95MatchedMm <= 0.45 &&
            stats.spanMajorMm >= 1.5 && stats.spanMinorMm >= 1.0;
    };
    if (cycleAtTargetMm <= 0.25 && cycleAngleDeg <= 2.2 &&
        obliqueWindowDirOk(forward, predictedForward) && obliqueWindowDirOk(reverse, predictedReverse)) {
        const auto& commonSupport = getCommonSupport();
        const std::size_t obliqueMinSites = std::max<std::size_t>(400U, minSites * 2U);
        if (commonSupport.fitPairedSites >= obliqueMinSites &&
            obliqueCommonDirOk(commonSupport.forward) && obliqueCommonDirOk(commonSupport.reverse)) {
            return true;
        }
    }
    return false;
}

// ---------------- 无位姿依赖的内蕴三维局部起伏特征召回（仅读取偶帧拟合观测） ----------------
using ReliefDesc = Eigen::Matrix<double, 21, 1>;

struct ReliefLandmarkSet {
    std::vector<Vec> points;
    std::vector<ReliefDesc> descriptors;
};

double linearQuantile(std::vector<double>& sorted, double q)
{
    if (sorted.empty()) return 0.0;
    if (sorted.size() == 1U) return sorted.front();
    const double pos = q * static_cast<double>(sorted.size() - 1U);
    const auto lo = static_cast<std::size_t>(std::floor(pos));
    const auto hi = std::min(sorted.size() - 1U, lo + 1U);
    const double frac = pos - static_cast<double>(lo);
    return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

ReliefLandmarkSet extractReliefLandmarks(const Points& observation, const Vec& cameraOriginInSubmap)
{
    ReliefLandmarkSet result;
    if (observation.size() < kMinPairs) return result;
    const PointIndex fullIndex(observation);
    const auto centers = sampleRevisitObservation(observation, 0.60);
    std::vector<Vec> fine, ring;
    std::vector<double> scaledHeights;
    for (const auto& rawCenter : centers) {
        const Vec p = rawCenter.cast<double>();
        fine.clear();
        std::vector<std::pair<double, Vec>> neighbors;
        fullIndex.visit(p, 1.75, [&](std::size_t idx, double sqDist) {
            const Vec diff = fullIndex.point(idx) - p;
            const double r = std::sqrt(sqDist);
            neighbors.emplace_back(r, diff);
            if (r <= 0.60) fine.push_back(diff);
        });
        if (fine.size() < 12U) continue;
        Vec fineMean = Vec::Zero();
        Eigen::Matrix3d fineSecond = Eigen::Matrix3d::Zero();
        for (const auto& q : fine) {
            fineMean += q;
            fineSecond.noalias() += q * q.transpose();
        }
        fineMean /= static_cast<double>(fine.size());
        const Eigen::Matrix3d fineCov = fineSecond / static_cast<double>(fine.size()) - fineMean * fineMean.transpose();
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> fineEigen(fineCov);
        if (fineEigen.info() != Eigen::Success) continue;
        const auto& fineVals = fineEigen.eigenvalues();
        if (fineVals[1] < 0.012 || fineVals[0] > 0.18 * fineVals[1]) continue;

        Vec normal = fineEigen.eigenvectors().col(0);
        const Vec ray = p - cameraOriginInSubmap;
        const double rayNorm = ray.norm();
        if (rayNorm < 1.0) continue;
        if (normal.dot(ray) > 0.0) normal = -normal;
        if (-normal.dot(ray) / rayNorm < 0.24) continue;

        const Vec axisU = fineEigen.eigenvectors().col(1);
        const Vec axisV = fineEigen.eigenvectors().col(2);
        ReliefDesc sig = ReliefDesc::Zero();
        constexpr std::array<std::pair<double, double>, 3> kShells{{{0.27, 0.68}, {0.68, 1.10}, {1.10, 1.70}}};
        bool validAllShells = true;
        int offset = 0;
        for (const auto& [innerR, outerR] : kShells) {
            std::array<int, 4> quadCounts{0, 0, 0, 0};
            ring.clear();
            scaledHeights.clear();
            for (const auto& [r, q] : neighbors) {
                if (r <= innerR || r > outerR) continue;
                const int quad = (q.dot(axisU) >= 0.0 ? 1 : 0) + (q.dot(axisV) >= 0.0 ? 2 : 0);
                ++quadCounts[quad];
                ring.push_back(q);
                scaledHeights.push_back(q.dot(normal) / outerR);
            }
            if (*std::min_element(quadCounts.begin(), quadCounts.end()) < 2 || ring.size() < 8U) {
                validAllShells = false;
                break;
            }
            std::sort(scaledHeights.begin(), scaledHeights.end());
            sig[offset + 0] = linearQuantile(scaledHeights, 0.10);
            sig[offset + 1] = linearQuantile(scaledHeights, 0.30);
            sig[offset + 2] = linearQuantile(scaledHeights, 0.50);
            sig[offset + 3] = linearQuantile(scaledHeights, 0.70);
            sig[offset + 4] = linearQuantile(scaledHeights, 0.90);

            Vec ringMean = Vec::Zero();
            Eigen::Matrix3d ringSecond = Eigen::Matrix3d::Zero();
            for (const auto& q : ring) {
                ringMean += q;
                ringSecond.noalias() += q * q.transpose();
            }
            ringMean /= static_cast<double>(ring.size());
            const Eigen::Matrix3d ringCov = ringSecond / static_cast<double>(ring.size()) - ringMean * ringMean.transpose();
            const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> ringEigen(ringCov, Eigen::EigenvaluesOnly);
            if (ringEigen.info() != Eigen::Success || ringEigen.eigenvalues()[2] <= 1e-9) {
                validAllShells = false;
                break;
            }
            const auto& rv = ringEigen.eigenvalues();
            sig[offset + 5] = std::sqrt(std::max(0.0, rv[0])) / outerR;
            sig[offset + 6] = 0.2 * std::sqrt(std::max(0.0, rv[1]) / rv[2]);
            offset += 7;
        }
        if (validAllShells) {
            result.points.push_back(p);
            result.descriptors.push_back(sig);
        }
    }
    return result;
}

Pose fitRigidUmeyama(const std::vector<Vec>& sourcePts, const std::vector<Vec>& targetPts)
{
    Vec srcMean = Vec::Zero(), dstMean = Vec::Zero();
    const double invN = 1.0 / static_cast<double>(sourcePts.size());
    for (std::size_t i = 0; i < sourcePts.size(); ++i) {
        srcMean += sourcePts[i];
        dstMean += targetPts[i];
    }
    srcMean *= invN;
    dstMean *= invN;
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (std::size_t i = 0; i < sourcePts.size(); ++i) {
        cov.noalias() += (targetPts[i] - dstMean) * (sourcePts[i] - srcMean).transpose();
    }
    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(cov, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d diag = Eigen::Matrix3d::Identity();
    if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0) {
        diag(2, 2) = -1.0;
    }
    Pose pose = Pose::Identity();
    pose.linear() = svd.matrixU() * diag * svd.matrixV().transpose();
    pose.translation() = dstMean - pose.linear() * srcMean;
    return pose;
}

struct ReliefHypothesis {
    bool valid = false;
    std::size_t matchedSites = 0;
    double residualP90Mm = std::numeric_limits<double>::infinity();
    double meanDescDist = std::numeric_limits<double>::infinity();
    Pose targetFromSource = Pose::Identity();
};

ReliefHypothesis matchReliefPair(const ReliefLandmarkSet& target, const ReliefLandmarkSet& source)
{
    ReliefHypothesis best;
    if (target.points.size() < 7U || source.points.size() < 7U) return best;

    const auto top3Neighbors = [](const std::vector<ReliefDesc>& queries, const std::vector<ReliefDesc>& refs) {
        std::vector<std::array<std::pair<double, std::size_t>, 3>> all(queries.size());
        for (std::size_t i = 0; i < queries.size(); ++i) {
            all[i].fill({std::numeric_limits<double>::infinity(), kMissing});
            for (std::size_t j = 0; j < refs.size(); ++j) {
                const double d = (queries[i] - refs[j]).norm();
                for (std::size_t k = 0; k < 3U; ++k) {
                    if (d < all[i][k].first) {
                        for (std::size_t s = 2U; s > k; --s) all[i][s] = all[i][s - 1U];
                        all[i][k] = {d, j};
                        break;
                    }
                }
            }
        }
        return all;
    };

    // 双向互为 top-3 描述子近邻，抑制平滑重复牙面的单向误匹配
    const auto fwdTop3 = top3Neighbors(target.descriptors, source.descriptors);
    const auto revTop3 = top3Neighbors(source.descriptors, target.descriptors);
    struct MatchEdge {
        std::size_t targetIdx = 0;
        std::size_t sourceIdx = 0;
        double descDist = 0.0;
    };
    std::vector<MatchEdge> edges;
    for (std::size_t i = 0; i < fwdTop3.size(); ++i) {
        for (const auto& [dist, j] : fwdTop3[i]) {
            if (j == kMissing) continue;
            bool mutual = false;
            for (const auto& [revDist, backIdx] : revTop3[j]) {
                (void)revDist;
                if (backIdx == i) {
                    mutual = true;
                    break;
                }
            }
            if (mutual) edges.push_back({i, j, dist});
        }
    }
    if (edges.size() < 7U) return best;

    const std::size_t m = edges.size();
    std::vector<std::vector<unsigned char>> compat(m, std::vector<unsigned char>(m, 0U));
    std::vector<int> degree(m, 0);
    for (std::size_t u = 0; u < m; ++u) {
        for (std::size_t v = u + 1U; v < m; ++v) {
            if (edges[u].targetIdx == edges[v].targetIdx || edges[u].sourceIdx == edges[v].sourceIdx) continue;
            const double dT = (target.points[edges[u].targetIdx] - target.points[edges[v].targetIdx]).norm();
            const double dS = (source.points[edges[u].sourceIdx] - source.points[edges[v].sourceIdx]).norm();
            if (dT >= 1.5 && dS >= 1.5 && std::abs(dT - dS) <= 0.25) {
                compat[u][v] = compat[v][u] = 1U;
                ++degree[u];
                ++degree[v];
            }
        }
    }

    std::vector<std::size_t> starts(m);
    for (std::size_t u = 0; u < m; ++u) starts[u] = u;
    std::sort(starts.begin(), starts.end(), [&](std::size_t a, std::size_t b) {
        if (degree[a] != degree[b]) return degree[a] > degree[b];
        if (edges[a].descDist != edges[b].descDist) return edges[a].descDist < edges[b].descDist;
        return a < b;
    });
    if (starts.size() > 120U) starts.resize(120U);

    std::vector<std::size_t> neighbors, avail;
    std::vector<std::pair<double, std::size_t>> residuals;
    for (const std::size_t i : starts) {
        if (degree[i] < 5) break;
        neighbors.clear();
        for (std::size_t j = 0; j < m; ++j) {
            if (compat[i][j]) neighbors.push_back(j);
        }
        std::sort(neighbors.begin(), neighbors.end(), [&](std::size_t a, std::size_t b) {
            if (edges[a].descDist != edges[b].descDist) return edges[a].descDist < edges[b].descDist;
            return a < b;
        });
        if (neighbors.size() > 28U) neighbors.resize(28U);

        for (std::size_t na = 0; na < neighbors.size(); ++na) {
            const std::size_t j = neighbors[na];
            for (std::size_t nb = na + 1U; nb < neighbors.size(); ++nb) {
                const std::size_t k = neighbors[nb];
                if (!compat[j][k]) continue;
                const double doubleAreaT = ((target.points[edges[j].targetIdx] - target.points[edges[i].targetIdx])
                    .cross(target.points[edges[k].targetIdx] - target.points[edges[i].targetIdx])).norm();
                const double doubleAreaS = ((source.points[edges[j].sourceIdx] - source.points[edges[i].sourceIdx])
                    .cross(source.points[edges[k].sourceIdx] - source.points[edges[i].sourceIdx])).norm();
                if (doubleAreaT < 2.0 || doubleAreaS < 2.0) continue;

                avail.clear();
                avail.push_back(i);
                avail.push_back(j);
                avail.push_back(k);
                for (std::size_t z = 0; z < m; ++z) {
                    if (compat[i][z] && compat[j][z] && compat[k][z]) avail.push_back(z);
                }
                if (avail.size() < 7U) continue;

                const Pose triPose = fitRigidUmeyama(
                    {source.points[edges[i].sourceIdx], source.points[edges[j].sourceIdx], source.points[edges[k].sourceIdx]},
                    {target.points[edges[i].targetIdx], target.points[edges[j].targetIdx], target.points[edges[k].targetIdx]});

                residuals.clear();
                for (const std::size_t z : avail) {
                    const double err = (triPose * source.points[edges[z].sourceIdx] - target.points[edges[z].targetIdx]).norm();
                    if (err <= 0.36) residuals.emplace_back(err, z);
                }
                if (residuals.size() < 7U) continue;
                std::sort(residuals.begin(), residuals.end());

                std::set<std::size_t> usedT, usedS;
                std::vector<Vec> inlierSrc, inlierDst;
                std::vector<std::size_t> chosen;
                for (const auto& [err, z] : residuals) {
                    (void)err;
                    if (usedT.count(edges[z].targetIdx) || usedS.count(edges[z].sourceIdx)) continue;
                    usedT.insert(edges[z].targetIdx);
                    usedS.insert(edges[z].sourceIdx);
                    chosen.push_back(z);
                    inlierSrc.push_back(source.points[edges[z].sourceIdx]);
                    inlierDst.push_back(target.points[edges[z].targetIdx]);
                }
                if (chosen.size() < 7U) continue;

                const Pose refined = fitRigidUmeyama(inlierSrc, inlierDst);
                Vec meanS = Vec::Zero();
                for (const auto& ps : inlierSrc) meanS += ps;
                meanS /= static_cast<double>(inlierSrc.size());
                Eigen::Matrix3d covS = Eigen::Matrix3d::Zero();
                std::vector<double> finalRes;
                finalRes.reserve(chosen.size());
                double descSum = 0.0;
                for (std::size_t cIdx = 0; cIdx < chosen.size(); ++cIdx) {
                    const Vec d = inlierSrc[cIdx] - meanS;
                    covS.noalias() += d * d.transpose();
                    finalRes.push_back((refined * inlierSrc[cIdx] - inlierDst[cIdx]).norm());
                    descSum += edges[chosen[cIdx]].descDist;
                }
                covS /= static_cast<double>(inlierSrc.size());
                const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spanEig(covS, Eigen::EigenvaluesOnly);
                if (spanEig.info() != Eigen::Success || std::sqrt(std::max(0.0, spanEig.eigenvalues()[1])) < 1.0) {
                    continue;
                }
                std::sort(finalRes.begin(), finalRes.end());
                const double p90 = linearQuantile(finalRes, 0.90);
                if (p90 > 0.36) continue;
                const double meanDesc = descSum / static_cast<double>(chosen.size());

                const bool better = !best.valid ||
                    chosen.size() > best.matchedSites ||
                    (chosen.size() == best.matchedSites && p90 < best.residualP90Mm - 1e-9) ||
                    (chosen.size() == best.matchedSites && std::abs(p90 - best.residualP90Mm) <= 1e-9 &&
                     meanDesc < best.meanDescDist);
                if (better) {
                    best.valid = true;
                    best.matchedSites = chosen.size();
                    best.residualP90Mm = p90;
                    best.meanDescDist = meanDesc;
                    best.targetFromSource = refined;
                }
            }
        }
    }
    return best;
}

std::vector<ReliefLandmarkSet> buildSubmapReliefViews(const RevisitSubmap& submap)
{
    std::vector<ReliefLandmarkSet> views;
    std::size_t fitIdx = 0;
    for (const auto& member : submap.members) {
        if (member.holdout) continue;
        if (fitIdx < submap.fitObservations.size()) {
            if (fitIdx == 0U || fitIdx == 2U) {
                const Vec camOrigin = member.submapFromFrame.block<3, 1>(0, 3).cast<double>();
                auto landmarks = extractReliefLandmarks(submap.fitObservations[fitIdx], camOrigin);
                if (landmarks.points.size() >= 7U) {
                    views.push_back(std::move(landmarks));
                }
            }
            ++fitIdx;
        }
    }
    if (views.empty() && submap.fitPoints.size() >= kMinPairs) {
        auto fallback = extractReliefLandmarks(submap.fitPoints, Vec::Zero());
        if (fallback.points.size() >= 7U) views.push_back(std::move(fallback));
    }
    return views;
}

Points commonWitnesses(const Points& source, const PointIndex& sourceIndex,
                      const PointIndex& targetIndex, const Pose& targetFromSource)
{
    Points witnesses;
    const Pose sourceFromTarget = targetFromSource.inverse();
    for (std::size_t i = 0; i < source.size(); ++i) {
        const auto target = targetIndex.nearest(targetFromSource * sourceIndex.point(i), kCheckRadius);
        if (target != kMissing &&
            sourceIndex.nearest(sourceFromTarget * targetIndex.point(target), kCheckRadius) == i) {
            witnesses.push_back(source[i]);
        }
    }
    return witnesses;
}

Points recurringFitSites(const RevisitSubmap& submap)
{
    std::vector<PointIndex> views;
    views.reserve(submap.fitObservations.size());
    for (const auto& observation : submap.fitObservations) views.emplace_back(observation);
    Points recurring;
    for (const auto& point : submap.fitPoints) {
        int seen = 0;
        for (const auto& view : views) {
            if (view.contains(point.cast<double>(), kCheckRadius) && ++seen == 2) {
                recurring.push_back(point);
                break;
            }
        }
    }
    return recurring;
}

Points restrictToFitFootprint(const Points& holdout, const PointIndex& footprint)
{
    Points region;
    for (const auto& point : holdout) {
        if (footprint.contains(point.cast<double>(), kFitFootprintRadius)) region.push_back(point);
    }
    return region;
}

RevisitCommonSupportStats checkCommonSupport(const RevisitSubmap& anchor, const RevisitSubmap& current,
                                            const Points& anchorRecurring, const Points& currentRecurring,
                                            const Pose& measured)
{
    const PointIndex anchorIndex(anchorRecurring), currentIndex(currentRecurring);
    const auto inverse = measured.inverse();
    const auto anchorSites = commonWitnesses(anchorRecurring, anchorIndex, currentIndex, inverse);
    const auto currentSites = commonWitnesses(currentRecurring, currentIndex, anchorIndex, measured);
    const auto anchorRegion = restrictToFitFootprint(anchor.holdoutPoints, PointIndex(anchorSites));
    const auto currentRegion = restrictToFitFootprint(current.holdoutPoints, PointIndex(currentSites));
    return {std::min(anchorSites.size(), currentSites.size()),
            checkHoldout(currentRegion, PointIndex(anchorRegion), measured),
            checkHoldout(anchorRegion, PointIndex(currentRegion), inverse)};
}

bool hasVisibleWitness(const RevisitDirectionStats& stats)
{
    // Positive evidence of continued visibility only. Failing this loose
    // check cannot distinguish departure, dropout and an uncertain pose.
    return stats.correspondences >= kMinPairs && stats.coverage >= kMinVisibleWitnessCoverage &&
        stats.spanMajorMm >= 1.0 && stats.spanMinorMm >= 0.5;
}

template<class Submaps>
void checkChronology(RevisitCandidateResult& result, const Submaps& submaps,
                     const std::vector<PointIndex>& fits, const std::vector<PointIndex>& holdouts,
                     std::size_t i, std::size_t j, bool decisionOnly)
{
    result.chronologyStatus = "departure_unproven";
    result.interveningWindows = j - i - 1U;
    if (result.interveningWindows == 0) return;
    const Pose anchorFromCurrent(result.anchorFromCurrent);
    const auto past = commonWitnesses(submaps[i].holdoutPoints, holdouts[i], holdouts[j], anchorFromCurrent.inverse());
    const auto recent = commonWitnesses(submaps[j].holdoutPoints, holdouts[j], holdouts[i], anchorFromCurrent);
    if (past.size() < kMinPairs || recent.size() < kMinPairs) return;
    const auto boundsOf = [](const Points& points) {
        Eigen::AlignedBox3d box;
        for (const auto& p : points) box.extend(p.cast<double>());
        return box;
    };
    const auto pastBounds = boundsOf(past);
    const auto recentBounds = boundsOf(recent);
    const Pose worldFromPast(submaps[i].worldFromSubmap.cast<double>());
    const Pose worldFromRecent(submaps[j].worldFromSubmap.cast<double>());
    const Vec focusCurrent = center(submaps[j].fitPoints);
    const Vec worldTargetPast = worldFromPast * (anchorFromCurrent * focusCurrent);
    const Vec worldTargetRecent = worldFromRecent * focusCurrent;

    bool coversTimeline = true;
    int previousSource = submaps[i].members.back().sourceId;
    std::size_t consecutiveAway = 0;
    std::size_t maxConsecutiveAway = 0;
    for (auto k = i + 1U; k < j; ++k) {
        const auto& middle = submaps[k];
        if (middle.members.empty()) {
            coversTimeline = false;
            consecutiveAway = 0;
            continue;
        }
        coversTimeline = coversTimeline && middle.members.front().sourceId - previousSource == 1;
        previousSource = middle.members.back().sourceId;
        const Pose worldFromMiddle(middle.worldFromSubmap.cast<double>());
        const Pose middleFromWorld = worldFromMiddle.inverse();
        const Pose middleFromPast = middleFromWorld * worldFromPast;
        const Pose middleFromRecent = middleFromWorld * worldFromRecent;

        // 仅当中间窗口自身包含充足的真实三维表面观测（排除丢帧/空窗口）时，才检验正面的离开证据
        bool clearlyDeparted = false;
        if (middle.fitPoints.size() >= kMinPairs && middle.holdoutPoints.size() >= kMinPairs) {
            const Vec worldMiddleSurface = worldFromMiddle * center(middle.fitPoints);
            const double surfaceExcursionMm = std::min((worldMiddleSurface - worldTargetPast).norm(),
                                                       (worldMiddleSurface - worldTargetRecent).norm());
            const double angleFromPastDeg = Eigen::AngleAxisd(
                worldFromPast.linear().transpose() * worldFromMiddle.linear()).angle() * 180.0 / 3.141592653589793;
            const double angleFromRecentDeg = Eigen::AngleAxisd(
                worldFromRecent.linear().transpose() * worldFromMiddle.linear()).angle() * 180.0 / 3.141592653589793;
            const double minAngleExcursionDeg = std::min(angleFromPastDeg, angleFromRecentDeg);

            result.maxInterveningExcursionMm = std::max(result.maxInterveningExcursionMm, surfaceExcursionMm);
            result.maxInterveningExcursionDeg = std::max(result.maxInterveningExcursionDeg, minAngleExcursionDeg);

            clearlyDeparted = surfaceExcursionMm >= kMinDepartureSurfaceExcursionMm ||
                (surfaceExcursionMm >= kMinDepartureCombinedExcursionMm && minAngleExcursionDeg >= kMinDepartureAngleDeg);
        }

        // Both chronology decisions are conjunctions. Skip work only when
        // neither can still pass, or bounds prove there are no correspondences.
        bool jointlyVisible = true;
        const auto checkWitness = [&](const Points& source, const Eigen::AlignedBox3d& bounds,
                                      const PointIndex& target, const Pose& pose) {
            if (!jointlyVisible && !clearlyDeparted) return;
            if (!target.mayOverlap(bounds, pose, kCheckRadius)) {
                jointlyVisible = false;
                return;
            }
            const auto stats = checkHoldout<false>(source, target, pose);
            jointlyVisible &= hasVisibleWitness(stats);
            clearlyDeparted &= stats.coverage <= kMaxAwayWitnessCoverage;
        };
        checkWitness(past, pastBounds, fits[k], middleFromPast);
        checkWitness(recent, recentBounds, fits[k], middleFromRecent);
        checkWitness(past, pastBounds, holdouts[k], middleFromPast);
        checkWitness(recent, recentBounds, holdouts[k], middleFromRecent);
        if (jointlyVisible) ++result.jointlyVisibleWindows;
        if (clearlyDeparted) {
            ++result.awayObservedWindows;
            ++consecutiveAway;
            maxConsecutiveAway = std::max(maxConsecutiveAway, consecutiveAway);
        } else {
            consecutiveAway = 0;
        }
        const auto unexamined = j - k - 1U;
        if (decisionOnly && (maxConsecutiveAway >= 2U || result.awayObservedWindows >= 3U) &&
            result.jointlyVisibleWindows + unexamined <= result.interveningWindows / 2U) {
            // Even if every remaining window is visible, it cannot overturn this result.
            result.chronologyStatus = "departed_and_returned";
            return;
        }
    }
    if (coversTimeline && submaps[j].members.front().sourceId - previousSource == 1 &&
        result.jointlyVisibleWindows == result.interveningWindows) {
        result.chronologyStatus = "continuous_support";
        return;
    }
    if ((maxConsecutiveAway >= 2U || result.awayObservedWindows >= 3U) &&
        result.jointlyVisibleWindows * 2U <= result.interveningWindows) {
        result.chronologyStatus = "departed_and_returned";
    }
}

void verify(RevisitCandidateResult& result, const RevisitSubmap& anchor, const RevisitSubmap& current,
            const Points& anchorRecurring, const Points& currentRecurring,
            const PointIndex& anchorFit, const PointIndex& currentFit,
            const PointIndex& anchorHoldout, const PointIndex& currentHoldout, const Pose& seed,
            bool online, tbb::task_arena* legacyArena)
{
    const Pose predicted(result.predictedAnchorFromCurrent);
    Fit forward, reverse;
    if (legacyArena) {
        legacyArena->execute([&] {
            tbb::parallel_invoke(
                [&] { forward = refine(current.fitPoints, anchorFit, seed); },
                [&] { reverse = refine(anchor.fitPoints, currentFit, seed.inverse()); });
        });
    } else if (online) {
        forward = refine(current.fitPoints, anchorFit, seed, true);
        if (forward.measured) reverse = refine(anchor.fitPoints, currentFit, seed.inverse(), true);
    } else {
        result.predictedForward = checkHoldout(current.holdoutPoints, anchorHoldout, predicted);
        result.predictedReverse = checkHoldout(anchor.holdoutPoints, currentHoldout, predicted.inverse());
        forward = refine(current.fitPoints, anchorFit, seed);
        reverse = refine(anchor.fitPoints, currentFit, seed.inverse());
    }
    result.observableDof = std::min(forward.dof, reverse.dof);
    result.observabilityEigenvalues =
        forward.dof <= reverse.dof ? forward.spectrum : reverse.spectrum;
    if (!forward.measured || !reverse.measured) {
        result.reason = forward.weak || reverse.weak ? "weak_fit_directions" : "insufficient_fit";
        return;
    }
    const Vec focus = center(current.fitPoints);
    const Pose inverseReverse = reverse.pose.inverse();
    result.cycleAtTargetMm = (forward.pose * focus - inverseReverse * focus).norm();
    result.cycleAngleDeg = Eigen::AngleAxisd(forward.pose.linear().transpose() * inverseReverse.linear())
        .angle() * 180.0 / 3.141592653589793;
    const Pose measured = midpoint(forward.pose, inverseReverse, focus);
    result.fitAvailable = true;
    result.anchorFromCurrent = measured.matrix();
    const bool disagreement = result.cycleAtTargetMm > 0.35 || result.cycleAngleDeg > 3.0;
    if (online && disagreement) {
        result.reason = "direction_disagreement";
        return;
    }
    result.forward = checkHoldout(current.holdoutPoints, anchorHoldout, measured);
    result.reverse = checkHoldout(anchor.holdoutPoints, currentHoldout, measured.inverse());
    if (online) {
        // Only predicted coverage participates in the gate; no distances are needed.
        result.predictedForward = checkHoldout<false>(current.holdoutPoints, anchorHoldout, predicted);
        result.predictedReverse = checkHoldout<false>(anchor.holdoutPoints, currentHoldout, predicted.inverse());
    } else {
        result.commonSupport = checkCommonSupport(anchor, current, anchorRecurring, currentRecurring, measured);
    }
    if (disagreement) {
        result.reason = "direction_disagreement";
        return;
    }
    const auto commonSupport = [&]() -> const RevisitCommonSupportStats& {
        if (online) {
            result.commonSupport = checkCommonSupport(anchor, current, anchorRecurring, currentRecurring, measured);
        }
        return result.commonSupport;
    };
    if (!sufficientCovisibleHoldout(anchor, current, result.forward, result.reverse,
                                    result.predictedForward, result.predictedReverse,
                                    result.cycleAtTargetMm, result.cycleAngleDeg, commonSupport)) {
        result.reason = "insufficient_independent_holdout";
        return;
    }
    const auto pairs = fitPairs(current.fitPoints, anchorFit, measured, 0.60);
    if (pairs.size() < kMinPairs) {
        result.reason = "insufficient_final_fit";
        return;
    }
    const auto system = buildSystem(pairs);
    const Eigen::SelfAdjointEigenSolver<NormalMatrix> eigen(system.scaled, Eigen::EigenvaluesOnly);
    if (eigen.info() != Eigen::Success || eigen.eigenvalues()[5] <= 0.0) {
        result.reason = "weak_final_directions";
        return;
    }
    const Twist spectrum = eigen.eigenvalues() / eigen.eigenvalues()[5];
    result.observabilityEigenvalues = result.observabilityEigenvalues.cwiseMin(spectrum);
    result.observableDof = static_cast<int>((result.observabilityEigenvalues.array() >= kRankFraction).count());
    if (result.observableDof < 6) {
        result.reason = "weak_final_directions";
        return;
    }
    for (const auto& pair : pairs) {
        const Vec normalLocal = measured.linear().transpose() * pair.normal;
        Twist j;
        j.head<3>() = pair.sourceLocal.cross(normalLocal);
        j.tail<3>() = normalLocal;
        result.information.noalias() += j * j.transpose();
    }
    result.accepted = true;
    result.reason = "independent_geometry_passed";
}

struct VerificationIndex {
    explicit VerificationIndex(bool fastMode = false, tbb::task_arena* arena = nullptr)
        : fastOnline(fastMode), legacyArena(arena) {}

    struct DetailedFit {
        explicit DetailedFit(const RevisitSubmap& submap)
            : planes(makeFitTarget(submap, points)), recurring(recurringFitSites(submap)) {}

        Points points; // planes borrows this vector; the owning pointer keeps it stable.
        PointIndex planes;
        Points recurring;
    };

    template<class Submaps>
    void update(const Submaps& submaps)
    {
        for (std::size_t i = coarse.size(); i < submaps.size(); ++i) {
            const auto& submap = submaps[i];
            coarse.emplace_back(submap.fitPoints);
            holdouts.emplace_back(submap.holdoutPoints);
            detailed.emplace_back();
            Vec worldCenter = Vec::Zero();
            if (!submap.fitPoints.empty()) {
                worldCenter = Pose(submap.worldFromSubmap.cast<double>()) * center(submap.fitPoints);
            }
            worldCenters.push_back(worldCenter);
            reliefViews.emplace_back();
        }
    }

    template<class Submaps>
    double overlap(const Submaps& submaps, std::size_t i, std::size_t j,
                   const Pose& seed) const
    {
        return std::min(coarseCoverage(submaps[j].fitPoints, coarse[i], seed),
                        coarseCoverage(submaps[i].fitPoints, coarse[j], seed.inverse()));
    }

    const std::vector<ReliefLandmarkSet>& reliefFor(const RevisitSubmap& submap, std::size_t i)
    {
        if (!reliefViews[i]) reliefViews[i] = buildSubmapReliefViews(submap);
        return *reliefViews[i];
    }

    template<class Submaps>
    std::optional<Pose> recallReliefSeed(const Submaps& submaps,
                                         std::size_t i, std::size_t j,
                                         double& bestOverlap)
    {
        std::optional<Pose> chosen;
        bestOverlap = 0.0;
        const auto& anchorViews = reliefFor(submaps[i], i);
        const auto& currentViews = reliefFor(submaps[j], j);
        std::size_t bestSites = 0;
        for (const auto& targetView : anchorViews) {
            for (const auto& sourceView : currentViews) {
                const auto hyp = matchReliefPair(targetView, sourceView);
                if (!hyp.valid) continue;
                const double ov = overlap(submaps, i, j, hyp.targetFromSource);
                if (ov > bestOverlap + 1e-6 ||
                    (std::abs(ov - bestOverlap) <= 1e-6 && hyp.matchedSites > bestSites)) {
                    bestOverlap = ov;
                    bestSites = hyp.matchedSites;
                    chosen = hyp.targetFromSource;
                }
            }
        }
        return chosen;
    }

    template<class Submaps>
    void measure(RevisitCandidateResult& result, const Submaps& submaps,
                 std::size_t i, std::size_t j, const Pose& seed)
    {
        if (!detailed[i]) detailed[i] = std::make_unique<DetailedFit>(submaps[i]);
        if (!detailed[j]) detailed[j] = std::make_unique<DetailedFit>(submaps[j]);
        verify(result, submaps[i], submaps[j], detailed[i]->recurring, detailed[j]->recurring,
               detailed[i]->planes, detailed[j]->planes,
               holdouts[i], holdouts[j], seed, fastOnline || legacyArena, legacyArena);
        // Batch diagnostics also show chronology for plausible fits rejected by geometry.
        const bool online = fastOnline || legacyArena;
        if ((!online || result.accepted) && result.fitAvailable &&
            result.cycleAtTargetMm <= 0.35 && result.cycleAngleDeg <= 3.0) {
            checkChronology(result, submaps, coarse, holdouts, i, j, online);
        }
        result.admittedFactor = result.accepted &&
            std::string_view{result.chronologyStatus} == "departed_and_returned";
    }

    template<class Fn>
    void runParallel(std::size_t count, Fn&& fn) const
    {
        if (count == 0U) return;
        if (count == 1U) {
            fn(0U);
            return;
        }
        if (fastOnline) {
            // Tasks write their own slots. Ranking and admission still run in
            // fixed order, independent of which worker finishes first.
            const auto lanes = std::min(count, std::size_t{3});
            const auto runLane = [&](std::size_t lane) {
                for (std::size_t i = lane; i < count; i += lanes) fn(i);
            };
            std::array<std::future<void>, 2> workers;
            for (std::size_t lane = 1; lane < lanes; ++lane)
                workers[lane - 1] = std::async(std::launch::async, runLane, lane);
            runLane(0U);
            for (std::size_t lane = 1; lane < lanes; ++lane) workers[lane - 1].get();
            return;
        }
        const auto run = [&] {
            tbb::parallel_for(std::size_t{0}, count, [&](std::size_t k) { fn(k); });
        };
        if (legacyArena) legacyArena->execute(run);
        else run();
    }

    template<class Submaps>
    void prepareDetailedByIds(const Submaps& submaps, std::vector<std::size_t> ids)
    {
        std::sort(ids.begin(), ids.end());
        ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
        std::vector<std::size_t> missing;
        missing.reserve(ids.size());
        for (const std::size_t id : ids) {
            if (id < detailed.size() && !detailed[id]) missing.push_back(id);
        }
        runParallel(missing.size(), [&](std::size_t k) {
            const std::size_t id = missing[k];
            detailed[id] = std::make_unique<DetailedFit>(submaps[id]);
        });
    }

    template<class Submaps>
    void prepareReliefByIds(const Submaps& submaps, std::vector<std::size_t> ids)
    {
        std::sort(ids.begin(), ids.end());
        ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
        std::vector<std::size_t> missing;
        missing.reserve(ids.size());
        for (const std::size_t id : ids) {
            if (id < reliefViews.size() && !reliefViews[id]) missing.push_back(id);
        }
        runParallel(missing.size(), [&](std::size_t k) {
            const std::size_t id = missing[k];
            reliefViews[id] = buildSubmapReliefViews(submaps[id]);
        });
    }

    std::vector<std::unique_ptr<DetailedFit>> detailed;
    std::vector<PointIndex> coarse, holdouts;
    std::vector<Vec> worldCenters;
    std::vector<std::optional<std::vector<ReliefLandmarkSet>>> reliefViews;
    const bool fastOnline;
    tbb::task_arena* const legacyArena;
};

bool eligibleWindow(const RevisitSubmap& submap)
{
    return !submap.members.empty() && !submap.fitPoints.empty() && !submap.holdoutPoints.empty();
}

bool separatedWindows(const RevisitSubmap& anchor, const RevisitSubmap& current)
{
    return current.members.front().sourceId - anchor.members.back().sourceId > kMinInterveningSources;
}

Pose predictedTransform(const RevisitSubmap& anchor, const RevisitSubmap& current)
{
    return Pose(anchor.worldFromSubmap.cast<double>()).inverse() *
        Pose(current.worldFromSubmap.cast<double>());
}

bool rigidProposal(const Eigen::Matrix4d& matrix)
{
    const Eigen::Matrix3d rotation = matrix.topLeftCorner<3, 3>();
    return matrix.allFinite() && insideIndex(matrix.topRightCorner<3, 1>()) &&
        (matrix.row(3) - Eigen::RowVector4d{0., 0., 0., 1.}).cwiseAbs().maxCoeff() <= 1e-5 &&
        (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() <= 1e-3 &&
        std::abs(rotation.determinant() - 1.) <= 1e-3;
}

} // namespace

RevisitTargetPlanes estimateRevisitTargetPlanes(const Points& target)
{
    const auto observation = sampleRevisitObservation(target, 0.25);
    RevisitTargetPlanes result;
    result.testedPoints = observation.size();
    std::vector<Vec> normals;
    appendPlanarSamples(observation, result.points, normals);
    result.normals.reserve(normals.size());
    for (const auto& normal : normals) result.normals.push_back(normal.cast<float>());
    return result;
}

FixedRevisitPoseCheck checkFixedRevisitPose(
    const Points& current, const Points& historical, const Eigen::Matrix4d& historicalFromCurrent)
{
    FixedRevisitPoseCheck result;
    if (!rigidProposal(historicalFromCurrent)) {
        result.reason = "invalid_measured_pose";
        return result;
    }
    const Pose measured(historicalFromCurrent);
    const auto currentSamples = sampleRevisitObservation(current, 0.45);
    const auto historicalSamples = sampleRevisitObservation(historical, 0.45);
    result.forward = checkHoldout(currentSamples, PointIndex(historicalSamples), measured);
    result.reverse = checkHoldout(historicalSamples, PointIndex(currentSamples), measured.inverse());
    if (!sufficientHoldout(result.forward) || !sufficientHoldout(result.reverse)) {
        result.reason = "insufficient_independent_holdout";
        return result;
    }
    const auto supportedDirections = [](const Points& source, const Points& target, const Pose& pose) {
        Points surface;
        std::vector<Vec> planes;
        appendPlanarSamples(sampleRevisitObservation(target, 0.25), surface, planes);
        const auto pairs = fitPairs(source, PointIndex(surface, std::move(planes)), pose, 0.60);
        if (pairs.size() < kMinPairs) return 0;
        const Eigen::SelfAdjointEigenSolver<NormalMatrix> eigen(buildSystem(pairs).scaled, Eigen::EigenvaluesOnly);
        if (eigen.info() != Eigen::Success || eigen.eigenvalues()[5] <= 0.0) return 0;
        return static_cast<int>((eigen.eigenvalues().array() >= kRankFraction * eigen.eigenvalues()[5]).count());
    };
    result.forwardObservableDof = supportedDirections(currentSamples, historical, measured);
    result.reverseObservableDof = supportedDirections(historicalSamples, current, measured.inverse());
    result.passed = result.forwardObservableDof == 6 && result.reverseObservableDof == 6;
    result.reason = result.passed ? "fixed_pose_cross_check_passed" : "weak_fixed_pose_directions";
    return result;
}

namespace {

struct RevisitMeasureTask {
    std::size_t resultIndex = 0;
    std::size_t i = 0;
    std::size_t j = 0;
    Pose seed = Pose::Identity();
};

template<class Submaps>
std::vector<RevisitCandidateResult> evaluateCandidates(
    const Submaps& submaps, VerificationIndex& index, std::size_t firstCurrent,
    std::size_t endCurrent, bool allowRelief, const RevisitRecallOptions& recall)
{
    std::vector<RevisitCandidateResult> results;
    std::vector<Pose> activeSeeds;
    struct ReliefTask {
        std::size_t resultIndex = 0;
        std::size_t i = 0;
        std::size_t j = 0;
        std::optional<Pose> seed;
        double overlap = 0.0;
    };
    std::vector<ReliefTask> reliefTasks;
    struct CurrentWindowSlice {
        std::size_t j = 0;
        bool hasLongRange = false;
        std::vector<std::pair<std::size_t, std::size_t>> ranked;
    };
    std::vector<CurrentWindowSlice> slices;

    for (std::size_t j = firstCurrent; j < endCurrent; ++j) {
        const auto& current = submaps[j];
        if (!eligibleWindow(current)) continue;
        CurrentWindowSlice slice;
        slice.j = j;
        bool sliceHasLongRange = false;
        for (std::size_t i = 0; i < j; ++i) {
            const auto& anchor = submaps[i];
            if (!eligibleWindow(anchor) || !separatedWindows(anchor, current)) continue;
            if (recall.anchorBeforeSource >= 0 && anchor.members.back().sourceId >= recall.anchorBeforeSource) continue;
            if (current.members.front().sourceId - anchor.members.back().sourceId >= 40) {
                sliceHasLongRange = true;
                break;
            }
        }
        slice.hasLongRange = sliceHasLongRange;
        const double reliefRadiusMm = std::max(48.0, recall.spatialRadiusMm());
        for (std::size_t i = 0; i < j; ++i) {
            const auto& anchor = submaps[i];
            if (!eligibleWindow(anchor) || !separatedWindows(anchor, current)) continue;
            if (recall.anchorBeforeSource >= 0 && anchor.members.back().sourceId >= recall.anchorBeforeSource) continue;
            const double worldCenterDist = (index.worldCenters[i] - index.worldCenters[j]).norm();
            if (!allowRelief && worldCenterDist > recall.spatialRadiusMm()) continue;
            RevisitCandidateResult result;
            result.anchorId = anchor.id;
            result.currentId = current.id;
            const Pose predictedSeed = predictedTransform(anchor, current);
            result.predictedAnchorFromCurrent = predictedSeed.matrix();
            result.coarseOverlap = index.overlap(submaps, i, j, predictedSeed);
            result.seedSource = "tracking_prediction";

            const std::size_t resultIndex = results.size();
            const bool longRangeAnchor = current.members.front().sourceId - anchor.members.back().sourceId >= 40;
            const bool afterGap = (j > 0U && !submaps[j - 1U].members.empty() &&
                                   current.members.front().sourceId - submaps[j - 1U].members.back().sourceId > 1);
            if (allowRelief && (!sliceHasLongRange || longRangeAnchor) &&
                result.coarseOverlap < 0.75 && (worldCenterDist <= reliefRadiusMm || afterGap)) {
                reliefTasks.push_back({resultIndex, i, j, std::nullopt, 0.0});
            }
            slice.ranked.emplace_back(i, resultIndex);
            results.push_back(result);
            activeSeeds.push_back(predictedSeed);
        }
        slices.push_back(std::move(slice));
    }

    // 预构建起伏视图并确定性并行执行无位姿依赖的 3D 起伏召回.
    if (!reliefTasks.empty()) {
        if (index.fastOnline) {
            // Predictive overlap is cheap. Bound intrinsic seed generation in
            // live windows; the full offline sweep still handles skipped pairs.
            std::vector<std::pair<double, std::size_t>> ranked;
            ranked.reserve(reliefTasks.size());
            for (std::size_t idx = 0; idx < reliefTasks.size(); ++idx) {
                const auto& task = reliefTasks[idx];
                const double score = results[task.resultIndex].coarseOverlap -
                    0.012 * (index.worldCenters[task.i] - index.worldCenters[task.j]).norm();
                ranked.emplace_back(-score, idx);
            }
            std::sort(ranked.begin(), ranked.end());
            const std::size_t limit = recall.boosted || recall.anchorBeforeSource >= 0 ? 8U : 4U;
            decltype(reliefTasks) chosen;
            for (std::size_t i = 0; i < std::min(limit, ranked.size()); ++i)
                chosen.push_back(std::move(reliefTasks[ranked[i].second]));
            reliefTasks = std::move(chosen);
        }
        std::vector<std::size_t> reliefIds;
        reliefIds.reserve(reliefTasks.size() * 2U);
        for (const auto& t : reliefTasks) {
            reliefIds.push_back(t.i);
            reliefIds.push_back(t.j);
        }
        index.prepareReliefByIds(submaps, std::move(reliefIds));
        index.runParallel(reliefTasks.size(), [&](std::size_t k) {
            auto& t = reliefTasks[k];
            t.seed = index.recallReliefSeed(submaps, t.i, t.j, t.overlap);
        });
        for (const auto& t : reliefTasks) {
            auto& result = results[t.resultIndex];
            if (t.seed && t.overlap >= 0.35 && t.overlap > result.coarseOverlap + 0.05) {
                if (index.fastOnline && !recall.boosted && recall.anchorBeforeSource < 0) {
                    const Pose expected(result.predictedAnchorFromCurrent);
                    const Eigen::Matrix3d change = expected.linear().transpose() * t.seed->linear();
                    if (Eigen::AngleAxisd(change).angle() > 0.55) continue;
                }
                activeSeeds[t.resultIndex] = *t.seed;
                result.coarseOverlap = t.overlap;
                result.seedSource = "intrinsic_xyz_relief";
            }
        }
    }

    std::vector<RevisitMeasureTask> measureTasks;
    std::vector<std::size_t> detailedIds;
    for (auto& slice : slices) {
        const auto& current = submaps[slice.j];
        std::stable_sort(slice.ranked.begin(), slice.ranked.end(), [&](const auto& a, const auto& b) {
            // 当存在 >=40 帧跨度历史时，优先把验证名额给长程重访锚点，防止刚刚扫过的顺扫近邻霸占 Top-K.
            if (slice.hasLongRange) {
                const bool longA = current.members.front().sourceId - submaps[a.first].members.back().sourceId >= 40;
                const bool longB = current.members.front().sourceId - submaps[b.first].members.back().sourceId >= 40;
                if (longA != longB) return longA;
            }
            return results[a.second].coarseOverlap > results[b.second].coarseOverlap;
        });
        for (std::size_t order = 0; order < slice.ranked.size(); ++order) {
            const auto [i, resultIndex] = slice.ranked[order];
            auto& result = results[resultIndex];
            result.rank = order + 1U;
            const auto fitLimit = index.fastOnline ? (recall.boosted ? 4U : 2U) : kRevisitMaxProposals;
            if (result.rank > fitLimit) {
                result.reason = "outside_top_k";
            } else if (result.coarseOverlap < 0.15) {
                result.reason = "low_coarse_overlap";
            } else {
                measureTasks.push_back({resultIndex, i, slice.j, activeSeeds[resultIndex]});
                detailedIds.push_back(i);
                detailedIds.push_back(slice.j);
            }
        }
    }

    // 预先确定性填充去重后的详细拟合结构，再并行测量每个候选写入各自结果槽.
    if (!measureTasks.empty()) {
        index.prepareDetailedByIds(submaps, std::move(detailedIds));
        index.runParallel(measureTasks.size(), [&](std::size_t k) {
            const auto& t = measureTasks[k];
            index.measure(results[t.resultIndex], submaps, t.i, t.j, t.seed);
        });
    }
    return results;
}

template<class Submaps>
std::vector<RevisitCandidateResult> evaluateProposals(
    const Submaps& submaps, const std::vector<RevisitGeometryProposal>& proposals, VerificationIndex& index,
    const RevisitRecallOptions& recall)
{
    if (proposals.empty()) return {};
    using Member = std::pair<std::size_t, const RevisitSubmapMember*>;
    std::unordered_map<int, Member> membership;
    for (std::size_t i = 0; i < submaps.size(); ++i) {
        for (const auto& member : submaps[i].members) {
            if (!membership.emplace(member.sourceId, Member{i, &member}).second) {
                throw std::invalid_argument("Duplicate source in revisit submap membership");
            }
        }
    }

    index.update(submaps);
    std::vector<RevisitCandidateResult> results;
    results.reserve(proposals.size());
    std::vector<RevisitMeasureTask> measureTasks;
    std::vector<std::size_t> detailedIds;
    for (const auto& proposal : proposals) {
        const std::size_t resultIndex = results.size();
        auto& result = results.emplace_back();
        result.rank = proposal.rank;
        const auto a = membership.find(proposal.anchorSourceId);
        const auto c = membership.find(proposal.currentSourceId);
        if (a != membership.end()) result.anchorId = submaps[a->second.first].id;
        if (c != membership.end()) result.currentId = submaps[c->second.first].id;
        if (a == membership.end() || c == membership.end()) {
            result.reason = "missing_accepted_observation";
            continue;
        }
        const auto [i, anchorMember] = a->second;
        const auto [j, currentMember] = c->second;
        const auto& anchor = submaps[i];
        const auto& current = submaps[j];
        result.predictedAnchorFromCurrent = predictedTransform(anchor, current).matrix();
        if (anchorMember->holdout || currentMember->holdout) {
            result.reason = "proposal_uses_holdout_observation";
            continue;
        }
        if (proposal.rank == 0 || proposal.rank > recall.proposalLimit() ||
            !rigidProposal(proposal.anchorFrameFromCurrentFrame)) {
            result.reason = "invalid_coarse_proposal";
            continue;
        }
        if (i >= j || !eligibleWindow(anchor) || !eligibleWindow(current) ||
            !separatedWindows(anchor, current) ||
            (recall.anchorBeforeSource >= 0 && anchor.members.back().sourceId >= recall.anchorBeforeSource)) {
            result.reason = "ineligible_submap_pair";
            continue;
        }
        const Pose seed = Pose(anchorMember->submapFromFrame.cast<double>()) *
            Pose(proposal.anchorFrameFromCurrentFrame) * Pose(currentMember->submapFromFrame.cast<double>()).inverse();
        result.seedSource = "external_proposal";
        result.coarseOverlap = index.overlap(submaps, i, j, seed);
        if (result.coarseOverlap < 0.15) {
            result.reason = "low_coarse_overlap";
            continue;
        }
        measureTasks.push_back({resultIndex, i, j, seed});
        detailedIds.push_back(i);
        detailedIds.push_back(j);
    }

    if (!measureTasks.empty()) {
        index.prepareDetailedByIds(submaps, std::move(detailedIds));
        index.runParallel(measureTasks.size(), [&](std::size_t k) {
            const auto& t = measureTasks[k];
            index.measure(results[t.resultIndex], submaps, t.i, t.j, t.seed);
        });
    }
    return results;
}

} // namespace

std::vector<RevisitCandidateResult> evaluateRevisitCandidates(const std::vector<RevisitSubmap>& submaps)
{
    VerificationIndex index;
    index.update(submaps);
    return evaluateCandidates(submaps, index, 0, submaps.size(), true, {});
}

std::vector<RevisitCandidateResult> evaluateRevisitProposals(
    const std::vector<RevisitSubmap>& submaps, const std::vector<RevisitGeometryProposal>& proposals)
{
    VerificationIndex index;
    return evaluateProposals(submaps, proposals, index, {});
}

class IncrementalRevisitVerifier::Impl {
public:
    explicit Impl(const std::deque<RevisitSubmap>& sequence, bool fast)
        : submaps(sequence), arena(fast ? nullptr :
            std::make_unique<tbb::task_arena>(4, 1, tbb::task_arena::priority::low)),
          index(fast, arena.get()) {}
    const std::deque<RevisitSubmap>& submaps;
    std::unique_ptr<tbb::task_arena> arena;
    VerificationIndex index;
};

IncrementalRevisitVerifier::IncrementalRevisitVerifier(const std::deque<RevisitSubmap>& sequence,
                                                       bool fastOnline)
    : impl_(std::make_unique<Impl>(sequence, fastOnline)) {}

IncrementalRevisitVerifier::~IncrementalRevisitVerifier() = default;

std::vector<RevisitCandidateResult> IncrementalRevisitVerifier::verifyWindow(
    std::size_t current, const std::vector<RevisitGeometryProposal>& proposals, bool allowRelief,
    const RevisitRecallOptions& recall)
{
    const auto& submaps = impl_->submaps;
    if (current >= submaps.size()) return {};
    auto results = evaluateProposals(submaps, proposals, impl_->index, recall);
    const bool hasAdmittedProposal = std::any_of(results.begin(), results.end(),
        [](const auto& r) { return r.admittedFactor; });
    if (impl_->index.fastOnline && hasAdmittedProposal) return results;
    impl_->index.update(submaps);
    // 当外部提案未命中（例如跨视角颊侧/舌侧倾斜重扫）时，对空间邻域启用多视角 3D 起伏补充召回.
    auto geometric = evaluateCandidates(submaps, impl_->index, current, current + 1U,
        allowRelief || !hasAdmittedProposal, recall);
    results.insert(results.end(), std::make_move_iterator(geometric.begin()),
        std::make_move_iterator(geometric.end()));
    return results;
}

} // namespace aidite::slam::tracking_v3
