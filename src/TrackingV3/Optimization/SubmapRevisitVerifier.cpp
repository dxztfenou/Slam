#include "TrackingV3/Optimization/SubmapRevisitVerifier.h"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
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
constexpr std::size_t kTopK = 4;
constexpr int kMinInterveningSources = 16;
constexpr std::size_t kMinPairs = 80;
constexpr double kCoarseRadius = 2.0;
constexpr double kCheckRadius = 0.50;
constexpr double kFitFootprintRadius = 0.75;
constexpr double kMinCoverage = 0.75;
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
            buckets_[cellOf(point(i))].push_back(i);
        }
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

private:
    template<class Visit>
    void visit(const Vec& p, double radius, Visit visitPoint) const
    {
        if (!insideIndex(p)) return;
        const auto low = cellOf(p.array() - radius);
        const auto high = cellOf(p.array() + radius);
        for (int z = low[2]; z <= high[2]; ++z) {
            for (int y = low[1]; y <= high[1]; ++y) {
                for (int x = low[0]; x <= high[0]; ++x) {
                    const auto it = buckets_.find({x, y, z});
                    if (it == buckets_.end()) continue;
                    for (const auto i : it->second) {
                        const double squared = (point(i) - p).squaredNorm();
                        if (squared <= radius * radius) visitPoint(i, squared);
                    }
                }
            }
        }
    }

    const Points& points_;
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> buckets_;
    std::vector<Vec> planes_;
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

Fit refine(const Points& source, const PointIndex& target, Pose initial)
{
    Fit fit;
    fit.pose = initial;
    for (int iter = 0; iter <= 30; ++iter) {
        const double radius = iter < 9 ? 1.50 : iter < 18 ? 0.90 : 0.60;
        const auto pairs = fitPairs(source, target, fit.pose, radius);
        if (pairs.size() < kMinPairs) return fit;
        const auto system = buildSystem(pairs);
        const Eigen::SelfAdjointEigenSolver<NormalMatrix> eigen(system.scaled);
        if (eigen.info() != Eigen::Success || eigen.eigenvalues()[5] <= 0.0) return fit;
        fit.spectrum = eigen.eigenvalues() / eigen.eigenvalues()[5];
        fit.dof = static_cast<int>((fit.spectrum.array() >= kRankFraction).count());
        if (iter == 30) {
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
        if (iter >= 18 && step.norm() < 0.002) {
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
        hits += target.nearest(pose * source[i].cast<double>(), kCoarseRadius) != kMissing;
    }
    return static_cast<double>(hits) / static_cast<double>(count);
}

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
        const auto i = target.nearest(transformed, kCheckRadius);
        if (i == kMissing) continue;
        distances.push_back((target.point(i) - transformed).norm());
        const Vec centered = local - origin;
        sum += centered;
        second.noalias() += centered * centered.transpose();
    }
    stats.correspondences = distances.size();
    stats.coverage = static_cast<double>(stats.correspondences) / static_cast<double>(stats.samples);
    if (distances.empty()) return stats;
    const auto position = static_cast<std::size_t>(std::ceil(0.95 * distances.size())) - 1U;
    std::nth_element(distances.begin(), distances.begin() + position, distances.end());
    stats.p95MatchedMm = distances[position];
    const Vec mean = sum / static_cast<double>(distances.size());
    const Eigen::Matrix3d covariance = second / static_cast<double>(distances.size()) - mean * mean.transpose();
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
            if (view.nearest(point.cast<double>(), kCheckRadius) != kMissing && ++seen == 2) {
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
        if (footprint.nearest(point.cast<double>(), kFitFootprintRadius) != kMissing) region.push_back(point);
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
    return stats.correspondences >= kMinPairs && stats.coverage >= 0.40 &&
        stats.spanMajorMm >= 1.0 && stats.spanMinorMm >= 0.5;
}

void checkChronology(RevisitCandidateResult& result, const std::vector<RevisitSubmap>& submaps,
                     const std::vector<PointIndex>& fits, const std::vector<PointIndex>& holdouts,
                     std::size_t i, std::size_t j)
{
    result.chronologyStatus = "departure_unproven";
    result.interveningWindows = j - i - 1U;
    if (result.interveningWindows == 0) return;
    const Pose anchorFromCurrent(result.anchorFromCurrent);
    const auto past = commonWitnesses(submaps[i].holdoutPoints, holdouts[i], holdouts[j], anchorFromCurrent.inverse());
    const auto recent = commonWitnesses(submaps[j].holdoutPoints, holdouts[j], holdouts[i], anchorFromCurrent);
    if (past.size() < kMinPairs || recent.size() < kMinPairs) return;
    const Pose worldFromPast(submaps[i].worldFromSubmap.cast<double>());
    const Pose worldFromRecent(submaps[j].worldFromSubmap.cast<double>());
    bool coversTimeline = true;
    int previousSource = submaps[i].members.back().sourceId;
    for (auto k = i + 1U; k < j; ++k) {
        const auto& middle = submaps[k];
        if (middle.members.empty()) {
            coversTimeline = false;
            continue;
        }
        coversTimeline = coversTimeline && middle.members.front().sourceId - previousSource == 1;
        previousSource = middle.members.back().sourceId;
        const Pose middleFromWorld = Pose(middle.worldFromSubmap.cast<double>()).inverse();
        const Pose middleFromPast = middleFromWorld * worldFromPast;
        const Pose middleFromRecent = middleFromWorld * worldFromRecent;
        if (hasVisibleWitness(checkHoldout(past, fits[k], middleFromPast)) &&
            hasVisibleWitness(checkHoldout(recent, fits[k], middleFromRecent)) &&
            hasVisibleWitness(checkHoldout(past, holdouts[k], middleFromPast)) &&
            hasVisibleWitness(checkHoldout(recent, holdouts[k], middleFromRecent))) {
            ++result.jointlyVisibleWindows;
        }
    }
    if (coversTimeline && submaps[j].members.front().sourceId - previousSource == 1 &&
        result.jointlyVisibleWindows == result.interveningWindows) {
        result.chronologyStatus = "continuous_support";
    }
}

void verify(RevisitCandidateResult& result, const RevisitSubmap& anchor, const RevisitSubmap& current,
            const Points& anchorRecurring, const Points& currentRecurring,
            const PointIndex& anchorFit, const PointIndex& currentFit,
            const PointIndex& anchorHoldout, const PointIndex& currentHoldout, const Pose& seed)
{
    const Pose predicted(result.predictedAnchorFromCurrent);
    result.predictedForward = checkHoldout(current.holdoutPoints, anchorHoldout, predicted);
    result.predictedReverse = checkHoldout(anchor.holdoutPoints, currentHoldout, predicted.inverse());
    const auto forward = refine(current.fitPoints, anchorFit, seed);
    const auto reverse = refine(anchor.fitPoints, currentFit, seed.inverse());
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
    result.forward = checkHoldout(current.holdoutPoints, anchorHoldout, measured);
    result.reverse = checkHoldout(anchor.holdoutPoints, currentHoldout, measured.inverse());
    result.commonSupport = checkCommonSupport(anchor, current, anchorRecurring, currentRecurring, measured);
    if (result.cycleAtTargetMm > 0.35 || result.cycleAngleDeg > 3.0) {
        result.reason = "direction_disagreement";
        return;
    }
    if (!sufficientHoldout(result.forward, result.predictedForward) ||
        !sufficientHoldout(result.reverse, result.predictedReverse)) {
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
    explicit VerificationIndex(const std::vector<RevisitSubmap>& submaps)
        : fitTargetPoints(submaps.size()), recurring(submaps.size())
    {
        coarse.reserve(submaps.size());
        fits.reserve(submaps.size());
        holdouts.reserve(submaps.size());
        for (std::size_t i = 0; i < submaps.size(); ++i) {
            const auto& submap = submaps[i];
            coarse.emplace_back(submap.fitPoints);
            fits.push_back(makeFitTarget(submap, fitTargetPoints[i]));
            holdouts.emplace_back(submap.holdoutPoints);
            recurring[i] = recurringFitSites(submap);
        }
    }

    double overlap(const std::vector<RevisitSubmap>& submaps, std::size_t i, std::size_t j,
                   const Pose& seed) const
    {
        return std::min(coarseCoverage(submaps[j].fitPoints, coarse[i], seed),
                        coarseCoverage(submaps[i].fitPoints, coarse[j], seed.inverse()));
    }

    void measure(RevisitCandidateResult& result, const std::vector<RevisitSubmap>& submaps,
                 std::size_t i, std::size_t j, const Pose& seed) const
    {
        verify(result, submaps[i], submaps[j], recurring[i], recurring[j], fits[i], fits[j],
               holdouts[i], holdouts[j], seed);
        if (result.fitAvailable && result.cycleAtTargetMm <= 0.35 && result.cycleAngleDeg <= 3.0) {
            checkChronology(result, submaps, coarse, holdouts, i, j);
        }
    }

    std::vector<Points> fitTargetPoints, recurring;
    std::vector<PointIndex> coarse, fits, holdouts;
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

std::vector<RevisitCandidateResult> evaluateRevisitCandidates(const std::vector<RevisitSubmap>& submaps)
{
    std::vector<RevisitCandidateResult> results;
    const VerificationIndex index(submaps);
    for (std::size_t j = 0; j < submaps.size(); ++j) {
        const auto& current = submaps[j];
        if (!eligibleWindow(current)) continue;
        std::vector<std::pair<std::size_t, std::size_t>> ranked;
        for (std::size_t i = 0; i < j; ++i) {
            const auto& anchor = submaps[i];
            if (!eligibleWindow(anchor) || !separatedWindows(anchor, current)) continue;
            RevisitCandidateResult result;
            result.anchorId = anchor.id;
            result.currentId = current.id;
            const Pose seed = predictedTransform(anchor, current);
            result.predictedAnchorFromCurrent = seed.matrix();
            result.coarseOverlap = index.overlap(submaps, i, j, seed);
            ranked.emplace_back(i, results.size());
            results.push_back(result);
        }
        std::stable_sort(ranked.begin(), ranked.end(), [&](const auto& a, const auto& b) {
            return results[a.second].coarseOverlap > results[b.second].coarseOverlap;
        });
        for (std::size_t order = 0; order < ranked.size(); ++order) {
            const auto [i, resultIndex] = ranked[order];
            auto& result = results[resultIndex];
            result.rank = order + 1U;
            if (result.rank > kTopK) {
                result.reason = "outside_top_k";
            } else if (result.coarseOverlap < 0.15) {
                result.reason = "low_coarse_overlap";
            } else {
                index.measure(result, submaps, i, j, Pose(result.predictedAnchorFromCurrent));
            }
        }
    }
    return results;
}

std::vector<RevisitCandidateResult> evaluateRevisitProposals(
    const std::vector<RevisitSubmap>& submaps,
    const std::vector<RevisitGeometryProposal>& proposals)
{
    using Member = std::pair<std::size_t, const RevisitSubmapMember*>;
    std::unordered_map<int, Member> membership;
    for (std::size_t i = 0; i < submaps.size(); ++i) {
        for (const auto& member : submaps[i].members) {
            if (!membership.emplace(member.sourceId, Member{i, &member}).second) {
                throw std::invalid_argument("Duplicate source in revisit submap membership");
            }
        }
    }

    std::optional<VerificationIndex> index;
    std::vector<RevisitCandidateResult> results;
    results.reserve(proposals.size());
    for (const auto& proposal : proposals) {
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
        if (proposal.rank == 0 || proposal.rank > kTopK ||
            !rigidProposal(proposal.anchorFrameFromCurrentFrame)) {
            result.reason = "invalid_coarse_proposal";
            continue;
        }
        if (i >= j || !eligibleWindow(anchor) || !eligibleWindow(current) ||
            !separatedWindows(anchor, current)) {
            result.reason = "ineligible_submap_pair";
            continue;
        }
        const Pose seed = Pose(anchorMember->submapFromFrame.cast<double>()) *
            Pose(proposal.anchorFrameFromCurrentFrame) * Pose(currentMember->submapFromFrame.cast<double>()).inverse();
        if (!index) index.emplace(submaps);
        result.coarseOverlap = index->overlap(submaps, i, j, seed);
        if (result.coarseOverlap < 0.15) {
            result.reason = "low_coarse_overlap";
            continue;
        }
        index->measure(result, submaps, i, j, seed);
    }
    return results;
}

} // namespace aidite::slam::tracking_v3
