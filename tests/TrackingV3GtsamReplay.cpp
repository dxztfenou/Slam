#include "Utils/json.hpp"

#include <gtsam/config.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>

#include <Eigen/Eigenvalues>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <bcrypt.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#if !defined(GTSAM_POSE3_EXPMAP) || !defined(GTSAM_SLOW_BUT_CORRECT_BETWEENFACTOR)
#error Build the diagnostic GTSAM package with GTSAM_POSE3_EXPMAP and GTSAM_SLOW_BUT_CORRECT_BETWEENFACTOR enabled.
#endif

namespace {
namespace fs = std::filesystem;
using Json = nlohmann::json;
using namespace gtsam;

constexpr double kMaxTranslationMm = 5.0;
constexpr double kMaxRotationRad = 0.08726646259971647;
constexpr double kFixtureTranslationMm = 0.01;
constexpr double kFixtureRotationRad = 0.0001;
// Numerical agreement on a shared objective, independent of scanner accuracy.
constexpr double kCaseAgreementMm = 0.02;
constexpr double kCaseAgreementRad = 0.0005;
constexpr double kCaseAgreementRelativeCost = 1.e-6;

void require(bool condition, const std::string& message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::string readBytes(const fs::path& path)
{
    std::ifstream input(path, std::ios::binary);
    require(static_cast<bool>(input), "Cannot read " + path.string());
    std::string bytes{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    require(!input.bad(), "Read failed: " + path.string());
    return bytes;
}

std::string sha256(const std::string& bytes)
{
    require(bytes.size() <= std::numeric_limits<unsigned long>::max(), "JSON too large for SHA256");
    struct Provider {
        BCRYPT_ALG_HANDLE handle = nullptr;
        ~Provider() { if (handle) BCryptCloseAlgorithmProvider(handle, 0); }
    } provider;
    const auto success = [](NTSTATUS status) { require(status >= 0, "Windows SHA256 failed"); };
    success(BCryptOpenAlgorithmProvider(&provider.handle, BCRYPT_SHA256_ALGORITHM, nullptr, 0));
    std::array<unsigned char, 32> digest{};
    auto mutableBytes = bytes;
    success(BCryptHash(provider.handle, nullptr, 0, reinterpret_cast<PUCHAR>(mutableBytes.data()),
                       static_cast<ULONG>(mutableBytes.size()), digest.data(),
                       static_cast<ULONG>(digest.size())));
    std::ostringstream hex;
    hex << std::hex << std::setfill('0');
    for (const auto byte : digest) hex << std::setw(2) << static_cast<unsigned int>(byte);
    return hex.str();
}

void writeJson(const fs::path& path, const Json& value)
{
    std::ofstream output(path, std::ios::binary);
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output << value.dump(2) << '\n';
    output.close();
}

struct Node {
    Key key;
    int frameId;
    uint64_t event;
    Pose3 original;
    std::array<double, 16> rawOriginal;
};

struct Edge {
    std::string id;
    Key from;
    Key to;
    uint64_t event;
    bool loop;
    Pose3 measurement;
    double translationWeight;
    double rotationWeight;
    bool hasInformation = false;
    Matrix66 information = Matrix66::Zero();
    bool useHuber = false;
    double huberK = 1.345;
};

struct Problem {
    std::vector<Node> nodes;
    std::vector<Edge> factors;
    double maxAllowedTranslationMm = kMaxTranslationMm;
    double maxAllowedRotationRad = kMaxRotationRad;
};

Eigen::Matrix3d skew3(const Eigen::Vector3d& v)
{
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

// SE(3) 伴随矩阵（顺序 [rx, ry, rz, tx, ty, tz]），用于将世界系左扰动信息矩阵变换至局部右扰动切空间
Matrix66 poseAdjoint(const Pose3& pose)
{
    Matrix66 adj = Matrix66::Zero();
    const Eigen::Matrix3d rot = pose.rotation().matrix();
    adj.topLeftCorner<3, 3>() = rot;
    adj.bottomRightCorner<3, 3>() = rot;
    adj.bottomLeftCorner<3, 3>() = skew3(pose.translation()) * rot;
    return adj;
}

// 对称化并特征值下界截断，确保传入 GTSAM Gaussian::Information 的 6x6 信息矩阵严格对称正定，同时保留弱方向软约束
Matrix66 regularizeInformation(const Matrix66& raw, double minRelEig = 1.e-4, double minAbsEig = 1.e-6)
{
    const Matrix66 sym = 0.5 * (raw + raw.transpose());
    const Eigen::SelfAdjointEigenSolver<Matrix66> eig(sym);
    require(eig.info() == Eigen::Success, "6x6 information eigendecomposition failed");
    const double maxEig = std::max(minAbsEig, eig.eigenvalues()[5]);
    const double floorEig = std::max(minAbsEig, minRelEig * maxEig);
    Vector6 clamped;
    for (int i = 0; i < 6; ++i) {
        clamped[i] = std::max(floorEig, eig.eigenvalues()[i]);
    }
    const Matrix66 rebuilt = eig.eigenvectors() * clamped.asDiagonal() * eig.eigenvectors().transpose();
    return 0.5 * (rebuilt + rebuilt.transpose());
}

// 构造围绕实测牙面中心而非相机原点的顺序边 6x6 信息矩阵，消除 50mm 杠杆臂导致的旋转发散
Matrix66 surfaceCoupledSequentialInfo(const Eigen::Vector3d& focusInToFrame, double supportRadiusMm, double weight)
{
    Matrix66 lever = Matrix66::Zero();
    lever.topLeftCorner<3, 3>() = supportRadiusMm * Eigen::Matrix3d::Identity();
    lever.bottomLeftCorner<3, 3>() = -skew3(focusInToFrame);
    lever.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity();
    return regularizeInformation(weight * (lever.transpose() * lever));
}

std::array<double, 16> flat(const Matrix4& matrix)
{
    std::array<double, 16> result{};
    for (Eigen::Index row = 0; row < 4; ++row) {
        for (Eigen::Index col = 0; col < 4; ++col) result[4 * row + col] = matrix(row, col);
    }
    return result;
}

Pose3 readPose(const Json& value)
{
    require(value.is_array() && value.size() == 16, "Expected a flat 4x4 pose");
    const auto entries = value.get<std::array<double, 16>>();
    const Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>> matrix(entries.data());
    const Matrix3 r = matrix.topLeftCorner<3, 3>();
    require(matrix.allFinite() && (matrix.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() <= 1.e-5 &&
                (r.transpose() * r - Matrix3::Identity()).norm() <= 2.e-3 &&
                std::abs(r.determinant() - 1.0) <= 2.e-3,
            "Non-rigid initial pose or factor measurement");
    // The recorded float RTs can be a few ulps off SO(3). Pose3 operates on
    // double rigid transforms; only the exported fixed anchor keeps its exact original matrix.
    return {Rot3::ClosestTo(r), matrix.topRightCorner<3, 1>()};
}

Problem readProblem(const Json& graph, const std::string& policy, bool directional = false)
{
    require(graph.at("schema") == "tracking-v3-frozen-graph/1" && graph.at("matrixLayout") == "rowMajorFlat" &&
                graph.at("translationUnit") == "mm" && graph.at("rotationUnit") == "rad" &&
                graph.at("epoch").at("needsResync") == false,
            "Unsupported frozen graph schema, matrix layout or epoch");
    Problem result;
    std::map<Key, int> frameOf;
    std::map<Key, Pose3> nodePoseOf;
    std::set<int> frames;
    const auto& anchor = graph.at("anchor");
    for (const auto& n : graph.at("nodes")) {
        const auto key = n.at("commitOrdinal").get<Key>();
        const auto frameId = n.at("frameId").get<int>();
        const auto event = n.at("firstAvailableEventOrdinal").get<uint64_t>();
        require(key > 0 && (result.nodes.empty() || key > result.nodes.back().key) &&
                    frameId >= 0 && frames.insert(frameId).second && n.at("poseValid") == true &&
                    n.at("fixed") == result.nodes.empty() && event == key,
                "Invalid frozen node key, order, pose or fixed anchor");
        if (result.nodes.empty()) {
            require(anchor.at("commitOrdinal") == key && anchor.at("frameId") == frameId,
                    "Frozen anchor does not match first node");
        }
        const auto& pose = n.at("trackingPose");
        const auto parsedPose = readPose(pose);
        result.nodes.push_back({key, frameId, event, parsedPose, pose.get<std::array<double, 16>>()});
        frameOf.emplace(key, frameId);
        nodePoseOf.emplace(key, parsedPose);
    }
    require(!result.nodes.empty(), "Frozen graph has no nodes");
    const auto mask = graph.at("policies").at(policy).get<std::vector<std::string>>();
    const std::set<std::string> selected(mask.begin(), mask.end());
    require(selected.size() == mask.size(), "Duplicate factor ID in policy");
    std::set<std::string> seen;
    std::vector<std::string> actual;
    for (const auto& e : graph.at("edges")) {
        const auto id = e.at("id").get<std::string>();
        require(seen.insert(id).second, "Duplicate edge ID");
        const bool used = e.at(policy + "Used").get<bool>();
        require(used == (selected.count(id) != 0), "Policy membership differs from edge flags: " + id);
        if (!used) continue;
        const auto readKey = [&](const Json& endpoint) {
            const auto key = endpoint.at("commitOrdinal").get<Key>();
            const auto it = frameOf.find(key);
            require(it != frameOf.end() && endpoint.at("frameId") == it->second,
                    "Admitted edge endpoint not found in frozen nodes: " + id);
            return key;
        };
        const auto from = readKey(e.at("from"));
        const auto to = readKey(e.at("to"));
        const auto event = e.at("firstAvailableEventOrdinal").get<uint64_t>();
        const auto translation = e.at("translationWeight").get<double>();
        const auto rotation = e.at("rotationWeight").get<double>();
        const auto& kind = e.at("kind");
        require(from != to && event >= std::max(from, to) &&
                    (kind == "Sequential" || kind == "SurfaceRevisit") &&
                    std::isfinite(translation) && translation > 0 && std::isfinite(rotation) && rotation > 0,
                "Invalid frozen factor: " + id);
        Edge factor{id, from, to, event, kind == "SurfaceRevisit", readPose(e.at("Zij")), translation, rotation};
        if (directional) {
            const Eigen::Vector3d nominalFocus(0.0, 0.0, 55.0);
            constexpr double kNominalRadiusMm = 12.0;
            if (!factor.loop) {
                factor.hasInformation = true;
                factor.information = surfaceCoupledSequentialInfo(nominalFocus, kNominalRadiusMm, translation);
            } else {
                factor.hasInformation = true;
                factor.useHuber = true;
                factor.huberK = 1.345;
                if (e.contains("informationMatrix") && e.at("informationMatrix").is_array() &&
                    e.at("informationMatrix").size() == 36) {
                    const auto rawEntries = e.at("informationMatrix").get<std::array<double, 36>>();
                    const Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> rawWorldH(rawEntries.data());
                    // 将 world 系左扰动点到面 Hessian 变换至 GTSAM BetweenFactor 的 to 节点局部右扰动切空间
                    const Matrix66 adjTo = poseAdjoint(nodePoseOf.at(to));
                    Matrix66 localH = adjTo.transpose() * rawWorldH * adjTo;
                    Matrix66 leverInv = Matrix66::Identity();
                    leverInv.topLeftCorner<3, 3>() = (1.0 / kNominalRadiusMm) * Eigen::Matrix3d::Identity();
                    leverInv.bottomLeftCorner<3, 3>() = (1.0 / kNominalRadiusMm) * skew3(nominalFocus);
                    Matrix66 metricH = leverInv.transpose() * localH * leverInv;
                    const double tr = metricH.trace();
                    if (std::isfinite(tr) && tr > 1.e-9) {
                        localH *= (6.0 * translation / tr);
                        factor.information = regularizeInformation(localH, 1.e-3, 1.e-6);
                    } else {
                        factor.information = surfaceCoupledSequentialInfo(nominalFocus, kNominalRadiusMm, translation);
                    }
                } else {
                    factor.information = surfaceCoupledSequentialInfo(nominalFocus, kNominalRadiusMm, translation);
                }
            }
        }
        result.factors.push_back(std::move(factor));
        actual.push_back(id);
    }
    require(actual == mask, "Factor mask is not in frozen graph order");
    return result;
}

std::vector<std::string> factorIds(const Problem& problem)
{
    std::vector<std::string> ids;
    for (const auto& edge : problem.factors) ids.push_back(edge.id);
    return ids;
}

std::size_t loopCount(const Problem& problem)
{
    return static_cast<std::size_t>(std::count_if(problem.factors.begin(), problem.factors.end(),
                                                  [](const auto& edge) { return edge.loop; }));
}

bool connected(const Problem& problem)
{
    if (problem.nodes.empty()) return false;
    std::map<Key, std::vector<Key>> adjacency;
    for (const auto& edge : problem.factors) {
        adjacency[edge.from].push_back(edge.to);
        adjacency[edge.to].push_back(edge.from);
    }
    const auto anchor = problem.nodes.front().key;
    std::set<Key> seen{anchor};
    std::vector<Key> stack{anchor};
    while (!stack.empty()) {
        const auto current = stack.back();
        stack.pop_back();
        for (const auto next : adjacency[current]) if (seen.insert(next).second) stack.push_back(next);
    }
    return seen.size() == problem.nodes.size();
}

// A variable at one endpoint is eliminated, not given a finite- or
// infinite-weight pseudo-prior. The residual is the same as BetweenFactor.
class FixedAnchorBetween final : public NoiseModelFactor1<Pose3> {
public:
    FixedAnchorBetween(Key key, const Pose3& anchor, const Pose3& measurement,
                       bool fromFixed, const SharedNoiseModel& noise)
        : NoiseModelFactor1<Pose3>(noise, key), anchor_(anchor), measurement_(measurement), fromFixed_(fromFixed) {}

    Vector evaluateError(const Pose3& pose, boost::optional<Matrix&> jacobian) const override
    {
        if (!jacobian) {
            const auto predicted = fromFixed_ ? anchor_.between(pose) : pose.between(anchor_);
            return Pose3::Logmap(measurement_.between(predicted));
        }
        Matrix66 hBetween, hLog;
        const auto predicted = fromFixed_ ? anchor_.between(pose, boost::none, hBetween)
                                          : pose.between(anchor_, hBetween, boost::none);
        const auto result = Pose3::Logmap(measurement_.between(predicted), hLog);
        *jacobian = hLog * hBetween;
        return result;
    }

private:
    Pose3 anchor_;
    Pose3 measurement_;
    bool fromFixed_;
};

void appendFactor(NonlinearFactorGraph& graph, const Node& anchor, const Edge& edge)
{
    SharedNoiseModel noise;
    if (edge.hasInformation) {
        const auto gaussian = noiseModel::Gaussian::Information(edge.information);
        if (edge.useHuber) {
            noise = noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(edge.huberK), gaussian);
        } else {
            noise = gaussian;
        }
    } else {
        Vector6 sigmas;
        sigmas.head<3>().setConstant(1.0 / std::sqrt(edge.rotationWeight));
        sigmas.tail<3>().setConstant(1.0 / std::sqrt(edge.translationWeight));
        noise = noiseModel::Diagonal::Sigmas(sigmas);
    }
    if (edge.from == anchor.key || edge.to == anchor.key) {
        const bool fromFixed = edge.from == anchor.key;
        graph.emplace_shared<FixedAnchorBetween>(fromFixed ? edge.to : edge.from,
                                               anchor.original, edge.measurement, fromFixed, noise);
    } else {
        graph.emplace_shared<BetweenFactor<Pose3>>(edge.from, edge.to, edge.measurement, noise);
    }
}

struct Solve {
    Values values;
    double initialCost = 0.0;
    double finalCost = 0.0;
    std::size_t iterations = 0;
    std::string gate;
};

Values initialValues(const Problem& problem)
{
    Values values;
    for (std::size_t i = 1; i < problem.nodes.size(); ++i) {
        values.insert(problem.nodes[i].key, problem.nodes[i].original);
    }
    return values;
}

Pose3 poseAt(const Node& anchor, const Values& values, Key key)
{
    return key == anchor.key ? anchor.original : values.at<Pose3>(key);
}

std::pair<double, double> poseDelta(const Pose3& original, const Pose3& current)
{
    return {(original.translation() - current.translation()).norm(),
            Rot3::Logmap(original.rotation().between(current.rotation())).norm()};
}

std::string correctionGate(const Problem& problem, const Values& values)
{
    if (!loopCount(problem)) return "NoUsableSurfaceRevisitEdges";
    for (const auto& node : problem.nodes) {
        const auto& pose = poseAt(problem.nodes.front(), values, node.key);
        if (!pose.matrix().allFinite()) return "InvalidRigidPose";
        const auto [mm, rad] = poseDelta(node.original, pose);
        if (mm > problem.maxAllowedTranslationMm || rad > problem.maxAllowedRotationRad) return "ExcessivePoseDelta";
    }
    return "Ready";
}

Solve batch(const Problem& problem)
{
    Solve result;
    if (!connected(problem)) {
        result.gate = "DisconnectedFromAnchor";
        return result;
    }
    NonlinearFactorGraph graph;
    for (const auto& edge : problem.factors) appendFactor(graph, problem.nodes.front(), edge);
    auto initial = initialValues(problem);
    result.initialCost = graph.error(initial);
    if (initial.empty()) {
        result.gate = "NoUsableSurfaceRevisitEdges";
        return result;
    }
    LevenbergMarquardtParams params;
    params.setLinearSolverType("MULTIFRONTAL_QR");
    params.setMaxIterations(300);
    params.setAbsoluteErrorTol(1.e-12);
    params.setRelativeErrorTol(1.e-12);
    params.setErrorTol(1.e-16);
    LevenbergMarquardtOptimizer optimizer(graph, initial, params);
    result.values = optimizer.optimize();
    result.finalCost = graph.error(result.values);
    result.iterations = optimizer.iterations();
    require(std::isfinite(result.initialCost) && std::isfinite(result.finalCost) &&
                result.finalCost <= result.initialCost + 1.e-10, "Invalid or increased LM objective");
    result.gate = correctionGate(problem, result.values);
    return result;
}

struct Difference {
    double maximumMm = 0.0;
    double p95Mm = 0.0;
    double maximumRad = 0.0;
    double p95Rad = 0.0;
    Json perNode = Json::array();
};

Difference compare(const Problem& problem, const Values& a, const Values& b, bool saveNodes)
{
    std::vector<double> translation, rotation;
    Difference result;
    const auto& anchor = problem.nodes.front();
    for (const auto& node : problem.nodes) {
        const auto [mm, rad] = poseDelta(poseAt(anchor, a, node.key), poseAt(anchor, b, node.key));
        translation.push_back(mm);
        rotation.push_back(rad);
        if (saveNodes) result.perNode.push_back({{"frameId", node.frameId}, {"commitOrdinal", node.key},
                                               {"mm", mm}, {"rad", rad}});
    }
    std::sort(translation.begin(), translation.end());
    std::sort(rotation.begin(), rotation.end());
    const auto p95 = static_cast<std::size_t>(std::ceil(translation.size() * 0.95)) - 1;
    result.maximumMm = translation.back();
    result.p95Mm = translation.at(p95);
    result.maximumRad = rotation.back();
    result.p95Rad = rotation.at(p95);
    return result;
}

ISAM2Params incrementalParams()
{
    ISAM2Params params;
    params.optimizationParams = ISAM2GaussNewtonParams(0.0);
    params.setFactorization("QR");
    params.setRelinearizeThreshold(1.e-7);
    params.relinearizeSkip = 1;
    params.findUnusedFactorSlots = false;
    return params;
}

struct IncrementalReplay {
    Solve result;
    Json updates = Json::array();
    Json checkpoints = Json::object();
    std::map<std::string, std::size_t> factorSlots;
};

IncrementalReplay incremental(const Problem& full)
{
    IncrementalReplay result;
    if (!connected(full)) {
        result.result.gate = "DisconnectedFromAnchor";
        return result;
    }
    ISAM2 solver(incrementalParams());
    Problem prefix;
    const auto& anchor = full.nodes.front();
    std::set<uint64_t> events;
    for (const auto& node : full.nodes) events.insert(node.event);
    for (const auto& edge : full.factors) events.insert(edge.event);
    std::set<Key> arrived;
    std::map<std::string, std::size_t> slots;
    const auto apply = [&](uint64_t event, const std::vector<const Edge*>& factors, const Values& additions) {
        if (factors.empty() && additions.empty()) return;
        NonlinearFactorGraph newFactors;
        std::vector<std::string> ids;
        for (const auto* edge : factors) {
            require(!slots.count(edge->id), "iSAM2 factor repeated: " + edge->id);
            appendFactor(newFactors, anchor, *edge);
            prefix.factors.push_back(*edge);
            ids.push_back(edge->id);
        }
        require(connected(prefix), "Incremental prefix has a component without the fixed anchor");
        const auto start = std::chrono::steady_clock::now();
        const auto update = solver.update(newFactors, additions);
        const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        const auto& newSlots = update.getNewFactorsIndices();
        require(newSlots.size() == ids.size(), "iSAM2 did not return one slot per factor ID");
        for (std::size_t i = 0; i < ids.size(); ++i) slots.emplace(ids[i], newSlots[i]);
        result.updates.push_back({{"eventOrdinal", event}, {"newFactors", ids}, {"slotIndices", newSlots},
                                  {"newKeyCount", additions.size()}, {"updateMs", ms}});
    };

    const auto checkpoint = [&](const std::string& name) {
        NonlinearFactorGraph graph;
        for (const auto& edge : prefix.factors) appendFactor(graph, anchor, edge);
        Values estimate = solver.calculateBestEstimate();
        const double immediateCost = graph.error(estimate);
        std::size_t extraUpdates = 0;
        const auto ref = batch(prefix); // rebuilt independently from first observations
        const auto start = std::chrono::steady_clock::now();
        for (; extraUpdates < 40 && !estimate.empty(); ++extraUpdates) {
            (void)solver.update({}, {}, {}, boost::none, boost::none, boost::none, true);
            auto next = solver.calculateBestEstimate();
            const auto difference = compare(prefix, estimate, next, false);
            estimate = std::move(next);
            if (difference.maximumMm < 1.e-6 && difference.maximumRad < 1.e-7) {
                ++extraUpdates;
                break;
            }
        }
        const auto extraMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        Solve solve;
        solve.values = std::move(estimate);
        solve.gate = correctionGate(prefix, solve.values);
        solve.initialCost = graph.error(initialValues(prefix));
        solve.finalCost = graph.error(solve.values);
        solve.iterations = extraUpdates;
        const auto difference = compare(prefix, ref.values, solve.values, true);
        const auto relative = std::abs(solve.finalCost - ref.finalCost) / std::max(1.0, std::abs(ref.finalCost));
        result.checkpoints[name] = {{"factorIds", factorIds(prefix)}, {"nodeCount", prefix.nodes.size()},
            {"factorCount", prefix.factors.size()}, {"loopEdgeCount", loopCount(prefix)}, {"batchGate", ref.gate},
            {"incrementalGate", solve.gate}, {"batchCost", ref.finalCost}, {"incrementalCost", solve.finalCost},
            {"costAfterOneUpdate", immediateCost}, {"relativeCostDiff", relative},
            {"maxDiffMm", difference.maximumMm}, {"p95DiffMm", difference.p95Mm},
            {"maxDiffRad", difference.maximumRad}, {"p95DiffRad", difference.p95Rad},
            {"perNode", difference.perNode}, {"extraUpdates", extraUpdates}, {"extraUpdateMs", extraMs},
            {"agreesWithBatch", relative <= kCaseAgreementRelativeCost && difference.maximumMm <= kCaseAgreementMm &&
                                difference.maximumRad <= kCaseAgreementRad && ref.gate == solve.gate}};
        return solve;
    };

    const auto available = [&](const Edge& edge, uint64_t event) {
        return edge.event <= event && arrived.count(edge.from) && arrived.count(edge.to) && !slots.count(edge.id);
    };
    std::string lastLoop;
    for (const auto event : events) {
        Values additions;
        for (const auto& node : full.nodes) {
            if (node.event != event) continue;
            arrived.insert(node.key);
            prefix.nodes.push_back(node);
            if (node.key != anchor.key) additions.insert(node.key, node.original);
        }
        std::vector<const Edge*> newSequential;
        for (const auto& edge : full.factors) {
            if (!edge.loop && available(edge, event)) newSequential.push_back(&edge);
        }
        apply(event, newSequential, additions);
        for (const auto& edge : full.factors) {
            if (!edge.loop || !available(edge, event)) continue;
            apply(event, {&edge}, {});
            if (lastLoop.empty()) (void)checkpoint("firstLoop");
            lastLoop = edge.id;
        }
    }
    require(slots.size() == full.factors.size() && prefix.nodes.size() == full.nodes.size(),
            "iSAM2 event stream dropped a node or factor");
    result.result = checkpoint(lastLoop.empty() ? "sequentialOnly" : "lastLoop");
    result.factorSlots = slots;
    if (!lastLoop.empty()) {
        const auto index = slots.at(lastLoop);
        const auto start = std::chrono::steady_clock::now();
        (void)solver.update({}, {}, {index});
        const auto removeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        prefix.factors.erase(std::remove_if(prefix.factors.begin(), prefix.factors.end(),
                                           [&](const auto& edge) { return edge.id == lastLoop; }), prefix.factors.end());
        (void)checkpoint("afterWithdrawal");
        result.checkpoints["afterWithdrawal"]["removedFactorId"] = lastLoop;
        result.checkpoints["afterWithdrawal"]["removedFactorSlot"] = index;
        result.checkpoints["afterWithdrawal"]["removeMs"] = removeMs;
    }
    return result;
}

Vector6 residual(const Edge& edge, const Pose3& from, const Pose3& to)
{
    return Pose3::Logmap(edge.measurement.between(from.between(to)));
}

Json solutionJson(const Problem& problem, const Solve& solve)
{
    Json poses = Json::array(), factors = Json::array();
    double maxMm = 0.0, maxRad = 0.0;
    if (solve.gate != "DisconnectedFromAnchor") {
        const auto& anchor = problem.nodes.front();
        for (const auto& node : problem.nodes) {
            const auto& current = poseAt(anchor, solve.values, node.key);
            const auto [mm, rad] = poseDelta(node.original, current);
            maxMm = std::max(maxMm, mm);
            maxRad = std::max(maxRad, rad);
            poses.push_back({{"frameId", node.frameId}, {"commitOrdinal", node.key},
                             {"originalPose", node.rawOriginal},
                             {"globalPose", node.key == anchor.key ? node.rawOriginal : flat(current.matrix())},
                             {"deltaMm", mm}, {"deltaRad", rad}});
        }
        const auto initial = initialValues(problem);
        for (const auto& edge : problem.factors) {
            const Vector6 before = residual(edge, poseAt(anchor, initial, edge.from), poseAt(anchor, initial, edge.to));
            const Vector6 after = residual(edge, poseAt(anchor, solve.values, edge.from), poseAt(anchor, solve.values, edge.to));
            factors.push_back({{"id", edge.id}, {"beforeLog", std::vector<double>(before.data(), before.data() + 6)},
                               {"afterLog", std::vector<double>(after.data(), after.data() + 6)}});
        }
    }
    return {{"poses", std::move(poses)}, {"factors", std::move(factors)}, {"nodeCount", problem.nodes.size()},
            {"sequentialEdgeCount", problem.factors.size() - loopCount(problem)}, {"loopEdgeCount", loopCount(problem)},
            {"gate", solve.gate}, {"maxDeltaMm", maxMm}, {"maxDeltaRad", maxRad}, {"iterations", solve.iterations},
            {"initialCost", solve.initialCost}, {"finalCost", solve.finalCost}};
}

Problem fixture(bool reversed, bool loop, bool disconnected)
{
    Problem problem;
    const std::vector<Pose3> actual = {
        {Rot3::Rx(0.24), {5.0, -3.0, 2.0}},
        {Rot3::Rx(0.24).compose(Rot3::Ry(-0.30)), {9.0, -1.0, 4.0}},
        {Rot3::Rz(0.36).compose(Rot3::Rx(-0.15)), {12.0, 0.0, 6.0}}};
    for (std::size_t i = 0; i < actual.size(); ++i) {
        const auto pose = i == 0 ? actual[i] : actual[i].compose(Pose3(Rot3::Rz(0.08), {-1.1, 0.3, 0.4}));
        problem.nodes.push_back({i + 1, static_cast<int>(i + 1), i + 1, pose, flat(pose.matrix())});
    }
    const auto add = [&](Key from, Key to, bool isLoop) {
        if (reversed) std::swap(from, to);
        problem.factors.push_back({std::to_string(problem.factors.size() + 1), from, to, std::max(from, to), isLoop,
                                   actual[from - 1].between(actual[to - 1]), isLoop ? 0.15 : 1.0, isLoop ? 0.23 : 1.0});
    };
    add(1, 2, false);
    if (!disconnected) add(2, 3, false);
    if (loop) add(3, 1, true);
    return problem;
}

void selfTest()
{
    for (const bool reversed : {false, true}) {
        for (const bool loop : {false, true}) {
            const auto problem = fixture(reversed, loop, false);
            const auto solved = batch(problem);
            require(solved.gate == (loop ? "Ready" : "NoUsableSurfaceRevisitEdges"), "Fixture gate mismatch");
            require(!solved.values.exists(problem.nodes.front().key) && solved.finalCost < 1.e-10,
                    "Fixture anchor was optimized or residual is nonzero");
            const auto& anchor = problem.nodes.front();
            const Pose3 known2(Rot3::Rx(0.24).compose(Rot3::Ry(-0.30)), {9.0, -1.0, 4.0});
            const Pose3 known3(Rot3::Rz(0.36).compose(Rot3::Rx(-0.15)), {12.0, 0.0, 6.0});
            for (const auto& [key, truth] : std::vector<std::pair<Key, Pose3>>{{2, known2}, {3, known3}}) {
                const auto [mm, rad] = poseDelta(truth, poseAt(anchor, solved.values, key));
                require(mm <= kFixtureTranslationMm && rad <= kFixtureRotationRad, "Noncommuting SE(3) fixture failed");
            }
        }
    }
    const auto unanchored = batch(fixture(false, false, true));
    require(unanchored.gate == "DisconnectedFromAnchor" && unanchored.values.empty(), "Unanchored fixture leaked poses");
    auto scaled = Matrix4::Identity().eval();
    scaled(0, 0) = 2.0;
    bool rejected = false;
    try { (void)readPose(flat(scaled)); } catch (const std::runtime_error&) { rejected = true; }
    require(rejected, "Nonrigid fixture accepted");
    for (const bool reversed : {false, true}) {
        const auto problem = fixture(reversed, true, false);
        const auto replay = incremental(problem);
        for (const std::string name : {"firstLoop", "lastLoop", "afterWithdrawal"}) {
            const auto& check = replay.checkpoints.at(name);
            require(check.at("agreesWithBatch") == true && check.at("maxDiffMm").get<double>() <= kFixtureTranslationMm &&
                    check.at("maxDiffRad").get<double>() <= kFixtureRotationRad, "iSAM2 fixture mismatch at " + name);
        }
        require(replay.checkpoints.at("afterWithdrawal").at("incrementalGate") == "NoUsableSurfaceRevisitEdges" &&
                    replay.factorSlots.size() == problem.factors.size(), "Fixture withdrawal or slot map mismatch");
    }
    // 自检：6x6 方向性信息矩阵 + Huber 鲁棒核在含杠杆臂与离群边扰动下 LM 与 iSAM2 收敛一致
    {
        auto dirProblem = fixture(false, true, false);
        const Eigen::Vector3d focus(0.0, 0.0, 50.0);
        for (auto& e : dirProblem.factors) {
            e.hasInformation = true;
            e.information = surfaceCoupledSequentialInfo(focus, 12.0, e.loop ? 0.5 : 1.0);
            if (e.loop) {
                e.useHuber = true;
                e.huberK = 1.345;
            }
        }
        const auto dirLm = batch(dirProblem);
        const auto dirIsam2 = incremental(dirProblem);
        require(dirLm.gate == "Ready" && dirIsam2.result.gate == "Ready", "Directional Huber fixture gate failed");
        const auto diff = compare(dirProblem, dirLm.values, dirIsam2.result.values, false);
        require(diff.maximumMm <= kFixtureTranslationMm && diff.maximumRad <= kFixtureRotationRad,
                "Directional Huber LM vs iSAM2 mismatch");
    }
    std::cout << "GTSAM " << GTSAM_VERSION_STRING
              << ": LM/iSAM2 directional 6x6 + Huber, fixed anchor, no loop, unanchored, nonrigid and withdrawal fixtures passed.\n";
}

void runCase(const fs::path& manifestPath, const fs::path& output)
{
    const auto bytes = readBytes(manifestPath);
    const auto manifest = Json::parse(bytes);
    require(manifest.at("schemaVersion") == 1 && manifest.at("kind") == "tracking-v3-go-freeze" &&
                manifest.at("graph") == "graph.json", "Invalid frozen graph manifest");
    const auto graphPath = fs::canonical(manifestPath).parent_path() / "graph.json";
    require(fs::canonical(graphPath) == graphPath, "Graph escapes frozen package");
    const auto graphBytes = readBytes(graphPath);
    const auto graphDigest = sha256(graphBytes);
    const auto& graphIdentity = manifest.at("files").at("graph.json");
    require(graphIdentity.at("bytes") == graphBytes.size() && graphIdentity.at("sha256") == graphDigest,
            "SHA256 or size mismatch: graph.json");
    const auto graph = Json::parse(graphBytes);
    const auto reviewed = readProblem(graph, "reviewed", false);
    const auto automatic = readProblem(graph, "automatic", false);
    const auto reviewedDir = readProblem(graph, "reviewed", true);
    const auto automaticDir = readProblem(graph, "automatic", true);
    const auto seq = [](const Problem& problem) {
        std::vector<std::string> ids;
        for (const auto& edge : problem.factors) if (!edge.loop) ids.push_back(edge.id);
        return ids;
    };
    require(seq(reviewed) == seq(automatic) && loopCount(reviewed) == 1,
            "Expected one reviewed loop and the same sequential factors in both policies");
    require(!fs::exists(output) || fs::is_empty(output), "Solver requires an empty output directory");
    fs::create_directories(output);
    Json index = {{"schemaVersion", 1}, {"frozenManifestSha256", sha256(bytes)}, {"frozenGraphSha256", graphDigest},
                  {"gtsamVersion", GTSAM_VERSION_STRING}, {"gtsamVersionNumeric", GTSAM_VERSION_NUMERIC},
                  {"objective", "Scalar baseline + surface-coupled directional 6x6 information with Huber(1.345) robust loop loss"},
                  {"anchor", "Fixed and eliminated from variables; output exact frozen anchor matrix"},
                  {"rotationInput", "Projected near-rigid float rotations to closest SO(3) in double"},
                  {"legacyDifferences", {"No weak tracking-pose priors", "No rotation limit", "Joint SE(3) solve"}},
                  {"incrementalAgreement", {{"maxMm", kCaseAgreementMm}, {"maxRad", kCaseAgreementRad},
                                             {"relativeCost", kCaseAgreementRelativeCost}}},
                  {"solutions", Json::array()}};
    struct CaseArm {
        std::string idPrefix;
        std::string policy;
        const Problem* problem;
    };
    for (const auto& arm : std::vector<CaseArm>{
             {"reviewed", "reviewed", &reviewed},
             {"automatic", "automatic", &automatic},
             {"reviewed-directional", "reviewed", &reviewedDir},
             {"automatic-directional", "automatic", &automaticDir}}) {
        const auto& policy = arm.policy;
        const auto* problem = arm.problem;
        const auto start = std::chrono::steady_clock::now();
        const auto solve = batch(*problem);
        const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        const auto file = arm.idPrefix + "-lm.poses.json";
        auto result = solutionJson(*problem, solve);
        result["solveMs"] = ms;
        writeJson(output / file, result);
        index["solutions"].push_back({{"id", arm.idPrefix + "-lm"}, {"backend", "GTSAM-LM"},
                                      {"policy", policy}, {"poses", file}, {"factorIds", factorIds(*problem)},
                                      {"gate", solve.gate}});
        std::cout << arm.idPrefix << " LM: " << solve.gate << ", max " << result.at("maxDeltaMm") << " mm / "
                  << result.at("maxDeltaRad") << " rad, cost " << solve.initialCost << " -> " << solve.finalCost << '\n';
        const auto incrementalReplay = incremental(*problem);
        const auto& incrementalSolve = incrementalReplay.result;
        const auto incrementalFile = arm.idPrefix + "-isam2.poses.json";
        auto incrementalJson = solutionJson(*problem, incrementalSolve);
        incrementalJson["settings"] = {{"relinearizeThreshold", 1.e-7}, {"relinearizeSkip", 1},
            {"wildfireThreshold", 0}, {"factorization", "QR"}, {"order", "frozen logical ordinal; loop ties split in frozen edge order"},
            {"timingIsOfflineSimulation", true}};
        incrementalJson["updates"] = incrementalReplay.updates;
        incrementalJson["checkpoints"] = incrementalReplay.checkpoints;
        incrementalJson["factorSlotsBeforeWithdrawal"] = incrementalReplay.factorSlots;
        writeJson(output / incrementalFile, incrementalJson);
        index["solutions"].push_back({{"id", arm.idPrefix + "-isam2"}, {"backend", "GTSAM-iSAM2"},
                                      {"policy", policy}, {"poses", incrementalFile}, {"factorIds", factorIds(*problem)},
                                      {"gate", incrementalSolve.gate}});
        std::cout << arm.idPrefix << " iSAM2: " << incrementalSolve.gate << ", max " << incrementalJson.at("maxDeltaMm")
                  << " mm / " << incrementalJson.at("maxDeltaRad") << " rad, cost " << incrementalSolve.initialCost
                  << " -> " << incrementalSolve.finalCost << '\n';
    }
    writeJson(output / "index.json", index);
}

Pose3 readPose4x4Nested(const Json& rows)
{
    require(rows.is_array() && rows.size() == 4, "Expected 4x4 nested pose matrix");
    std::array<double, 16> flatEntries{};
    for (int r = 0; r < 4; ++r) {
        require(rows.at(r).is_array() && rows.at(r).size() == 4, "Expected 4 columns in pose row");
        for (int c = 0; c < 4; ++c) {
            flatEntries[4 * r + c] = rows.at(r).at(c).get<double>();
        }
    }
    return readPose(Json(flatEntries));
}

Matrix66 readMatrix6x6Nested(const Json& rows)
{
    require(rows.is_array() && rows.size() == 6, "Expected 6x6 nested matrix");
    Matrix66 m = Matrix66::Zero();
    for (int r = 0; r < 6; ++r) {
        require(rows.at(r).is_array() && rows.at(r).size() == 6, "Expected 6 columns in 6x6 row");
        for (int c = 0; c < 6; ++c) {
            m(r, c) = rows.at(r).at(c).get<double>();
        }
    }
    require(m.allFinite(), "Nonfinite 6x6 information matrix");
    return m;
}

// 消费 SlamSample --revisit-submaps 报告：仅在检出可入图回环因子时触发 GTSAM LM 与 iSAM2 子图优化
void runSubmapRevisit(const fs::path& reportPath, const fs::path& output)
{
    const auto bytes = readBytes(reportPath);
    const auto reportSha = sha256(bytes);
    const auto report = Json::parse(bytes);
    require(report.at("schemaVersion") == 1 && report.at("kind") == "tracking-v3-revisit-diagnostic",
            "Expected a schema 1 tracking-v3-revisit-diagnostic JSON");
    require(!fs::exists(output) || fs::is_empty(output), "Solver requires an empty output directory");
    fs::create_directories(output);

    const auto& windows = report.at("windows");
    require(windows.is_array() && !windows.empty(), "Revisit report contains no submap windows");
    const auto admitted = report.value("admittedFactors", Json::array());

    Problem problem;
    // 子图跨长段失跟恢复可能校正 >5mm 累积漂移，设置合理的子图级刚体上限 50mm / 35deg
    problem.maxAllowedTranslationMm = 50.0;
    problem.maxAllowedRotationRad = 35.0 * 3.141592653589793 / 180.0;

    std::vector<Eigen::Vector3d> windowFocus;
    std::vector<std::pair<int, int>> windowSourceSpan;
    for (std::size_t idx = 0; idx < windows.size(); ++idx) {
        const auto& w = windows.at(idx);
        const int id = w.at("id").get<int>();
        require(id == static_cast<int>(idx), "Submap IDs must be contiguous 0..M-1");
        const auto& members = w.at("members");
        require(members.is_array() && !members.empty(), "Empty submap members");
        const uint64_t event = members.back().at("commitOrdinal").get<uint64_t>();
        const Pose3 pose = readPose4x4Nested(w.at("worldFromSubmap"));
        Eigen::Vector3d focus(0.0, 0.0, 50.0);
        if (w.contains("surfaceFocusMm") && w.at("surfaceFocusMm").is_array() && w.at("surfaceFocusMm").size() == 3) {
            focus = {w.at("surfaceFocusMm").at(0).get<double>(),
                     w.at("surfaceFocusMm").at(1).get<double>(),
                     w.at("surfaceFocusMm").at(2).get<double>()};
        }
        windowFocus.push_back(focus);
        windowSourceSpan.emplace_back(members.front().at("sourceId").get<int>(),
                                      members.back().at("sourceId").get<int>());
        problem.nodes.push_back({static_cast<Key>(idx + 1U), id, event, pose, flat(pose.matrix())});
    }

    // 构建相邻子图顺序边（若跨失跟丢帧缺口，自动降低桥接刚度以吸收漂移）
    for (std::size_t idx = 1; idx < problem.nodes.size(); ++idx) {
        const auto& prev = problem.nodes[idx - 1U];
        const auto& curr = problem.nodes[idx];
        const int sourceGap = windowSourceSpan[idx].first - windowSourceSpan[idx - 1U].second;
        require(sourceGap >= 1, "Non-increasing source IDs across submaps");
        const double seqWeight = sourceGap == 1 ? 1.0 : 1.0 / (1.0 + 25.0 * static_cast<double>(sourceGap - 1));
        Edge seq{"seq:" + std::to_string(prev.frameId) + "-" + std::to_string(curr.frameId),
                 prev.key, curr.key, curr.event, false, prev.original.between(curr.original), seqWeight, seqWeight};
        seq.hasInformation = true;
        seq.information = surfaceCoupledSequentialInfo(windowFocus[idx], 12.0, seqWeight);
        problem.factors.push_back(std::move(seq));
    }

    // 注入检出的可信回环因子（带右扰动 6x6 点到面信息矩阵与 Huber 鲁棒核）
    for (const auto& f : admitted) {
        const int anchorId = f.at("anchorSubmapId").get<int>();
        const int currentId = f.at("currentSubmapId").get<int>();
        require(anchorId >= 0 && currentId > anchorId &&
                    static_cast<std::size_t>(currentId) < problem.nodes.size(),
                "Invalid submap IDs in admitted loop factor");
        const Key fromKey = static_cast<Key>(anchorId + 1);
        const Key toKey = static_cast<Key>(currentId + 1);
        const uint64_t event = std::max({f.at("firstAvailableEventOrdinal").get<uint64_t>(),
                                         problem.nodes[anchorId].event, problem.nodes[currentId].event});
        const Pose3 zij = readPose4x4Nested(f.at("anchorFromCurrent"));
        const Matrix66 rawInfo = readMatrix6x6Nested(f.at("information"));

        // 将未加权点到面法向矩阵归一化到目标表面毫米尺度，赋予高于单条连续边的闭环刚度并启用 Huber 核
        Matrix66 leverInv = Matrix66::Identity();
        leverInv.topLeftCorner<3, 3>() = (1.0 / 12.0) * Eigen::Matrix3d::Identity();
        leverInv.bottomLeftCorner<3, 3>() = (1.0 / 12.0) * skew3(windowFocus[currentId]);
        const double metricTrace = (leverInv.transpose() * rawInfo * leverInv).trace();
        const double scale = (std::isfinite(metricTrace) && metricTrace > 1.e-6) ? (6.0 * 4.0 / metricTrace) : 1.0;

        Edge loopEdge{f.at("id").get<std::string>(), fromKey, toKey, event, true, zij, 4.0, 4.0};
        loopEdge.hasInformation = true;
        loopEdge.information = regularizeInformation(scale * rawInfo, 1.e-4, 1.e-6);
        loopEdge.useHuber = true;
        loopEdge.huberK = 1.345;
        problem.factors.push_back(std::move(loopEdge));
    }

    const bool triggered = loopCount(problem) > 0;
    Json summary = {
        {"schemaVersion", 1},
        {"kind", "tracking-v3-submap-gtsam-trigger-summary"},
        {"revisitReportSha256", reportSha},
        {"gtsamVersion", GTSAM_VERSION_STRING},
        {"submapCount", problem.nodes.size()},
        {"admittedLoopFactorCount", loopCount(problem)},
        {"loopClosureDetected", triggered},
        {"optimizationTriggered", triggered}
    };

    if (!triggered) {
        summary["gate"] = "NoUsableSurfaceRevisitEdges";
        summary["reason"] = "No admitted departed-and-returned loop closure factors; pose graph solve skipped.";
        summary["maxSubmapDeltaMm"] = 0.0;
        summary["maxSubmapDeltaRad"] = 0.0;
        writeJson(output / "trigger-summary.json", summary);
        std::cout << "Submap GTSAM trigger: loopClosureDetected=false, optimizationTriggered=false, gate=NoUsableSurfaceRevisitEdges\n";
        return;
    }

    const auto lmStart = std::chrono::steady_clock::now();
    const auto lmSolve = batch(problem);
    const double lmMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - lmStart).count();
    auto lmJson = solutionJson(problem, lmSolve);
    lmJson["solveMs"] = lmMs;
    writeJson(output / "submap-lm.poses.json", lmJson);

    const auto isamReplay = incremental(problem);
    const auto& isamSolve = isamReplay.result;
    auto isamJson = solutionJson(problem, isamSolve);
    isamJson["updates"] = isamReplay.updates;
    isamJson["checkpoints"] = isamReplay.checkpoints;
    writeJson(output / "submap-isam2.poses.json", isamJson);

    const auto agreement = compare(problem, lmSolve.values, isamSolve.values, false);

    // 计算每条准入回环边在优化前后的目标牙面闭合残差，并导出全部源帧优化后世界位姿
    const auto& fixedAnchor = problem.nodes.front();
    Json closureVerification = Json::array();
    for (const auto& f : admitted) {
        const int aId = f.at("anchorSubmapId").get<int>();
        const int cId = f.at("currentSubmapId").get<int>();
        const Pose3 meas = readPose4x4Nested(f.at("anchorFromCurrent"));
        const Eigen::Vector3d focus = windowFocus[cId];

        const Pose3 origA = problem.nodes[aId].original;
        const Pose3 origC = problem.nodes[cId].original;
        const Pose3 predBefore = origA.between(origC);
        const double errBeforeMm = (meas.transformFrom(focus) - predBefore.transformFrom(focus)).norm();
        const double errBeforeDeg = Rot3::Logmap(predBefore.rotation().between(meas.rotation())).norm() * 180.0 / 3.141592653589793;

        const Pose3 optA = poseAt(fixedAnchor, isamSolve.values, static_cast<Key>(aId + 1));
        const Pose3 optC = poseAt(fixedAnchor, isamSolve.values, static_cast<Key>(cId + 1));
        const Pose3 predAfter = optA.between(optC);
        const double errAfterMm = (meas.transformFrom(focus) - predAfter.transformFrom(focus)).norm();
        const double errAfterDeg = Rot3::Logmap(predAfter.rotation().between(meas.rotation())).norm() * 180.0 / 3.141592653589793;

        closureVerification.push_back({
            {"id", f.at("id")},
            {"anchorSubmapId", aId},
            {"currentSubmapId", cId},
            {"beforeTargetDiscrepancyMm", errBeforeMm},
            {"afterTargetDiscrepancyMm", errAfterMm},
            {"beforeAngleDiscrepancyDeg", errBeforeDeg},
            {"afterAngleDiscrepancyDeg", errAfterDeg}
        });
    }

    Json framePoses = Json::array();
    Json lmRefusionPoses = Json::array();
    Json isamRefusionPoses = Json::array();
    bool hasAllFrameIds = report.contains("frozenGoManifestSha256");
    std::size_t flatRowIndex = 0;
    for (std::size_t idx = 0; idx < windows.size(); ++idx) {
        const Pose3 origSubmap = problem.nodes[idx].original;
        const Pose3 optSubmapLm = poseAt(fixedAnchor, lmSolve.values, static_cast<Key>(idx + 1U));
        const Pose3 optSubmapIsam = poseAt(fixedAnchor, isamSolve.values, static_cast<Key>(idx + 1U));
        for (const auto& m : windows.at(idx).at("members")) {
            const Pose3 rel = readPose4x4Nested(m.at("submapFromFrame"));
            const Pose3 origFrame = origSubmap.compose(rel);
            const Pose3 optFrameLm = optSubmapLm.compose(rel);
            const Pose3 optFrameIsam = optSubmapIsam.compose(rel);
            const auto [dMm, dRad] = poseDelta(origFrame, optFrameIsam);
            framePoses.push_back({
                {"sourceId", m.at("sourceId")},
                {"commitOrdinal", m.at("commitOrdinal")},
                {"submapId", static_cast<int>(idx)},
                {"originalWorldFromFrame", flat(origFrame.matrix())},
                {"lmWorldFromFrame", flat(optFrameLm.matrix())},
                {"isam2WorldFromFrame", flat(optFrameIsam.matrix())},
                {"deltaMm", dMm},
                {"deltaDeg", dRad * 180.0 / 3.141592653589793}
            });
            if (hasAllFrameIds && m.contains("frameId") && m.contains("rawOriginalPose")) {
                const auto rawOrig = m.at("rawOriginalPose").get<std::array<double, 16>>();
                const auto [lmMm, lmRad] = poseDelta(origFrame, optFrameLm);
                lmRefusionPoses.push_back({
                    {"frameId", m.at("frameId")},
                    {"commitOrdinal", m.at("commitOrdinal")},
                    {"originalPose", rawOrig},
                    {"globalPose", flatRowIndex == 0 ? rawOrig : flat(optFrameLm.matrix())},
                    {"deltaMm", lmMm},
                    {"deltaRad", lmRad}
                });
                isamRefusionPoses.push_back({
                    {"frameId", m.at("frameId")},
                    {"commitOrdinal", m.at("commitOrdinal")},
                    {"originalPose", rawOrig},
                    {"globalPose", flatRowIndex == 0 ? rawOrig : flat(optFrameIsam.matrix())},
                    {"deltaMm", dMm},
                    {"deltaRad", dRad}
                });
            } else {
                hasAllFrameIds = false;
            }
            ++flatRowIndex;
        }
    }
    writeJson(output / "frame-poses-optimized.json", framePoses);

    if (hasAllFrameIds && !lmRefusionPoses.empty()) {
        writeJson(output / "submap-lm.refusion.poses.json", {{"poses", std::move(lmRefusionPoses)}});
        writeJson(output / "submap-isam2.refusion.poses.json", {{"poses", std::move(isamRefusionPoses)}});
        writeJson(output / "refusion-index.json", {
            {"schemaVersion", 1},
            {"frozenManifestSha256", report.at("frozenGoManifestSha256")},
            {"gtsamVersion", GTSAM_VERSION_STRING},
            {"solutions", {
                {{"id", "submap-revisit-lm"}, {"backend", "GTSAM-LM"}, {"policy", "submap-revisit"},
                 {"poses", "submap-lm.refusion.poses.json"}, {"revisitReportSha256", reportSha},
                 {"admittedLoopFactorCount", loopCount(problem)}},
                {{"id", "submap-revisit-isam2"}, {"backend", "GTSAM-iSAM2"}, {"policy", "submap-revisit"},
                 {"poses", "submap-isam2.refusion.poses.json"}, {"revisitReportSha256", reportSha},
                 {"admittedLoopFactorCount", loopCount(problem)}}
            }}
        });
    }

    summary["gate"] = isamSolve.gate;
    summary["lmGate"] = lmSolve.gate;
    summary["isam2Gate"] = isamSolve.gate;
    summary["lmSolveMs"] = lmMs;
    summary["initialCost"] = lmSolve.initialCost;
    summary["lmFinalCost"] = lmSolve.finalCost;
    summary["isam2FinalCost"] = isamSolve.finalCost;
    summary["maxSubmapDeltaMm"] = isamJson.at("maxDeltaMm");
    summary["maxSubmapDeltaDeg"] = isamJson.at("maxDeltaRad").get<double>() * 180.0 / 3.141592653589793;
    summary["lmVsIsam2MaxDiffMm"] = agreement.maximumMm;
    summary["lmVsIsam2MaxDiffRad"] = agreement.maximumRad;
    summary["closureVerification"] = std::move(closureVerification);
    writeJson(output / "trigger-summary.json", summary);

    std::cout << "Submap GTSAM trigger: loopClosureDetected=true, optimizationTriggered=true, loops="
              << loopCount(problem) << ", LM=" << lmSolve.gate << " (" << lmMs << " ms), iSAM2=" << isamSolve.gate
              << ", cost " << lmSolve.initialCost << " -> " << isamSolve.finalCost
              << ", LM-vs-iSAM2 maxDiff=" << agreement.maximumMm << " mm\n";
}
} // namespace

int main(int argc, char** argv)
{
    try {
        if (argc == 2 && std::string(argv[1]) == "--self-test") {
            selfTest();
            return 0;
        }
        if (argc == 5 && std::string(argv[1]) == "--case" && std::string(argv[3]) == "--out") {
            runCase(argv[2], argv[4]);
            return 0;
        }
        if (argc == 5 && std::string(argv[1]) == "--submap-revisit" && std::string(argv[3]) == "--out") {
            runSubmapRevisit(argv[2], argv[4]);
            return 0;
        }
        std::cerr << "Usage: TrackingV3GtsamReplay --self-test | --case manifest.json --out empty-dir | --submap-revisit revisit-report.json --out empty-dir\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "TrackingV3GtsamReplay: " << error.what() << '\n';
        return 7;
    }
}
