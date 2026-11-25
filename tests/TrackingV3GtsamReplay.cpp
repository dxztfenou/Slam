#include "Utils/json.hpp"

#include <gtsam/config.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>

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
};

struct Problem {
    std::vector<Node> nodes;
    std::vector<Edge> factors;
};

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

Problem readProblem(const Json& graph, const std::string& policy)
{
    require(graph.at("schema") == "tracking-v3-frozen-graph/1" && graph.at("matrixLayout") == "rowMajorFlat" &&
                graph.at("translationUnit") == "mm" && graph.at("rotationUnit") == "rad" &&
                graph.at("epoch").at("needsResync") == false,
            "Unsupported frozen graph schema, matrix layout or epoch");
    Problem result;
    std::map<Key, int> frameOf;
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
        result.nodes.push_back({key, frameId, event, readPose(pose), pose.get<std::array<double, 16>>()});
        frameOf.emplace(key, frameId);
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
        result.factors.push_back({id, from, to, event, kind == "SurfaceRevisit", readPose(e.at("Zij")),
                                  translation, rotation});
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
    Vector6 sigmas;
    sigmas.head<3>().setConstant(1.0 / std::sqrt(edge.rotationWeight));
    sigmas.tail<3>().setConstant(1.0 / std::sqrt(edge.translationWeight));
    const auto noise = noiseModel::Diagonal::Sigmas(sigmas);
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
        if (mm > kMaxTranslationMm || rad > kMaxRotationRad) return "ExcessivePoseDelta";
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
    std::cout << "GTSAM " << GTSAM_VERSION_STRING
              << ": LM rotation/direction, fixed anchor, no loop, unanchored and nonrigid fixtures, iSAM2 prefixes and withdrawal passed.\n";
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
    const auto reviewed = readProblem(graph, "reviewed");
    const auto automatic = readProblem(graph, "automatic");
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
                  {"objective", "sum 1/2 ||Log(Zij^-1 Xi^-1 Xj)||^2 weighted by frozen rotation/translation scalars"},
                  {"anchor", "Fixed and eliminated from variables; output exact frozen anchor matrix"},
                  {"rotationInput", "Projected near-rigid float rotations to closest SO(3) in double"},
                  {"legacyDifferences", {"No weak tracking-pose priors", "No rotation limit", "Joint SE(3) solve"}},
                  {"incrementalAgreement", {{"maxMm", kCaseAgreementMm}, {"maxRad", kCaseAgreementRad},
                                             {"relativeCost", kCaseAgreementRelativeCost}}},
                  {"solutions", Json::array()}};
    for (const auto& [policy, problem] : std::vector<std::pair<std::string, const Problem*>>{
             {"reviewed", &reviewed}, {"automatic", &automatic}}) {
        const auto start = std::chrono::steady_clock::now();
        const auto solve = batch(*problem);
        const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        const auto file = policy + "-lm.poses.json";
        auto result = solutionJson(*problem, solve);
        result["solveMs"] = ms;
        writeJson(output / file, result);
        index["solutions"].push_back({{"id", policy + "-lm"}, {"backend", "GTSAM-LM"},
                                      {"policy", policy}, {"poses", file}, {"factorIds", factorIds(*problem)},
                                      {"gate", solve.gate}});
        std::cout << policy << " LM: " << solve.gate << ", max " << result.at("maxDeltaMm") << " mm / "
                  << result.at("maxDeltaRad") << " rad, cost " << solve.initialCost << " -> " << solve.finalCost << '\n';
        const auto incrementalReplay = incremental(*problem);
        const auto& incrementalSolve = incrementalReplay.result;
        const auto incrementalFile = policy + "-isam2.poses.json";
        auto incrementalJson = solutionJson(*problem, incrementalSolve);
        incrementalJson["settings"] = {{"relinearizeThreshold", 1.e-7}, {"relinearizeSkip", 1},
            {"wildfireThreshold", 0}, {"factorization", "QR"}, {"order", "frozen logical ordinal; loop ties split in frozen edge order"},
            {"timingIsOfflineSimulation", true}};
        incrementalJson["updates"] = incrementalReplay.updates;
        incrementalJson["checkpoints"] = incrementalReplay.checkpoints;
        incrementalJson["factorSlotsBeforeWithdrawal"] = incrementalReplay.factorSlots;
        writeJson(output / incrementalFile, incrementalJson);
        index["solutions"].push_back({{"id", policy + "-isam2"}, {"backend", "GTSAM-iSAM2"},
                                      {"policy", policy}, {"poses", incrementalFile}, {"factorIds", factorIds(*problem)},
                                      {"gate", incrementalSolve.gate}});
        std::cout << policy << " iSAM2: " << incrementalSolve.gate << ", max " << incrementalJson.at("maxDeltaMm")
                  << " mm / " << incrementalJson.at("maxDeltaRad") << " rad, cost " << incrementalSolve.initialCost
                  << " -> " << incrementalSolve.finalCost << '\n';
    }
    writeJson(output / "index.json", index);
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
        std::cerr << "Usage: TrackingV3GtsamReplay --self-test | --case manifest.json --out empty-dir\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "TrackingV3GtsamReplay: " << error.what() << '\n';
        return 7;
    }
}
