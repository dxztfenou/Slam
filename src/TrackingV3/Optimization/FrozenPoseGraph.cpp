#include "TrackingV3/Optimization/FrozenPoseGraph.h"

#include "TrackingV3/Optimization/LoopClosureTypes.h"
#include "Utils/json.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <stdexcept>

namespace aidite::slam::tracking_v3 {
namespace {

using Json = nlohmann::json;

void require(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<typename Matrix>
Json matrixJson(const Matrix& matrix)
{
    require(matrix.allFinite(), "Non-finite frozen graph matrix");
    auto values = Json::array();
    for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
        for (Eigen::Index col = 0; col < matrix.cols(); ++col) {
            values.push_back(matrix(row, col));
        }
    }
    return values;
}

template<typename Matrix>
Matrix readMatrix(const Json& values)
{
    Matrix matrix;
    require(values.is_array() && values.size() == static_cast<std::size_t>(matrix.size()),
            "Unexpected frozen matrix dimensions");
    std::size_t i = 0;
    for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
        for (Eigen::Index col = 0; col < matrix.cols(); ++col) {
            matrix(row, col) = values.at(i++).get<typename Matrix::Scalar>();
        }
    }
    require(matrix.allFinite(), "Non-finite frozen graph matrix");
    return matrix;
}

Json nodeKey(GraphNodeRef node)
{
    return {{"commitOrdinal", node.commitOrdinal}, {"frameId", node.frameId}};
}

GraphNodeRef readNodeKey(const Json& node)
{
    return {node.at("commitOrdinal").get<uint64_t>(), node.at("frameId").get<int>()};
}

Json epochJson(GraphEpoch epoch)
{
    return {{"sessionEpoch", epoch.sessionEpoch}, {"generation", epoch.generation},
            {"needsResync", epoch.needsResync}};
}

GraphEpoch readEpoch(const Json& epoch)
{
    return {epoch.at("sessionEpoch").get<uint64_t>(), epoch.at("generation").get<uint64_t>(),
            epoch.at("needsResync").get<bool>()};
}

Json revisitJson(const SurfaceRevisitEdgeFact& fact)
{
    return {{"status", toString(fact.status)}, {"statusCode", static_cast<int>(fact.status)},
            {"rejectReason", toString(fact.rejectReason)},
            {"rejectReasonCode", static_cast<int>(fact.rejectReason)},
            {"surfaceAnchorId", fact.surfaceAnchorId},
            {"centroidDistanceMm", fact.centroidDistanceMm},
            {"centroidGateRejected", fact.centroidGateRejected},
            {"centroidPrealigned", fact.centroidPrealigned},
            {"currentSampleCount", fact.currentSampleCount},
            {"anchorSampleCount", fact.anchorSampleCount},
            {"normalCoverage", fact.normalCoverage},
            {"observabilityScore", fact.observabilityScore},
            {"observableDof", fact.observableDof},
            {"observabilityDegenerate", fact.observabilityDegenerate},
            {"recoveryContext", fact.recoveryContext}};
}

SurfaceRevisitEdgeFact readRevisit(const Json& json, const FrozenPoseGraphEdge& edge,
                                  const Json& information)
{
    SurfaceRevisitEdgeFact fact;
    fact.from = edge.diagnostic.from;
    fact.to = edge.diagnostic.to;
    fact.surfaceAnchorId = json.at("surfaceAnchorId").get<uint64_t>();
    fact.relativePoseValid = edge.measurement.has_value();
    if (edge.measurement) {
        fact.relativePose = *edge.measurement;
    }
    if (!information.is_null()) {
        fact.informationMatrix = readMatrix<Eigen::Matrix<double, 6, 6>>(information);
    }
    fact.overlap = edge.diagnostic.overlap;
    fact.residual = edge.diagnostic.residual;
    fact.correspondenceCount = edge.diagnostic.correspondenceCount;
    const auto status = json.at("statusCode").get<int>();
    const auto reason = json.at("rejectReasonCode").get<int>();
    require(status >= 0 && status <= static_cast<int>(SurfaceRevisitEdgeStatus::Rejected) &&
            reason >= 0 && reason <= static_cast<int>(SurfaceRevisitRejectReason::GeometryMismatch),
            "Invalid frozen verifier status");
    fact.status = static_cast<SurfaceRevisitEdgeStatus>(status);
    fact.rejectReason = static_cast<SurfaceRevisitRejectReason>(reason);
    fact.centroidDistanceMm = json.at("centroidDistanceMm").get<double>();
    fact.centroidGateRejected = json.at("centroidGateRejected").get<bool>();
    fact.centroidPrealigned = json.at("centroidPrealigned").get<bool>();
    fact.currentSampleCount = json.at("currentSampleCount").get<std::size_t>();
    fact.anchorSampleCount = json.at("anchorSampleCount").get<std::size_t>();
    fact.normalCoverage = json.at("normalCoverage").get<double>();
    fact.observabilityScore = json.at("observabilityScore").get<double>();
    fact.observableDof = json.at("observableDof").get<int>();
    fact.observabilityDegenerate = json.at("observabilityDegenerate").get<bool>();
    fact.recoveryContext = json.at("recoveryContext").get<bool>();
    return fact;
}

Json graphJson(const FrozenPoseGraph& graph)
{
    require(!graph.nodes.empty() && !graph.epoch.needsResync, "Frozen graph has no usable snapshot");
    auto nodes = Json::array();
    for (std::size_t i = 0; i < graph.nodes.size(); ++i) {
        const auto& node = graph.nodes[i];
        auto row = nodeKey(node.pose.node);
        row["sourceIndex"] = node.sourceIndex;
        row["trackingPose"] = matrixJson(node.pose.trackingPose);
        row["poseValid"] = node.pose.poseValid;
        row["fixed"] = i == 0U;
        row["firstAvailableEventOrdinal"] = node.firstAvailableEventOrdinal;
        row["prior"] = i == 0U ? Json(nullptr)
            : Json{{"mean", row["trackingPose"]}, {"translationWeight", kPoseGraphPriorWeight},
                   {"rotationWeight", kPoseGraphPriorWeight}};
        nodes.push_back(std::move(row));
    }
    auto edges = Json::array();
    auto automatic = Json::array();
    auto reviewed = Json::array();
    Json reviewedId = nullptr;
    for (std::size_t i = 0; i < graph.edges.size(); ++i) {
        const auto& edge = graph.edges[i];
        const auto& d = edge.diagnostic;
        const bool sequential = d.kind == PoseGraphEdgeKind::Sequential;
        const bool reviewedSelected = graph.reviewedEdgeIndex && i == *graph.reviewedEdgeIndex;
        const bool reviewedUsed = d.usedInGraph && (sequential || reviewedSelected);
        const auto id = std::string(sequential ? "sequential:" : "revisit:") +
            std::to_string(i + 1U);
        if (reviewedSelected) {
            reviewedId = id;
        }
        if (edge.usedAutomatically) {
            automatic.push_back(id);
        }
        if (reviewedUsed) {
            reviewed.push_back(id);
        }
        const auto information = edge.revisit && !edge.revisit->informationMatrix.isZero(0.0)
            ? matrixJson(edge.revisit->informationMatrix) : Json(nullptr);
        edges.push_back({
            {"id", id}, {"kind", sequential ? "Sequential" : "SurfaceRevisit"},
            {"from", nodeKey(d.from)}, {"to", nodeKey(d.to)},
            {"firstAvailableEventOrdinal", edge.firstAvailableEventOrdinal},
            {"Zij", edge.measurement ? matrixJson(*edge.measurement) : Json(nullptr)},
            {"informationMatrix", information},
            {"translationWeight", edge.translationWeight}, {"rotationWeight", edge.rotationWeight},
            {"automaticUsed", edge.usedAutomatically}, {"reviewedUsed", reviewedUsed},
            {"reviewedOnly", edge.reviewedOnly},
            {"automaticReason", edge.reviewedOnly ? "NotAutomaticallyRecalled" : edge.admissionReason},
            {"reviewedReason", sequential || reviewedSelected
                ? edge.admissionReason : "ExcludedByReviewedPolicy"},
            {"residualMm", d.residual}, {"overlap", d.overlap},
            {"correspondenceCount", d.correspondenceCount}, {"poseMismatchMm", d.poseMismatchMm},
            {"robustWeight", d.robustWeight}, {"switchedOut", d.switchedOut},
            {"verifier", edge.revisit ? revisitJson(*edge.revisit) : Json(nullptr)},
        });
    }
    return {
        {"schema", "tracking-v3-frozen-graph/1"}, {"epoch", epochJson(graph.epoch)},
        {"globalVersion", graph.globalVersion}, {"anchor", nodeKey(graph.nodes.front().pose.node)},
        {"poseConvention", "Xi = T_world_i; Zij = T_i_j maps points from 'to' node j to 'from' node i"},
        {"matrixLayout", "rowMajorFlat"}, {"translationUnit", "mm"}, {"rotationUnit", "rad"},
        {"eventOrder", "logical order, not measured latency: accepted commit ordinal; deferred routine and targeted review revisit at batch end"},
        {"batchEndEventOrdinal", graph.batchEndEventOrdinal},
        {"informationMatrixConvention", {
            {"frame", "world; left perturbation of the ICP current (from) pose"},
            {"components", {"wx", "wy", "wz", "vx", "vy", "vz"}},
            {"units", {"rad", "rad", "rad", "mm", "mm", "mm"}},
            {"meaning", "Verifier point-to-plane robust J^T W J; unnormalized; not used by InternalPoseGraph"},
        }},
        {"internalPoseGraph", {
            {"translationModel", "fixed original from-rotation times Zij translation"},
            {"rotationCorrectionLimitRad", kPoseGraphRotationCorrectionMaxRad},
            {"rotationIterations", kPoseGraphRotationIterations},
            {"refusionMaxTranslationMm", kPoseGraphRefusionMaxDeltaMm},
            {"refusionMaxRotationRad", kPoseGraphRefusionMaxRotationDeltaRad},
        }},
        {"nodes", std::move(nodes)}, {"edges", std::move(edges)},
        {"policies", {{"automatic", std::move(automatic)}, {"reviewed", std::move(reviewed)}}},
        {"reviewedEdgeId", std::move(reviewedId)},
    };
}

void validateGraph(const FrozenPoseGraph& graph)
{
    require(!graph.nodes.empty() && !graph.epoch.needsResync, "Missing or stale frozen graph nodes");
    uint64_t previousOrdinal = 0U;
    std::set<int> frameIds;
    std::set<int> sourceIndices;
    std::set<std::pair<uint64_t, int>> keys;
    for (const auto& node : graph.nodes) {
        const auto key = node.pose.node;
        require(key.commitOrdinal > previousOrdinal && key.frameId >= 0 &&
                    frameIds.insert(key.frameId).second &&
                    (node.sourceIndex == -1 || sourceIndices.insert(node.sourceIndex).second) &&
                    key.commitOrdinal == node.firstAvailableEventOrdinal,
                "Frozen graph node identity or order is inconsistent");
        keys.emplace(key.commitOrdinal, key.frameId);
        previousOrdinal = key.commitOrdinal;
    }
    require(graph.batchEndEventOrdinal == previousOrdinal + 1U, "Invalid frozen batch end event");
    for (std::size_t i = 0; i < graph.edges.size(); ++i) {
        const auto& edge = graph.edges[i];
        const auto& d = edge.diagnostic;
        const bool endpointsPresent =
            keys.count({d.from.commitOrdinal, d.from.frameId}) != 0U &&
            keys.count({d.to.commitOrdinal, d.to.frameId}) != 0U;
        require(edge.firstAvailableEventOrdinal >=
                    std::max(d.from.commitOrdinal, d.to.commitOrdinal) &&
                    edge.usedAutomatically == (d.usedInGraph && !edge.reviewedOnly) &&
                    (!edge.reviewedOnly || (graph.reviewedEdgeIndex == i &&
                     edge.firstAvailableEventOrdinal == graph.batchEndEventOrdinal)) &&
                    (edge.admissionReason == "EndpointsOutsideSnapshot") != endpointsPresent &&
                    std::isfinite(edge.translationWeight) && std::isfinite(edge.rotationWeight),
                "Inconsistent frozen edge endpoints, order or admission");
        if (d.usedInGraph) {
            require(edge.measurement && edge.translationWeight > 0.0 && edge.rotationWeight > 0.0 &&
                        d.from.commitOrdinal != d.to.commitOrdinal && !d.switchedOut &&
                        edge.admissionReason == "Admitted",
                    "Admitted edge has invalid measurement or weights");
        } else {
            require(edge.translationWeight == 0.0 && edge.rotationWeight == 0.0 &&
                        edge.admissionReason != "Admitted",
                    "Excluded edge has solve weight");
        }
    }
    if (graph.reviewedEdgeIndex) {
        require(*graph.reviewedEdgeIndex < graph.edges.size(), "Invalid reviewed edge index");
        const auto& edge = graph.edges[*graph.reviewedEdgeIndex];
        require(edge.revisit && edge.measurement && !edge.revisit->recoveryContext &&
                    edge.revisit->status == SurfaceRevisitEdgeStatus::Accepted,
                "Reviewed edge is not backed by an accepted verifier measurement");
    }
}

Json readJson(const std::filesystem::path& path)
{
    std::ifstream input(path, std::ios::binary);
    require(input.is_open(), "Cannot open frozen pose graph file");
    return Json::parse(input);
}

void writeJson(const std::filesystem::path& path, const Json& json)
{
    std::ofstream output(path, std::ios::binary);
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output << json.dump(2) << '\n';
    output.close();
}

Json solutionJson(const FrozenPoseGraphSolution& solution)
{
    const auto& result = solution.result;
    const auto& overlay = solution.overlay;
    auto poses = Json::array();
    for (const auto& pose : overlay.poses) {
        auto row = nodeKey(pose.node);
        row["trackingPose"] = matrixJson(pose.trackingPose);
        row["globalPose"] = matrixJson(pose.globalPose);
        row["poseValid"] = pose.poseValid;
        row["changed"] = pose.changed;
        poses.push_back(std::move(row));
    }
    return {
        {"schema", "tracking-v3-frozen-internal-solution/1"},
        {"epoch", epochJson(overlay.baseEpoch)}, {"globalVersion", overlay.globalVersion},
        {"status", static_cast<int>(result.status)}, {"backend", toString(result.backend)},
        {"fallbackReason", toString(result.fallbackReason)}, {"fallbackUsed", result.fallbackUsed},
        {"graphAdmissibility", toString(result.graphAdmissibility)},
        {"overlayReady", overlay.ready},
        {"externalSolverInputReady", result.externalSolverInputReady},
        {"se3BackendValidationPassed", result.se3BackendValidationPassed},
        {"refusionGate", toString(result.refusionGate)}, {"refusionReady", result.refusionReady},
        {"nodeCount", result.nodeCount}, {"sequentialEdgeCount", result.sequentialEdgeCount},
        {"surfaceRevisitEdgeCount", result.surfaceRevisitEdgeCount},
        {"rejectedSurfaceRevisitEdgeCount", result.rejectedSurfaceRevisitEdgeCount},
        {"switchedSurfaceRevisitEdgeCount", result.switchedSurfaceRevisitEdgeCount},
        {"changedPoseCount", result.changedPoseCount},
        {"poseDeltaAverageMm", result.poseDeltaAverageMm}, {"poseDeltaMaxMm", result.poseDeltaMaxMm},
        {"poseRotationDeltaAverageRad", result.poseRotationDeltaAverageRad},
        {"poseRotationDeltaMaxRad", result.poseRotationDeltaMaxRad},
        {"poses", std::move(poses)},
    };
}

} // namespace

void writeFrozenPoseGraph(const std::filesystem::path& path, const FrozenPoseGraph& graph)
{
    validateGraph(graph);
    writeJson(path, graphJson(graph));
}

FrozenPoseGraph readFrozenPoseGraph(const std::filesystem::path& path)
{
    const auto json = readJson(path);
    require(json.at("schema") == "tracking-v3-frozen-graph/1", "Unsupported frozen graph schema");
    require(json.at("nodes").is_array() && json.at("edges").is_array(),
            "Expected arrays of frozen nodes and edges");
    FrozenPoseGraph graph;
    graph.epoch = readEpoch(json.at("epoch"));
    graph.globalVersion = json.at("globalVersion").get<uint64_t>();
    graph.batchEndEventOrdinal = json.at("batchEndEventOrdinal").get<uint64_t>();
    for (const auto& row : json.at("nodes")) {
        FrozenPoseGraphNode node;
        node.pose.node = readNodeKey(row);
        node.pose.trackingPose = readMatrix<Eigen::Matrix4f>(row.at("trackingPose"));
        node.pose.globalPose = node.pose.trackingPose;
        node.pose.poseValid = row.at("poseValid").get<bool>();
        node.sourceIndex = row.at("sourceIndex").get<int>();
        node.firstAvailableEventOrdinal = row.at("firstAvailableEventOrdinal").get<uint64_t>();
        graph.nodes.push_back(std::move(node));
    }
    const auto& reviewedId = json.at("reviewedEdgeId");
    for (const auto& row : json.at("edges")) {
        FrozenPoseGraphEdge edge;
        auto& d = edge.diagnostic;
        const auto& kind = row.at("kind");
        require(kind == "Sequential" || kind == "SurfaceRevisit", "Unknown frozen factor type");
        d.kind = kind == "Sequential" ? PoseGraphEdgeKind::Sequential : PoseGraphEdgeKind::SurfaceRevisit;
        d.from = readNodeKey(row.at("from"));
        d.to = readNodeKey(row.at("to"));
        edge.usedAutomatically = row.at("automaticUsed").get<bool>();
        edge.reviewedOnly = row.at("reviewedOnly").get<bool>();
        d.usedInGraph = edge.reviewedOnly ? row.at("reviewedUsed").get<bool>() : edge.usedAutomatically;
        d.residual = row.at("residualMm").get<double>();
        d.overlap = row.at("overlap").get<double>();
        d.correspondenceCount = row.at("correspondenceCount").get<int>();
        d.poseMismatchMm = row.at("poseMismatchMm").get<double>();
        d.robustWeight = row.at("robustWeight").get<double>();
        d.switchedOut = row.at("switchedOut").get<bool>();
        if (!row.at("Zij").is_null()) {
            edge.measurement = readMatrix<Eigen::Matrix4f>(row.at("Zij"));
        }
        edge.translationWeight = row.at("translationWeight").get<double>();
        edge.rotationWeight = row.at("rotationWeight").get<double>();
        edge.admissionReason = row.at(edge.reviewedOnly ? "reviewedReason" : "automaticReason").get<std::string>();
        edge.firstAvailableEventOrdinal = row.at("firstAvailableEventOrdinal").get<uint64_t>();
        if (!row.at("verifier").is_null()) {
            edge.revisit = readRevisit(row.at("verifier"), edge, row.at("informationMatrix"));
            d.revisitStatus = edge.revisit->status;
            d.recoveryContext = edge.revisit->recoveryContext;
        }
        require((d.kind == PoseGraphEdgeKind::SurfaceRevisit) == edge.revisit.has_value(),
                "Verifier record presence does not match factor type");
        if (row.at("id") == reviewedId) {
            graph.reviewedEdgeIndex = graph.edges.size();
        }
        graph.edges.push_back(std::move(edge));
    }
    validateGraph(graph);
    require(graphJson(graph) == json, "Frozen graph metadata, solver settings or masks differ");
    return graph;
}

void writeFrozenPoseGraphSolution(const std::filesystem::path& path,
                                  const FrozenPoseGraphSolution& solution)
{
    writeJson(path, solutionJson(solution));
}

void checkFrozenPoseGraphSolution(const std::filesystem::path& path,
                                  const FrozenPoseGraphSolution& solution)
{
    const auto expected = readJson(path);
    const auto actual = solutionJson(solution);
    require(expected == actual, "Frozen graph solution differs in counts, gate or pose");
}

} // namespace aidite::slam::tracking_v3
