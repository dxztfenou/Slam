#include "TrackingV3GoFreeze.h"
#include "TrackingV3GoFusion.h"

#include "Utils/json.hpp"

#include <Eigen/Geometry>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <bcrypt.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace tracking_v3_go {
namespace {

namespace fs = std::filesystem;
using json = nlohmann::json;
using namespace aidite::slam::tracking_v3;

constexpr const char* kObservations = "observations.bin";
constexpr const char* kGraph = "graph.json";
constexpr const char* kBefore = "internal/before.ply";
constexpr const char* kAnchor = "internal/anchor.ply";
constexpr const char* kConfig = "provenance/algPara.json";
constexpr const char* kCalibration = "provenance/calibParams.yml";
constexpr std::size_t kAnchorFrames = 20;

void Require(bool condition, const std::string& message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::string Sha256(const fs::path& path)
{
    struct Algorithm {
        BCRYPT_ALG_HANDLE handle = nullptr;
        ~Algorithm() { if (handle) BCryptCloseAlgorithmProvider(handle, 0); }
    } algorithm;
    struct Hash {
        BCRYPT_HASH_HANDLE handle = nullptr;
        ~Hash() { if (handle) BCryptDestroyHash(handle); }
    };
    const auto check = [](NTSTATUS status) {
        if (status < 0) throw std::runtime_error("Windows SHA256 operation failed");
    };
    check(BCryptOpenAlgorithmProvider(&algorithm.handle, BCRYPT_SHA256_ALGORITHM,
                                      nullptr, 0));
    DWORD objectSize = 0, bytesRead = 0;
    check(BCryptGetProperty(algorithm.handle, BCRYPT_OBJECT_LENGTH,
                           reinterpret_cast<PUCHAR>(&objectSize), sizeof(objectSize),
                           &bytesRead, 0));
    std::vector<unsigned char> object(objectSize);
    Hash hash;
    check(BCryptCreateHash(algorithm.handle, &hash.handle, object.data(),
                          objectSize, nullptr, 0, 0));
    std::ifstream input(path, std::ios::binary);
    Require(static_cast<bool>(input), "Cannot read for SHA256: " + path.string());
    std::vector<unsigned char> buffer(1024 * 1024);
    while (input) {
        input.read(reinterpret_cast<char*>(buffer.data()), buffer.size());
        if (input.gcount() > 0) {
            check(BCryptHashData(hash.handle, buffer.data(),
                                 static_cast<ULONG>(input.gcount()), 0));
        }
    }
    Require(input.eof() && !input.bad(), "Read failed for SHA256: " + path.string());
    std::array<unsigned char, 32> digest{};
    check(BCryptFinishHash(hash.handle, digest.data(), static_cast<ULONG>(digest.size()), 0));
    std::ostringstream result;
    result << std::hex << std::setfill('0');
    for (const auto byte : digest) result << std::setw(2) << static_cast<unsigned int>(byte);
    return result.str();
}

json FileIdentity(const fs::path& path)
{
    return {{"bytes", fs::file_size(path)}, {"sha256", Sha256(path)}};
}

void WriteJson(const fs::path& path, const json& data)
{
    std::ofstream file(path, std::ios::binary);
    file << data.dump(2) << '\n';
    file.close();
    Require(static_cast<bool>(file), "Cannot write " + path.string());
}

json ReadJson(const fs::path& path)
{
    std::ifstream file(path, std::ios::binary);
    Require(static_cast<bool>(file), "Cannot read " + path.string());
    return json::parse(file);
}

std::array<float, 16> PoseValues(const Eigen::Matrix4f& pose)
{
    std::array<float, 16> values{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) values[4 * r + c] = pose(r, c);
    }
    return values;
}

json FrameMapping(const SubmittedFrames& submitted, int start, int end, int step,
                  const std::vector<AcceptedFrameRecord>& records, FrozenPoseGraph& graph,
                  bool annotate)
{
    Require(start >= 0 && end >= start && step == 1 &&
                submitted.size() == static_cast<std::size_t>(static_cast<int64_t>(end) - start + 1),
            "Incomplete contiguous source frame range");
    Require(records.size() >= kAnchorFrames, "Fewer than 20 committed frames for start anchor");
    std::unordered_map<int, int> sourceByFrame;
    std::unordered_map<int, const AcceptedFrameRecord*> acceptedByFrame;
    for (std::size_t i = 0; i < records.size(); ++i) {
        const auto& record = records[i];
        Require(record.commitOrdinal == i + 1 && record.pose.allFinite() &&
                    acceptedByFrame.emplace(record.frameId, &record).second,
                "Invalid accepted frame sequence");
    }
    auto mapping = json::array();
    std::size_t acceptedCount = 0;
    for (std::size_t i = 0; i < submitted.size(); ++i) {
        const auto [source, frameId] = submitted[i];
        Require(source == start + static_cast<int64_t>(i) && frameId >= 0 &&
                    sourceByFrame.emplace(frameId, source).second,
                "Missing/duplicate source frame or internal ID");
        json entry = {{"sourceIndex", source}, {"frameId", frameId}, {"accepted", false}};
        const auto match = acceptedByFrame.find(frameId);
        if (match != acceptedByFrame.end()) {
            ++acceptedCount;
            entry["accepted"] = true;
            entry["commitOrdinal"] = match->second->commitOrdinal;
            entry["originalPose"] = PoseValues(match->second->pose);
        }
        mapping.push_back(std::move(entry));
    }
    Require(acceptedCount == records.size(), "Accepted frame missing source mapping");
    Require(graph.nodes.size() == records.size(), "Frozen graph does not cover the committed sequence");
    for (auto& node : graph.nodes) {
        const auto accepted = acceptedByFrame.find(node.pose.node.frameId);
        Require(accepted != acceptedByFrame.end() &&
                    node.pose.node.commitOrdinal == accepted->second->commitOrdinal &&
                    PoseValues(node.pose.trackingPose) == PoseValues(accepted->second->pose),
                "Graph initial pose differs from accepted frame record");
        const auto source = sourceByFrame.at(node.pose.node.frameId);
        if (annotate) node.sourceIndex = source;
        else Require(node.sourceIndex == source, "Graph source index differs from frame mapping");
    }
    Require(!graph.nodes.empty() && graph.nodes.front().pose.node.frameId == records.front().frameId,
            "Graph first anchor does not match the first committed frame");
    return mapping;
}

json MeshStats(const SurfaceMapMeshResult& mesh)
{
    return {{"vertices", mesh.vertices.size()}, {"faces", mesh.faces.size()}};
}

json SaveMesh(const fs::path& path, SurfaceMapMeshResult mesh, ExportMesh writePly)
{
    auto counts = MeshStats(mesh);
    Require(writePly(mastercontrol::MeshData{std::move(mesh.vertices), std::move(mesh.colors),
                              std::move(mesh.normals), std::move(mesh.faces)}, path.string()),
            "Cannot export mesh: " + path.string());
    return counts;
}

json SolveSummary(const FrozenPoseGraphSolution& solution)
{
    const auto& result = solution.result;
    return {{"backend", toString(result.backend)}, {"nodes", result.nodeCount},
            {"sequentialEdges", result.sequentialEdgeCount},
            {"loopEdges", result.surfaceRevisitEdgeCount},
            {"changedPoses", result.changedPoseCount}, {"gate", toString(result.refusionGate)},
            {"maxDeltaMm", result.poseDeltaMaxMm}, {"maxDeltaRad", result.poseRotationDeltaMaxRad}};
}

bool MeshAllowed(const FrozenPoseGraphSolution& solution)
{
    const auto& result = solution.result;
    return result.refusionReady && result.refusionGate == OptimizationRefusionGate::Ready &&
        result.se3BackendValidationPassed && result.surfaceRevisitEdgeCount > 0;
}

std::string PoseFile(const std::string& policy) { return "internal/" + policy + ".poses.json"; }
std::string AfterFile(const std::string& policy) { return "internal/" + policy + ".after.ply"; }

} // namespace

std::string HashFrozenInput(const fs::path& path)
{
    return Sha256(path);
}

void Freeze(const FreezeSource& source, const SubmittedFrames& submitted,
            const AcceptedFrameStore& store, const LegacyOctreeTsdfBackendOptions& options,
            FrozenPoseGraph& graph, const OptimizationScheduler& scheduler,
            const FrozenPoseGraphSolution& automatic, ExportMesh exportMesh)
{
    const auto records = store.committedRecords();
    auto mapping = FrameMapping(submitted, source.start, source.end, source.step, records, graph, true);
    auto reviewedIds = json(nullptr);
    std::optional<FrozenPoseGraphSolution> reviewed;
    if (source.reviewedSources) {
        const auto [first, last] = *source.reviewedSources;
        Require(first >= source.start && last <= source.end && first < last, "Invalid reviewed source pair");
        const auto from = submitted.at(first - source.start).second;
        const auto to = submitted.at(last - source.start).second;
        reviewedIds = {from, to};
        selectFrozenReviewedEdge(graph, from, to, scheduler);
        reviewed = solveFrozenPoseGraph(graph, true);
        Require(automatic.result.backend == OptimizationBackendKind::InternalPoseGraph &&
                    reviewed->result.backend == OptimizationBackendKind::InternalPoseGraph &&
                    reviewed->result.surfaceRevisitEdgeCount == 1 &&
                    reviewed->result.sequentialEdgeCount == automatic.result.sequentialEdgeCount &&
                    reviewed->result.nodeCount == automatic.result.nodeCount,
                "Expected two InternalPoseGraph solves with a shared sequential graph and one reviewed loop");
    }

    const fs::path root = fs::current_path() / "frozen";
    Require(fs::create_directory(root), "Freeze requires a fresh output directory: " + root.string());
    fs::create_directory(root / "internal");
    fs::create_directory(root / "provenance");
    json files = json::object();
    const auto registerFile = [&](const std::string& name) { files[name] = FileIdentity(root / name); };
    fs::copy_file(source.config, root / kConfig);
    fs::copy_file(source.calibration, root / kCalibration);
    registerFile(kConfig);
    registerFile(kCalibration);
    auto fusion = WriteFusionObservations(root / kObservations, records, options);
    registerFile(kObservations);
    writeFrozenPoseGraph(root / kGraph, graph);
    registerFile(kGraph);
    const auto savePoses = [&](const std::string& policy, const FrozenPoseGraphSolution& solution) {
        auto summary = SolveSummary(solution);
        writeFrozenPoseGraphSolution(root / PoseFile(policy), solution);
        registerFile(PoseFile(policy));
        summary["poses"] = PoseFile(policy);
        summary["afterMesh"] = nullptr;
        return summary;
    };
    auto policies = json{{"automatic", savePoses("automatic", automatic)}};
    if (reviewed) policies["reviewed"] = savePoses("reviewed", *reviewed);
    auto manifest = json{
        {"schemaVersion", 1}, {"kind", "tracking-v3-go-freeze"},
        {"caseDirectory", fs::canonical(source.caseDirectory).generic_u8string()},
        {"startSourceIndex", source.start}, {"endSourceIndex", source.end}, {"step", source.step},
        {"submittedFrames", submitted.size()}, {"acceptedFrames", records.size()},
        {"acceptedSequenceFingerprint", std::to_string(store.summary().acceptedSequenceFingerprint)},
        {"frames", std::move(mapping)}, {"fusion", std::move(fusion)}, {"observations", kObservations},
        {"poseConvention", "T_world_frame, mm, flat row-major 4x4"},
        {"reviewedSourceIndices", source.reviewedSources ? json(*source.reviewedSources) : json(nullptr)},
        {"reviewedFrameIds", reviewedIds},
        {"graph", kGraph}, {"anchorFrames", kAnchorFrames},
        {"beforeMesh", kBefore}, {"anchorMesh", kAnchor},
        {"policies", std::move(policies)},
        {"binaryIdentity", {{"SlamSample.exe", FileIdentity(source.executable)},
                            {"Slam.dll", FileIdentity(source.executable.parent_path() / "Slam.dll")}}},
        {"config", kConfig}, {"calibration", kCalibration}, {"files", files}};
    // Preserve the one-run inputs and solves even if the subsequent mesh stage fails.
    WriteJson(root / "manifest.json.tmp", manifest);
    manifest["beforeMeshCounts"] = SaveMesh(root / kBefore,
        BuildFusionMesh(records, options, records.size()), exportMesh);
    registerFile(kBefore);
    manifest["anchorMeshCounts"] = SaveMesh(root / kAnchor,
        BuildFusionMesh(records, options, kAnchorFrames), exportMesh);
    registerFile(kAnchor);
    const auto saveAfter = [&](const std::string& policy, const FrozenPoseGraphSolution& solution) {
        if (MeshAllowed(solution)) {
            const auto name = AfterFile(policy);
            auto& summary = manifest.at("policies").at(policy);
            summary["afterMesh"] = name;
            summary["afterMeshCounts"] = SaveMesh(root / name,
                BuildFusionMesh(records, options, records.size(), &solution.overlay), exportMesh);
            registerFile(name);
        }
    };
    if (reviewed) saveAfter("reviewed", *reviewed);
    saveAfter("automatic", automatic);
    manifest["files"] = std::move(files);
    WriteJson(root / "manifest.json.tmp", manifest);
    fs::rename(root / "manifest.json.tmp", root / "manifest.json");
    std::cout << "Frozen GO package: " << (root / "manifest.json") << '\n';
}

int CheckFrozen(const fs::path& manifestPath)
{
    try {
        const auto root = fs::canonical(manifestPath).parent_path();
        const auto manifest = ReadJson(manifestPath);
        Require(manifest.at("schemaVersion") == 1 && manifest.at("kind") == "tracking-v3-go-freeze",
                "Unsupported GO package format");
        const auto& files = manifest.at("files");
        std::unordered_set<std::string> checkedFiles;
        const auto checkFile = [&](const std::string& name) {
            const auto path = root / name;
            Require(fs::canonical(path) == path.lexically_normal(), "Invalid package path: " + name);
            const auto& identity = files.at(name);
            Require(Sha256(path) == identity.at("sha256"), "SHA256 mismatch: " + name);
            Require(fs::file_size(path) == identity.at("bytes"), "Size mismatch: " + name);
            checkedFiles.insert(name);
        };
        Require(manifest.at("graph") == kGraph && manifest.at("observations") == kObservations &&
                    manifest.at("config") == kConfig && manifest.at("calibration") == kCalibration &&
                    manifest.at("beforeMesh") == kBefore && manifest.at("anchorMesh") == kAnchor &&
                    manifest.at("anchorFrames") == kAnchorFrames, "Invalid frozen artifact roles");
        for (const auto* file : {kGraph, kObservations, kConfig, kCalibration, kBefore, kAnchor}) checkFile(file);

        auto graph = readFrozenPoseGraph(root / kGraph);
        const auto fusion = ReadFusionObservations(root / kObservations, manifest.at("fusion"));
        SubmittedFrames submitted;
        for (const auto& row : manifest.at("frames")) {
            submitted.emplace_back(row.at("sourceIndex").get<int>(), row.at("frameId").get<int>());
        }
        const auto start = manifest.at("startSourceIndex").get<int>();
        const auto end = manifest.at("endSourceIndex").get<int>();
        Require(manifest.at("submittedFrames") == submitted.size() &&
                    manifest.at("acceptedFrames") == fusion.records.size() &&
                    manifest.at("acceptedSequenceFingerprint") == manifest.at("fusion").at("acceptedSequenceFingerprint") &&
                    FrameMapping(submitted, start, end, manifest.at("step").get<int>(),
                                 fusion.records, graph, false) == manifest.at("frames"),
                "Frozen source/accepted pose mapping mismatch");
        const auto frozenMask = graph.reviewedEdgeIndex;
        std::vector<std::string> policyNames{"automatic"};
        if (manifest.at("reviewedSourceIndices").is_null()) {
            Require(manifest.at("reviewedFrameIds").is_null() && !frozenMask, "Unexpected reviewed edge mask");
        } else {
            const auto sourceIds = manifest.at("reviewedSourceIndices").get<std::array<int, 2>>();
            const auto reviewedIds = manifest.at("reviewedFrameIds").get<std::array<int, 2>>();
            Require(sourceIds[0] >= start && sourceIds[1] <= end && sourceIds[0] < sourceIds[1] &&
                        submitted.at(sourceIds[0] - start).second == reviewedIds[0] &&
                        submitted.at(sourceIds[1] - start).second == reviewedIds[1], "Reviewed ID mapping mismatch");
            selectFrozenReviewedEdge(graph, reviewedIds[0], reviewedIds[1]);
            Require(frozenMask == graph.reviewedEdgeIndex, "Reviewed edge mask mismatch");
            policyNames.emplace_back("reviewed");
        }
        Require(manifest.at("policies").size() == policyNames.size(), "Unexpected frozen policies");

        json policies = json::object();
        for (const auto& policy : policyNames) {
            auto solution = solveFrozenPoseGraph(graph, policy == "reviewed");
            const auto& saved = manifest.at("policies").at(policy);
            const auto poses = PoseFile(policy);
            const auto after = AfterFile(policy);
            Require(saved.at("poses") == poses, "Unexpected pose artifact for " + policy);
            checkFile(poses);
            checkFrozenPoseGraphSolution(root / poses, solution);
            auto summary = SolveSummary(solution);
            for (auto item = summary.begin(); item != summary.end(); ++item) {
                Require(saved.at(item.key()) == item.value(), "Summary mismatch for " + policy + ": " + item.key());
            }
            if (MeshAllowed(solution)) {
                Require(saved.at("afterMesh") == after, "Missing approved after mesh for " + policy);
                checkFile(after);
            } else {
                Require(saved.at("afterMesh").is_null() && !fs::exists(root / after),
                        "Rejected policy has an after mesh: " + policy);
            }
            summary["reproduced"] = true;
            policies[policy] = std::move(summary);
        }
        Require(checkedFiles.size() == files.size(), "Unexpected package file entry");
        const auto replayMesh = [&](const char* file, std::size_t count, const char* stats) {
            auto mesh = BuildFusionMesh(fusion.records, fusion.options, count);
            Require(MeshStats(mesh) == manifest.at(stats), "Re-fused mesh count mismatch: " + std::string(file));
            return CheckFusionMeshPly(root / file, mesh);
        };
        const auto aa = replayMesh(kBefore, fusion.records.size(), "beforeMeshCounts");
        const auto anchor = replayMesh(kAnchor, kAnchorFrames, "anchorMeshCounts");
        const bool passed = aa.at("passed").get<bool>() && anchor.at("passed").get<bool>();
        std::cout << json{{"passed", passed}, {"manifestSha256", Sha256(manifestPath)},
                          {"submittedFrames", submitted.size()}, {"acceptedFrames", fusion.records.size()},
                          {"policies", std::move(policies)}, {"originalRtAA", aa}, {"anchorAA", anchor}}.dump(2)
                  << '\n';
        return passed ? 0 : 7;
    } catch (const std::exception& error) {
        std::cerr << "GO frozen check failed: " << error.what() << '\n';
        return 7;
    }
}

namespace {

bool IsId(const std::string& value)
{
    return !value.empty() && value.size() <= 80 &&
        value.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789-_") == std::string::npos;
}

bool Within(const fs::path& directory, const fs::path& target)
{
    const auto pair = std::mismatch(directory.begin(), directory.end(), target.begin(), target.end());
    return pair.first == directory.end();
}

Eigen::Matrix4d ReadCandidatePose(const json& row)
{
    const auto& field = row.at("globalPose");
    Require(field.is_array() && field.size() == 16, "Expected flat row-major candidate pose");
    const auto array = field.get<std::array<double, 16>>();
    return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(array.data());
}

fs::path CandidateJson(const fs::path& directory, const json& field)
{
    const fs::path name = field.get<std::string>();
    Require(!name.empty() && name == name.filename() && name.extension() == ".json",
            "Expected a candidate artifact file name");
    const auto path = directory / name;
    Require(fs::canonical(path) == path, "Invalid candidate artifact path");
    return path;
}

bool IsRigid(const Eigen::Matrix4d& pose)
{
    const auto r = pose.topLeftCorner<3, 3>();
    return pose.allFinite() &&
        (pose.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).cwiseAbs().maxCoeff() < 1.e-5 &&
        (r.transpose() * r - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() < 2.e-3 &&
        std::abs(r.determinant() - 1.) < 2.e-3;
}

struct CandidateGraph {
    std::size_t sequential = 0;
    std::size_t loops = 0;
    bool anchored = false;
};

CandidateGraph ValidateFactorMask(const json& entry, const json& graph,
                                 const FrozenPoseGraph& typedGraph)
{
    const auto policy = entry.at("policy").get<std::string>();
    Require(policy == "reviewed" || policy == "automatic", "Unknown frozen graph policy");
    const auto selection = entry.value("factorSelection", std::string("frozen"));
    Require(selection == "frozen" || selection == "subset", "Unknown graph factor selection");
    const auto baseIds = graph.at("policies").at(policy).get<std::vector<std::string>>();
    const auto inputIds = entry.at("factorIds").get<std::vector<std::string>>();
    const std::unordered_set<std::string> expected(baseIds.begin(), baseIds.end());
    const std::unordered_set<std::string> actual(inputIds.begin(), inputIds.end());
    Require(actual.size() == inputIds.size() && (selection == "subset" || actual == expected),
            "Candidate does not use the declared frozen factor mask");
    for (const auto& id : actual) {
        Require(expected.count(id) != 0U, "Candidate contains an out-of-policy factor: " + id);
    }
    std::unordered_map<int, std::vector<int>> adjacency;
    CandidateGraph result;
    for (const auto& edge : graph.at("edges")) {
        const auto id = edge.at("id").get<std::string>();
        const auto isSequential = edge.at("kind") == "Sequential";
        if (!actual.count(id)) {
            Require(!isSequential || !expected.count(id), "Candidate removed a sequential factor");
            continue;
        }
        if (isSequential) ++result.sequential;
        else ++result.loops;
        const auto from = edge.at("from").at("frameId").get<int>();
        const auto to = edge.at("to").at("frameId").get<int>();
        adjacency[from].push_back(to);
        adjacency[to].push_back(from);
    }
    const auto anchorId = typedGraph.nodes.front().pose.node.frameId;
    std::vector<int> todo{anchorId};
    std::unordered_set<int> visited{anchorId};
    for (std::size_t i = 0; i < todo.size(); ++i) {
        for (const auto peer : adjacency[todo[i]]) {
            if (visited.emplace(peer).second) todo.push_back(peer);
        }
    }
    result.anchored = visited.size() == typedGraph.nodes.size();
    return result;
}

std::string GateCandidate(const json& solution, const FrozenPoseGraph& graph,
                          OptimizedPoseOverlay& overlay, double& maxMm, double& maxRad)
{
    const auto& rows = solution.at("poses");
    if (!rows.is_array() || rows.size() != graph.nodes.size()) return "IncompletePoseTable";
    overlay.ready = true;
    for (std::size_t i = 0; i < graph.nodes.size(); ++i) {
        const auto& row = rows.at(i);
        auto patch = graph.nodes[i].pose;
        if (row.at("frameId") != patch.node.frameId || row.at("commitOrdinal") != patch.node.commitOrdinal) {
            return "PoseIdentityMismatch";
        }
        const auto pose = ReadCandidatePose(row);
        const Eigen::Matrix4d initial = patch.trackingPose.cast<double>();
        if (!patch.poseValid || !IsRigid(initial) || !IsRigid(pose)) return "InvalidRigidPose";
        if (i == 0 && (pose - initial).cwiseAbs().maxCoeff() > 1.e-6) return "AnchorPoseChanged";
        const auto mm = (pose.col(3).head<3>() - initial.col(3).head<3>()).norm();
        const Eigen::Matrix3d delta = initial.topLeftCorner<3, 3>().transpose() * pose.topLeftCorner<3, 3>();
        const auto rad = Eigen::AngleAxisd(delta).angle();
        maxMm = std::max(maxMm, mm);
        maxRad = std::max(maxRad, rad);
        patch.globalPose = i == 0 ? patch.trackingPose : pose.cast<float>().eval();
        overlay.poses.push_back(std::move(patch));
    }
    return maxMm > kPoseGraphRefusionMaxDeltaMm || maxRad > kPoseGraphRefusionMaxRotationDeltaRad
        ? "ExcessivePoseDelta" : "Ready";
}

std::size_t VerifyLocalSupports(const json& evidence, const std::string& manifestSha,
                                const OptimizedPoseOverlay& overlay)
{
    Require(evidence.at("frozenManifestSha256") == manifestSha && evidence.at("support").is_array(),
            "Local evidence does not describe the same frozen observations");
    std::unordered_set<int> allIds;
    std::unordered_set<int> changed;
    for (const auto& patch : overlay.poses) {
        allIds.insert(patch.node.frameId);
        if ((patch.trackingPose - patch.globalPose).cwiseAbs().maxCoeff() > 1.e-6f) {
            changed.insert(patch.node.frameId);
        }
    }
    std::unordered_set<int> supported;
    for (const auto& row : evidence.at("support")) {
        if (!row.at("passed").get<bool>()) continue;
        const auto id = row.at("frameId").get<int>();
        Require(changed.count(id) && supported.emplace(id).second,
                "Local evidence lists unsupported or duplicate correction");
        std::unordered_set<int> references;
        for (const auto* key : {"trainingFrameIds", "holdoutFrameIds"}) {
            const auto list = row.at(key).get<std::vector<int>>();
            Require(!list.empty(), "Local correction needs train and holdout observations");
            for (const auto peer : list) {
                Require(allIds.count(peer) && !changed.count(peer) && references.emplace(peer).second,
                        "Local correction reference observations are not disjoint and fixed");
            }
        }
    }
    Require(supported == changed, "A local pose changed without a held-out support record");
    return changed.size();
}

} // namespace

int RefuseFrozen(const fs::path& manifestPath, const fs::path& solutionsIndex,
                 const fs::path& output, ExportMesh exportMesh)
{
    try {
        const auto root = fs::canonical(manifestPath).parent_path();
        const auto manifestSha = Sha256(manifestPath);
        const auto manifest = ReadJson(manifestPath);
        Require(manifest.at("schemaVersion") == 1 && manifest.at("kind") == "tracking-v3-go-freeze" &&
                    manifest.at("graph") == kGraph && manifest.at("observations") == kObservations &&
                    manifest.at("beforeMesh") == kBefore && manifest.at("anchorMesh") == kAnchor &&
                    manifest.at("anchorFrames") == kAnchorFrames, "Invalid frozen package for refusion");
        for (const auto* name : {kGraph, kObservations, kBefore, kAnchor}) {
            Require(Sha256(root / name) == manifest.at("files").at(name).at("sha256"),
                    "SHA256 mismatch: " + std::string(name));
        }
        const auto indexPath = fs::canonical(solutionsIndex);
        const auto index = ReadJson(indexPath);
        Require(index.at("schemaVersion") == 1 && index.at("frozenManifestSha256") == manifestSha &&
                    index.at("solutions").is_array() && !index.at("solutions").empty(),
                "Solution index does not target this frozen manifest");
        const auto outputPath = fs::weakly_canonical(fs::absolute(output));
        Require(!Within(root, outputPath) && !fs::exists(outputPath), "Use a new output directory outside frozen");
        auto graph = readFrozenPoseGraph(root / kGraph);
        const auto rawGraph = ReadJson(root / kGraph);
        const auto fusion = ReadFusionObservations(root / kObservations, manifest.at("fusion"));
        SubmittedFrames submitted;
        for (const auto& row : manifest.at("frames")) {
            submitted.emplace_back(row.at("sourceIndex").get<int>(), row.at("frameId").get<int>());
        }
        Require(FrameMapping(submitted, manifest.at("startSourceIndex").get<int>(),
                             manifest.at("endSourceIndex").get<int>(), manifest.at("step").get<int>(),
                             fusion.records, graph, false) == manifest.at("frames"), "Original RT mapping mismatch");

        std::unordered_set<std::string> usedIds;
        for (const auto& entry : index.at("solutions")) {
            const auto id = entry.at("id").get<std::string>();
            Require(IsId(id) && usedIds.insert(id).second, "Invalid or duplicate solution ID");
        }
        Require(fs::create_directory(outputPath), "Cannot create refusion output directory");
        auto reports = json::array();
        for (const auto& entry : index.at("solutions")) {
            const auto id = entry.at("id").get<std::string>();
            const auto directory = outputPath / id;
            Require(fs::create_directory(directory), "Cannot create candidate directory: " + id);
            auto report = json{{"schemaVersion", 1}, {"id", id}, {"backend", entry.at("backend")},
                               {"edgePolicy", entry.at("policy")}, {"frozenManifestSha256", manifestSha},
                               {"nodes", graph.nodes.size()}, {"status", "blocked"}};
            try {
                constexpr const char* before = "TrackingV3GoPairBefore.ply";
                constexpr const char* after = "TrackingV3GoPairAfter.ply";
                constexpr const char* anchor = "TrackingV3GoPairAnchor.ply";
                const auto local = entry.at("policy") == "local-refit";
                const auto submapLoop = entry.at("policy") == "submap-revisit";
                auto gate = std::string("Ready");
                if (local) {
                    report["factorSelection"] = "independently measured local pose corrections";
                } else if (submapLoop) {
                    const auto loopFactors = entry.at("admittedLoopFactorCount").get<std::size_t>();
                    report["factorSelection"] = "verified departed-and-returned submap loop closure factors";
                    report["revisitReportSha256"] = entry.at("revisitReportSha256").get<std::string>();
                    report["loopEdges"] = loopFactors;
                    if (loopFactors == 0) gate = "NoUsableSurfaceRevisitEdges";
                } else {
                    const auto factors = ValidateFactorMask(entry, rawGraph, graph);
                    report["sequentialEdges"] = factors.sequential;
                    report["loopEdges"] = factors.loops;
                    report["factorIds"] = entry.at("factorIds");
                    report["factorSelection"] = entry.value("factorSelection", std::string("frozen"));
                    if (entry.contains("measurementAuditSha256")) {
                        report["measurementAuditSha256"] = entry.at("measurementAuditSha256");
                        report["measurementOverrides"] = entry.at("measurementOverrides");
                    }
                    if (!factors.anchored) gate = "DisconnectedGraph";
                    else if (factors.loops == 0) gate = "NoUsableSurfaceRevisitEdges";
                }
                if (gate == "Ready" && entry.value("status", std::string("solved")) == "rejected") {
                    gate = "SolverRejected";
                    report["solverReason"] = entry.at("reason");
                }
                OptimizedPoseOverlay overlay;
                if (gate == "Ready") {
                    const auto path = CandidateJson(indexPath.parent_path(), entry.at("poses"));
                    const auto solution = ReadJson(path);
                    double maxMm = 0, maxRad = 0;
                    gate = GateCandidate(solution, graph, overlay, maxMm, maxRad);
                    report["poseFileSha256"] = Sha256(path);
                    report["maxDeltaMm"] = maxMm;
                    report["maxDeltaRad"] = maxRad;
                    if (gate == "Ready" && local) {
                        const auto supportPath = CandidateJson(indexPath.parent_path(), entry.at("supportFile"));
                        const auto supportSha = Sha256(supportPath);
                        Require(supportSha == entry.at("supportSha256"), "Local evidence SHA256 mismatch");
                        const auto count = VerifyLocalSupports(ReadJson(supportPath), manifestSha, overlay);
                        report["supportSha256"] = supportSha;
                        report["supportedLocalCorrections"] = count;
                        if (count == 0) gate = "NoSupportedLocalCorrections";
                    }
                }
                report["refusionGate"] = gate;
                report["reason"] = gate;
                if (gate == "Ready") {
                    auto mesh = BuildFusionMesh(fusion.records, fusion.options, fusion.records.size(), &overlay);
                    fs::copy_file(root / kBefore, directory / before);
                    fs::copy_file(root / kAnchor, directory / anchor);
                    const auto sameBefore = Sha256(directory / before) == manifest.at("files").at(kBefore).at("sha256");
                    const auto sameAnchor = Sha256(directory / anchor) == manifest.at("files").at(kAnchor).at("sha256");
                    Require(sameBefore && sameAnchor, "Copied common mesh SHA256 differs");
                    report["afterMeshCounts"] = SaveMesh(directory / after, std::move(mesh), exportMesh);
                    report["files"] = {{before, FileIdentity(directory / before)}, {anchor, FileIdentity(directory / anchor)},
                                       {after, FileIdentity(directory / after)}};
                    report["frames"] = json::array();
                    for (const auto& record : fusion.records) {
                        report["frames"].push_back({{"ordinal", record.commitOrdinal}, {"frameId", record.frameId}});
                    }
                    report["before"] = before;
                    report["after"] = after;
                    report["anchor"] = anchor;
                    report["anchorFrames"] = kAnchorFrames;
                    report["integratedFramesPerMesh"] = fusion.records.size();
                    report["committedFrames"] = fusion.records.size();
                    report["loadedFrames"] = submitted.size();
                    report["requestedFrames"] = submitted.size();
                    report["acceptedSequenceFingerprint"] = manifest.at("acceptedSequenceFingerprint");
                    report["status"] = "ready";
                    report["reason"] = "Complete";
                }
            } catch (const std::exception& error) {
                report["refusionGate"] = "InvalidCandidateOrRefusionFailed";
                report["reason"] = error.what();
            }
            const auto path = directory / "TrackingV3GoPair.json";
            WriteJson(path, report);
            reports.push_back({{"id", id}, {"manifest", id + "/TrackingV3GoPair.json"},
                               {"status", report.at("status")}, {"refusionGate", report.at("refusionGate")},
                               {"reason", report.at("reason")}});
        }
        WriteJson(outputPath / "index.json", {{"schemaVersion", 1}, {"frozenManifestSha256", manifestSha},
                  {"solutionsIndexSha256", Sha256(indexPath)}, {"results", std::move(reports)}});
        std::cout << "Frozen refusion results: " << outputPath / "index.json" << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "GO refusion failed: " << error.what() << '\n';
        return 7;
    }
}

} // namespace tracking_v3_go
