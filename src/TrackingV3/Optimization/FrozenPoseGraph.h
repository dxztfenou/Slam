#pragma once

#include "TrackingV3/Optimization/OptimizationTypes.h"

#include <filesystem>
#include <string>

namespace aidite::slam::tracking_v3 {

class OptimizationScheduler;

inline constexpr double kPoseGraphPriorWeight = 1.0e-4;
inline constexpr double kPoseGraphRefusionMaxDeltaMm = 5.0;
inline constexpr double kPoseGraphRefusionMaxRotationDeltaRad = 0.08726646259971647;
inline constexpr double kPoseGraphRotationCorrectionMaxRad = 0.065;
inline constexpr int kPoseGraphRotationIterations = 4;

struct FrozenPoseGraphNode {
    OptimizedPosePatch pose;
    int sourceIndex = -1;
    uint64_t firstAvailableEventOrdinal = 0;
};

struct FrozenPoseGraphEdge {
    PoseGraphEdgeDiagnostic diagnostic;
    std::optional<Eigen::Matrix4f> measurement;
    std::optional<SurfaceRevisitEdgeFact> revisit;
    bool usedAutomatically = false;
    // The reviewed pair may be measured on the same snapshots even when
    // automatic candidate recall did not produce that particular factor.
    bool reviewedOnly = false;
    double translationWeight = 0.0;
    double rotationWeight = 0.0;
    std::string admissionReason;
    uint64_t firstAvailableEventOrdinal = 0;
};

// Owns only the initial poses and factors. No tracking/fusion frame references.
struct FrozenPoseGraph {
    GraphEpoch epoch;
    uint64_t globalVersion = 0;
    uint64_t batchEndEventOrdinal = 0;
    std::vector<FrozenPoseGraphNode> nodes;
    std::vector<FrozenPoseGraphEdge> edges;
    std::optional<std::size_t> reviewedEdgeIndex;
};

struct FrozenPoseGraphSolution {
    OptimizedPoseOverlay overlay;
    OptimizationResult result;
};

void selectFrozenReviewedEdge(FrozenPoseGraph& graph, int earlierFrameId, int laterFrameId);
void selectFrozenReviewedEdge(FrozenPoseGraph& graph, int earlierFrameId, int laterFrameId,
                              const OptimizationScheduler& scheduler);
FrozenPoseGraphSolution solveFrozenPoseGraph(const FrozenPoseGraph& graph, bool reviewed);

// Matrices are serialized as flat row-major arrays. Read/check throw on mismatch.
void writeFrozenPoseGraph(const std::filesystem::path& path, const FrozenPoseGraph& graph);
FrozenPoseGraph readFrozenPoseGraph(const std::filesystem::path& path);
void writeFrozenPoseGraphSolution(const std::filesystem::path& path, const FrozenPoseGraphSolution& solution);
void checkFrozenPoseGraphSolution(const std::filesystem::path& path, const FrozenPoseGraphSolution& solution);

} // namespace aidite::slam::tracking_v3
