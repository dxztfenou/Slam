#pragma once

#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Optimization/FrozenPoseGraph.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "SlamInterface.h"

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace tracking_v3_go {

struct FreezeSource {
    std::filesystem::path caseDirectory;
    std::filesystem::path calibration;
    std::filesystem::path config;
    std::filesystem::path executable;
    int start = 0;
    int end = 0;
    int step = 1;
    std::optional<std::array<int, 2>> reviewedSources;
};

// Ordered pairs of (source index, Tracking V3 frame ID) for every submitted frame.
using SubmittedFrames = std::vector<std::pair<int, int>>;
using ExportMesh = bool (*)(const mastercontrol::MeshData&, std::string);

std::string HashFrozenInput(const std::filesystem::path& path);

void Freeze(
    const FreezeSource& source, const SubmittedFrames& submitted,
    const aidite::slam::tracking_v3::AcceptedFrameStore& store,
    const aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions& options,
    aidite::slam::tracking_v3::FrozenPoseGraph& graph,
    const aidite::slam::tracking_v3::OptimizationScheduler& scheduler,
    const aidite::slam::tracking_v3::FrozenPoseGraphSolution& automatic,
    ExportMesh exportMesh);

int CheckFrozen(const std::filesystem::path& manifest);
int RefuseFrozen(const std::filesystem::path& manifest,
                 const std::filesystem::path& solutionsIndex,
                 const std::filesystem::path& output,
                 ExportMesh exportMesh);

} // namespace tracking_v3_go
