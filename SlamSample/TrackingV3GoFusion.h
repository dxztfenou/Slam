#pragma once

#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Optimization/GraphTypes.h"
#include "json.hpp"

#include <filesystem>

namespace tracking_v3_go {

struct FrozenFusion {
  std::vector<aidite::slam::tracking_v3::AcceptedFrameRecord> records;
  aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions options;
};

nlohmann::json WriteFusionObservations(
    const std::filesystem::path &path,
    const std::vector<aidite::slam::tracking_v3::AcceptedFrameRecord> &records,
    const aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions &options);

FrozenFusion ReadFusionObservations(const std::filesystem::path &path,
                                    const nlohmann::json &metadata);

aidite::slam::tracking_v3::SurfaceMapIntegrationRequest MakeRefusionRequest(
    const aidite::slam::tracking_v3::AcceptedFrameRecord &record,
    const Eigen::Matrix4f &pose);

aidite::slam::tracking_v3::SurfaceMapMeshResult BuildFusionMesh(
    const std::vector<aidite::slam::tracking_v3::AcceptedFrameRecord> &records,
    const aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions &options,
    std::size_t count,
    const aidite::slam::tracking_v3::OptimizedPoseOverlay *overlay = nullptr,
    bool deterministic = true);

nlohmann::json CheckFusionMeshPly(
    const std::filesystem::path &path,
    const aidite::slam::tracking_v3::SurfaceMapMeshResult &replayed);

} // namespace tracking_v3_go
