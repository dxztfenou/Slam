#pragma once

#include "TrackingV3/Map/SurfacePointSetMap.h"

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <unordered_map>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct PointCloudSurfaceMapSnapshot {
    std::vector<Eigen::Vector3f> vertices{};
    std::vector<Eigen::Vector3f> colors{};
    std::vector<Eigen::Vector3f> normals{};
    int integratedFrameCount = 0;
};

struct PointCloudNearestResult {
    bool found = false;
    Eigen::Vector3f point = Eigen::Vector3f::Zero();
    double squaredDistance = std::numeric_limits<double>::max();
    std::size_t pointIndex = 0;
    std::size_t visitedVoxelCount = 0;
    std::size_t candidateCount = 0;
};

struct PointCloudSurfaceMapIndexStats {
    double voxelSizeMm = 1.0;
    std::size_t indexedPointCount = 0;
    std::size_t voxelCount = 0;
    bool dirty = false;
    std::size_t nearestQueryCount = 0;
    std::size_t nearestHitCount = 0;
    std::size_t nearestCandidateCount = 0;

    double averageCandidatesPerQuery() const noexcept
    {
        return nearestQueryCount == 0U
            ? 0.0
            : static_cast<double>(nearestCandidateCount) /
                  static_cast<double>(nearestQueryCount);
    }
};

class PointCloudSurfaceMap final : public SurfacePointSetMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;

    TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest& request) override;
    TrackingResult<SurfaceMapReferenceResult> buildReference(const SurfaceMapReferenceRequest& request) override;

    std::size_t vertexCount() const noexcept;
    int integratedFrameCount() const noexcept;
    const std::vector<Eigen::Vector3f>& vertices() const noexcept;
    const std::vector<Eigen::Vector3f>& normals() const noexcept;
    PointCloudNearestResult findNearest(const Eigen::Vector3f& point,
                                        double maxDistanceMm) const;
    TrackingResult<SurfaceCorrespondence> queryCorrespondence(
        const SurfaceCorrespondenceQuery& query) const override;
    PointCloudSurfaceMapIndexStats spatialIndexStats(
        bool rebuildIfDirty = true) const;
    void setSpatialIndexVoxelSizeMm(double voxelSizeMm) noexcept;
    void setSpatialIndexMaxPointCount(std::size_t maxPointCount) noexcept;
    void setSpatialIndexMaxPointsPerVoxel(std::size_t maxPointsPerVoxel) noexcept;
    void setRetentionLimits(std::size_t maxFrameCount,
                            std::size_t maxPointCount) noexcept;
    SurfacePointSetSnapshot pointSetSnapshot(std::size_t maxPointCount) const override;
    PointCloudSurfaceMapSnapshot snapshot() const;
    void replaceWithSnapshot(PointCloudSurfaceMapSnapshot snapshot);
    void clear() noexcept;

private:
    struct VoxelKey {
        int x = 0;
        int y = 0;
        int z = 0;

        bool operator==(const VoxelKey& other) const noexcept
        {
            return x == other.x && y == other.y && z == other.z;
        }
    };

    struct VoxelKeyHash {
        std::size_t operator()(const VoxelKey& key) const noexcept;
    };

    struct RetainedFrameSpan {
        int frameId = -1;
        std::size_t pointCount = 0;
    };

    VoxelKey voxelKeyFor(const Eigen::Vector3f& point) const noexcept;
    void markSpatialIndexDirty() noexcept;
    void trimRetainedFrames();
    void ensureSpatialIndex() const;
    bool hasNeighborWithin(const Eigen::Vector3f& point,
                           double maxDistanceMm) const;

    std::vector<Eigen::Vector3f> vertices_;
    std::vector<Eigen::Vector3f> colors_;
    std::vector<Eigen::Vector3f> normals_;
    // 按需缓存的无源法向目标局部平面法向，不污染 normals_ 与 snapshot()
    mutable std::vector<Eigen::Vector3f> derivedTargetNormals_;
    std::deque<RetainedFrameSpan> retainedFrameSpans_;
    int integratedFrameCount_ = 0;
    std::size_t maxRetainedFrameCount_ = 0;
    std::size_t maxRetainedPointCount_ = 0;
    double spatialIndexVoxelSizeMm_ = 1.0;
    std::size_t spatialIndexMaxPointCount_ = 60000;
    std::size_t spatialIndexMaxPointsPerVoxel_ = 0;
    mutable bool spatialIndexDirty_ = true;
    mutable std::size_t spatialIndexSourcePointCount_ = 0;
    mutable std::size_t spatialIndexPointCount_ = 0;
    mutable std::unordered_map<VoxelKey, std::vector<std::size_t>, VoxelKeyHash> spatialIndex_;
    mutable std::size_t nearestQueryCount_ = 0;
    mutable std::size_t nearestHitCount_ = 0;
    mutable std::size_t nearestCandidateCount_ = 0;
};

} // namespace aidite::slam::tracking_v3
