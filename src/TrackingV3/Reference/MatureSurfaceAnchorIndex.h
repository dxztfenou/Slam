#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

struct AnchorSurfaceSamples {
    std::vector<float> xyz;
    std::vector<float> normals;
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    Eigen::Vector3f normal = Eigen::Vector3f::Zero();
    int size() const noexcept { return static_cast<int>(xyz.size() / 3); }
};

AnchorSurfaceSamples sampleAnchorSurface(const SurfaceFrame& frame);

struct MatureSurfaceAnchor {
    int frameId = -1;
    uint64_t commitOrdinal = 0;
    Eigen::Matrix4f localPose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    AnchorSurfaceSamples surface;
};

class MatureSurfaceAnchorIndex {
public:
    using Matches = std::vector<const MatureSurfaceAnchor*>;
    using PoseTable = std::vector<std::pair<uint64_t, Eigen::Matrix4f>>;
    void insert(int frameId, uint64_t ordinal, const Eigen::Matrix4f& pose,
                AnchorSurfaceSamples samples);
    Matches query(int frameId, const Eigen::Matrix4f& seed,
                  const AnchorSurfaceSamples& surface) const;
    void updatePoses(uint64_t version, const Eigen::Matrix4f& worldToTracking,
                     const PoseTable& published);
    std::size_t size() const noexcept { return anchors_.size(); }

private:
    std::deque<MatureSurfaceAnchor> anchors_;
    uint64_t poseVersion_ = 0;
};

struct MatureSurfaceQuery {
    const AnchorSurfaceSamples& source;
    const MatureSurfaceAnchorIndex::Matches& targets;
    const Eigen::Matrix4f& seed;
};

} // namespace aidite::slam::tracking_v3
