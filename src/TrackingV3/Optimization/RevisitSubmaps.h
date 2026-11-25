#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct RevisitFrame {
    int sourceId = -1;
    std::uint64_t commitOrdinal = 0;
    Eigen::Matrix4f worldFromFrame = Eigen::Matrix4f::Identity();
    std::vector<Eigen::Vector3f> points;
};

struct RevisitSubmapMember {
    int sourceId = -1;
    std::uint64_t commitOrdinal = 0;
    Eigen::Matrix4f submapFromFrame = Eigen::Matrix4f::Identity();
    bool holdout = false;
};

struct RevisitSubmap {
    int id = -1;
    Eigen::Matrix4f worldFromSubmap = Eigen::Matrix4f::Identity();
    std::vector<RevisitSubmapMember> members;
    std::vector<Eigen::Vector3f> fitPoints;
    std::vector<Eigen::Vector3f> holdoutPoints;
    // Independent fit observations in the same anchor coordinates. Kept
    // separate so a local target plane cannot straddle two historical layers.
    std::vector<std::vector<Eigen::Vector3f>> fitObservations;
};

// Uses the same deterministic centroid sampling as the sealed windows, in
// the observation's camera coordinates.
std::vector<Eigen::Vector3f> sampleRevisitObservation(
    const std::vector<Eigen::Vector3f>& points, double voxelMm);

// Offline snapshot from a single sequence of accepted observations. The first
// frame fixes each anchor; alternating whole frames supply fit/holdout points.
// Split at source gaps. Windows of fewer than four frames retain their
// membership and poses but are not eligible for independent verification.
// Optional explicit starts partition the entire accepted sequence. The first
// start must be its first source and every explicit window must have 4 to
// framesPerSubmap consecutive sources. A real gap may fall between windows.
// Returns deterministic, capped voxel-centroid samples in each anchor's mm
// coordinates. Invalid settings, IDs, poses or geometry throw invalid_argument.
std::vector<RevisitSubmap> sealRevisitSubmaps(const std::vector<RevisitFrame>& frames,
                                            std::size_t framesPerSubmap = 8,
                                            double voxelMm = 0.45,
                                            const std::vector<int>& windowStarts = {});

} // namespace aidite::slam::tracking_v3
