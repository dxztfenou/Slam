#include "RevisitSubmaps.h"

#include <Eigen/LU>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr std::size_t kMinVerificationFrames = 4;
constexpr std::size_t kMaxSamplesPerSplit = 16000;

bool isRigidPose(const Eigen::Matrix4f& pose)
{
    if (!pose.allFinite() ||
        (pose.row(3) - Eigen::RowVector4f{0.0F, 0.0F, 0.0F, 1.0F}).cwiseAbs().maxCoeff() > 1e-5F) {
        return false;
    }
    const Eigen::Matrix3f rotation = pose.block<3, 3>(0, 0);
    return (rotation.transpose() * rotation - Eigen::Matrix3f::Identity()).cwiseAbs().maxCoeff() <= 1e-3F &&
           std::abs(rotation.determinant() - 1.0F) <= 1e-3F;
}

using Voxel = std::array<std::int64_t, 3>;

std::int64_t voxelIndex(double component, double voxelMm)
{
    const double coordinate = std::floor(component / voxelMm);
    constexpr double limit = 0x1p63;
    if (!std::isfinite(coordinate) || coordinate < -limit || coordinate >= limit) {
        throw std::invalid_argument("Revisit point lies outside the voxel index range");
    }
    return static_cast<std::int64_t>(coordinate);
}

struct Centroid {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    std::size_t count = 0;
};

struct VoxelHash {
    std::size_t operator()(const Voxel& voxel) const noexcept
    {
        std::size_t hash = 0;
        for (const auto axis : voxel) {
            hash ^= static_cast<std::size_t>(axis) + 0x9e3779b9U + (hash << 6U) + (hash >> 2U);
        }
        return hash;
    }
};

using Voxels = std::unordered_map<Voxel, Centroid, VoxelHash>;

void accumulate(Voxels& voxels, const std::vector<Eigen::Vector3f>& cameraPoints,
                const Eigen::Matrix4f& submapFromFrame, double voxelMm, Voxels* observation = nullptr)
{
    const Eigen::Matrix3d rotation = submapFromFrame.block<3, 3>(0, 0).cast<double>();
    const Eigen::Vector3d translation = submapFromFrame.block<3, 1>(0, 3).cast<double>();
    for (const auto& cameraPoint : cameraPoints) {
        const Eigen::Vector3d point = rotation * cameraPoint.cast<double>() + translation;
        if (!point.allFinite() || point.cwiseAbs().maxCoeff() > (std::numeric_limits<float>::max)()) {
            throw std::invalid_argument("Revisit observation has invalid local coordinates");
        }
        const auto add = [&](Voxels& points, double resolution) {
            auto& centroid = points[{voxelIndex(point.x(), resolution), voxelIndex(point.y(), resolution),
                                     voxelIndex(point.z(), resolution)}];
            centroid.sum += point;
            ++centroid.count;
        };
        add(voxels, voxelMm);
        if (observation != nullptr) add(*observation, std::min(voxelMm, 0.25));
    }
}

std::vector<Eigen::Vector3f> sampleCentroids(const Voxels& voxels)
{
    // Stride through all positions when capped, rather than truncating one
    // side of the grid. Keep the original voxel order and per-voxel sums.
    std::vector<const Voxels::value_type*> ordered;
    ordered.reserve(voxels.size());
    for (const auto& voxel : voxels) ordered.push_back(&voxel);
    std::sort(ordered.begin(), ordered.end(), [](const auto* a, const auto* b) {
        return a->first < b->first;
    });
    const auto count = (std::min)(voxels.size(), kMaxSamplesPerSplit);
    std::vector<Eigen::Vector3f> points;
    points.reserve(count);
    for (std::size_t sample = 0; sample < count; ++sample) {
        const auto sampleIndex = sample * (voxels.size() / count) + (sample * (voxels.size() % count)) / count;
        const auto& centroid = ordered[sampleIndex]->second;
        points.push_back((centroid.sum / static_cast<double>(centroid.count)).cast<float>());
    }
    return points;
}

Eigen::Matrix4f relativePose(const Eigen::Matrix4f& anchor, const Eigen::Matrix4f& pose)
{
    const Eigen::Matrix3d inverseRotation = anchor.block<3, 3>(0, 0).cast<double>().transpose();
    const Eigen::Vector3d translation = inverseRotation *
        (pose.block<3, 1>(0, 3).cast<double>() - anchor.block<3, 1>(0, 3).cast<double>());
    if (!translation.allFinite() || translation.cwiseAbs().maxCoeff() > (std::numeric_limits<float>::max)()) {
        throw std::invalid_argument("Revisit submap displacement is outside the float range");
    }
    Eigen::Matrix4f relative = Eigen::Matrix4f::Identity();
    relative.block<3, 3>(0, 0) = (inverseRotation * pose.block<3, 3>(0, 0).cast<double>()).cast<float>();
    relative.block<3, 1>(0, 3) = translation.cast<float>();
    return relative;
}

std::vector<std::size_t> explicitWindowBoundaries(const std::vector<RevisitFrame>& frames,
                                                 const std::vector<int>& starts,
                                                 std::size_t framesPerSubmap)
{
    if (starts.empty()) return {};
    if (frames.empty() || starts.front() != frames.front().sourceId) {
        throw std::invalid_argument("Explicit revisit windows must start at the first accepted source");
    }
    std::vector<std::size_t> boundaries;
    boundaries.reserve(starts.size() + 1U);
    std::size_t cursor = 0;
    for (const auto start : starts) {
        while (cursor < frames.size() && frames[cursor].sourceId < start) {
            ++cursor;
        }
        if (cursor == frames.size() || frames[cursor].sourceId != start) {
            throw std::invalid_argument("Explicit revisit window starts must be increasing accepted source IDs");
        }
        boundaries.push_back(cursor++);
    }
    boundaries.push_back(frames.size());
    for (std::size_t i = 1; i < boundaries.size(); ++i) {
        const auto first = boundaries[i - 1U];
        const auto last = boundaries[i];
        const auto count = last - first;
        const auto span = static_cast<std::size_t>(frames[last - 1U].sourceId - frames[first].sourceId);
        if (count < kMinVerificationFrames || count > framesPerSubmap || span != count - 1U) {
            throw std::invalid_argument("Explicit revisit windows must have four to the configured maximum consecutive sources");
        }
    }
    return boundaries;
}

} // namespace

std::vector<Eigen::Vector3f> sampleRevisitObservation(
    const std::vector<Eigen::Vector3f>& points, double voxelMm)
{
    if (!std::isfinite(voxelMm) || voxelMm <= 0.0) {
        throw std::invalid_argument("Revisit observation requires a finite positive voxel size");
    }
    Voxels voxels;
    accumulate(voxels, points, Eigen::Matrix4f::Identity(), voxelMm);
    return sampleCentroids(voxels);
}

std::vector<RevisitSubmap> sealRevisitSubmaps(const std::vector<RevisitFrame>& frames,
                                            std::size_t framesPerSubmap,
                                            double voxelMm,
                                            const std::vector<int>& windowStarts)
{
    if (framesPerSubmap < kMinVerificationFrames || !std::isfinite(voxelMm) || voxelMm <= 0.0) {
        throw std::invalid_argument("Revisit submaps require at least four frames and a finite positive voxel size");
    }
    int lastSourceId = -1;
    std::uint64_t lastOrdinal = 0;
    for (const auto& frame : frames) {
        if (frame.sourceId <= lastSourceId || frame.commitOrdinal <= lastOrdinal || !isRigidPose(frame.worldFromFrame)) {
            throw std::invalid_argument("Revisit observation requires an increasing source ID and commit ordinal and a rigid pose");
        }
        lastSourceId = frame.sourceId;
        lastOrdinal = frame.commitOrdinal;
    }

    const auto boundaries = explicitWindowBoundaries(frames, windowStarts, framesPerSubmap);
    std::vector<RevisitSubmap> submaps;
    for (std::size_t first = 0; first < frames.size();) {
        std::size_t last = first + 1;
        if (boundaries.empty()) {
            while (last < frames.size() && last - first < framesPerSubmap &&
                   frames[last].sourceId - frames[last - 1].sourceId == 1) {
                ++last;
            }
        } else {
            last = boundaries[submaps.size() + 1U];
        }

        RevisitSubmap submap;
        submap.id = static_cast<int>(submaps.size());
        submap.worldFromSubmap = frames[first].worldFromFrame;
        submap.members.reserve(last - first);
        const bool canVerify = last - first >= kMinVerificationFrames;
        Voxels fit, holdout;
        for (std::size_t index = first; index < last; ++index) {
            const auto& frame = frames[index];
            RevisitSubmapMember member;
            member.sourceId = frame.sourceId;
            member.commitOrdinal = frame.commitOrdinal;
            member.submapFromFrame = index == first ? Eigen::Matrix4f::Identity()
                                                   : relativePose(submap.worldFromSubmap, frame.worldFromFrame);
            member.holdout = (index - first) % 2 != 0;
            if (canVerify) {
                if (member.holdout) {
                    accumulate(holdout, frame.points, member.submapFromFrame, voxelMm);
                } else {
                    Voxels observation;
                    accumulate(fit, frame.points, member.submapFromFrame, voxelMm, &observation);
                    submap.fitObservations.push_back(sampleCentroids(observation));
                }
            }
            submap.members.push_back(std::move(member));
        }
        submap.fitPoints = sampleCentroids(fit);
        submap.holdoutPoints = sampleCentroids(holdout);
        submaps.push_back(std::move(submap));
        first = last;
    }
    return submaps;
}

} // namespace aidite::slam::tracking_v3
