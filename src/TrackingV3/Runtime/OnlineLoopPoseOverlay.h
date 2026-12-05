#pragma once

#include <Eigen/Core>

#include <cstdint>

namespace aidite::slam::tracking_v3 {

struct OnlineLoopSolveStamp {
    uint64_t sessionEpoch = 0;
    uint64_t revision = 0;
    uint64_t globalVersion = 0;
    uint64_t snapshotCommitOrdinal = 0;
};

inline bool canPublishOnlineLoop(const OnlineLoopSolveStamp& solve,
                                 const OnlineLoopSolveStamp& current) noexcept
{
    return solve.sessionEpoch == current.sessionEpoch &&
        solve.revision == current.revision &&
        solve.globalVersion == current.globalVersion &&
        solve.snapshotCommitOrdinal != 0 &&
        solve.snapshotCommitOrdinal <= current.snapshotCommitOrdinal;
}

inline Eigen::Matrix4f onlineLoopTailCorrection(
    const Eigen::Matrix4f& localCursorPose,
    const Eigen::Matrix4f& publishedCursorPose) noexcept
{
    // Tracking stays in its original coordinates; convert later local poses
    // directly to the newest output coordinates, without accumulating corrections.
    Eigen::Matrix4f localInverse = Eigen::Matrix4f::Identity();
    localInverse.topLeftCorner<3, 3>() = localCursorPose.topLeftCorner<3, 3>().transpose();
    localInverse.topRightCorner<3, 1>() =
        -localInverse.topLeftCorner<3, 3>() * localCursorPose.topRightCorner<3, 1>();
    return publishedCursorPose * localInverse;
}

} // namespace aidite::slam::tracking_v3
