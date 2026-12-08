#pragma once

#include <Eigen/Core>

namespace aidite::slam::tracking_v3 {

using WorkCenterMotion = Eigen::Matrix<double, 6, 1>;
using WorkCenterCovariance = Eigen::Matrix<double, 6, 6>;

struct KinematicPrediction {
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f lastPose = Eigen::Matrix4f::Identity();
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    WorkCenterCovariance innovationCovariance = WorkCenterCovariance::Identity();
    int gap = 0;

    bool continuous() const noexcept { return gap >= 1 && gap <= 4; }
    bool withinMotionEnvelope(const Eigen::Matrix4f& candidate) const;
    bool needsCompetingSeed(const Eigen::Matrix4f& candidate) const;
    double innovationSquared(const Eigen::Matrix4f& candidate) const;
};

// Pose comes from the commit store. Only velocity is filtered; extrapolation is a seed.
class KinematicTrajectoryFilter {
public:
    int lastFrameId() const noexcept { return lastFrameId_; }
    const Eigen::Matrix4f& lastPose() const noexcept { return lastPose_; }
    KinematicPrediction predict(int frameId, const Eigen::Vector3f& center) const;
    void observe(int frameId, const Eigen::Matrix4f& pose, const Eigen::Vector3f& center,
                 double rms, double overlap);
    void adoptAnchoredPose(int frameId, const Eigen::Matrix4f& pose,
                          const KinematicPrediction& prediction);
    void applyWorldCorrection(const Eigen::Matrix4f& deltaWorld);
    void reset() noexcept;

private:
    int lastFrameId_ = -1;
    Eigen::Matrix4f lastPose_ = Eigen::Matrix4f::Identity();
    Eigen::Vector3f center_ = Eigen::Vector3f::Zero();
    WorkCenterMotion velocity_ = WorkCenterMotion::Zero();
    WorkCenterCovariance covariance_ = WorkCenterCovariance::Identity();
};

} // namespace aidite::slam::tracking_v3
