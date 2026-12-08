#include "TrackingV3/Prior/KinematicTrajectoryFilter.h"
#include "TrackingV3/Runtime/OnlineLoopPoseOverlay.h"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr double kRad = 0.017453292519943295;

Eigen::Vector3d transform(const Eigen::Matrix4f& pose, const Eigen::Vector3f& center)
{
    return pose.topLeftCorner<3, 3>().cast<double>() * center.cast<double>() +
           pose.topRightCorner<3, 1>().cast<double>();
}

WorkCenterMotion difference(const Eigen::Matrix4f& from, const Eigen::Matrix4f& to,
                            const Eigen::Vector3f& center)
{
    WorkCenterMotion delta;
    delta.head<3>() = transform(to, center) - transform(from, center);
    const Eigen::Matrix3d change = to.topLeftCorner<3, 3>().cast<double>() *
                                   from.topLeftCorner<3, 3>().transpose().cast<double>();
    const Eigen::AngleAxisd rotation(Eigen::Quaterniond(change).normalized());
    delta.tail<3>() = rotation.angle() * rotation.axis();
    return delta;
}

WorkCenterCovariance diagonalNoise(double mm, double rad)
{
    WorkCenterCovariance noise = WorkCenterCovariance::Zero();
    noise.diagonal().head<3>().setConstant(mm * mm);
    noise.diagonal().tail<3>().setConstant(rad * rad);
    return noise;
}

WorkCenterCovariance centerTransport(const Eigen::Matrix4f& pose,
                                     const Eigen::Vector3f& displacement)
{
    const Eigen::Vector3d d = pose.topLeftCorner<3, 3>().cast<double>() * displacement.cast<double>();
    WorkCenterCovariance t = WorkCenterCovariance::Identity();
    t.topRightCorner<3, 3>() << 0., d.z(), -d.y(), -d.z(), 0., d.x(), d.y(), -d.x(), 0.;
    return t;
}

} // namespace

bool KinematicPrediction::withinMotionEnvelope(const Eigen::Matrix4f& candidate) const
{
    if (!candidate.allFinite()) return false;
    if (!continuous()) return true;
    const auto motion = difference(lastPose, candidate, center);
    return motion.head<3>().norm() <= 4.2 * gap && motion.tail<3>().norm() <= 6.5 * kRad * gap;
}

double KinematicPrediction::innovationSquared(const Eigen::Matrix4f& candidate) const
{
    if (!candidate.allFinite()) return std::numeric_limits<double>::infinity();
    if (!continuous()) return 0.;
    const auto delta = difference(pose, candidate, center);
    return delta.dot(innovationCovariance.ldlt().solve(delta));
}

bool KinematicPrediction::needsCompetingSeed(const Eigen::Matrix4f& candidate) const
{
    if (!continuous()) return false;
    if (!withinMotionEnvelope(candidate)) return true;
    const auto delta = difference(pose, candidate, center);
    return delta.head<3>().norm() > 2.25 * std::sqrt(static_cast<double>(gap)) ||
           delta.tail<3>().norm() > 4.5 * kRad * std::sqrt(static_cast<double>(gap)) ||
           innovationSquared(candidate) > 16.8;
}

KinematicPrediction KinematicTrajectoryFilter::predict(int frameId,
                                                       const Eigen::Vector3f& center) const
{
    KinematicPrediction result;
    result.pose = result.lastPose = lastPose_;
    result.center = center;
    result.gap = lastFrameId_ < 0 || frameId <= lastFrameId_ ? 0 : frameId - lastFrameId_;
    result.innovationCovariance = diagonalNoise(3.5, 8. * kRad);
    if (!result.continuous()) return result;
    const double dt = result.gap * std::pow(0.88, result.gap);
    const auto transport = centerTransport(lastPose_, center - center_);
    const WorkCenterMotion move = dt * transport * velocity_;
    const double angle = move.tail<3>().norm();
    Eigen::Quaterniond rotation(lastPose_.topLeftCorner<3, 3>().cast<double>());
    if (angle > 1.0e-12) {
        rotation = Eigen::Quaterniond(Eigen::AngleAxisd(angle, move.tail<3>() / angle)) * rotation;
    }
    const Eigen::Matrix3d r = rotation.normalized().toRotationMatrix();
    result.pose.topLeftCorner<3, 3>() = r.cast<float>();
    result.pose.topRightCorner<3, 1>() =
        (transform(lastPose_, center) + move.head<3>() - r * center.cast<double>()).cast<float>();
    result.innovationCovariance =
        dt * dt * transport * covariance_ * transport.transpose() +
        result.gap * diagonalNoise(0.65, 1.4 * kRad);
    return result;
}

void KinematicTrajectoryFilter::observe(int frameId, const Eigen::Matrix4f& pose,
                                        const Eigen::Vector3f& center,
                                        double rms, double overlap)
{
    if (frameId <= lastFrameId_ || !pose.allFinite() || !center.allFinite()) return;
    const int gap = lastFrameId_ < 0 ? 0 : frameId - lastFrameId_;
    if (gap < 1 || gap > 4) {
        velocity_.setZero();
        covariance_ = diagonalNoise(1.5, 3. * kRad);
    } else {
        const auto transport = centerTransport(lastPose_, center - center_);
        const WorkCenterMotion predicted = transport * velocity_;
        const WorkCenterMotion measured = difference(lastPose_, pose, center) / gap;
        const double maneuver = std::clamp((measured - predicted).head<3>().norm(), 0., 2.);
        const WorkCenterCovariance predictedCov = transport * covariance_ * transport.transpose() +
            gap * diagonalNoise(0.20 + 0.20 * maneuver, (0.40 + 0.30 * maneuver) * kRad);
        const double uncertainty = std::clamp(rms / std::max(0.35, overlap), 0.08, 0.60);
        const WorkCenterCovariance observation =
            diagonalNoise(0.24 + uncertainty, (0.55 + 2. * uncertainty) * kRad) / gap;
        const WorkCenterCovariance innovation = predictedCov + observation;
        const WorkCenterCovariance gain = innovation.ldlt().solve(predictedCov).transpose();
        velocity_ = predicted + gain * (measured - predicted);
        const WorkCenterCovariance remain = WorkCenterCovariance::Identity() - gain;
        covariance_ = remain * predictedCov * remain.transpose() +
                      gain * observation * gain.transpose();
    }
    lastFrameId_ = frameId;
    lastPose_ = pose;
    center_ = center;
}

void KinematicTrajectoryFilter::applyWorldCorrection(const Eigen::Matrix4f& deltaWorld)
{
    if (lastFrameId_ < 0 || !deltaWorld.allFinite()) return;
    const Eigen::Matrix3d r = Eigen::Quaterniond(deltaWorld.topLeftCorner<3, 3>().cast<double>())
                                  .normalized().toRotationMatrix();
    WorkCenterCovariance rotate = WorkCenterCovariance::Zero();
    rotate.topLeftCorner<3, 3>() = rotate.bottomRightCorner<3, 3>() = r;
    velocity_ = (rotate * velocity_).eval();
    covariance_ = (rotate * covariance_ * rotate.transpose()).eval();
    lastPose_ = (deltaWorld * lastPose_).eval();
    lastPose_.topLeftCorner<3, 3>() =
        Eigen::Quaternionf(lastPose_.topLeftCorner<3, 3>()).normalized().toRotationMatrix();
}

void KinematicTrajectoryFilter::adoptAnchoredPose(int frameId, const Eigen::Matrix4f& pose,
                                                 const KinematicPrediction& prediction)
{
    if (frameId <= lastFrameId_ || !prediction.continuous() || !pose.allFinite()) return;
    applyWorldCorrection(onlineLoopTailCorrection(prediction.pose, pose));
    const auto transport = centerTransport(lastPose_, prediction.center - center_);
    velocity_ = (transport * velocity_).eval();
    covariance_ = (transport * covariance_ * transport.transpose()).eval();
    lastFrameId_ = frameId;
    lastPose_ = pose;
    center_ = prediction.center;
}

void KinematicTrajectoryFilter::reset() noexcept
{
    *this = KinematicTrajectoryFilter{};
}

} // namespace aidite::slam::tracking_v3
