#pragma once

#include "PointCloudSceneRenderer.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace slam_viewer {

class OptimizationWaveAnimator final {
public:
    enum class Order { Frame, Topology };
    using SlotMap = std::unordered_map<std::uint64_t, std::size_t>;

    void start(const mastercontrol::OptimizationVisualEvent& event, const SlotMap& slots,
               std::vector<FrameGpuState>& displayed, std::vector<Eigen::Matrix4f>& live,
               bool replay, Order order, bool animate)
    {
        // The view already contains the prior wave's current interpolated states.
        moves_.clear();
        moves_.reserve(event.frameUpdates.size());
        preview_ = replay;
        elapsed_ = 0.0f;
        for (const auto& update : event.frameUpdates) {
            const auto slot = slots.find(update.commitOrdinal);
            if (slot == slots.end()) continue;
            const auto i = slot->second;
            if (!replay) live[i] = update.newPose;
            const float rank = order == Order::Frame ? update.normalizedOrderRank : update.normalizedWaveRank;
            displayed[i].appearance.y() = update.surfaceDeltaMm;
            if (!animate) {
                displayed[i].pose = live[i];
                displayed[i].appearance.x() = 0.0f;
                continue;
            }
            if (replay) displayed[i].pose = update.oldPose;
            moves_.push_back({i, displayed[i].pose, update.newPose, std::clamp(rank,0.0f,1.0f),
                displayed[i].appearance.x()});
        }
    }

    void advance(float seconds, std::vector<FrameGpuState>& displayed,
                 const std::vector<Eigen::Matrix4f>& live)
    {
        if (!active()) return;
        elapsed_ += std::max(seconds, 0.0f);
        for (const auto& move : moves_) {
            auto& frame = displayed[move.slot];
            const float phase = elapsed_ - (0.16f + 0.67f * move.rank);
            const float p = std::clamp(phase / 0.37f, 0.0f, 1.0f);
            const float a = smooth(p);
            if (a > 0.0f) frame.pose = interpolate(move.from, move.to, a);
            const float waveHead = (phase - 0.15f) / 0.13f;
            const float pulse = phase >= 0.0f ? smooth(std::min(phase/0.08f, 1.0f)) *
                std::exp(-0.5f * waveHead * waveHead) : 0.0f;
            frame.appearance.x() = std::max(pulse, move.oldGlow * std::exp(-elapsed_ * 18.0f));
            if (elapsed_ >= duration) {
                frame.pose = preview_ ? interpolate(move.to, live[move.slot],
                    smooth(std::min((elapsed_-duration) / 0.26f, 1.0f))) : move.to;
                frame.appearance.x() = 0.0f;
            }
        }
        if (elapsed_ >= duration + (preview_ ? 0.26f : 0.0f)) moves_.clear();
    }

    bool active() const { return !moves_.empty(); }
    float progress() const { return std::clamp(elapsed_ / duration, 0.0f, 1.0f); }

    static Eigen::Matrix4f interpolate(const Eigen::Matrix4f& from, const Eigen::Matrix4f& to, float a)
    {
        const Eigen::Quaternionf q0(from.topLeftCorner<3,3>()), q1(to.topLeftCorner<3,3>());
        Eigen::Matrix4f out = Eigen::Matrix4f::Identity();
        out.topLeftCorner<3,3>() = q0.normalized().slerp(a, q1.normalized()).toRotationMatrix();
        out.topRightCorner<3,1>() = (1-a) * from.topRightCorner<3,1>() + a * to.topRightCorner<3,1>();
        return out;
    }

private:
    struct Motion {
        std::size_t slot;
        Eigen::Matrix4f from, to;
        float rank, oldGlow;
    };
    static float smooth(float a) { return a*a*(3.0f-2.0f*a); }
    static constexpr float duration = 1.35f;
    std::vector<Motion> moves_;
    float elapsed_ = 0.0f;
    bool preview_ = false;
};

} // namespace slam_viewer
