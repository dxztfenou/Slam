#pragma once

#include "json.hpp"

#include <opencv2/core.hpp>

#include <stdexcept>

namespace slam_replay {

// Tracking V3 constructs its reference backends in Init(), so the replay
// calibration has to be present in that call's configuration.
inline void applyCameraQ(nlohmann::json& config, const cv::Mat& cameraQ)
{
    if (cameraQ.rows != 4 || cameraQ.cols != 4 || cameraQ.channels() != 1) {
        throw std::invalid_argument("Expected a single-channel 4x4 camera Q matrix.");
    }
    cv::Mat q;
    cameraQ.convertTo(q, CV_64F);
    const double focalLength = q.at<double>(2, 3);
    if (!cv::checkRange(q) || focalLength <= 0.0) {
        throw std::invalid_argument("Invalid camera Q matrix.");
    }
    config["common"]["camPar"] = {
        {"fx", focalLength}, {"fy", focalLength},
        {"cx", -q.at<double>(0, 3)}, {"cy", -q.at<double>(1, 3)}};
}

} // namespace slam_replay
