#pragma once

#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"
#include "json.hpp"

#include <cmath>
#include <stdexcept>

namespace aidite::slam::tracking_v3 {

inline FcgfOptions readFcgfOptions(const nlohmann::json& config, FcgfOptions options = {})
{
    options.modelDirectory = config.value("modelDirectory", options.modelDirectory);
    options.codebookPath = config.value("codebookPath", options.codebookPath);
    options.voxelSizeMm = config.value("voxelSizeMm", options.voxelSizeMm);
    options.geometricInlierDistanceMm = config.value("geometricInlierDistanceMm", options.geometricInlierDistanceMm);
    options.minCorrespondences = config.value("minCorrespondences", options.minCorrespondences);
    const auto capacity = config.value("capacity", static_cast<int>(options.capacity));
    const auto maxCandidates = config.value("maxCandidates", static_cast<int>(options.maxCandidates));
    if (!std::isfinite(options.voxelSizeMm) || options.voxelSizeMm <= 0.0F ||
        !std::isfinite(options.geometricInlierDistanceMm) || options.geometricInlierDistanceMm <= 0.0F ||
        options.minCorrespondences < 3 || capacity < 1 || capacity > 3000 ||
        maxCandidates < 1 || maxCandidates > 10) {
        throw std::invalid_argument("FCGF configuration is out of range");
    }
    options.capacity = static_cast<std::size_t>(capacity);
    options.maxCandidates = static_cast<std::size_t>(maxCandidates);
    return options;
}

} // namespace aidite::slam::tracking_v3
