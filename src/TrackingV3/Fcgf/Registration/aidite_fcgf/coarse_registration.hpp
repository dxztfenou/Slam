#pragma once

#include "aidite_fcgf/api.h"

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace aidite::fcgf {

/* Internal stages consume configuration already validated by the C API. */
struct DescriptorSet {
  /* Maps each raw point to its row in the engine's FP16 descriptor output. */
  const std::int32_t* rawToVoxel{};
  std::int64_t rawPointCount{};
  /* Optional sampled raw-point indices; null means use every raw point. */
  const std::int64_t* selectedRawIndices{};
  std::int64_t count{};
  /* Optional borrowed device map; skips uploading the host map for matching. */
  const std::int32_t* deviceRawToVoxel{};
};

struct FeatureMatch {
  std::int64_t firstIndex{};
  std::int64_t secondIndex{};
  float similarity{};
};

struct FgrResult {
  Eigen::Matrix4f sourceToTarget{Eigen::Matrix4f::Identity()};
  std::int64_t inlierCount{};
  float inlierResidual{std::numeric_limits<float>::infinity()};
};

bool estimateTransformFgr(const float* firstXyz,
                          std::int64_t firstPointCount,
                          const float* secondXyz,
                          std::int64_t secondPointCount,
                          const std::vector<FeatureMatch>& matches,
                          const AiditeFcgfConfig& options,
                          FgrResult* result,
                          std::string* error);

}  // namespace aidite::fcgf
