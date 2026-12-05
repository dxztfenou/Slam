#pragma once

#include "aidite_fcgf/coarse_registration.hpp"

#include <cuda_runtime_api.h>

#include <memory>
#include <string>
#include <vector>

namespace aidite::fcgf {

/*
 * GPU implementation of mutual-nearest-neighbour matching. TensorRT's FP16
 * L2-normalized descriptors stay on the device; only point-to-voxel maps and
 * final match indices cross the host/device boundary.
 */
class GpuFeatureMatcher final {
 public:
  GpuFeatureMatcher();
  GpuFeatureMatcher(const GpuFeatureMatcher&) = delete;
  GpuFeatureMatcher& operator=(const GpuFeatureMatcher&) = delete;
  ~GpuFeatureMatcher();

  bool match(const void* voxelDescriptorsFp16, int descriptorChannels,
             const DescriptorSet& current, const DescriptorSet& reference,
             const AiditeFcgfConfig& options, cudaStream_t stream,
             std::vector<FeatureMatch>* matches, std::string* error);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

/* GPU VLAD 聚合器。码本只上传一次，逐帧聚合直接读取缓存中的 FP16 描述子。 */
class GpuVladAggregator final {
 public:
  GpuVladAggregator();
  GpuVladAggregator(const GpuVladAggregator&) = delete;
  GpuVladAggregator& operator=(const GpuVladAggregator&) = delete;
  ~GpuVladAggregator();

  bool initialize(const std::vector<float>& centers, int clusterCount,
                  int descriptorChannels, std::string* error);
  int dimension() const noexcept;
  bool aggregate(const void* descriptorsFp16, std::int64_t descriptorCount,
                 cudaStream_t stream, std::vector<float>* descriptor,
                 std::string* error);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace aidite::fcgf
