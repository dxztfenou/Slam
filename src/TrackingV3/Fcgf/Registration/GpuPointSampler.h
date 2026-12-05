#pragma once
#include "aidite_fcgf/device_input.h"
#include <cuda_runtime_api.h>
#include <memory>
#include <vector>

namespace aidite::fcgf
{
// Reuses device gather buffers and a pinned host output. Only the selected XYZ
// returns to CPU FGR/cache storage; voxelization reads devicePoints() directly.
class GpuPointSampler
{
  public:
    GpuPointSampler();
    ~GpuPointSampler();
    GpuPointSampler(const GpuPointSampler &) = delete;
    GpuPointSampler &operator=(const GpuPointSampler &) = delete;
    void reserve(size_t count);
    const float *devicePoints() const;
    void uploadHost(const float *points, int64_t count, cudaStream_t stream);
    void gather(const AiditeFcgfDevicePointCloud &cloud, const std::vector<int64_t> &selected, float *output,
                cudaStream_t stream);

  private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace aidite::fcgf
