#pragma once
#include <array>
#include <cstdint>
#include <cuda_runtime_api.h>
#include <memory>
#include <vector>
namespace aidite::fcgf
{
struct GpuVoxelizedPair
{
    const void *featuresFp16{}, *indicesInt32{}, *spatialShapeInt32{}, *batchSizeInt32{};
    std::array<const int32_t *, 2> deviceRawToVoxel{};
    std::array<std::vector<int32_t>, 2> rawToVoxel;
    int64_t voxelCount{};
};
// GPU hash deduplication followed by a stable first-occurrence prefix scan.
// Quantization, row numbering, shared origin/shape and FP16 ones match the
// existing CPU voxelizer. Buffers grow only when the sample budget grows.
class GpuVoxelizer
{
  public:
    GpuVoxelizer();
    ~GpuVoxelizer();
    GpuVoxelizer(const GpuVoxelizer &) = delete;
    GpuVoxelizer &operator=(const GpuVoxelizer &) = delete;
    void reserve(int maximumPointsPerCloud, cudaStream_t stream);
    GpuVoxelizedPair build(const float *first, int firstCount, const float *second, int secondCount, float voxelSize,
                           cudaStream_t stream);

  private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace aidite::fcgf
