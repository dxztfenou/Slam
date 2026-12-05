#include "GpuPointSampler.h"
#include <cuda_runtime.h>
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
namespace aidite::fcgf
{
namespace
{
void check(cudaError_t status)
{
    if (status != cudaSuccess)
        throw std::runtime_error(std::string("FCGF GPU gather: ") + cudaGetErrorString(status));
}
__global__ void gatherPoints(const float *xyz, const int32_t *valid, const int64_t *selected, int count, float *output)
{
    int row = blockIdx.x * blockDim.x + threadIdx.x;
    if (row >= count)
        return;
    int id = valid[selected ? selected[row] : row];
    for (int c = 0; c < 3; ++c)
        output[3 * row + c] = xyz[3 * id + c];
}
} // namespace
class GpuPointSampler::Impl
{
  public:
    int64_t *indices{};
    float *points{}, *host{};
    size_t capacity{};
    ~Impl()
    {
        cudaFree(indices);
        cudaFree(points);
        cudaFreeHost(host);
    }
};
GpuPointSampler::GpuPointSampler() : impl_(new Impl)
{
}
GpuPointSampler::~GpuPointSampler() = default;
const float *GpuPointSampler::devicePoints() const
{
    return impl_->points;
}
void GpuPointSampler::reserve(size_t count)
{
    auto &p = *impl_;
    if (count <= p.capacity)
        return;
    // Allocate replacements first so a failed growth leaves existing storage usable.
    Impl next;
    check(cudaMalloc(&next.indices, count * sizeof(int64_t)));
    check(cudaMalloc(&next.points, count * 3 * sizeof(float)));
    check(cudaHostAlloc(&next.host, count * 3 * sizeof(float), cudaHostAllocDefault));
    std::swap(next.indices, p.indices);
    std::swap(next.points, p.points);
    std::swap(next.host, p.host);
    p.capacity = count;
}
void GpuPointSampler::uploadHost(const float *points, int64_t count, cudaStream_t stream)
{
    if (!points || count <= 0 || count > std::numeric_limits<int>::max())
        throw std::invalid_argument("Invalid FCGF host point input");
    reserve(size_t(count));
    check(cudaMemcpyAsync(impl_->points, points, size_t(count) * 3 * sizeof(float), cudaMemcpyHostToDevice, stream));
}
void GpuPointSampler::gather(const AiditeFcgfDevicePointCloud &cloud, const std::vector<int64_t> &selected,
                             float *output, cudaStream_t stream)
{
    int64_t count = selected.empty() ? cloud.point_count : int64_t(selected.size());
    if (!output || !cloud.xyz || !cloud.valid_indices || count <= 0 ||
        cloud.point_count > std::numeric_limits<int>::max() || count > cloud.point_count)
        throw std::invalid_argument("Invalid FCGF device point input");
    for (auto id : selected)
        if (id < 0 || id >= cloud.point_count)
            throw std::invalid_argument("Invalid FCGF sample index");
    reserve(size_t(count));
    auto &p = *impl_;
    if (cloud.ready_event)
        check(cudaStreamWaitEvent(stream, static_cast<cudaEvent_t>(cloud.ready_event), 0));
    if (!selected.empty())
        check(cudaMemcpyAsync(p.indices, selected.data(), selected.size() * sizeof(int64_t), cudaMemcpyHostToDevice,
                              stream));
    gatherPoints<<<(int(count) + 127) / 128, 128, 0, stream>>>(
        cloud.xyz, cloud.valid_indices, selected.empty() ? nullptr : p.indices, int(count), p.points);
    check(cudaGetLastError());
    check(cudaMemcpyAsync(p.host, p.points, size_t(count) * 3 * sizeof(float), cudaMemcpyDeviceToHost, stream));
    check(cudaStreamSynchronize(stream));
    std::copy_n(p.host, size_t(count) * 3, output);
}
} // namespace aidite::fcgf
