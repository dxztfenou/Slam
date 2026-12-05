#include "GpuVoxelizer.h"
#include <cuda_runtime.h>
#include <cub/device/device_scan.cuh>
#include <algorithm>
#include <climits>
#include <cmath>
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
        throw std::runtime_error(std::string("FCGF GPU voxelization: ") + cudaGetErrorString(status));
}
struct Buffer
{
    void *data{};
    size_t capacity{};
    ~Buffer()
    {
        cudaFree(data);
    }
    void reserve(size_t bytes)
    {
        if (bytes <= capacity)
            return;
        void *next{};
        check(cudaMalloc(&next, bytes));
        cudaFree(data);
        data = next;
        capacity = bytes;
    }
};
struct Metadata
{
    int voxelCount, firstVoxelCount, error, batchSize;
    int minimum[3], maximum[3], shape[3];
};
__global__ void initialize(Metadata *m, int batchSize)
{
    if (threadIdx.x)
        return;
    m->voxelCount = 0;
    m->firstVoxelCount = 0;
    m->error = 0;
    m->batchSize = batchSize;
    for (int c = 0; c < 3; ++c)
    {
        m->minimum[c] = INT_MAX;
        m->maximum[c] = INT_MIN;
        m->shape[c] = 0;
    }
}
__global__ void quantize(const float *first, int firstCount, const float *second, int count, double inverse, int3 *keys,
                         Metadata *m)
{
    int row = blockIdx.x * blockDim.x + threadIdx.x;
    if (row >= count)
        return;
    const float *point = row < firstCount ? first + row * 3 : second + (row - firstCount) * 3;
    int coordinate[3]{};
    for (int c = 0; c < 3; ++c)
    {
        double value = floor(double(point[c]) * inverse);
        if (!isfinite(value) || value < double(INT_MIN) || value > double(INT_MAX))
            atomicExch(&m->error, 1);
        else
            coordinate[c] = int(value);
    }
    keys[row] = make_int3(coordinate[0], coordinate[1], coordinate[2]);
}
__device__ unsigned hashKey(int3 k)
{
    unsigned h = unsigned(k.x) * 0x8da6b343u;
    h ^= unsigned(k.y) * 0xd8163841u;
    h ^= unsigned(k.z) * 0xcb1ab31fu;
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    return h;
}
__global__ void insertKeys(const int3 *keys, int firstCount, int count, int *table, unsigned capacity, int *slots)
{
    int row = blockIdx.x * blockDim.x + threadIdx.x;
    if (row >= count)
        return;
    int3 key = keys[row];
    int batchOffset = row < firstCount ? 0 : int(capacity);
    unsigned slot = hashKey(key) & (capacity - 1);
    for (;;)
    {
        int address = batchOffset + int(slot);
        int previous = atomicCAS(table + address, -1, row);
        if (previous == -1)
        {
            slots[row] = address;
            return;
        }
        int3 other = keys[previous];
        if (key.x == other.x && key.y == other.y && key.z == other.z)
        {
            // Scheduling cannot change the representative or final row order.
            atomicMin(table + address, row);
            slots[row] = address;
            return;
        }
        slot = (slot + 1) & (capacity - 1);
    }
}
__global__ void markFirst(const int *table, const int *slots, int count, int *flags)
{
    int row = blockIdx.x * blockDim.x + threadIdx.x;
    if (row < count)
        flags[row] = (table[slots[row]] == row);
}
__global__ void emit(const int3 *keys, const int *table, const int *slots, const int *flags, const int *prefix,
                     int firstCount, int count, int *mapping, int4 *indices, unsigned short *features, Metadata *m)
{
    int row = blockIdx.x * blockDim.x + threadIdx.x;
    if (row >= count)
        return;
    mapping[row] = prefix[table[slots[row]]];
    if (row == count - 1)
        m->voxelCount = prefix[row] + flags[row];
    if (row == firstCount - 1)
        m->firstVoxelCount = prefix[row] + flags[row];
    if (!flags[row])
        return;
    int3 key = keys[row];
    int voxel = prefix[row];
    indices[voxel] = make_int4(row < firstCount ? 0 : 1, key.x, key.y, key.z);
    features[voxel] = 0x3c00u;
    atomicMin(m->minimum, key.x);
    atomicMin(m->minimum + 1, key.y);
    atomicMin(m->minimum + 2, key.z);
    atomicMax(m->maximum, key.x);
    atomicMax(m->maximum + 1, key.y);
    atomicMax(m->maximum + 2, key.z);
}
__global__ void finalizeShape(Metadata *m)
{
    if (threadIdx.x)
        return;
    long long volume = 1;
    for (int c = 0; c < 3; ++c)
    {
        long long extent = (long long)m->maximum[c] - (long long)m->minimum[c] + 1;
        if (extent <= 0 || extent > INT_MAX || volume > LLONG_MAX / extent)
        {
            m->error = 2;
            return;
        }
        m->shape[c] = int(extent);
        volume *= extent;
    }
}
__global__ void shiftIndices(int4 *indices, int capacity, const Metadata *m)
{
    int row = blockIdx.x * blockDim.x + threadIdx.x;
    if (row >= capacity || row >= m->voxelCount || m->error)
        return;
    int4 v = indices[row];
    v.y = int((long long)v.y - m->minimum[0]);
    v.z = int((long long)v.z - m->minimum[1]);
    v.w = int((long long)v.w - m->minimum[2]);
    indices[row] = v;
}
} // namespace
class GpuVoxelizer::Impl
{
  public:
    Buffer keys, table, slots, flags, prefix, mapping, indices, features, metadata, temporary;
    int capacity = 0;
    unsigned tableCapacity = 0;
    Metadata *host{};
    Impl()
    {
        check(cudaHostAlloc(&host, sizeof(Metadata), cudaHostAllocDefault));
    }
    ~Impl()
    {
        cudaFreeHost(host);
    }
};
GpuVoxelizer::GpuVoxelizer() : impl_(new Impl)
{
}
GpuVoxelizer::~GpuVoxelizer() = default;
void GpuVoxelizer::reserve(int maximumPointsPerCloud, cudaStream_t stream)
{
    auto &p = *impl_;
    if (maximumPointsPerCloud <= p.capacity)
        return;
    // Prevent integer overflow in combined raw IDs, hash offsets and launch sizes.
    if (maximumPointsPerCloud > (1 << 27))
        throw std::invalid_argument("FCGF GPU sample budget is too large");
    int n = maximumPointsPerCloud * 2;
    unsigned tableCapacity = 1;
    while (tableCapacity < unsigned(maximumPointsPerCloud) * 2)
        tableCapacity *= 2;
    p.keys.reserve(size_t(n) * sizeof(int3));
    p.table.reserve(size_t(tableCapacity) * 2 * sizeof(int));
    p.slots.reserve(size_t(n) * sizeof(int));
    p.flags.reserve(size_t(n) * sizeof(int));
    p.prefix.reserve(size_t(n) * sizeof(int));
    p.mapping.reserve(size_t(n) * sizeof(int));
    p.indices.reserve(size_t(n) * sizeof(int4));
    p.features.reserve(size_t(n) * sizeof(unsigned short));
    p.metadata.reserve(sizeof(Metadata));
    size_t bytes = 0;
    check(cub::DeviceScan::ExclusiveSum(nullptr, bytes, (int *)p.flags.data, (int *)p.prefix.data, n, stream));
    p.temporary.reserve(bytes);
    p.capacity = maximumPointsPerCloud;
    p.tableCapacity = tableCapacity;
}
GpuVoxelizedPair GpuVoxelizer::build(const float *first, int firstCount, const float *second, int secondCount,
                                     float voxelSize, cudaStream_t stream)
{
    if (!first || firstCount <= 0 || secondCount < 0 || (secondCount > 0 && !second) || !std::isfinite(voxelSize) ||
        voxelSize <= 0)
        throw std::invalid_argument("Invalid FCGF GPU voxelizer input");
    reserve(std::max(firstCount, secondCount), stream);
    auto &p = *impl_;
    int n = firstCount + secondCount, blocks = (n + 127) / 128;
    auto *m = (Metadata *)p.metadata.data;
    initialize<<<1, 1, 0, stream>>>(m, secondCount > 0 ? 2 : 1);
    check(cudaMemsetAsync(p.table.data, 0xff, size_t(p.tableCapacity) * 2 * sizeof(int), stream));
    quantize<<<blocks, 128, 0, stream>>>(first, firstCount, second, n, 1.0 / double(voxelSize), (int3 *)p.keys.data, m);
    insertKeys<<<blocks, 128, 0, stream>>>((int3 *)p.keys.data, firstCount, n, (int *)p.table.data, p.tableCapacity,
                                           (int *)p.slots.data);
    markFirst<<<blocks, 128, 0, stream>>>((int *)p.table.data, (int *)p.slots.data, n, (int *)p.flags.data);
    size_t bytes = p.temporary.capacity;
    check(cub::DeviceScan::ExclusiveSum(p.temporary.data, bytes, (int *)p.flags.data, (int *)p.prefix.data, n, stream));
    emit<<<blocks, 128, 0, stream>>>((int3 *)p.keys.data, (int *)p.table.data, (int *)p.slots.data, (int *)p.flags.data,
                                     (int *)p.prefix.data, firstCount, n, (int *)p.mapping.data, (int4 *)p.indices.data,
                                     (unsigned short *)p.features.data, m);
    finalizeShape<<<1, 1, 0, stream>>>(m);
    shiftIndices<<<blocks, 128, 0, stream>>>((int4 *)p.indices.data, n, m);
    check(cudaGetLastError());
    GpuVoxelizedPair result;
    result.rawToVoxel[0].resize(firstCount);
    result.rawToVoxel[1].resize(secondCount);
    check(cudaMemcpyAsync(p.host, m, sizeof(Metadata), cudaMemcpyDeviceToHost, stream));
    check(cudaMemcpyAsync(result.rawToVoxel[0].data(), p.mapping.data, size_t(firstCount) * sizeof(int),
                          cudaMemcpyDeviceToHost, stream));
    if (secondCount)
        check(cudaMemcpyAsync(result.rawToVoxel[1].data(), (int *)p.mapping.data + firstCount,
                              size_t(secondCount) * sizeof(int), cudaMemcpyDeviceToHost, stream));
    check(cudaStreamSynchronize(stream));
    if (p.host->error)
        throw std::invalid_argument("FCGF quantized coordinates or sparse extent exceed their integer range");
    result.featuresFp16 = p.features.data;
    result.indicesInt32 = p.indices.data;
    result.spatialShapeInt32 = m->shape;
    result.batchSizeInt32 = &m->batchSize;
    result.deviceRawToVoxel = {(int *)p.mapping.data, (int *)p.mapping.data + firstCount};
    result.voxelCount = p.host->voxelCount;
    return result;
}
} // namespace aidite::fcgf
