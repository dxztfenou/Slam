#pragma once

#include "TrackingV3/Backend/CudaTsdfKernelApi.h"

namespace aidite::slam::tracking_v3::cuda_colored_detail {

constexpr int kBlocks = 16;
constexpr int kThreads = 128;
constexpr int kMaxSampleSlots = 24576;

// Hessian (upper triangle), gradient, fit metrics, and exposure cross terms.
enum FitSlot {
    Gradient = 21, Cost = 27, GeometrySquared, GeometryCount,
    SourceCount, PhotoCount, ExposureCross,
    ExposureGradient = ExposureCross + 6, ExposureHessian, GainCross,
    GainGradient = GainCross + 6, GainHessian, ExposureGain, MetricCount
};

struct FrameView {
    const float* xyz = nullptr;
    const float* normals = nullptr;
    const unsigned char* validity = nullptr;
    const unsigned char* colors = nullptr;
    int count = 0;
    int xyzStride = 0;
    int normalStride = 0;
    int width = 0;
    int height = 0;
    float fx = 0.0F, fy = 0.0F, cx = 0.0F, cy = 0.0F;
};

struct Evaluation {
    CudaTsdfVolumeView volume;
    float pose[12]{};
    float center[3]{};
    float photoReferenceOrigin[3]{};
    float maxDistance = 0.0F;
    float photoScale = 0.0F;
    float exposure = 0.0F; // Brightness offset in scaled residual units.
    float gain = 0.0F;     // Additive change to the unit brightness slope.
    bool useVolume = false;
    bool photoReferenceValid = false;
    bool useNearestGrid = false;
};

struct NearestGrid {
    float origin[3]{};
    int dims[3]{};
    float inverseCellMm = 1.0F;
    const int* offsets = nullptr;
};

struct Workspace;
Workspace* createWorkspace(int device) noexcept;
void destroyWorkspace(Workspace* workspace) noexcept;
bool upload(Workspace* workspace, const FrameView& host, bool target) noexcept;
bool uploadGrid(Workspace* workspace, const NearestGrid& grid, int offsetCount) noexcept;
bool centroid(Workspace* workspace, double* blockResults) noexcept;
bool evaluate(Workspace* workspace, const Evaluation& input, double* blockResults) noexcept;

} // namespace aidite::slam::tracking_v3::cuda_colored_detail
