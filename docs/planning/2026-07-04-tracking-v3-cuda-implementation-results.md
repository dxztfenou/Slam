# Tracking V3 CUDA Implementation Results

Date: 2026-07-04

## Scope

This note records the repo-local CUDA implementation and benchmark evidence for
the Tracking V3 efficiency work. The scope is limited to `D:\code\slam-refactor`
and built-in `SlamSample`.

Constraints preserved:

- no downstream project validation,
- no threshold tuning,
- no `PointImage` / `RangeImage` in V3 core contracts,
- CPU fallback remains selectable,
- generated runtime/log artifacts are left untracked.

The backup commit before CUDA work was:

```text
f9ce94e chore(tracking-v3): 备份效率方案与阶段结果
```

## Code Implemented

### Phase 0: CUDA build and runtime probe

Implemented:

- `SLAM_ENABLE_CUDA` CMake option.
- CUDA language and `CUDAToolkit` are enabled only when
  `SLAM_ENABLE_CUDA=ON`.
- `.cu` code is isolated in `TrackingV3CudaKernels` to avoid leaking PCL/MSVC
  flags into nvcc.
- Runtime probe:
  - `src/TrackingV3/Backend/CudaRuntimeProbe.h`
  - `src/TrackingV3/Backend/CudaRuntimeProbe.cpp`
- `SlamSample` logs:

```text
TRACKING_V3_CUDA_BACKEND_SUMMARY
```

### Phase 1: device frame cache

Implemented:

- `src/TrackingV3/Backend/CudaDeviceFrameCache.h`
- `src/TrackingV3/Backend/CudaDeviceFrameCache.cpp`

The cache uploads ordered `SurfaceFrame` positions, normals, and validity to
device buffers and records upload/cache-hit stats.

Current limitation:

- This is contract-tested, but it is not yet wired into the hot `SlamSample`
  reference/integration path. Therefore it has no measured end-to-end runtime
  gain yet.

### Phase 2: CUDA ordered reference quality

Implemented:

- `src/TrackingV3/Backend/CudaOrderedReferenceQuality.h`
- `src/TrackingV3/Backend/CudaOrderedReferenceQuality.cpp`
- `src/TrackingV3/Backend/CudaOrderedReferenceQuality.cu`

Configuration:

```json
trackingV3.legacyOctreeTsdf.enableCudaOrderedReferenceQuality
```

Runtime counters were added to:

```text
TRACKING_V3_LEGACY_OCTREE_TSDF_TIMING
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY
```

The first CUDA version uploaded full comparable arrays per call. It was then
changed to packed sampled arrays. The latest version also reuses thread-local
device buffers to avoid per-call `cudaMalloc` / `cudaFree`.

## Verification

Commands run successfully after code changes:

```powershell
git diff --check

cmake -B dist\build\x64 -S . -DCMAKE_BUILD_TYPE=Release -DSLAM_ENABLE_CUDA=OFF
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe

cmake -B dist\build\x64-cuda -S . -DCMAKE_BUILD_TYPE=Release -DSLAM_ENABLE_CUDA=ON
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

Notes:

- The clean CPU and CUDA build caches were confirmed as:
  - `dist\build\x64`: `SLAM_ENABLE_CUDA:BOOL=OFF`
  - `dist\build\x64-cuda`: `SLAM_ENABLE_CUDA:BOOL=ON`
- Some clean rebuild runs diverged into a recovery-heavy branch and are not
  valid speed baselines for CUDA module attribution. Those runs are documented
  below as rejected evidence.

## Focused Benchmark Evidence

Dataset and range:

```text
bareEquip04_upper 201_500
```

Runner:

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --exe <runtime>\SlamSample.exe `
  --v3-config <config> `
  --legacy-config SlamSample\algPara.json `
  --output-root <output> `
  --datasets bareEquip04_upper `
  --ranges 201_500 `
  --mode-set v3 `
  --timeout-sec 600 `
  --finish-timeout-ms 600000 `
  --no-plot `
  --prune-extra-ply
```

### Same-binary A/B after buffer reuse

This is the most reliable module-attribution test because the executable is the
same and only `enableCudaOrderedReferenceQuality` changes.

Runtime:

```text
dist/tracking-v3-efficiency-1p5-cuda-module-bench/runtime_cuda_buffer_reuse
```

| Case | Config switch | Total | Runtime run | Valid / missing | Log |
| --- | ---: | ---: | ---: | ---: | --- |
| Toggle off | `enableCudaOrderedReferenceQuality=false` | `38.005s` | `37.863s` | `299 / 1` | `ordered_quality_cuda_binary_after_buffer_reuse_toggle_off/.../log_matrix_bareEquip04_upper_201_500_v3_2026-07-04_20-11-55.log` |
| Toggle on | `enableCudaOrderedReferenceQuality=true` | `37.861s` | `37.684s` | `299 / 1` | `ordered_quality_cuda_binary_after_buffer_reuse_toggle_on/.../log_matrix_bareEquip04_upper_201_500_v3_2026-07-04_20-12-33.log` |

Observed end-to-end delta:

```text
totalSec:      38.005s -> 37.861s = 0.144s faster
runtimeRunSec: 37.863s -> 37.684s = 0.179s faster
```

This is a real but very small whole-run gain. It is too small to move the
overall `1.5x legacy` target by itself.

### CUDA ordered-quality internal counters

Before thread-local device-buffer reuse:

```text
tracking-reference CUDA ordered quality:
  kernel=0.011s
  transfer=0.524s
  attempts=294

legacy TSDF CUDA ordered quality:
  kernel=0.001s
  transfer=0.080s
  attempts=15
```

After thread-local device-buffer reuse:

```text
tracking-reference CUDA ordered quality:
  kernel=0.010s
  transfer=0.274s
  attempts=292

legacy TSDF CUDA ordered quality:
  kernel=0.001s
  transfer=0.070s
  attempts=15
```

Module-level delta:

```text
tracking-reference kernel+transfer:
  0.535s -> 0.284s = 0.251s faster, about 46.9% reduction

tracking-reference transfer only:
  0.524s -> 0.274s = 0.250s faster, about 47.7% reduction

legacy TSDF transfer only:
  0.080s -> 0.070s = 0.010s faster, about 12.5% reduction
```

Interpretation:

- The CUDA kernel is cheap.
- The remaining cost is mostly host/device transfer.
- Even after buffer reuse, this module is not important enough to produce a
  large end-to-end win.

### Rejected speed evidence

The following clean CPU/CUDA rebuild runs are not valid for module-attribution:

| Case | Total | Valid / missing | Reason rejected |
| --- | ---: | ---: | --- |
| CPU clean after buffer reuse | `128.656s` | `189 / 111` | entered recovery-heavy branch with `relocSec=66.371s` |
| CUDA clean after buffer reuse | `124.400s` | `193 / 107` | entered recovery-heavy branch with `relocSec=62.916s` |

These runs are useful diagnostics for branch sensitivity, but not for CUDA
speed attribution. The same-binary A/B above is the stricter comparison for the
implemented ordered-quality feature.

## Current Hotspot Status

Using the stable same-binary A/B row, the dominant remaining costs are still
CPU-side TSDF/reference work:

```text
toggle_off:
  referenceSec=8.332
  mapUpdateSec=15.994
  refTsdfRaycastSec=8.353
  integrateTrackingReferenceMapSec=6.827
  integrateFinalFusionMapSec=6.435

toggle_on:
  referenceSec=8.694
  mapUpdateSec=15.650
  refTsdfRaycastSec=8.717
  integrateTrackingReferenceMapSec=6.623
  integrateFinalFusionMapSec=6.345
```

The implemented CUDA ordered-quality path does not touch the dominant work:

- TSDF raycast reference construction,
- tracking-reference TSDF integration,
- final-fusion TSDF integration.

## CUDA Benefit By Module

| Module | Implemented? | Measured benefit | Conclusion |
| --- | --- | ---: | --- |
| CUDA build/runtime probe | Yes | `0s` runtime gain | Required boundary only. |
| `CudaDeviceFrameCache` | Yes | `0s` in `SlamSample` | Contract-tested, but not wired into hot path yet. |
| Ordered reference quality | Yes | `0.144s` total / `0.179s` runtime-run in same-binary A/B | Real but negligible whole-run gain. |
| Ordered-quality transfer optimization | Yes | `0.251s` less kernel+transfer inside tracking-reference quality | Useful micro-optimization; not target-carrying. |
| TSDF raycast reference | No | none yet | Highest credible CUDA ROI. Needs compact/device-resident TSDF state, not direct legacy octree pointer traversal. |
| Tracking-reference TSDF integration | No | none yet | Highest wall-time target. Needs `CudaTsdfSurfaceStateBackend` or equivalent device-resident surface state. |
| Final-fusion TSDF integration | No | none yet | Medium ROI. Should follow tracking-reference state work. |
| Fine ICP / ordered reductions | No | none yet | Secondary; current fine timing is smaller than reference/map-update floor. |
| ReLOC / primary-coarse policy | No | not targeted | CUDA should not accelerate rejected policy shortcuts. |

## Conclusion

The CUDA plan is partially implemented in code through Phase 0, Phase 1, and a
Phase 2 ordered-quality kernel. The measured result is strict:

- CUDA is available and buildable on the local RTX 5060 Laptop GPU.
- Device residency primitives exist, but are not yet part of the hot path.
- Ordered-quality CUDA can be made efficient internally, but the module is too
  small to materially reduce Tracking V3 runtime.
- The real `1.5x legacy` path still requires CUDA or structural replacement of
  TSDF raycast/reference and TSDF integration, not more ordered-quality work.

The next code target should therefore be one of:

1. `CudaTsdfSurfaceStateBackend` with compact voxel/block arrays and CPU export
   fallback.
2. `CudaTsdfRaycastReferenceView` consuming that device-resident state.
3. A device-resident correspondence/reduction path only after reference view
   output can remain on GPU.

Directly CUDA-izing `FusionAttach::raycast_teeth` or
`FusionTsdf::fusion_one_frame_speckle_parallel_teeth` against the current legacy
octree is not a clean first step because the hot data structure is pointer-heavy
and CPU-owned. Doing that would likely repeat the current ordered-quality
failure mode: fast kernels surrounded by transfer and adapter overhead.
