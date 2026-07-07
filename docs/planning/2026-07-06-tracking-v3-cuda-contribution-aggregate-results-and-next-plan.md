# Tracking V3 CUDA Contribution Aggregate Result And Next Plan

Date: 2026-07-06

## Scope

This note records the benchmark result for the continued CUDA conversion attempt on the repo-local `SlamSample` focused case:

```text
Dataset: bareEquip04_upper
Range: 201_500
Executable: dist\bin\Release\SlamSample.exe
CUDA build: dist\build\x64-cuda
Config root: dist\tracking-v3-efficiency-1p5-configs
Benchmark root: dist\tracking-v3-efficiency-1p5-cuda-tsdf-contribution-aggregate-bench
```

The comparison is intentionally local to this repository and built-in `SlamSample`; no downstream project was used.

## Implemented Attempt

The attempted CUDA conversion deepened the previous TSDF integration prepass:

- Added CUDA contribution output in `CudaTsdfIntegrationPrepass`.
- The CUDA kernel now computes per-valid-point center-voxel contribution fields:
  - center `volumeId`,
  - base TSDF weighted term,
  - weighted normal term,
  - weighted prepared color,
  - color weight and sample count.
- `FusionTsdf` then groups returned contributions by center voxel and uses the existing `LeafTSDFTeeth::run_accumulated_prepared_color_and_update()` path to reduce repeated CPU leaf writes.
- The path is still behind `trackingV3.legacyOctreeTsdf.enableCudaTsdfIntegrationPrepass` and remains default-off.

This explicitly avoids putting `PointImage` / `RangeImage` into V3 core; the change is still inside the legacy TSDF adapter/fusion implementation boundary.

## Verification

Build and lightweight checks passed:

```text
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample
  PASS

dist\bin\Release\TrackingV3ContractTest.exe
  PASS

git diff --check
  PASS
```

`git diff --check` only emitted the pre-existing line-ending warning for `src/Fusion/FusionTsdf.hpp` in earlier checks; the latest check exited successfully.

## Runtime Result

Focused same-segment results:

| Case | Harness total | Runtime run | Ratio vs legacy total | Ratio vs legacy runtime | Valid / missing |
| --- | ---: | ---: | ---: | ---: | ---: |
| Legacy CPU | `23.605s` | `22.634s` | `1.000x` | `1.000x` | `255 / 45` |
| V3 CUDA off | `46.357s` | `46.197s` | `1.964x` | `2.041x` | `299 / 1` |
| V3 CUDA on | `48.560s` | `48.409s` | `2.057x` | `2.139x` | `299 / 1` |

Conclusion against the requested target:

```text
Target <= 1.5x legacy: NOT met.
Preferred <= 0.8x legacy: NOT met.
CUDA contribution aggregate vs CUDA-off V3: regressed by +2.203s total / +2.212s runtime.
```

The current CUDA-on result is not just short of being faster than legacy; it is slower than the V3 CUDA-off control row.

## Internal Timing Evidence

CUDA off:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY totalSec=45.986 referenceSec=11.728 mapUpdateSec=20.333
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=11.773 integrateTotalSec=20.332 integrateFusionMapSec=17.124 integrateTrackingReferenceMapSec=9.407 integrateFinalFusionMapSec=7.716
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY integrateFusionSec=1.832 integrateFusionCollectSec=0.240 integrateFusionParallelSec=1.585
TRACKING_V3_LEGACY_OCTREE_TSDF_TIMING integrateFusionSec=0.968 integrateFusionCollectSec=0.138 integrateFusionParallelSec=0.827
```

CUDA on:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY totalSec=48.190 referenceSec=11.777 mapUpdateSec=22.645
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=11.825 integrateTotalSec=22.644 integrateFusionMapSec=19.437 integrateTrackingReferenceMapSec=11.023 integrateFinalFusionMapSec=8.414
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY integrateFusionSec=3.508 integrateFusionCollectSec=1.075 integrateFusionParallelSec=2.384 cudaTsdfIntegrationPrepassTransferSec=0.968 cudaTsdfIntegrationPrepassKernelSec=0.029
TRACKING_V3_LEGACY_OCTREE_TSDF_TIMING integrateFusionSec=1.760 integrateFusionCollectSec=0.544 integrateFusionParallelSec=1.192 cudaTsdfIntegrationPrepassTransferSec=0.516 cudaTsdfIntegrationPrepassKernelSec=0.013
```

The kernel itself is cheap:

```text
tracking-reference kernel: 0.029s
final-fusion kernel:       0.013s
combined kernel:           0.042s
```

But the path regresses because it adds host/device transfer and CPU regrouping while the final mutable octree write remains CPU-owned:

```text
tracking-reference transfer: 0.968s
final-fusion transfer:       0.516s
combined transfer:           1.484s
```

The hot map-update bucket worsened:

```text
mapUpdateSec:           20.333s -> 22.645s  (+2.312s)
integrateFusionMapSec:  17.124s -> 19.437s  (+2.313s)
trackingRef integrate:   9.407s -> 11.023s  (+1.616s)
finalFusion integrate:   7.716s ->  8.414s  (+0.698s)
```

## RT / Quality Result

RT comparison against legacy was generated for both CUDA on and off using `tools\plot_world_pose_rt_comparison.py`.

CUDA on vs legacy:

```text
common_frames=255
direct_translation mean=0.767211mm p95=1.314550mm max=1.954293mm
direct_rotation mean=0.471625deg p95=0.838266deg max=1.410420deg
relative_translation mean=0.218283mm p95=0.595801mm max=1.610715mm
relative_rotation mean=0.087821deg p95=0.476739deg max=1.256578deg
```

CUDA off vs legacy:

```text
common_frames=255
direct_translation mean=0.788014mm p95=1.340413mm max=1.973285mm
direct_rotation mean=0.468052deg p95=0.815659deg max=1.415841deg
relative_translation mean=0.218920mm p95=0.641808mm max=1.606411mm
relative_rotation mean=0.129034deg p95=0.488427deg max=1.251843deg
```

RT conclusion:

- No large RT instability was introduced by the CUDA contribution aggregate path on this focused row.
- The path slightly changes trajectory details but stays close to the CUDA-off RT envelope.
- The blocker is performance, not a new accuracy collapse.

Artifacts:

```text
dist\tracking-v3-efficiency-1p5-cuda-tsdf-contribution-aggregate-bench\toggle_on\bareEquip04_upper\201_500\analysis\cuda_tsdf_contribution_on_vs_legacy_summary.md
dist\tracking-v3-efficiency-1p5-cuda-tsdf-contribution-aggregate-bench\toggle_off\bareEquip04_upper\201_500\analysis\cuda_tsdf_contribution_off_vs_legacy_summary.md
```

## Failure Reason

This attempt still has the same structural failure mode as earlier CUDA attempts, although it is deeper than the first prepass:

1. The GPU kernel is not the bottleneck once launched.
2. The data still starts as CPU `PointImage` vectors and ends in a CPU pointer-heavy octree.
3. Every frame still pays host-to-device upload and device-to-host readback.
4. CPU grouping and CPU leaf creation/update remain in the hot path.
5. The legacy octree write model is lock-heavy and pointer-heavy, so it is a poor CUDA boundary.

The core problem is not that CUDA cannot compute the math; it is that the current boundary sends compact results back to the CPU too early and then performs the expensive mutable state update in the existing octree structure.

## Decision

Do not promote `enableCudaTsdfIntegrationPrepass=true` as an efficiency path.

Keep it default-off only as an experimental/prototype path unless it is later replaced by a device-resident map backend.

## Next Optimization Direction

The next credible path is not another shallow CUDA loop conversion. To reach `<=1.5x legacy`, and especially the requested `<=0.8x legacy`, V3 needs to stop using the CPU legacy octree as the hot tracking-reference state.

### Phase A: Device-Resident Tracking Reference TSDF Backend

Implement a new V3 adapter-local backend, for example:

```text
CudaTsdfSurfaceStateBackend
CudaTsdfRaycastReferenceView
```

Key requirements:

- Keep CPU fallback and final CPU mesh export path.
- Store compact voxel/block state on GPU across frames.
- Integrate accepted frame points into device-resident TSDF state without per-frame readback.
- Raycast the next tracking reference directly from device-resident state.
- Only read back ordered reference output needed by current CPU aligners; later alignment can consume device output directly.
- Keep this behind JSON config, default-off until it beats the CPU path and passes RT gates.

Expected impact:

- Removes most of `integrateTrackingReferenceMapSec` and a meaningful part of `refTsdfRaycastSec` from the CPU hot path.
- This targets the dominant repeated buckets instead of the tiny kernel fragments.

### Phase B: Split Tracking Reference From Final Fusion More Aggressively

Use GPU state for tracking-reference continuity and defer/finalize the CPU legacy octree mesh path separately:

- Tracking reference: device-resident, low-latency, frame-to-frame.
- Final mesh: CPU legacy octree or async batched export path, not blocking every tracking state commit.

This can target:

```text
integrateTrackingReferenceMapSec=11.023s CUDA-on current
integrateFinalFusionMapSec=8.414s CUDA-on current
refTsdfRaycastSec=11.825s CUDA-on current
```

### Phase C: Alignment Boundary After Reference Residency

Only after reference geometry is resident or cheaply available:

- Move ordered correspondence/reduction to CUDA.
- Keep legacy ICP fallback until RT controls show no regression.
- Avoid simply increasing sample counts or tuning thresholds.

## Concrete Next Implementation Plan

1. Add a V3-only `CudaTsdfSurfaceState` data model:
   - fixed-size or growable block table,
   - compact voxel arrays for TSDF, weight, color, and updated flags,
   - CPU export snapshot method for diagnostics/mesh fallback.
2. Add a `CudaTsdfSurfaceMap` / adapter layer behind existing `SurfaceMap` interfaces.
3. Wire it only for the dedicated tracking-reference TSDF map first.
4. Implement CUDA integration that mutates device state and does not read contributions back every frame.
5. Implement CUDA raycast reference directly from that device state.
6. Benchmark the same focused row:

```powershell
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config <cuda-state-on-config> --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-efficiency-1p5-cuda-state-bench --datasets bareEquip04_upper --ranges 201_500 --mode-set both --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply
python tools\plot_world_pose_rt_comparison.py --v3-csv dist\tracking-v3-efficiency-1p5-cuda-state-bench\bareEquip04_upper\201_500\v3\TrackingV3WorldPoseDiagnostics.csv --legacy-csv dist\tracking-v3-efficiency-1p5-cuda-state-bench\bareEquip04_upper\201_500\legacy\LegacyWorldPoseDiagnostics.csv --out-dir dist\tracking-v3-efficiency-1p5-cuda-state-bench\bareEquip04_upper\201_500\analysis --label cuda_state_vs_legacy --top-n 30
```

Acceptance for the next phase:

```text
Primary speed: V3 <= 1.5x legacy on harness total and runtimeRunSec.
Preferred speed: V3 <= 0.8x legacy.
RT quality: no adjacent relative 2mm / 2deg regression, and no obvious visual unfused/layer-cake output.
```
