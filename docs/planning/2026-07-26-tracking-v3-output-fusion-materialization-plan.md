# Tracking V3 output-fusion materialization plan

## Problem

The default CUDA Tracking V3 run now produces visually acceptable
`FinalFusionFront.ply`, but the final export path is paying a large synchronous
cost at the end of the run.

Current 12-group timing evidence:

- `meshExtractSec` is almost entirely `meshServiceExtractSec`; `meshExportSec`
  is only milliseconds.
- The V3 output path calls `OutputFusionProjection::extractFinalMesh()`, which
  first catches the output projection up to the accepted-frame head.
- On the representative `bareEquip01_upper / 000_300` run, export triggers
  `integrationAttempts=300` and `catchUpSec=10.007`.
- Across the 12 groups, the replay cost is roughly:
  - `catchUpSec`: `107.7s`
  - PointImage rebuild: `12.1s`
  - legacy consistency filtering: `67.1s`
  - legacy TSDF fusion: `26.1s`

So the expensive operation is not PLY writing or PCA summary. It is delayed CPU
legacy TSDF materialization.

## Current ownership issue

The runtime currently has three different surface owners:

1. CUDA resident TSDF for tracking reference and CUDA-side accepted-frame
   integration.
2. PointCloudSurfaceMap for diagnostics and fallback reference.
3. Legacy Octree TSDF output projection, populated only when
   `OutputFusionProjection` is asked for final mesh.

The product-facing final mesh path currently uses the third owner directly.
That makes `Finish()` / `GetFusionData(isMesh=true)` / `SlamSample` export
behave like a synchronous accepted-frame journal replay.

This also bypasses the existing `TrackingFusionSurfaceMap::extractMesh()`
strategy, which already has the concept of using an actively maintained
tracking-reference TSDF map as the deferred-final-mesh source.

## Target

Make final mesh extraction use a map that is already materialized during the
run in default CUDA mode, instead of doing full accepted-frame replay during
export.

The narrow owner is:

- `TrackingReferenceSurfaceMapService` hot-path update policy.
- `TrackingV3ComponentGraph` final-mesh source selection.
- Runtime / sample call sites that request final mesh.

## Non-targets

- Do not implement CUDA output fusion.
- Do not change tracking thresholds.
- Do not change ReLOC internals.
- Do not reintroduce `PointImage` / `RangeImage` into V3 core.
- Do not change candidate selection or pose arbitration.
- Do not add a dataset gate.
- Do not run a full matrix as part of the first implementation check.

## Design

Use the existing CPU legacy tracking-reference TSDF map as the default CUDA
final mesh source when the configuration requests tracking-reference final mesh
behavior:

```text
default CUDA tracking
  -> CUDA resident backend remains primary tracking reference
  -> CPU tracking-reference TSDF is also updated in the hot path
  -> final mesh extraction first reads that already-materialized TSDF mesh
  -> only fallback to OutputFusionProjection replay if the maintained mesh is unavailable
```

This is deliberately not CUDA output fusion. CUDA still reports
`residentOutputFusionProjection=false`. The CPU tracking-reference TSDF is a
legacy-compatible mesh materialization path used for product output.

## Implementation plan

1. Extend `TrackingReferenceSurfaceMapServiceOptions` with a boolean that keeps
   CPU tracking-map updates enabled for final mesh even when resident CUDA is
   the primary tracking-reference provider.
2. Set that option from `TrackingV3ComponentGraph` only when the reference
   options already say final mesh may come from the tracking-reference map.
3. Add a `TrackingV3ComponentGraph::extractFinalMesh()` helper:
   - first tries `trackingReferenceOctreeMap_` if service stats prove it has
     integrated frames for final mesh;
   - falls back to `OutputFusionProjection::extractFinalMesh()` only when the
     maintained mesh is unavailable or disabled.
4. Replace V3 runtime and sample final mesh call sites with the helper.
5. Add focused resident-map contract coverage so resident CUDA primary mode
   still updates the CPU tracking map when final mesh materialization is
   requested.

## Expected result

- `meshServiceExtractSec` should stop containing a 293~301-frame replay in the
  normal default CUDA path.
- `TRACKING_V3_OUTPUT_FUSION_PROJECTION_SUMMARY` should no longer appear as the
  normal final export owner when the maintained tracking-reference mesh exists.
- Total work is no longer hidden at export; a smaller CPU TSDF maintenance cost
  may move into runtime, but the final mesh extraction step should become close
  to direct mesh extraction rather than journal replay.

## Validation

Minimum validation for this slice:

```powershell
git diff --check
cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1
dist/bin/Release/TrackingV3ContractTest.exe --group all
cmake --build dist/build/x64-cuda-default --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1
```

Focused runtime check:

```powershell
python tools/run_slam_sample_dataset_matrix.py `
  --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe `
  --v3-config D:\code\slam-refactor\SlamSample\algPara.json `
  --output-root D:\code\slam-refactor\dist\tracking-v3-output-fusion-materialization-smoke `
  --timeout-sec 300 `
  --finish-timeout-ms 300000 `
  --mode-set v3 `
  --datasets bareEquip01_upper `
  --ranges 000_300 `
  --no-plot `
  --prune-extra-ply
```

Exit criteria:

- Focused contract passes.
- `FinalFusionFront.ply` has vertices and faces.
- Focused run no longer shows final export as a full output-projection replay
  when the maintained tracking-reference mesh is available.
