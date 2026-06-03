# Tracking V3 Realtime Legacy Replacement Plan

## Goal

Replace the legacy realtime scan path with Tracking V3 for the downstream
training run, scoped to live tracking, live fusion display, and `Stop` output.
`Pause`, `GlobalOptimization`, and secondary global re-fusion are out of scope
for this first replacement slice.

## Fixed Input

- Data root: `D:\data\output260128_CastModel_bareEquip_01`
- Upper frames: `D:\data\output260128_CastModel_bareEquip_01\Upper`
- Requested calibration file:
  `D:\code\dentalscanserviceinterface\build\Release\res\scan\config\calibParams.yml`
- Downstream runtime directory:
  `D:\code\dentalscanserviceinterface\build\Release`

## Current Evidence

- `260529-174211.log` used legacy, not V3:
  - `LEGACY_FRAME_POSE=1072`
  - `TRACKING_V3_INTERFACE_FRAME=0`
  - stop log: `SlamInterface---> Stop.`
- `260529-165427.log` used V3 but did not provide a usable realtime mesh:
  - processed `281`
  - accepted `111`
  - rejected `170`
  - final `TRACKING_V3_INTERFACE_OUTPUT kind=fusionData ... faces=0`
- The requested `calibParams.yml` has `P_L.fx≈3107`, but the downstream log
  shows the actual SLAM camera model as `fx≈3202.827`, `cx≈-52.061`,
  `cy≈221.489`. Replacement verification must record the effective
  `SetCameraMatrix` values, not only the YAML path.

## Design

Tracking V3 stays as the lifecycle and pipeline owner. The first replacement
slice makes V3 return the same class of realtime geometry that the old chain
returned: TSDF / marching-cube mesh, not raw accumulated points.

The current point-map remains available for diagnostics, but product-facing
mesh output should come from `TrackingFusionSurfaceMap::extractMesh()`, which
delegates to the V3 fusion backend. In the current implementation that backend
is `LegacyOctreeTsdfBackend`, already wrapped behind the V3 `SurfaceMap`
interface. This borrows the working geometric principle without restoring old
worker/manager ownership as V3 core.

## Implementation Tasks

### Task 1: Make V3 `GetFusionData(..., isMesh=true, ...)` return mesh

Files:

- Modify: `src/Interface/SlamInterface.cpp`

Steps:

1. In the V3 branch of `SlamInterface::GetFusionData`, call
   `state->session->surfaceMap.extractMesh()` when `isMesh == true`.
2. Fill vertices, colors, normals, and faces from `SurfaceMapMeshResult`.
3. Keep the existing point-map snapshot behavior for `isMesh == false`.
4. Log `TRACKING_V3_INTERFACE_OUTPUT kind=mesh ... faces=<n>` when mesh
   extraction succeeds.
5. If mesh extraction fails, log the backend status and fall back to the
   point-map snapshot only as a diagnostic fallback.

Verification:

```powershell
cmake --build dist/build/x64 --config Release --target Slam
```

### Task 2: Replace the temporary realtime frame-surface callback

Files:

- Modify: `src/Interface/SlamInterface.cpp`

Steps:

1. Stop using the accepted raw frame triangulation as the product realtime
   callback source.
2. On accepted V3 frames, periodically extract the current TSDF mesh from
   `state->session->surfaceMap.extractMesh()`.
3. Convert the extracted mesh into a `ScanChunkMesh` with a stable chunk id so
   downstream updates one actor instead of creating one full actor per frame.
4. Emit `TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot ...`.
5. Call `_chunkColorMeshCallback` outside the session lock.

Verification:

```powershell
cmake --build dist/build/x64 --config Release --target Slam
```

Expected downstream evidence:

- `TRACKING_V3_INTERFACE_CHUNK_CALLBACK` exists.
- callback `faces` is greater than zero after the TSDF has enough frames.
- downstream renderer receives mesh chunks before `Stop`.

### Task 3: Add effective calibration evidence

Files:

- Modify: `src/Interface/SlamInterface.cpp`
- Modify: `docs/planning/findings.md`

Steps:

1. Keep the existing V3 `SetCameraMatrix` log.
2. Include enough values in verification notes to compare requested
   `calibParams.yml` with the effective camera model passed by downstream.
3. Do not add a new runtime config path.

Verification:

- The downstream log must show `SLAM_INTERFACE_TRACKING_BACKEND ... SetCameraMatrix`
  before `Start`.

### Task 4: Build and package Release DLL for manual replacement

Files:

- Output: `manual_replace\Slam.dll`

Steps:

1. Build Release `Slam`.
2. Copy `dist\bin\Release\Slam.dll` to `manual_replace\Slam.dll`.
3. Confirm the DLL is not Debug-linked.

Verification:

```powershell
dumpbin /dependents manual_replace\Slam.dll
```

Expected:

- Depends on `Log.dll`, not `Log_d.dll`.

## Acceptance Gate

This slice is acceptable only if the next downstream log shows all of:

- V3 backend selected.
- No `LEGACY_FRAME_POSE`.
- `TRACKING_V3_INTERFACE_CHUNK_CALLBACK` with `faces > 0`.
- `GetFusionData(..., isMesh=true, ...)` returns `faces > 0`.
- Runtime is not worse because of one full mesh extraction per input frame;
  if full snapshot extraction is heavy, raise callback interval before
  changing tracking policy.

## Non-Goals

- Do not change ReLOC internals.
- Do not reintroduce `PointImage` or `RangeImage` into V3 core.
- Do not make global optimization parity a blocker for this slice.
- Do not add environment-variable product behavior.
