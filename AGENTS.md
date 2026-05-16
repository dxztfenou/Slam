# AGENTS.md

This file is the canonical agent guidance for this repository. Codex and Opencode reads `AGENTS.md` by default; other agent-specific files, such as `CLAUDE.md`, should defer to this file instead of duplicating instructions.

## Overview

This is an **industrial-grade dental SLAM (Simultaneous Localization and Mapping) framework** written in C++17, targeting MSVC on Windows. It processes depth/color/normal frames from an intraoral scanner to produce real-time 3D tooth reconstructions via ICP tracking + TSDF fusion. The output is a shared DLL (`Slam.dll`) consumed by host applications.

## Build Commands

Requires the environment variable `AIDITE_SLAM_THIRDPARTY` to point to the third-party library root (OpenCV 4.5.3, Eigen3, TBB 2022, OpenMesh, VTK 9.3, spdlog, FLANN, GoogleTest).

```bash
# Configure (Release)
cmake -B dist/build -S . -DCMAKE_BUILD_TYPE=Release

# Build the Slam DLL + SlamSample executable
cmake --build dist/build --config Release

# Build Debug (adds 'd' suffix: Slamd.dll, SlamSampled.exe)
cmake --build dist/build --config Debug

# Install to %AIDITE_MAIN_THIRDPARTY%/SlamInstall (or fallback D:/code/ThirdPartyLibraries/SlamInstall)
cmake --install dist/build --config Release

# Run tests (requires SlamSample sources to be present)
ctest --test-dir dist/build --output-on-failure
```

Build outputs go to `dist/bin/` (executables/DLLs) and `dist/lib/` (import libs). The public header `SlamInterface.h` is copied to `dist/include/` post-build.

To enable release builds with debug symbols (for profiling):
```bash
cmake -B dist/build -S . -DRELEASE_WITH_DEBUG=ON
```

### Running SlamSample

```
dist/bin/Release/SlamSample.exe <data_path> <start_idx> <frame_count> <config_path>
# Example:
dist/bin/Release/SlamSample.exe "D:/Data/Upper/" 0 116 "SlamSample/algPara.json"
```

Input data layout expected by the sample:
```
<data_path>/
  0/  0.exr (depth), 1.exr (normals), 2.png (color)
  1/  ...
```

## Architecture

### Module Map

```
src/
  Interface/      SlamInterface (.h/.cpp) — sole public DLL API
  Core/           FusionAlgoManagerTeeth — orchestrator; Workers/ (4 pipeline threads)
  Tracking/       IcpBaseOnCam (point-to-plane ICP), ParticleTrack (rough tracking)
  Fusion/         FusionTsdf.hpp (TSDF integration), FusionAttach.hpp (raycast/helpers)
  Octree/         Sparse octree (TopTree/MiddleTree/Leaf), LeafTSDFTeeth (voxel data)
  Registration/
    ContinuousReg/   ContinuousRegistration interface + ContinuousRegistrationWithKeyframe impl
    Abstraction/     Pipeline, groupers, solvers, finders, pairs — pose-graph optimization
    common/          nearestSearch, DebugHelper, CubicContainer
  ReLoc/          ReLOC re-localization (Hough, LRF, RANSAC)
  DataStructures/ PointImage, RangeImage, Cloud, RigidMatrix, Volume, etc.
  IO/             SlamBuffer (producer-consumer queue), RawDataQueue, SynchronizedQueue
  Parameters/     ParamsJson (JSON→structs), CommonParameter, TrackParameter, FusionParameter
  Utils/          json.hpp (nlohmann), Parallel.h (TBB wrappers), RetVal.h
SlamSample/       Standalone test/demo executable; algPara.json is the canonical config
```

### Data Flow Pipeline

```
SlamInterface::InputFrameMat()
  → delete_island() preprocessing
  → SlamBuffer<ScanData>::put()          [producer; blocks if full]
  → FusionTrackWorker                    [consumer thread]
      ├─ ParticleTrack  (rough ICP)
      ├─ IcpBaseOnCam   (fine ICP, point-to-plane, TBB-parallel)
      ├─ FusionTsdf     (TSDF integration into sparse octree)
      └─ Raycast        (generate reference frame for next ICP)
  → AddFrameWorker                       [post-fusion bookkeeping]
  → RealtimeRegistWorker                 [incremental pose-graph optimization]
      └─ ContinuousRegistration          [keyframe selection + SparseSolver]
           → triggers PoseFusionWorker on need_update()
  → PoseFusionWorker                     [back-field reconstruction + volume swap]
```

### Key Design Patterns

**Dual-volume (front/back field):** Two TSDF octrees (`_volumeFront`, `_volumeBehind`) enable non-blocking global optimization. The back field is rebuilt with optimized poses while the front field continues live tracking; then pointers are swapped atomically.

**Strict frame accounting (RAII):** `FusionTrackWorker` uses a single `std::atomic<int> _pendingFrames` counter. Frames are incremented on entry to `InputFrameMat` and decremented via `ActiveFrameGuard` RAII on exit from `fusion_operator`. `Stop()` drains to zero before returning.

**Poison-pill shutdown:** Workers are stopped by pushing a `nullptr` `ScanData` into `SlamBuffer`, which signals the consumer to exit its loop.

**Lock hierarchy:** `_mtxFusion` > `_mtxForUpdata` > `m_regMtx`. Callbacks always release their lock before calling into another worker to prevent cross-component deadlock. Use `std::recursive_mutex` where re-entrant locking is needed.

**Non-blocking switch:** Volume swap is gated on `_pendingFrames <= 1`. If the queue is busy, the switch is deferred to the next iteration (fall-through, no spin-wait).

### ICP Algorithm (IcpBaseOnCam)

Point-to-plane ICP with:
- Coarse→fine iterations: sparse sampling (12×) for early iters, full sampling for later
- Distance threshold decreasing from `icpDis[1]` (200 mm) to `icpDis[0]` (5 mm) over iterations
- Bilinear interpolation of reference normals at sub-pixel accuracy
- Outlier rejection via `nth_element` (retain 80–95% of correspondences)
- Convergence by eigenvalue analysis of the 6×6 information matrix (degenerate scene detection)
- Cholesky solve (`Eigen llt()`) of the 6-DOF linearized system

### TSDF Fusion (FusionTsdf / Octree)

- Sparse octree, default depth 13, voxel size 0.2 mm → ~1638 mm range
- Each input point updates a 3×3×3 voxel neighborhood (smooth surface, better trilinear interpolation)
- Voxel weights decay with depth and boundary proximity
- Raycast finds TSDF zero-crossings along each pixel ray; trilinear interpolation for sub-voxel surface position
- Color is fused separately, weighted by |n_z|

### Global Optimization (ContinuousRegistration)

Triggered every `leastUpdateThre` frames (default 80) or at `maxUpdateThre` (default 200):
1. Keyframe selection via `ContinousSelectKeyFrame`
2. Incremental pose-graph construction (`ExpandGrouper`, `DynamicAppendPairs`)
3. Sparse linear solve (`SparseSolver`)
4. Back-field TSDF rebuild with optimized poses
5. Front/back volume pointer swap
6. `done_update()` resets frame counter

### Configuration (algPara.json)

All algorithm parameters live in `SlamSample/algPara.json`. Key sections:

| Section | Important fields |
|---------|-----------------|
| `common` | `imageSize`, `sampleRata`, `camPar` (fx/fy/cx/cy) |
| `fusion` | `treeDepth` (13), `pointDis` (0.2 mm), `viewBox` (90–115 mm) |
| `track` | `icpIterNum` (15), `icpDis` ([5.0, 200.0]), `icpDisAvgThread` |
| `realTimeReg` | `bEnable`, `leastUpdateThre` (80), `maxUpdateThre` (200) |

## Public API Usage Pattern

```cpp
SlamInterface slam;
slam.Init(jsonConfigString, /*print=*/true);
slam.SetCameraMatrix(qMatrix);          // 4×4 reprojection (Q) matrix
slam.SetChunkColorMeshCallback(cb);     // register result callback
slam.Start();

for (each frame)
    slam.InputFrameMat(depth, color, normal, frameId);

slam.Finish(/*timeout_ms=*/50000);
slam.SaveMesh("output.ply");
slam.Stop();
```

`SlamInterface.h` (copied to `dist/include/`) is the **only** header external consumers should include. All internal headers are private to the DLL.

## Testing

Tests live inside `SlamSample/SlamSample.cpp` under `#ifdef _GTEST`. Compile with the `_GTEST` preprocessor define to enable them. Named test cases: `Stop_001` (immediate stop), `Stop_002` (short timeout), `Stop_003` (full processing), `Stop_Death004` (pause/resume — known instability).

### Performance Test Rules

- ReLOC and tracking performance comparisons on the `output260327_ yiguanshi/Upper` dataset must use the full 1445-frame run (`0..1444`). Do not substitute shorter smoke/probe runs for final performance conclusions if the full run does not crash.
- `SlamSample.cpp` must not trigger pause-driven global optimization during performance comparisons. Keep the sample pause path disabled (for example `pauseIdx = 0`, or a value larger than the tested frame range) unless the task explicitly tests pause/resume optimization behavior.
- For ReLOC speed conclusions, report the primary answer as whether the new scheme improves computation efficiency, using `RELOC_TIMING` fields from full-run logs rather than coarse wall-clock differences between unrelated log events.

## Commit Preparation Rules

When preparing a commit message, do not commit automatically unless the user explicitly asks to commit.

The user's default preference is a single combined commit. First summarize the work as one commit message, then briefly analyze whether splitting would be useful. Only propose split commits when there is a clear review or risk-control benefit, or when the user asks for splitting.

Commit summaries must be based on explicit Git inspection, not conversation context alone. Before summarizing, run professional Git review commands such as `git status`, `git diff --stat`, `git diff`, and `git diff --cached` as applicable, and use those results as the source of truth.

Before proposing a commit message, list:

- Files intended to be included in the commit, grouped as added/modified/deleted.
- Files intentionally excluded from the commit, with reasons.
- Any untracked files or generated artifacts that should not be committed.

Commit messages should be written in Chinese unless the user requests otherwise.

Use Conventional Commits:

```text
type(scope): short summary

body explaining what changed and why
```

Prefer the single-commit proposal unless the work is clearly unrelated or the user asks for multiple commits. If splitting is recommended, explain the reason after presenting the one-commit version.

## Planning Files

File-based planning notes for this repository live under `docs/planning/`, not the repository root:

- `docs/planning/task_plan.md`
- `docs/planning/findings.md`
- `docs/planning/progress.md`

The installed `planning-with-files-zh` skill defaults to root-level planning files, but for this repository do not create or update root-level `task_plan.md`, `findings.md`, or `progress.md` unless explicitly requested.

## Environment & Toolchain

- **Compiler:** MSVC (Visual Studio); `/MP` multi-processor compilation always enabled
- **C++ Standard:** C++17
- **Runtime:** `MultiThreadedDLL` (MD) in Release, `MultiThreadedDebugDLL` (MDd) in Debug
- **Release flags:** `/O2 /Ob2 /Ot /fp:fast /arch:AVX2`
- **Debug suffix:** `d` appended to all output names (e.g., `Slamd.dll`)
- **Logging:** spdlog-based; log files rotate, keeping last 10; format `log_YYYY-MM-DD_HH-MM-SS.log`
