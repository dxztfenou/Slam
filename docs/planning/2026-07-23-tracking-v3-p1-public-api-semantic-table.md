# Tracking V3 P1-1A Public API Semantic Table

Date: 2026-07-23

Scope: document the current Tracking V3 public behavior from the current
worktree. This table was created in P1-1A and updated as P1-1B through P1-1D
closed; the table itself does not change runtime behavior.

## Owner and Freshness Terms

- **Point map**: `TrackingV3ComponentGraph::pointMap()` snapshot. It is the
  V3 source for `OutputPointClouds()` and non-mesh fusion data.
- **Output fusion projection**: `OutputFusionProjection`. Before extracting a
  mesh it catches up to the committed `AcceptedFrameStore` ordinal.
- **Mesh cache**: serialized mesh plus resume pose compatibility data. It is
  not a serialized TSDF volume or a full tracking-resume state.

## Semantic Table

| API | Current V3 behavior and source | Target public semantic | P1 disposition |
| --- | --- | --- | --- |
| `Start()` | From `Ready`, `Running`, or `Paused`, lifecycle enters `Running` and session input opens. A V3 runtime is initialized first only from `Idle`. | Idempotently start or resume V3 input; no hidden second lifecycle owner. | Implemented; P1-1B lifecycle evidence closed. |
| `Pause()` | From `Running` or `Paused`, lifecycle enters `Paused` and `TrackingSession::pauseInput()` closes ingress. It performs no map/output snapshot or resource synchronization. | Paused means **input stopped only**; no implicit drain, output catch-up, or resource sync. | Implemented; P1-1B contract closed. |
| `Finish(timeoutMs)` | From `Running` or `Paused`, lifecycle records `Finishing` then returns to the prior state; session closes input and increments drain/flush counters. Runtime returns the point-map snapshot, but does not force output-fusion mesh catch-up. | Success means the documented point-map drain/flush effect, not a mesh-projection catch-up promise. | Implemented within that boundary; P1-1B contract closed. |
| `Stop()` | Lifecycle accepts stop (including `Idle`), session closes input/cancels, scheduler receives stop notification, then `SlamInterface` destroys the V3 runtime. It does not promise a final output catch-up. | Stop is cancellation/teardown, not finish/finalize; it must keep that distinction. | Implemented; P1-1B lifecycle evidence closed. |
| `OutputPointClouds(...)` | Always returns the current point-map snapshot. V3 ignores `isMesh` and `isFront`. | Point-map-only output with immediate snapshot freshness; callers requiring a mesh use `GetFusionData(isMesh=true)`. Ignored legacy flags are documented here. | Implemented; P1-1C evidence-closed. |
| `GetFusionData(out, isMesh=true)` | First serves a loaded mesh cache only before new point-map integration; otherwise `OutputFusionProjection::extractFinalMesh()` catches up to the committed ordinal. If no mesh is available, it clears output and returns `false`; `isFront` is ignored. | Mesh requests are served only by the output-fusion projection at its committed ordinal. A mesh-unavailable result must be explicit, not a successful silent point-map substitution. | Implemented; P1-1C closed. |
| `SaveTsdfVolume(path)` | Exports the output-fusion mesh (or loaded mesh cache) and resume pose through `WriteTrackingV3MeshCache`; it returns false if no faces exist. | Preserve compatibility export as **mesh cache**, not a TSDF-volume serializer. | Implemented compatibility-only behavior; P1-1D closed. |
| `LoadTsdfVolume(path)` | Reads a mesh cache and resume pose into runtime cache. It supports pre-scan display and `GetResumePose()`, but does not restore a V3 map or a true resumable tracking/fusion state. | Expose compatibility-only mesh-cache load; do not claim resume-from-volume capability. | Implemented compatibility-only behavior; P1-1D closed. |
| `GlobalOptimization()` | Logs `OptimizationBackendNotInstalled` and returns `false`. | Remain explicitly unsupported until an optimization product task is opened. | Implemented and evidence-closed; backlog only if product scope changes. |

## Evidence Pointers

- Public dispatch: `src/Interface/SlamInterface.cpp` (`Start`, `Pause`,
  `Finish`, `Stop`, output, persistence, and optimization methods).
- Lifecycle/input effects: `src/TrackingV3/Lifecycle/ScanLifecycleStateMachine.cpp`,
  `src/TrackingV3/TrackingFacade.cpp`, and `src/TrackingV3/TrackingSession.cpp`.
- Output freshness: `src/TrackingV3/Runtime/TrackingV3Runtime.cpp` and
  `src/TrackingV3/Commit/AcceptedFrameMapProjections.cpp`.
- Persistence compatibility: `WriteTrackingV3MeshCache` /
  `ReadTrackingV3MeshCache` in `src/Interface/SlamInterface.cpp`,
  `TrackingV3Runtime::restoreLoadedMeshCache`, and
  `tests/SlamInterfacePublicApiContract.cpp`.

## Stop Line

This table does not authorize a lifecycle rewrite, map/output algorithm
change, CUDA output fusion, true TSDF persistence, ReLOC work, threshold
tuning, or a dataset run. P1-1 is closed; any P1-2 work must open its own
owner boundary first.
