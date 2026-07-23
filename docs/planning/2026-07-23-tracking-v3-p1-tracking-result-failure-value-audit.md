# Tracking V3 P1-2A `TrackingResult` Failure-Value Audit

Date: 2026-07-23

## Scope and Method

This is a source audit, not a `TrackingResult<T>` change. `TrackingResult<T>`
always has a default-constructed `value`; this document only classifies
**explicit** `failure.value` writes and reads. It does not claim that a failure
without an explicit assignment has no default `T` object.

The command below found 180 direct production uses under `src/TrackingV3`:

```powershell
rg -n "failure\.value" src/TrackingV3 -g "*.h" -g "*.cpp"
```

Of those, 179 are writes or mutations and one is a diagnostic read:
`PriorPoseFineAligner.cpp:3095` passes the failed refinement to metrics. The
initial text-only assignment classifier reported one additional apparent read;
`BasicTrackingPipeline.cpp:253` is actually a mutation through
`failure.value.stageStatuses.push_back(...)`.

Classification is semantic, not a mechanical interpretation of
`TrackingStatusCode`: a failed candidate with its diagnostic pose belongs to
**degraded retry/projection**, while a failed device or map operation carrying
an update summary is a **system error**.

## Production Writer/Reader Classification

| Owner / direct-use range | Count | Classification | P1-2A disposition |
| --- | ---: | --- | --- |
| `Align/PriorPoseFineAligner.cpp` | 45 writes + 1 diagnostic read | degraded retry/projection | Candidate/refinement diagnostics; large owner, backlog. |
| `Map/LegacyOctreeTsdfBackend.cpp` | 23 | system error | Partial update/reference/mesh backend results; separate legacy-map boundary. |
| `Pose/SequentialSurfacePoseProvider.cpp` | 21 | degraded retry/projection | Pose candidates and missing-reference outcomes; backlog. |
| `Backend/CudaTsdfSurfaceState.cpp` | 14 | system error | CUDA state/update failure summaries; CUDA boundary remains closed. |
| `Map/TrackingFusionSurfaceMap.cpp` | 7 | system error | Map/update/output failure summaries; separate map owner. |
| `Runtime/SourceDrivenTrackingRuntime.cpp:30-129` | 6 | system error | Selected first migration owner; all six failure branches carry a run summary. |
| `Pose/LegacyParticlePoseAdapter.cpp` | 6 | degraded retry/projection | Fallback pose candidates; backlog. |
| `Quality/StaticFrameQualityEvaluator.cpp` | 5 | domain rejection | Frame-quality decisions carry rejection facts. |
| `Map/PointCloudSurfaceMap.cpp` | 5 | system error | Point-map update/reference failures; separate map owner. |
| `Backend/CudaDeviceFrameCache.cpp` | 5 | system error | Device-frame cache failure summaries; CUDA boundary remains closed. |
| `Align/LegacyIcpReferenceAligner.cpp` | 5 | degraded retry/projection | Alignment candidates remain available for arbitration. |
| `Pipeline/BasicTrackingPipeline.cpp:252-253` | 2 | domain rejection | Missing input frame is explicitly represented in pipeline output. |
| `Pipeline/BasicTrackingPipeline.cpp:602,687` | 2 | degraded retry/projection | Pending projection replay and incomplete pipeline output are workflow facts. |
| `Reference/CudaResidentTrackingMapBackend.cpp` | 4 | system error | Resident backend availability/update failure summaries; CUDA boundary remains closed. |
| `Runner/TrackingV3ContractRunner.cpp` | 3 | system error | Contract-runner propagation; direct reader of the selected source-driven owner. |
| `Reference/TrackingReferenceSurfaceMapService.cpp` | 3 | degraded retry/projection | Reference candidate is retained for fallback/arbitration. |
| `Commit/HistoryStateCommitStage.cpp` | 2 | domain rejection | Commit precondition/history rejection facts. |
| `Prior/SequentialMotionPriorEstimator.cpp` | 2 | degraded retry/projection | Missing/degraded motion prior facts. |
| `TrackingFacade.cpp` | 2 | system error | Lifecycle/session operation failure summaries. |
| `Reference/SurfaceMapReferenceProvider.cpp` | 1 | degraded retry/projection | Reference request diagnostic value. |
| `Align/FineAligner.h` | 1 | degraded retry/projection | Candidate list retained for selection. |
| `Source/ScannerSurfaceFrameSource.cpp` | 1 | domain rejection | Invalid scanner-frame request facts. |
| `Source/SyntheticSurfaceFrameSource.cpp` | 1 | domain rejection | Invalid synthetic-frame request facts. |
| `Reference/TrackingResidentMapBackend.h` | 1 | system error | Explicit unsupported output-projection result. |
| `Reference/CpuSurfaceMapTrackingReferenceMapService.cpp` | 1 | degraded retry/projection | CPU reference candidate is forwarded for fallback. |
| `Pose/SurfacePoseProvider.h` | 1 | degraded retry/projection | Default pose-provider failure has no selected pose. |
| `Prior/LkMotionPriorEstimator.cpp` | 1 | degraded retry/projection | LK prior is unavailable/degraded. |
| `Preprocess/SurfaceFrameIslandFilter.cpp` | 1 | domain rejection | Preprocess rejection statistics. |
| `Preprocess/PassThroughPreprocessStage.cpp` | 1 | domain rejection | Preprocess input rejection facts. |
| `TrackingSession.cpp` | 1 | system error | Session processing failure summary. |
| `Map/SurfaceMap.h` | 1 | system error | Explicit unsupported mesh extraction. |
| `Init/HighestConfidencePoseInitializer.cpp` | 1 | domain rejection | No usable initial pose candidate. |
| `History/InMemoryFrameHistory.cpp` | 1 | domain rejection | Empty-history query returns `nullopt`, not a usable record. |
| `Coarse/LegacyRaycastParticleCoarseAligner.cpp` | 1 | degraded retry/projection | Coarse candidate diagnostic result. |
| `Backend/CudaBackend.cpp` | 1 | system error | CUDA frame preparation failure summary. |
| `Recovery/LegacyFeatureReLOCAdapter.cpp` | 1 | degraded retry/projection | Recovery candidate diagnostic result; ReLOC internals stay frozen. |
| `Validate/SurfacePoseValidator.cpp` | 1 | domain rejection | Validator decision carries the rejection fact. |

## Test-Only Fixtures

`tests/` contains 37 direct writers: `TrackingV3RejectingComponents.h` (10),
`TrackingV3PipelineRetryContract.cpp` (4), `TrackingV3PipelineBehaviorContract.cpp`
(3), `TrackingV3ResidentMapContract.cpp` (3), `TrackingV3WorkflowContract.cpp`
(3), `TrackingV3BackendResourceContract.cpp` (2),
`TrackingV3RecoveryPipelineContract.cpp` (2),
`TrackingV3RejectingComponentContract.cpp` (2),
`TrackingV3RelocPipelineContract.cpp` (2), `TrackingV3RuntimeRunnerContract.cpp`
(2), `TrackingV3SurfaceMapContract.cpp` (2),
`TrackingV3HistoryCommitContract.cpp` (1), and
`TrackingV3ReferenceStrategyContract.cpp` (1).

They are deliberate fixture payloads, not independent production owners. Do
not mass-migrate them; update only the fixture that protects the selected
production owner.

## Selected P1-2B Owner: Source-Driven Run Result

`SourceDrivenTrackingRuntime` is the smallest meaningful system-error owner:

- Its six writes all follow initialization, start, source, frame, empty-input,
  or stop failures. None is a domain rejection or a reusable tracking
  candidate.
- Its direct consumers reveal the leakage rather than a missing diagnostic
  channel: `SlamSample/SlamSample.cpp` logs `runtimeResult.value` after failure,
  while `TrackingV3ContractRunner.cpp` converts the failed runtime summary into
  another failed value and `TrackingV3RuntimeRunnerContract.cpp` asserts those
  values.
- `SlamSample` already has `diagnosticMetricsSink` and the typed error fields;
  P1-2B can stop reading a failed result value without adding a second
  diagnostics framework.

### P1-2B Result (Closed)

Target only the source-driven run-result contract:

1. Removed the six `failure.value = summary` writes in
   `SourceDrivenTrackingRuntime.cpp`.
2. `SlamSample` and `TrackingV3ContractRunner` now read a run summary only
   after successful `runtimeResult`; their failure paths use existing typed
   errors and existing facade/metrics diagnostics.
3. Replaced only the affected failure-value assertions in
   `TrackingV3RuntimeRunnerContract.cpp` with the explicit error/lifecycle
   facts that remain public.

This reduced production direct uses from 180 to 173. The two remaining
`TrackingV3ContractRunner.cpp` writes belong to its explicit rejecting-pipeline
fixture and are outside this owner boundary.

Non-target remained unchanged: no template redesign, no migration of map,
alignment, CUDA, or ReLOC owners, and no dataset run.

### Second P1-2B Result (Closed): TrackingFacade Input Gate

`TrackingFacade::processFrame` had two `InvalidInput` branches, one for each
input overload, that constructed a dropped `TrackingPipelineResult` solely to
write it into failure. They now return the typed `TrackingFacade` error
directly. `TrackingV3RuntimeRunnerContract` covers both idle overload calls:
each rejects without accepting input or processing a frame.

This reduced production direct uses from 173 to 171. `TrackingSession` ingress
failure is intentionally not included: it is the next distinct owner, not an
implementation detail of the facade's lifecycle gate.

### Third P1-2B Result (Closed): TrackingSession Ingress Failure

`TrackingSession::processFrame(FrameIngressInput, ...)` had one system-error
wrapper that converted a failed ingress result into a dropped
`TrackingPipelineResult` solely to assign it to `failure.value`. It now returns
the typed `TrackingSession` error directly, preserving the ingress code,
reason, and legacy code.

`TrackingV3RuntimeRunnerContract` installs the existing rejecting pipeline,
then supplies an invalid `width=0` ingress. It asserts `InvalidInput`, the
`TrackingSession` module, and unchanged processed-frame state without reading a
failure payload. The existing valid-ingress rejecting-pipeline fixture remains
unchanged because its failed pipeline payload belongs to that fixture owner.

This reduced production direct uses from 171 to 170. No normal pipeline
rejection, facade lifecycle gate, template, map, pose, CUDA, or ReLOC owner was
opened.

### Fourth P1-2B Result (Closed): SurfaceMap Default Mesh Unsupported

The default `SurfaceMap::extractMesh()` implementation represented a system
capability error (`NotImplemented`) by manufacturing an empty mesh result only
to assign it to `failure.value`. It now returns the typed error directly. The
error's module remains the backend `name()` and its reason still identifies
unsupported mesh extraction.

`TrackingV3CoreContract` calls this inherited default through a map that does
not override `extractMesh()`. It asserts only the typed code/module/reason and
does not read a failed mesh payload. No concrete surface map, projection
catch-up, CUDA output fusion, or ReLOC path changed.

This reduced production direct uses from 170 to 169.

## Backlog

- `PriorPoseFineAligner` and `LegacyOctreeTsdfBackend` are the largest owners;
  each needs a separate semantic audit, not a batch edit.
- CUDA map/cache/state owners remain outside P1-2B because this task does not
  reopen CUDA behavior.
- `LegacyFeatureReLOCAdapter` stays adapter-only; do not modify ReLOC internals.
- `BasicTrackingPipeline` null-input guard is now closed: after the
  source-driven runtime's `InvalidInput` reader boundary was made payload-free,
  the guard now directly returns its typed error. Its contract asserts no
  history/map/metrics/publisher/scheduler side effect and does not read a
  failed payload. This reduces production direct use count from 169 to 167.
- The remaining `BasicTrackingPipeline` payload writes represent normal
  pipeline rejection or degraded critical-projection replay. They are not
  follow-on cleanup for the null-input guard and require their own semantic
  owner audit before any migration.

### Reader Dependency Result (Closed): SourceDrivenTrackingRuntime InvalidInput

`SourceDrivenTrackingRuntime` now checks a failed `InvalidInput` pipeline
result before accessing its payload. It derives only `frameStatus` and
`frameCompleted=false` from the typed error, stops the facade, and publishes
the existing source summary. The non-`InvalidInput` branch continues to read
the payload because it represents the in-band domain rejection/degraded
outcome contract.

`TrackingV3RuntimeRunnerContract` exercises this branch with a pipeline that
returns typed `InvalidInput` without assigning a `TrackingPipelineResult`.
The runtime exits with the original reason, stops cleanly, and publishes the
source failure without reading the default payload.

This closes the reader prerequisite only. `BasicTrackingPipeline::process`
input-guard payload remains a new, separate writer owner; do not combine it
with this reader change or mass-migrate other pipeline failure payloads.

### Default Resident Output Projection Result (Closed)

`TrackingResidentMapBackend::projectOutputSurface()` is an explicit capability
error when a backend does not provide output projection. It now returns typed
`NotImplemented` directly and no longer manufactures an empty
`SurfaceMapMeshResult` in `failure.value`. The resident-map contract calls the
base default through a test backend and asserts only the typed error facts.

This is not CUDA output fusion work: concrete CUDA resident map behavior and
the `outputFusionProjection=false` product capability remain unchanged. The
change reduces production direct use count from 167 to 166.

### Point-Map Integrate Input Result (Closed)

`PointCloudSurfaceMap::integrate()` now returns typed errors for its four
input/system guards: missing frame, invalid pose, missing positions tensor,
and invalid positions layout. None has performed an update, so no
`SurfaceMapUpdateResult` is carried on failure. The surface-map contract
exercises missing frame, invalid pose, and missing positions while asserting
the map remains empty.

`PointCloudSurfaceMap::buildReference()` when empty remains unchanged. That
failed reference is a domain/fallback observation with useful reference facts,
not an integrate input error. The input-guard change reduces production direct
use count from 166 to 162.

### P1-2B Result (Closed): TrackingFusionSurfaceMap Extract-Mesh Preflight

The seven writers split into five partial-update workflow facts and two pure
extract-mesh preflight errors. The five retained writers (`389`, `498`,
`1444`, `1519`, and `1546`) carry a successful reference integration or the
caller-provided fallback update; they remain outside this slice.

The deferred-flush (`1347`) and async-drain (`1361`) branches had not produced
a mesh. Their only explicit value fields duplicated backend/status information
already represented by the typed failure. They now return the existing
code/module/reason directly. `TrackingV3FusionCadenceContract` injects one
deferred final-fusion failure and one async worker failure, asserting only the
typed error facts without reading a failed mesh payload. This reduces production
direct uses from 162 to 160.

### Generic Runtime Mesh-Failure Diagnostic Result (Closed)

`TrackingV3Runtime::getFusionData()` was a separate public-output diagnostic
reader: the production component graph binds `OutputFusionProjection` to
`legacyOctreeMap_`, not to `TrackingFusionSurfaceMap`, so it was not a reader
of the two preflight branches closed above.

It now treats failed mesh extraction as a typed diagnostic only: the failed path
logs code/module/reason and no longer reads `mesh.value`. A successful but empty
mesh may still log vertices/faces/integratedFrames because that payload is a
successful output fact, not a failed-value surrogate. The existing public API
contract covers the empty-session `GetFusionData(isMesh=true)` failure and
empty output. This removes the runtime failed-payload reader without changing
the remaining production writer count.

Validation: `TrackingV3ContractTest` built and passed, Release `SlamSample`
built and linked, and `git diff --check` passed with only existing CRLF
warnings. The three untracked P1 planning docs also passed
`git diff --no-index --check` whitespace review; exit code `1` was the expected
diff-present result.

### P1-2B Result (Evidence-Closed): TrackingFusionSurfaceMap Partial Update Facts

The five retained `TrackingFusionSurfaceMap` writes were audited as
partial-update workflow facts and were not migrated:

- `389`: dedicated tracking-reference map failure occurs after a successful
  `referenceUpdate`; the payload derives from `referenceUpdate.value` and
  records the failed tracking-reference backend/status while preserving the
  reference update fact.
- `498`: final fusion update failure occurs after a successful reference map
  update; the payload derives from `referenceUpdate.value` and records the
  failed fusion backend/status.
- `1434` and `1536`: async/deferred helper missing-frame preflight branches
  return the caller-provided `fallbackUpdate`. These helpers are private and
  are called from `integrate()` with `referenceUpdate.value`, so the payload is
  the already-completed reference/fallback state.
- `1509`: async worker failure returns the same caller-provided
  `fallbackUpdate`, preserving the current integrate call's reference/fallback
  facts while reporting the async failure code/reason.

These branches are different from the already-removed pure extract-mesh
preflight errors because a reference/fallback update fact exists before the
failure return. No C++ change was made, no test was added, and the remaining
production direct writer count stays at 160. Future producer-side owners such
as `LegacyOctreeTsdfBackend` and `PriorPoseFineAligner` remain separate backlog
work; if the team still wants to remove these retained writes, first open a
dedicated explicit partial-update/fallback carrier owner instead of deleting
the payloads in place.

### P1-2B Result (Evidence-Closed): PriorPoseFineAligner Candidate Diagnostics

`PriorPoseFineAligner.cpp` was audited as one owner boundary. Its 45 direct
`failure.value` uses are not 45 independent default-payload errors; they are
clustered around candidate and public diagnostic carriers:

- `refinePoseWithOrderedProjectiveGuide()`,
  `refinePoseWithOrderedReferenceIcp()`,
  `refinePoseWithLegacyIcpReference()`, `refinePoseWithSurfaceMap()`,
  `refinePoseWithPclGicp()`, and `refinePoseWithCandidates()` return failed
  `IcpRefinement` values that preserve attempted candidate facts such as
  residual, overlap, correspondence count, iteration, validity flags, and PCL
  decision/fallback status.
- `align()` explicitly reads those failed refinement payloads in
  `appendRefinementCandidate` via
  `makeAlignmentCandidateFromRefinement(..., refinement.value, status, source,
  options_)`, so removing the payloads would erase candidate publication and
  summary evidence rather than just a redundant error value.
- `alignCandidates()` reads `selected.value` when no candidates were published
  and returns the resulting candidate vector through `failure.value` on failed
  selection. This is the candidate-list diagnostic contract, not a system-error
  payload.
- `align()` public failure paths for missing initial pose, missing current
  frame, source-point collection failure, and final refinement failure all
  return an `AlignmentResult` that has already been recorded through
  `recordDiagnostic(...)`; these results feed the same candidate/diagnostic
  surface.

Therefore this owner is evidence-closed with no C++ change. The current
production direct `failure.value` count remains 160, including the 45
`PriorPoseFineAligner` uses. If the team later wants to remove these payloads,
that must start with a new explicit candidate/diagnostic carrier design instead
of deleting the failed-value assignments inside this owner.

### P1-2B Result (Evidence-Closed): LegacyOctreeTsdfBackend Diagnostics

`LegacyOctreeTsdfBackend.cpp` was audited as one owner boundary. Its 23 direct
`failure.value` writes are grouped as:

- `integrate()`: 6 failed `SurfaceMapUpdateResult` payloads carrying legacy
  backend, frame id, status, and integration counters for invalid input,
  initialization, point-image build, filtered-empty input, and legacy fusion
  refusal.
- `prepareDeferredFusion()`: 6 failed update payloads for deferred final-fusion
  preflight/build/filter failures, preserving backend/frame/status and the
  deferred update context before the queue entry is accepted.
- `flushDeferredFusion()`: 4 failed update payloads for initialization,
  empty queue, filtered-empty pending input, and deferred fusion refusal,
  preserving backend/status/pending-frame context.
- `buildReference()`: 6 failed `SurfaceMapReferenceResult` payloads preserving
  TSDF raycast reference source, quality/source-valid diagnostics, native-view
  state, and failure status.
- `extractMesh()`: 1 failed `SurfaceMapMeshResult` payload preserving legacy
  backend and integrated-frame output diagnostics when the legacy volume is not
  initialized.

The active reader evidence supports retaining these values. The legacy TSDF
contract asserts failed `integrate()` payload facts such as backend kind and
frame id. `TrackingFusionSurfaceMap::recordTsdfRaycastReferenceQuality()`
reads `reference.value.reference.quality` even for failed TSDF raycast
references, and the high-gate raycast contract asserts failed-reference
`sourceValidCount` is propagated into diagnostics/summary. Mesh failure
readers have already been narrowed to typed failure or success-only payload
paths; the remaining mesh payload is an output diagnostic fact, not a smoke
fix.

Therefore this owner is evidence-closed with no C++ change. The current
production direct `failure.value` count remains 160, including the 23
`LegacyOctreeTsdfBackend` uses. If a future slice wants to remove any of these
payloads, it should first add an explicit TSDF update/reference/output diagnostic
carrier rather than deleting the assignments inside this owner.

### P1-2B Result (Closed): SequentialSurfacePoseProvider Empty Vector Payloads

`SequentialSurfacePoseProvider.cpp` was audited as one owner boundary using the
case-sensitive production direct-use count. The owner started with 21 direct
`failure.value` writes under `rg 'failure\\.value'`; a case-insensitive
PowerShell search also reports `fallbackFailure.value`, but that line is not
part of the production direct-count convention.

Six empty vector failure payload writes were removed because they carried no
domain facts:

- `poseVectorFailure()` no longer writes `failure.value = {}`.
- `estimateCandidates()` no longer writes an empty vector on failed primary
  candidates.
- `estimateCandidatesPrimary()` no longer writes empty vectors for missing
  frame, first-frame failure, forced particle disabled, or particle fallback
  failure.

The downstream reader evidence is typed-error only: `SequentialMotionPriorEstimator`
returns a failed `MotionPriorCandidateSet` from `poseResults.code/module/reason`
and does not read failed vector values. The change therefore removes false
payload semantics without changing candidate selection, fallback ordering,
motion-prior policy, thresholds, LK, particle fallback, ReLOC, CUDA, or smoke
scope.

The remaining 15 direct writes are retained as pose diagnostics: failed
`RigidPoseEstimate` payloads preserve LK/ordered rigid candidate attempt facts
such as counts, residuals, and transforms, while failed `SurfacePoseResult`
payloads preserve request frame identity for fallback/preflight failures.

Validation: `TrackingV3ContractTest` built and passed, Release `SlamSample`
built and linked, and `git diff --check` passed. The production direct
`failure.value` count is now 154.

### P1-2B Result (Closed): SequentialMotionPriorEstimator Empty Candidate Set

`SequentialMotionPriorEstimator.cpp` had two empty failed
`MotionPriorCandidateSet` payload writes. Both were typed-error-only branches:

- missing motion-prior request frame;
- failed `poseProvider_.estimateCandidates(...)` conversion.

Neither branch carries candidate facts. The success path is the only path that
constructs `MotionPriorCandidateSet` from `poseResults.value`, while the failed
path forwards only code/module/reason/legacyCode. The two `failure.value = {}`
writes were removed without changing motion-prior policy, candidate generation,
fallback ordering, thresholds, LK, particle fallback, ReLOC, CUDA, or smoke
scope.

Validation: `TrackingV3ContractTest` built and passed, Release `SlamSample`
built and linked. The production direct `failure.value` count is now 152.
