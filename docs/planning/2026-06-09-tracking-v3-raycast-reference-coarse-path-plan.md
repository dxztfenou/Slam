# Tracking V3 Raycast-Reference Coarse Path Plan

Date: 2026-06-09

## Goal

Stop chasing individual RT outliers with validator gates and late fallback
arbitration. Restore the legacy principle that actually explains the gap:

```text
map/raycast reference -> coarse registration against that reference -> one fine alignment
```

The first implementation target is a V3-owned coarse-registration stage that
consumes `ReferenceResult`, produces an initial pose candidate, and feeds the
normal fine aligner. It must not be hidden inside `PriorPoseFineAligner`, and it
must not be a dataset-specific threshold patch.

## Cleanup Baseline

Code cleanup performed before this plan:

- rolled back the uncommitted Stage 157+ algorithm experiments in
  `src/TrackingV3`, `SlamSample`, and `tests`;
- kept the committed `RetainedSurfaceFrame` lifecycle fix from `HEAD`;
- kept matrix-runner infrastructure that makes V3 and legacy configs explicit;
- removed the already-rejected
  `quarantineAcceptedAfterDroppedUngroundedReference` option, default policy
  wiring, config parsing, and contract test.

The cleaned baseline is intentionally conservative: it removes the failed
state-quarantine path and avoids preserving the later continuity-only,
support-dominant, guide-anchor, provisional-ownership, and hidden
particle-reference ICP experiments.

## Non-Goals

- Do not inspect downstream projects.
- Do not port the global optimization worktree.
- Do not tune thresholds to rescue one dataset row.
- Do not modify ReLOC internals.
- Do not make `PriorPoseFineAligner` own more coarse-registration candidates.
- Do not keep large diagnostic PLYs beyond the requested TSDF mesh.

## Architecture

Current pipeline shape:

```text
Preprocess
FrameQuality
MotionPrior
ReferenceProvider
PoseInitializer
FineAligner
PoseValidator
Commit/MapUpdate
```

Target shape:

```text
Preprocess
FrameQuality
MotionPrior
ReferenceProvider
ReferenceCoarseAligner
PoseInitializer
FineAligner
PoseValidator
Commit/MapUpdate
```

The new stage is deliberately placed after `ReferenceProvider`, because the
root gap is that legacy runs particle rough registration against
`_dataForTrack._referFrame`, not against only the previous frame.

## Task 1: Add Coarse Alignment Boundary

Files:

- Create: `src/TrackingV3/Coarse/CoarseAligner.h`
- Create: `src/TrackingV3/Coarse/CoarseAlignmentTypes.h`
- Create: `src/TrackingV3/Coarse/NullCoarseAligner.cpp`
- Create: `src/TrackingV3/Coarse/NullCoarseAligner.h`
- Modify: `CMakeLists.txt`
- Modify: `tests/TrackingV3ContractTest.cpp`

Interface:

```cpp
struct CoarseAlignmentRequest {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    ReferenceResult reference{};
    Eigen::Matrix4f predictedPose = Eigen::Matrix4f::Identity();
    bool predictedPoseValid = false;
    MotionPriorSource predictedPoseSource = MotionPriorSource::None;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid = false;
};

enum class CoarseAlignmentSource : uint8_t {
    None,
    ReferenceParticle,
};

struct CoarseAlignmentResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    CoarseAlignmentSource source = CoarseAlignmentSource::None;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double confidence = 0.0;
    double roughResidual = 0.0;
    int correspondenceCount = 0;
    ReferenceSource referenceSource = ReferenceSource::None;
    int referenceFrameId = -1;
};
```

Contract:

- `NullCoarseAligner` returns `NotImplemented`.
- Pipeline must continue to work with `NullCoarseAligner`.
- No fallback policy or config behavior changes in this task.

## Task 2: Wire Coarse Result Into Pose Initialization

Files:

- Modify: `src/TrackingV3/Pipeline/BasicTrackingPipeline.h`
- Modify: `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- Modify: `src/TrackingV3/Init/PoseInitializerTypes.h`
- Modify: `src/TrackingV3/Init/HighestConfidencePoseInitializer.cpp`
- Modify: `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
- Modify: `tests/TrackingV3ContractTest.cpp`

Behavior:

- `BasicTrackingPipeline` receives `CoarseAligner&` after `ReferenceProvider&`.
- For each pose attempt, after reference selection and before
  `PoseInitializer`, call the coarse aligner with the selected `ReferenceResult`.
- If coarse succeeds, append it as a pose candidate to
  `PoseInitializerInput`.
- `HighestConfidencePoseInitializer` can select the coarse candidate exactly as
  it selects LK/particle candidates today.
- `FineAligner` remains a single fine alignment stage. It should not know
  whether the initial pose came from LK, previous-frame particle, or
  reference-particle coarse registration except through diagnostics.

Important constraint:

- Do not add a second fine-alignment attempt just because coarse succeeded.
  One coarse estimate should feed one fine ICP path.

## Task 3: Implement Legacy Raycast Particle Coarse Adapter

Files:

- Create: `src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.cpp`
- Create: `src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h`
- Prefer extracting shared conversion helpers from
  `src/TrackingV3/Align/PriorPoseFineAligner.cpp` into a small adapter helper
  if duplication becomes noticeable.
- Modify: `CMakeLists.txt`
- Modify: `SlamSample/SlamSample.cpp`
- Modify: `src/Interface/SlamInterface.cpp`

Adapter rule:

- Only run when `ReferenceResult` has:
  - `orderedReferenceFrame != nullptr`;
  - `orderedReferencePoseValid == true`;
  - a map-grounded source, first priority `ReferenceSource::TsdfRaycast`.
- Convert the selected reference frame and current frame to the legacy
  `PointImage` representation.
- Run `ParticleTrack::partical_track_teeth(referenceFrame, currentFrame, rt, frameId)`.
- Compose the world pose from `orderedReferencePose * currentToReference`.
- Report `roughResidual`, correspondence/support counts, and reference source.

This adapter borrows the legacy algorithmic principle, but it stays behind a V3
interface. It must not reintroduce legacy worker ownership or `TeethSLAM`
state into V3.

## Task 4: Remove Hidden Fine-Aligner Coarse Ownership

Files:

- Modify: `src/TrackingV3/Align/PriorPoseFineAligner.h`
- Modify: `src/TrackingV3/Align/PriorPoseFineAligner.cpp`
- Modify: `SlamSample/algPara.json`
- Modify: `SlamSample/SlamSample.cpp`
- Modify: `src/Interface/SlamInterface.cpp`
- Modify: `tests/TrackingV3ContractTest.cpp`

Change:

- Deprecate or remove `enableLegacyParticleReferenceInitialization` as an
  adoption path inside `PriorPoseFineAligner`.
- If temporary diagnostics are still needed, keep them disabled and label them
  as diagnostics only.
- The production path for reference-particle rough registration must be the new
  `CoarseAligner`, not a fine-aligner side channel.

## Task 5: Diagnostics Without Gate Creep

Files:

- Modify: `SlamSample/SlamSample.cpp`
- Modify: `src/Interface/SlamInterface.cpp`
- Modify: `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
- Modify: `tools/plot_world_pose_rt_comparison.py` only if needed for labels.

Add CSV/log fields:

- `coarseAttempted`
- `coarseUsed`
- `coarseSource`
- `coarseResidual`
- `coarseCorrespondenceCount`
- `coarseReferenceSource`
- `coarseReferenceFrameId`
- `coarseInitialToRefinedMm`
- `coarseInitialToRefinedDeg`

Do not add new accept/reject gates in this task. The diagnostic question is:

```text
Did reference-based coarse registration give fine ICP a legacy-like basin?
```

## Task 6: Verification Slices

Build and contract:

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
```

Focused V3-vs-legacy runs:

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe `
  --v3-config D:\code\slam-refactor\SlamSample\algPara.json `
  --legacy-config D:\code\slam-refactor\SlamSample\algPara.json `
  --output-root dist\tracking-v3-raycast-reference-coarse-stage1 `
  --datasets bareEquip03_upper bareEquip04_upper bareEquip02_lower `
  --ranges 201_500 301_600 `
  --prune-extra-ply `
  --timeout-sec 600 `
  --finish-timeout-ms 600000
```

Primary diagnostic windows:

- `bareEquip03_upper 201_500`, especially sourceIndex `261..265` and later
  adjacent outliers;
- `bareEquip04_upper 301_600`, as a strict adjacent control;
- `bareEquip02_lower 201_500`, because it remains a clear lagging row.

Required report for each focused row:

- V3/legacy valid pose counts and V3-only missing spans;
- common valid frames;
- direct RT mean/p95/max;
- adjacent relative RT mean/p95/max;
- first adjacent threshold hit;
- top outlier;
- coarse diagnostics at the outlier frame:
  reference source, coarse source, rough residual, correspondence/support,
  fine residual, and whether ReLOC was involved in legacy.

## Acceptance Criteria

The first implementation should be considered promising only if:

- reference-particle coarse attempts occur against map/raycast references, not
  previous raw frames;
- fine ICP receives a coarse initial pose near legacy's basin on the known
  `03_upper 201_500` failure window;
- V3 does not increase candidate/retry explosion relative to the cleaned
  baseline;
- adjacent relative RT improves on the target row without regressing the control
  rows into new large adjacent splits;
- no new dataset-specific thresholds are added.

## Stop Rule

If the new coarse stage cannot improve the basin on the focused windows after
one implementation pass, stop and inspect reference generation quality:

- was `ReferenceSource::TsdfRaycast` available?
- did it have enough raw support?
- was `orderedReferenceFrame` actually the raycast/map reference?
- was the predicted pose too far for raycast reference generation?

Do not respond by adding another validator gate.
