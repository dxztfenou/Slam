# Tracking V3 Active Findings

> Lightweight findings only. Detailed historical notes live in
> `docs/planning/archive/2026-05-19-tracking-v3/`.

## Confirmed Facts

- Legacy `0..400 step=2` world RT is a usable reference answer: the exported rigid transforms were previously checked as mathematically valid.
- Legacy `0..400` reference has `201` input rows, `176` accepted world poses, `25` missing poses, and `FinalFusionFront.ply` covers the full dental arch.
- V3 can run the same long segment, but its committed pose/reference chain still falls short of legacy. The fixed current output is `TrackingV3OctreeTsdfFusionMesh.ply` under `current_v3`.
- Default V3 long-run behavior improved after Stage 139, but pose alignment still drifts: latest alignment had `commonRows=176`, `commonAcceptedRows=137`, `acceptedAvgRel=15.825mm`, and `maxRel=42.725mm`.
- The dominant technical problem remains reference/history grounding and pose commit semantics, not lack of another generic ICP/GICP candidate.

## Negative Or Non-default Experiments

- TSDF raycast adoption experiments increased adopted candidates but worsened pose path and/or mesh thickness; keep global adoption disabled by default.
- Ungrounded-reference pose-update gating default-on collapsed coverage to a very small accepted set; keep it opt-in only.
- `allowMapProjectiveReferenceRescue=true` was a controlled negative experiment on `0..400`; it produced worse coverage and mesh quality than the default run.
- PCL/GICP large-update recovery helped the earliest frame split when constrained to grounded references, but it did not solve late long-segment drift.

## Current Working Hypothesis

V3 still loses continuity when grounded guide/map/TSDF references are unavailable or rejected, then raw point-map fallback can sustain plausible temporary refined poses without producing a legacy-like committed pose chain. The next C++ work should focus on that reference/validator boundary.

## 2026-05-19 Stage 139 Evidence

- Confirmed a TSDF raycast hard-gate bug in `SlamSample`: `fusion.fusionLimitNum=3000` had been reused as `LegacyOctreeTsdfBackendOptions::minRaycastReferenceValidCount`. This mixed fusion admission with TSDF reference raw-source support. The gate now stays under `trackingV3.legacyOctreeTsdf.minRaycastReferenceValidCount`, while `trackingV3.reference.minTsdfRaycastReferenceValidCount` remains the reference quality gate.
- Latest default V3 run on `0..400 step=2` after the hard-gate fix produced `accepted=155`, `fusion eligible/integrated=148`, `tsdfRaycastCandidate=201`, `tsdfRaycastReference=0`, `raycastRefSuccess=124`, `raycastRefFailure=77`, and `TrackingV3OctreeTsdfFusionMesh.ply` with `144676` vertices / `272257` faces / PCA `48.498 x 36.548 x 28.150`.
- Strict `legacyTsdfReferenceRescue` did not change reference adoption because TSDF candidates still failed overlap / point-map comparison. A relaxed rescue experiment adopted TSDF raycast references (`tsdfRaycastReference=28`) but collapsed coverage (`accepted=5`, `integrated=2`, mesh `5590` vertices), so blindly enabling TSDF adoption is a negative path.
- The long fracture now concentrates at frames `106..137`: legacy accepts most of this interval, but V3 rejects every frame in the interval. At frame `106`, guide-frame reference has usable local support (`guideValid=1174`, `guideOverlap=0.625`, `guideStepMm=2.373`) but loses to point-map (`guideDecision=pointMapBetter`), then point-map alignment is rejected as high residual. This supports the current root cause: point-map fallback quality is over-dominating grounded guide reference in the recovery segment.

## 2026-05-19 Design Conformance Review

- Current Tracking V3 work is still aligned with the high-level design: public API remains outside V3 internals, the active path is a pipeline with explicit stage interfaces, and core contracts such as `TrackingStatusCode`, `SurfaceFrame`, `ReferenceProvider`, `MotionPriorEstimator`, `FineAligner`, `PoseValidator`, `ReLOCAdapter`, `OptimizationScheduler`, `ComputeBackend`, and `LegacyOctreeTsdfBackend` exist.
- The strongest alignment point is that current Stage 139 is working on reference/history grounding, which matches the design requirement that tracking remain map-to-frame and that raycast be treated as a replaceable reference-provider implementation rather than a hardcoded core.
- `PointImage` / `RangeImage` references inside V3 are still concentrated in adapter/backend surfaces such as `LegacyPointImageSurfaceAdapter`, `LegacyRangeImageSurfaceAdapter`, and `LegacyOctreeTsdfBackend`; this is acceptable by the design boundary as long as those types do not become canonical V3 pipeline data.
- ReLOC internals remain frozen. V3 uses `ReLOCAdapter` / `NullReLOCAdapter` boundaries and does not modify `src/ReLOC`; this matches the architecture review.
- The main remaining design gap is not architectural direction but incomplete algorithm replacement: there is no real `LkMotionPrior` implementation yet. Current `SequentialMotionPriorEstimator` delegates to `SurfacePoseProvider`; this is acceptable for the current reference-grounding stage, but it must not be mistaken for the final LK-prior design.
- Another guardrail: controlled PCL/GICP and map-projective/TSDF rescue switches are acceptable only as bounded reference/align experiments. They would become design drift if enabled globally to chase visual output without evidence.

## 2026-05-19 Controlled Fallback Policy

- A staged fallback path is a valid compromise if it stays behind the same module boundaries as the V3 pipeline. The fallback should be a pluggable implementation choice, not a hidden branch that revives the old worker/manager chain.
- Good fallback candidates are the module-level adapters that already have a clean contract: `ReferenceProvider`, `MotionPriorEstimator`, `FineAligner`, and `ReLOCAdapter`. These can select a legacy-backed implementation when a new implementation is repeatedly failing or is still under validation.
- Bad fallback candidates are the architectural invariants: public API compatibility, `SurfaceFrame` / `SurfaceStorage`, pipeline/session/lifecycle, history commit semantics, `TrackingStatusCode`, and logging schema. Those must not flip back to the old chain.
- The fallback must be explicit in config and diagnostics. A run should clearly say it is in degraded / legacy-backed mode, so comparison with the pure V3 path remains honest.
- The fallback should be temporary and measurable. If a module keeps falling back for a long time, that means the module is not ready yet, not that the old path has become the new default.

## 2026-05-20 Stage 139 PCL/GICP Recovery Evidence

- Frame 110 showed the precise failure mode: internal ICP found good geometry but exceeded the initial-pose update guard, then the aligner returned the initial pose and validator rejected it as `HighResidual`. The mature PCL/GICP candidate on the same frame had much better residual / overlap / correspondence and could be used as a bounded recovery candidate.
- The implemented recovery is not global `adoptPclGicp=true`. It only adopts PCL/GICP when internal ICP is a large-update case, PCL/GICP improves residual enough, overlap / correspondence remain strong, candidate update is bounded, and final pose step from the last accepted pose is bounded.
- A first smoke after wiring the branch exposed an implementation error: PCL/GICP was selected but the final large-update guard still reverted to the initial pose. After fixing that guard, the same `0..400 step=2` V3-only run improved materially: `historySize=190`, validator accepted `190`, fusion integrated `182`, and frames `110..119` became accepted.
- Latest V3 TSDF mesh: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `183916` vertices / `347181` faces / PCA `48.724 x 36.724 x 28.179`.
- Fixed legacy reference remains unchanged: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare\FinalFusionFront.ply`, previously recorded as `106118` vertices / `202666` faces / PCA `69.724 x 54.299 x 29.838`.
- Remaining gap: V3 mesh coverage and PCA extents are still smaller than legacy even after the accepted/fusion break around 110 improved. The next evidence-led target should be late/remaining skipped intervals and reference source distribution, not another blind registration toggle.

## 2026-05-20 RT-Only Alignment Evidence

- Rechecked the fixed `0..400 step=2` CSV outputs without using PLY evidence. Legacy has `201` input rows, `176` rows with `hasWorldPose=1`; V3 has `201` refined rows and `190` accepted rows. Common legacy-valid plus V3-accepted rows: `168`.
- The determinant / orthonormality check only proves each row is a plausible rigid transform; it does not prove that legacy and V3 share the required world coordinate anchor. The required comparison contract is a world RT list, such as the old `compare_rt_poses.py` format, where each accepted frame pose is directly comparable by `frameId`.
- Raw absolute RT values are not directly comparable because legacy's first valid world pose is frameId `4` / sourceIndex `6`, while V3 starts accepting from frameId `1` / sourceIndex `0`. The useful comparison is relative motion between common accepted frame pairs.
- Relative RT comparison shows V3 is not tracking legacy closely enough: over `167` common-pair steps, average relative translation disagreement is `2.234mm`, median `1.283mm`, p90 `5.185mm`, max `13.955mm`; average relative rotation disagreement is `1.847deg`, max `14.513deg`.
- Using a soft threshold of relative translation `>2mm` or rotation `>5deg`, first divergence is frameId `12` / sourceIndex `22` on pair `10->12`; first adjacent-frame divergence is frameId `13` / sourceIndex `24` on pair `12->13`.
- Using a stronger threshold of relative translation `>5mm` or rotation `>5deg`, first clear adjacent divergence is frameId `17` / sourceIndex `32` on pair `16->17` (`6.853mm`, `3.532deg`; legacy step `1.982mm`, V3 step `5.404mm`).
- Strong RT outliers are not periodic. V3 rejected frames cluster at `4..6`, `11`, `33..38`, and `120`; strong relative RT outliers appear at frameIds `17, 32, 39, 92, 108, 110, 111, 113, 115, 118, 121, 127, 144, 153, 173, 189, 192, 196, 198`. Gap distributions are mixed, not every fixed `N` frames.
- The most suspicious pattern is bursty reference/pose instability, especially around sourceIndex `214..242` and late `376..396`, not a timer-like or step-loop periodic drop.

## 2026-05-20 World-RT Output Contract Correction

- Rechecked the old script `D:\code\slam\.agent\scripts\compare_rt_poses.py`: it expects text blocks `Frame <id>:` followed by 12 floats, parsed as `R(3x3)+t`, and compares same-frame world translations directly. It does not perform gauge alignment.
- Rechecked the old C++ dump guarded by `DEBUG_DUMP_RT_TXT` in `ContinuousRegistrationWithKeyframe.cpp`: the dumped world pose is `worldPose = print_rt * originalPose`, i.e. the current optimization delta applied to the original frame pose, not a local frame-to-frame delta.
- Added C++ diagnostic exports in `SlamSample`: V3 now writes `TrackingV3WorldPoseDiagnostics.csv` with the same world-pose columns as legacy, and `TrackingV3WorldPoses.txt` in the old script format. Future legacy runs also write `LegacyWorldPoses.txt`; the fixed current `legacy_compare` was not rerun.
- Fresh V3-only `0..400 step=2` run generated `TrackingV3WorldPoseDiagnostics.csv` with `201` rows, `190` world poses, `11` missing rows (`4..6`, `11`, `33..38`, `120`), and cumulative accepted-pose translation `501.672mm`.
- Under the strict world-RT direct-compare contract, legacy and V3 are already different at the first common comparable frame: frameId `7` / sourceIndex `12` has `7.577mm` translation disagreement and `2.038deg` rotation disagreement. All `168` common world-pose rows exceed `5mm` translation difference; average direct translation disagreement is `31.955mm`, p90 `60.147mm`, max `69.569mm`.
- The first-order mismatch is not periodic loss. It begins with incompatible accepted/missing sets: legacy misses `1..3` while V3 accepts them, legacy has poses for `4..6` while V3 rejects them, so the first common comparable frame is only `7`.

## 2026-05-20 World-RT Text Script Recheck

- Re-ran a script-level comparison using the old parser from `D:\code\slam\.agent\scripts\compare_rt_poses.py`. The fixed `legacy_compare` directory does not currently contain `LegacyWorldPoses.txt`, so a temporary script-format text file was generated from the existing `LegacyWorldPoseDiagnostics.csv`; legacy itself was not rerun.
- Parsed pose counts: V3 text `190`, legacy text `176`, common frame ids `168`. This matches the CSV counts and confirms `TrackingV3WorldPoses.txt` is parseable by the old workflow.
- Direct same-frame world-RT comparison confirms a clear mismatch from the first common frame: frameId `7` / sourceIndex `12`, translation disagreement `7.577297mm`, rotation disagreement `2.038588deg`.
- Across common world poses, direct translation disagreement averages `31.954683mm`, median `34.959875mm`, p90 `60.147164mm`, max `69.569256mm`; `162/168` common rows exceed `5mm`. Direct rotation disagreement averages `34.163732deg`, p90 `56.204351deg`, max `62.759281deg`.
- Accepted/missing mismatch remains the first root symptom: legacy missing frame ids are `1,2,3,9,11,35,38,89,91,98,104,105,107,112,114,135,143,167,177,179,180,181,182,188,201`; V3 missing frame ids are `4,5,6,11,33,34,35,36,37,38,120`.
- Relative-pair comparison remains useful only as secondary context: first strong adjacent relative divergence is pair `16->17` / sourceIndex `32` with `6.852660mm` translation disagreement and `3.532157deg` rotation disagreement. Strong relative outliers are bursty (`17,32,39,92,108,110,111,113,115,118,121,127,144,153,173,189,192,196,198`), not periodic.

## 2026-05-20 Start-Anchor / Accepted-First-Frame Fix

- The legacy/V3 start mismatch was confirmed to be an accepted-first-frame mismatch, not a transform math problem. Legacy only writes world RT after `_rtRecord` receives a frame; on the fixed `0..400 step=2` reference, the first valid legacy world RT is `frameId=4 / sourceIndex=6 / rtRecordIndex=0 / initial`.
- Before the fix, V3 accepted low-point bootstrap frames `1..3` into history/world RT because `SurfacePoseValidator` checked `minFrameValidRatio` but not an absolute valid-point threshold. Fusion eligibility later skipped those same frames as `insufficientPoints`, so history/world-pose and fusion/map anchors diverged.
- The C++ fix adds `SurfacePoseValidatorOptions::minFrameValidPointCount`, defaulted in `SlamSample` from `fusionEligibility.minValidPointCount`. Low-point bootstrap frames are now rejected before history, motion prior, reference map, or world-RT export can treat them as accepted.
- Fresh V3-only `0..400 step=2` smoke after the fix: `TrackingV3WorldPoseDiagnostics.csv` now has first valid V3 world RT at `frameId=4 / sourceIndex=6 / rtRecordIndex=0`, matching legacy exactly at the start (`0.0mm` translation difference on the first common frame).
- Latest V3 start-gated run metrics: validator `accepted=164`, `rejected=37`, `lowFramePoints=8`; fusion eligibility `evaluated=164`, `eligible=164`, `skipped=0`, `integrated=164`, `eligibleFrames=4-10;12-32;40-90;92-99;101-104;106-109;132-187;189-201`.
- Latest V3 TSDF mesh after the start-anchor fix: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `140815` vertices / `266015` faces / PCA `53.943 x 42.913 x 24.733`.
- Remaining problem is no longer start anchor. V3 still misses `110..131` and has fewer common accepted world poses than legacy (`164` V3 poses vs `176` legacy poses, `150` common frame ids), so the next target should be mid-segment reference/pose continuity.

## 2026-05-20 Dense / Residual / Bootstrap Probe Follow-up

- Dense nearest-neighbor sampling did not close the RT gap. With `maxSourcePoints=8000`, `maxReferencePoints=30000`, and `pclGicpMaxReferencePoints=30000`, V3 still diverged at the first real motion after the shared anchor: `frameId=5 / sourceIndex=8` differed from legacy by about `9.751mm` and `7.502deg`.
- The same frame shows the core correspondence-model gap: legacy recorded about `19792` correspondences and residual `0.018766`, while V3's nearest-neighbor / PCL-GICP recovery accepted a much larger update with only about `2584` correspondences and residual around `0.201476`.
- Switching candidate comparison to point-to-plane RMS and tightening PCL/GICP recovery reduced bad large-update acceptance, but then exposed a mid-run bootstrap bug: zero-geometry / identity frames could be accepted as bootstrap after the run had already started.
- The bootstrap fix is valid: `SurfacePoseValidator::isBootstrapFrame` and `BasicTrackingPipeline` now only allow bootstrap behavior before any accepted pose exists. After this correction, the current nearest-neighbor path collapses to the first valid pose when bad point-to-point fallback is disabled.
- Disabling point-to-point fallback avoids accepting the early wrong motion, but pure point-to-plane nearest-neighbor alignment cannot progress on the real segment. This is an architectural signal, not a threshold issue.
- Current conclusion: the remaining RT divergence is caused by the aligner/reference correspondence model. Legacy succeeds because it uses ordered/projective correspondence against a raycast / image-domain reference with tens of thousands of correspondences; V3's nearest-neighbor point-cloud path is underconstrained on this data.
- Next C++ direction: implement an explicit, config-visible legacy-backed or projective `FineAligner` path behind the V3 `FineAligner` interface. Keep `PointImage` / `RangeImage` inside the adapter/backend boundary and keep the old worker/manager chain out of V3 core.

## 2026-05-20 Camera / Ordered-Fallback / Normalized Point-To-Plane Evidence

- V3 smoke now preserves the legacy camera model instead of letting JSON defaults silently change the projective/ordered correspondence geometry. `TRACKING_V3_SURFACE_CAMERA_MODEL` confirms the runtime camera口径, and `TrackingLogSchema.md` documents `SurfaceCameraModel` / `MotionPriorOptions` as run-level summaries.
- A controlled default-on test of `SequentialSurfacePoseProviderOptions::enableOrderedRigidFallback` was negative: accepted coverage dropped to `127` frames and the missing span expanded to `110-175`. Keep ordered-rigid fallback disabled by default until the rough prior is proven against legacy RT.
- `PriorPoseFineAligner` now uses legacy-style centroid and scale normalization in its point-to-plane solve. This improved numerical behavior, but the latest normalized point-to-plane run still differs from fixed legacy by direct world-RT averages of about `18.45mm` translation and `11.69deg` rotation over `149` common rows.
- Frame `5` remains off by about `9.161mm / 7.899deg` even after the camera-model and point-to-plane math fixes. That means the next likely gap is the coarse prior / ordered projective tracking stage, not just fine-aligner numerical scaling.
- Legacy uses `ParticleTrack::partical_track_teeth(...)` before fine ICP in `src/Core/TeethSlam.cpp`; current V3 coarse prior is still `SequentialMotionPriorEstimator` backed mainly by `SequentialSurfacePoseProvider` LK / constant-velocity behavior. The next code reading should compare these paths before changing thresholds.

## 2026-05-20 Legacy Particle Prior Adapter Evidence

- Added a config-visible legacy particle fallback behind `SequentialSurfacePoseProvider`, but kept it default-off after testing. The adapter constructs legacy `PointImage` only inside the pose-provider boundary and records `poseParticle` / `poseLastParticleResidual` in the run summary, so it does not move `PointImage` back into V3 core.
- The adapter now treats the old `ParticleTrack` stdout-only failure as a real failure when it returns identity with zero residual. This prevents a failed particle run from being accepted as a valid identity prior.
- A contract test covers the intended fallback order: when LK cannot produce a prior and `enableLegacyParticleFallback=true`, `ParticleFallback` is tried before `ConstantVelocity`.
- Controlled V3 smoke with `enableLegacyParticleFallback=true` was negative. It used `poseParticle=29`, but dropped to `126` accepted world poses, expanded the missing span to `110..175`, and produced `TrackingV3OctreeTsdfFusionMesh.ply` with `80843` vertices / `152488` faces / PCA `61.971 x 27.698 x 25.690`.
- That same particle-enabled run still did not fix the first real divergence: frame `5` remained `ConstantVelocity` and stayed about `9.161mm / 7.899deg` away from legacy. Therefore this is not the right default route.
- The follow-up default-off V3 smoke is the current output to inspect: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `101204` vertices / `189011` faces / PCA `60.120 x 45.701 x 30.261`, with `163` V3 world poses and `157` TSDF-integrated frames.
- Direct world-RT comparison for the default-off latest smoke remains unchanged in the first split: first common frame `4` matches exactly, frame `5` differs by about `9.161mm / 7.899deg`; across `149` common poses, average direct disagreement is about `18.445mm / 11.692deg`.
- Root-cause refinement: simply putting `ParticleTrack` into the sequential prior against the previous raw accepted frame is not mathematically equivalent to legacy. Legacy particle tracking operates against the current raycast/reference frame before fine ICP. The next useful C++ target should be a legacy-backed/projective alignment path using the selected ordered reference, or a reference-provider output that exposes the correct ordered raycast/reference image to `FineAligner`.

## 2026-05-21 Stage 139 Selected Ordered Reference Implementation

- The next C++ change targets the confirmed gap between `LegacyOctreeTsdfBackend` and `PriorPoseFineAligner`: the backend already builds an ordered TSDF raycast `PointImage`, but only exposed it as a point-cloud map to V3 alignment.
- The implementation direction is to convert the raycast output immediately into an owned V3 `SurfaceFrame` snapshot at the backend boundary, attach it to `ReferenceResult`, and let `PriorPoseFineAligner` prefer that selected ordered reference before falling back to `lastAcceptedFrame`.
- This preserves the design boundary: old `PointImage` remains inside the legacy TSDF backend, while V3 core sees only `SurfaceFrame` / `ReferenceResult`.
- The default long-segment smoke still leaves TSDF raycast adoption/rescue disabled, so this C++ slice does not change the default mesh by itself. It prepares the selected-reference/projective route for the next controlled TSDF rescue/adoption experiment instead of silently changing default policy.

## 2026-05-21 Stage 139 Recovery Flag / Reference Boundary / Deferred TSDF Rescue

- Fixed a validator-to-fusion consistency bug: validator-grounded large-update recovery is now surfaced through `TrackingDecision::largeUpdateRecoveryUsed`, and `BasicTrackingPipeline` uses that decision-level flag when building `SurfaceMapIntegrationRequest`. Before this, frame `106` could be accepted into history/world RT but skipped by TSDF fusion as `largePoseUpdate`, creating a history/reference/fusion mismatch.
- After the recovery flag sync, the V3 smoke had fusion eligibility `skipped=0` and frame `106` entered TSDF fusion. This removes one false discontinuity source, but it does not solve the remaining world-pose break around `107..136`.
- Cleaned up selected ordered-reference semantics: `PriorPoseFineAligner` no longer implicitly falls back from ordered/projective alignment to `lastAcceptedFrame` when the selected `ReferenceResult` did not provide an ordered reference. `TrackingFusionSurfaceMap` now attaches an explicit ordered reference only when a guide-frame reference is selected.
- This boundary change exposed the real point-map fallback weakness. `pointMap` frames no longer secretly use stale `legacyProjective` data; rejected frames `111..135` are now mostly genuine point-map residual / overlap / correspondence failures.
- Implemented deferred TSDF rescue semantics: enabling `allowTsdfRaycastReferenceRescue` now defers a viable TSDF raycast candidate until before point-map fallback, instead of immediately adopting TSDF over earlier grounded references. If another reference is selected, the pending TSDF candidate is still counted as `adoptionDisabled`.
- Latest default-policy V3 smoke remains default-off for TSDF rescue/adoption: `historySize=162`, validator `accepted=162/rejected=39`, fusion `integrated=162/skipped=0`, missing world poses `1-3;11;91;100;105;107-136;188;195`, `guideFrameReference=117`, `pointMapFallback=84`, `tsdfRaycastReference=0`, mesh `101396` vertices / `188969` faces / PCA `61.075 x 48.980 x 30.051`.
- Current root cause after these fixes: the accepted-vs-fused mismatch is gone, and stale ordered-reference leakage is gone. The remaining break is a true selected-reference / correspondence-model problem. The next C++ work should test controlled TSDF/map-projective rescue or implement a proper ordered/projective map-to-frame reference behind the V3 interfaces, not revive stale guide leakage or pile on generic ICP variants.

## 2026-05-21 Stage 139 Pipeline TSDF Retry Experiment

- A controlled run using existing `legacyTsdfReferenceRescue` before pipeline retry adopted TSDF references (`tsdfRaycastReference=43`) but did not shorten the main break: V3 still missed `107..136`, with `historySize=163`, fusion `integrated=163`, and mesh `99460` vertices / `185369` faces / PCA `61.869 x 46.597 x 29.684`.
- Added an explicit pipeline experiment switch, `trackingV3.pipeline.retryRecoverableWithTsdfRaycastReference`, so a recoverable validator reject can request the same frame again with `ReferenceSource::TsdfRaycast`. This stays behind `BasicTrackingPipelineOptions` and is default-off.
- The pipeline retry experiment was negative when forced on with the TSDF rescue config: `historySize` dropped to `127`, missing span expanded to `110..175`, and mesh shrank to `81868` vertices / `152073` faces / PCA `64.790 x 26.759 x 24.809`.
- The negative result is important: accepting same-frame TSDF retry poses after a validator reject can poison the next accepted history anchor. Therefore `legacyTsdfReferenceRescue` must not automatically enable pipeline retry; retry remains an explicit diagnostic switch only.
- Latest default-policy output after restoring the fixed `current_v3` directory: `historySize=162`, validator `accepted=162/rejected=39`, fusion `integrated=162/skipped=0`, missing world poses `1-3;11;91;100;105;107-136;188;195`, and `TrackingV3OctreeTsdfFusionMesh.ply` has `101385` vertices / `188969` faces / PCA `61.074 x 48.980 x 30.051`.
- Current next target is still not another fallback toggle. The code now proves that the break is downstream of reference arbitration and cannot be fixed by retrying TSDF after validation reject. The next implementation should focus on why the selected ordered/projective candidate around the break produces wrong pose updates, especially the rough prior / projective solve and validator thresholds around frames `106..110`.

## 2026-05-21 Stage 139 Grounded Recovery Gate Probe

- Frame `106` remains a suspicious accepted bad anchor in the default run: V3 accepts it with guideFrame / legacyProjective, but direct same-frame world translation differs from legacy by about `19.336mm`. Its `initToRefinedMm` is about `28.372mm`; validator accepts it through grounded-reference large-update recovery because the final step from the last accepted pose is below the default `16mm` grounded gate.
- A controlled config with `trackingV3.poseValidator.maxGroundedReferencePoseUpdateTranslationMm=9.0` was negative. It prevented too much recovery, collapsed accepted coverage to `91` poses, expanded missing frames to `105-106;108;110-201`, and shrank the TSDF mesh to `57531` vertices / `108747` faces / PCA `56.842 x 26.920 x 22.808`.
- Therefore the remaining issue is not solved by globally tightening grounded recovery. The bad `106` anchor must be addressed at the quality/source of the ordered/projective candidate or by a more specific recovery gate, not by a blunt validator threshold.
- After the negative gate probe, the fixed `current_v3` directory was restored with the default config. Latest main mesh: `TrackingV3OctreeTsdfFusionMesh.ply`, `101393` vertices / `188969` faces / PCA `61.075 x 48.978 x 30.051`, with missing world poses still `1-3;11;91;100;105;107-136;188;195`.

## 2026-05-21 Stage 139 Reference-Bound Particle Initialization

- Implemented a config-visible legacy particle rough initialization inside `PriorPoseFineAligner`, behind `trackingV3.fineAligner.enableLegacyParticleReferenceInitialization`. It only runs for weak priors (`ConstantVelocity` or `None`) and only when the selected reference explicitly carries `orderedReferenceFrame / orderedReferencePose`; temporary `PointImage` construction stays inside the fine-aligner adapter boundary.
- Added diagnostics for this path: `legacyParticleReferenceAttempted/Used/Failed`, residual, update size, runtime summary counts, and fine-aligner option logging. The contract test now proves a selected ordered reference can invoke and use this reference-bound particle initialization before projective alignment.
- Controlled V3-only smoke with the switch enabled was negative even though the path executed: `alignLegacyParticleReferenceCandidate=29`, `alignLegacyParticleReference=22`, `alignLegacyParticleReferenceFailed=7`, `historySize=131`, fusion `integrated=130`, missing world poses expanded to `110-168`, and `TrackingV3OctreeTsdfFusionMesh.ply` shrank to `85262` vertices / `160009` faces / PCA `60.077 x 29.022 x 24.517`.
- The negative result means old particle rough against the selected ordered reference is available as an explicit diagnostic/fallback experiment, but should remain default-off. It can poison anchors when enabled globally, so the next work should inspect per-frame cases where it was used versus legacy RT before considering any narrower gate.
- Restored `current_v3` with the default config after the negative experiment. Latest default-policy output has `historySize=162`, validator `accepted=162/rejected=39`, fusion `integrated=162`, missing world poses `1-3;11;91;100;105;107-136;188;195`, and mesh `101381` vertices / `188969` faces / PCA `61.074 x 48.979 x 30.052`.

## 2026-05-21 Stage 139 Segmented 0..400 Comparison

- Ran four standalone source-index segments, each with its own legacy and V3 output: `0..100`, `101..200`, `201..300`, and `301..400` at `step=2`. Outputs are under `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\`.
- Segment `101..200` is the cleanest local pass: legacy mesh `38446` vertices / `73075` faces / PCA `46.247 x 20.966 x 20.102`; V3 mesh `38532` vertices / `73085` faces / PCA `45.438 x 20.475 x 20.412`. Direct same-frame world RT over `47` common accepted poses averaged `2.117mm / 1.501deg`, with no row above the `5mm or 5deg` threshold.
- Segment `201..300` is the decisive local failure: legacy produced `45` world poses and a mesh `37733` vertices / `70072` faces / PCA `41.857 x 21.909 x 19.989`, while V3 produced only `8` world poses, missed frame ids `9-50`, and its TSDF mesh collapsed to `5327` vertices / `9551` faces / PCA `19.063 x 16.030 x 10.990`.
- The `201..300` result means the main long-run fracture around full-run frame ids `107..136` is not only cumulative drift from earlier frames. When the problematic area is started as its own segment, V3 still loses tracking after source index about `217`.
- Segment `0..100` has close mesh extents but still shows early RT disagreement: legacy `24852` vertices / `47047` faces / PCA `30.116 x 28.842 x 13.269`; V3 `27957` vertices / `52226` faces / PCA `30.306 x 29.131 x 13.024`; first direct RT threshold hit is frame id `5` at about `9.170mm / 7.886deg`.
- Segment `301..400` produces a plausible-sized V3 mesh but RT is not close enough: legacy `31488` vertices / `57541` faces / PCA `43.172 x 27.357 x 21.340`; V3 `35322` vertices / `65449` faces / PCA `38.316 x 27.643 x 20.918`; direct same-frame world RT averaged `16.848mm / 8.841deg`, first threshold hit frame id `3`.
- V3 reference-source distribution in the standalone segment failure is strongly different: `201..300` selected `pointMap=44` and `guideFrame=6`, while the locally healthy `101..200` selected `pointMap=14` and `guideFrame=36`. Next C++ investigation should focus on why the `201..300` data quickly falls back to point-map and then cannot recover ordered/projective map-to-frame tracking.

## 2026-05-21 Stage 139 `s201_300` Breakpoint Diagnosis

- User visual review confirmed the segment split: `s000_100` and `s101_200` are visually close, `s301_400` has lower-priority noise, and `s201_300` is the decisive mismatch to investigate first.
- Rechecked `s201_300` CSVs. V3 frames `1..8` are close to legacy (`avgT=0.419mm`, `maxT=0.753mm`, `avgR=0.999deg`, `maxR=1.536deg` over the common accepted rows), so this segment is not failing from a bad world anchor.
- The first break is frame `9` / sourceIndex `217`: both legacy and V3 miss this frame, but V3 selected `guideFrame` and then rejected it as `LargeJump`. Its guide/projective alignment had `residual=0.230117`, `overlap=0.489684`, `corr=14336`, `initToRefined=15.112mm`, and final step from the last accepted pose `16.535mm`, just outside the default grounded recovery gate.
- The decisive failure is the next frame: legacy accepts frame `10` / sourceIndex `219` with a `12.595mm` world-pose step, but V3 rejects frame `10` and then misses `10..50`. V3 frame `10` selected `pointMap`, had only `1191` point-map valid count / `0.370` overlap, and was rejected after a large unstable point-map/PCL path.
- Code inspection shows why frame `10` was forced away from guideFrame: `TrackingFusionSurfaceMap::buildReference()` calls `recordGuideFrameAccepted()` immediately when a guideFrame reference is selected, before `SurfacePoseValidator` decides whether the frame is accepted. Therefore the rejected frame `9` still increments `consecutiveGuideFrameReferenceCount_`; frame `10` sees `guideConsecutive=3`, hits `maxConsecutiveGuideFrameReferences=3`, and guideFrame is `riskRejected`.
- Working segment `s101_200` can survive the same consecutive-guide rejection pattern because its point-map fallback remains strong (`pointMapOverlap=1.0` around frame `9`) and the local update is small. In `s201_300`, the fallback is weak exactly after the rejected guide frame, so the premature consecutive-guide state update turns one rejected frame into a permanent tracking break.
- Current root-cause hypothesis: guide-frame consecutive-reference state is updated at reference-selection time instead of accepted-frame/map-integration time. The next C++ fix should move that state transition behind the accepted-frame path, so rejected guideFrame attempts do not block the next frame from using a grounded guide reference.

## 2026-05-22 Stage 139 Fine-Aligner Legacy Distance Inheritance

- Confirmed the guide-consecutive bug had already been fixed in code: `recordGuideFrameAccepted()` now runs from `TrackingFusionSurfaceMap::integrate()` after accepted map integration input is built, not during reference selection.
- Isolated a second independent `s201_300` failure source: V3 fine-aligner still defaulted to `3mm` correspondence distance, while the old fine ICP is constructed with `IcpBaseOnCam(... Eigen::Vector2f(5, icpDis(0)) ...)` and the runtime `track.icpDis[0]` is `5.0`.
- A single-variable `s201_300` V3 smoke with only `trackingV3.fineAligner.maxCorrespondenceDistanceMm=5.0` and `legacyProjectiveMaxCorrespondenceDistanceMm=5.0` accepted `50/50`, fused `50/50`, and generated `TrackingV3OctreeTsdfFusionMesh.ply` with `38637` vertices / `71413` faces / PCA `34.285 x 22.111 x 17.530`. No TSDF rescue or grounded-gate relaxation was enabled.
- The corresponding RT comparison still is not final parity: against local legacy `s201_300`, direct same-frame world RT over `45` common rows averaged `8.372mm / 9.667deg`, with first `>5mm or >5deg` at frame `10` / sourceIndex `219`. This fixes local continuity and mesh production, not legacy-equivalent pose accuracy.
- Implemented the principled code fix in `SlamSample`: V3 `PriorPoseFineAlignerOptions::maxCorrespondenceDistanceMm` and `legacyProjectiveMaxCorrespondenceDistanceMm` now inherit `track.icpDis[0]` by default, while explicit `trackingV3.fineAligner.*` JSON keys still override.
- Fresh default `s201_300` after the code fix reproduced the single-variable result: `accepted=50/50`, `integrated=50/50`, mesh `38632` vertices / `71413` faces / PCA `34.285 x 22.108 x 17.531`.
- Fresh default `0..400` after the same fix did not close the full run. It accepted only `111/201`, missing `110..177` and late `195..200`; the latest long mesh is `73887` vertices / `138570` faces / PCA `58.861 x 24.980 x 22.032`.
- Long-run RT evidence shows the remaining break is now cumulative drift before the local `s201_300` area: by full-run frame `95`, direct world RT is already about `29.7mm / 15.6deg` from legacy, and frames `106..109` remain about `28mm / 15-17deg` off before the `110..177` rejection span. Therefore `s201_300` is locally trackable, but the long run enters it with a bad accumulated world/reference anchor.

## 2026-05-23 Stage 139 Legacy ICP Fine-Aligner Adapter

- Finished the default-off legacy-backed `IcpBaseOnCam` fine-aligner path behind `PriorPoseFineAligner`. The path only runs when the selected reference explicitly carries an ordered reference frame / pose; temporary `PointImage` construction stays inside the fine-aligner adapter boundary.
- Fixed the build surface for this adapter: `TrackingV3ContractTest` now compiles the old `getIcpMat.cpp` and `IcpBaseOnCam.cpp` sources because `PriorPoseFineAligner` directly references `IcpBaseOnCam`.
- Decoupled legacy ICP from `enableLegacyProjectiveGuideAlignment`: disabling the projective candidate no longer prevents selected ordered references from attempting the legacy ICP candidate. The contract test covers this boundary by proving a selected ordered reference invokes legacy ICP independently of the projective switch.
- Controlled `0..100 step=2` V3 smoke with only `trackingV3.fineAligner.enableLegacyIcpReferenceAlignment=true` proved the new path is wired on real data: `legacyIcpAttempted=33`, `legacyIcpUsed=24`, `legacyIcpFailed=9`, with the first used frame showing residual `0.025051`, overlap `0.720755`, and `41380` correspondences.
- The same controlled smoke was not an improvement. It produced the same accepted world-pose count and missing set as default (`36` poses, missing `1-3;11-12;14-15;33-40`) and a slightly smaller TSDF mesh: legacy-ICP probe `25109` vertices / `47527` faces / PCA `29.974 x 25.702 x 14.718`; default probe `25224` vertices / `47660` faces / PCA `30.009 x 25.867 x 14.683`.
- Current conclusion: simply swapping the fine-align solver to old `IcpBaseOnCam` against the selected guide ordered reference does not fix continuity. The remaining gap is more likely reference identity / accumulated anchor drift: the old chain's successful fine ICP is fed by its raycast/projectGuid reference loop, while current V3 still often aligns against guideFrame / point-map-selected context.

## 2026-05-23 Stage 139 Raycast + Reference-Particle Rescue Evidence

- The combined explicit experiment `fallbackPolicy=legacyTsdfReferenceRescue` plus `trackingV3.fineAligner.enableLegacyParticleReferenceInitialization=true` is the first strong long-segment positive result. It keeps old `PointImage` construction inside backend/fine-aligner adapters while using V3 `ReferenceResult` / `FineAligner` boundaries.
- On `0..100 step=2`, the combined probe produced `47` V3 world poses with only `1-3;11` missing. Direct world-RT comparison against fixed legacy had `44` common poses, average `0.800mm / 1.155deg`, and no common row above `5mm` or `5deg`; frames `33..40` no longer form the earlier break.
- On `0..400 step=2`, the combined probe produced `192` V3 world poses, `192` TSDF-integrated frames, missing only `1-3;11;91;100;105;143;188`, and `TrackingV3OctreeTsdfFusionMesh.ply` with `107283` vertices / `204856` faces / PCA `71.556 x 53.633 x 29.645`. This is close to the fixed legacy mesh metrics previously recorded as `106118` vertices / `202666` faces / PCA `69.724 x 54.299 x 29.838`.
- Direct world-RT comparison for the long combined probe had `175` common poses, average `2.517mm / 2.652deg`, median `1.674mm / 1.477deg`, p90 `4.501mm / 4.692deg`, max `5.971mm / 5.704deg`; the first row above the `5mm or 5deg` threshold is frame `111` by rotation. Adjacent relative-motion comparison had no pair above `5mm` or `5deg`.
- This result supports making the combination an explicit fallback preset, not a silent default. The implemented policy name is `legacyRaycastParticleReferenceRescue`: it enables deferred TSDF raycast rescue and reference-bound legacy particle initialization together, while keeping global TSDF adoption off and keeping sequential motion-prior particle fallback off unless separately configured.

## 2026-05-23 Stage 139 Feedback And Particle Negative Probes

- Rechecked the latest fixed `current_v3` against the fixed `legacy_compare` after `legacyRaycastParticleReferenceRescue` became the active preset. The restored long run has `192` V3 world poses, missing `1-3;11;91;100;105;143;188`, and `TrackingV3OctreeTsdfFusionMesh.ply` with `107564` vertices / `205275` faces / PCA `72.327 x 53.442 x 29.677`.
- Direct world-RT comparison still is not final parity: `175` common poses, average `2.946mm / 3.285deg`, p90 `6.107mm / 6.143deg`, max `7.617mm / 7.283deg`, first `>5mm or >5deg` at frame `111`.
- Relative-pair evidence localizes the new main RT jump to `110 -> 111`: before frame `111`, direct error is about `1-2mm`; frame `111` jumps to about `5.438mm / 6.367deg`. From frames `113..134`, relative step differences are mostly small, so the later large direct error is mostly inherited offset rather than repeated periodic loss.
- Two C++ hypotheses were tested and rejected, then reverted before the final fixed output was restored:
  - Recreating `ParticleTrack` for every reference-bound particle attempt prevents stale residual reuse but collapses the long run to `162` poses and a `94693`-vertex mesh. The current transition still relies on persistent legacy-particle state / identity-relative-to-reference behavior.
  - Limiting accepted ordered-reference feedback to only selected TSDF raycast references collapses the long run to `101` poses and a `55450`-vertex mesh. Current V3 still needs accepted ordered-reference feedback for raycast guide continuity; narrowing it globally is not safe.
- The next useful C++ target is narrower than both failed probes: inspect frame `110/111` where selected reference falls to point-map / non-ordered map correspondence, `legacyProjectiveAttempted=0`, internal ICP accepts `0.066560/0.099363` residual with about `4106/5273` correspondences, and that single accepted step creates the persistent RT offset.

## 2026-05-23 Stage 139 Temporary 0..800 Smoke Expansion

- The source segment changed from `0..400` to `0..800`, so refreshing `legacy_compare` was allowed under the fixed-output rule. Both outputs were regenerated in the standard directories: V3 under `dist/tracking-v3-smoke40/current_v3`, legacy under `dist/tracking-v3-smoke40/legacy_compare`.
- Legacy `0..800 step=2` produced `FinalFusionFront.ply` with `142873` vertices / `274167` faces / PCA `70.035 x 54.005 x 34.945`. Its world-pose export has `355/401` valid poses, `46` missing rows, cumulative translation `694.626mm`, and max step `13.961mm`.
- V3 `0..800 step=2` with active `trackingV3.fallbackPolicy=legacyRaycastParticleReferenceRescue` produced `TrackingV3OctreeTsdfFusionMesh.ply` with `171443` vertices / `324215` faces / PCA `73.089 x 53.539 x 35.872`. Its world-pose export has `328/401` valid poses and `73` missing rows.
- V3 fusion admission is no longer the immediate bottleneck in this run: `evaluated=328`, `eligible=328`, `integrated=328`, `skipped=0`. Reference distribution was `guideFrameReference=228`, `tsdfRaycastReference=124`, `pointMapFallback=49`, with `raycastRefSuccess=397/401`.
- Direct same-frame world-RT comparison over `313` common accepted poses is worse than the `0..400` visual result suggests: average `9.112mm / 7.018deg`, median `5.916mm / 5.947deg`, p90 `27.002mm / 19.128deg`, max `29.787mm / 20.922deg`. The first `>5mm or >5deg` row is still frame `111` / sourceIndex `220` (`5.335mm / 6.426deg`).
- Adjacent relative-motion comparison is mostly good but not perfect: `287` adjacent common pairs average `0.370mm / 0.283deg`, with `4` pairs above `5mm or 5deg`. The first adjacent relative hit is `256 -> 257` / sourceIndex `512` (`10.226mm / 18.312deg`).
- The expanded data exposes a new major continuity gap: V3 misses `276..320`, then `322..329`, while legacy only has a shorter missing interval `278..293` plus scattered misses around `304`, `317`, `323`, and `325..326`. The common-sequence relative jump across V3's long hole is `275 -> 321` (`34.583mm / 26.548deg`), so this is a real long-segment break to inspect next if the user accepts the 0..800 expansion as the new working segment.
- Around the new break, frames `276..278` still select `tsdfRaycast` but are rejected; frames `279..300` mostly fall to `pointMap` with high residuals around `2.5..3.7`; later rejected frames alternate `tsdfRaycast`, `pointMap`, and `guideFrame`. This points back to reference/pose arbitration under a bad local anchor, not to TSDF fusion eligibility.

## 2026-05-26 Phase 2 Closure Decision

- Current Phase 2 has achieved the important architectural milestone: V3 can run the long real-data pipeline through runtime, history, reference arbitration, validator, TSDF backend, and continuous TSDF fusion without returning to the old worker/manager ownership model.
- The current default/preset baseline is `trackingV3.fallbackPolicy=legacyRaycastParticleReferenceRescue`. It is explicit and diagnostic-visible: it combines deferred TSDF raycast reference rescue with reference-bound legacy particle initialization, while keeping global TSDF adoption and sequential motion-prior particle fallback separate.
- This is not final parity. Visual mesh continuity and PCA similarity are not enough, because direct world-RT still shows larger cumulative drift than legacy. On `0..800`, direct same-frame world-RT averaged `9.112mm / 7.018deg` over `313` common accepted poses, with the first threshold hit still at frame `111` / sourceIndex `220`.
- Phase 2 should close as a baseline freeze, not as a claim that V3 has matched legacy tracking accuracy. The residual evidence to carry forward is: frame `111` RT jump, `276..320` / `322..329` long missing spans, and the fact that bad local anchors can still push reference selection between `tsdfRaycast`, `pointMap`, and `guideFrame`.
- It is now reasonable to open Phase 3 plugin work, but only behind the existing V3 interfaces. The first plugin target should be a real diagnostic `LkMotionPrior` behind `MotionPriorEstimator`, because that matches the overview design's preferred replacement direction for particle rough prior.
- GICP / robust ICP should be Phase 3 fine-aligner candidates only when evaluated against a grounded selected reference and a known initial pose. A blind nearest-neighbor point-cloud GICP path has already been shown to be underconstrained on this data class and should not become the default just because the mesh is visually close.
- Phase 3 acceptance must be world-RT driven: a plugin can move toward default only if it improves both same-frame world-RT and the carried break windows while preserving TSDF fusion continuity and fixed-output reproducibility.

## 2026-05-26 Phase 2 Closure Artifact

- Created `docs/planning/2026-05-26-tracking-v3-phase2-baseline-closure.md` as the Phase 2 handoff artifact.
- The closure document freezes the active `legacyRaycastParticleReferenceRescue` baseline, records fixed V3/legacy output paths, summarizes `0..400` and `0..800` evidence, and carries the residual windows into Phase 3.
- Fresh CSV recheck confirmed the key `0..800` direct world-RT numbers: `313` common poses, average `9.112mm / 7.018deg`, median `5.916mm / 5.947deg`, p90 `27.002mm / 19.128deg`, max `29.787mm / 20.922deg`, first direct threshold hit frame `111` / sourceIndex `220`.
- Phase 2 is closed as a continuous-fusion baseline freeze, not as final parity. Phase 3 should begin with diagnostic plugin candidates behind existing V3 interfaces.

## 2026-05-26 Stage 144 LK Prior Design

- Current code already has LK math inside `SequentialSurfacePoseProvider`, but that is not a clean Phase 3 plugin because `SequentialMotionPriorEstimator` only wraps the provider's final selected pose as one candidate.
- Stage 144 should expose LK at the `MotionPriorEstimator` boundary. The implemented design adds a diagnostic `LkMotionPriorEstimator` plus a wrapper that appends its candidate behind the existing sequential primary prior, so the active `legacyRaycastParticleReferenceRescue` baseline remains the coarse-prior path unless LK adoption is explicitly enabled.
- Default config remains diagnostic-only: `trackingV3.motionPrior.enableDiagnosticLkCandidate=false` and `adoptDiagnosticLkCandidate=false`. When enabled with adoption still false, LK writes run/CSV diagnostics but enters the candidate set with `confidence=0`, so `HighestConfidencePoseInitializer` cannot silently promote it to default.
- Diagnostics are run-level `TRACKING_V3_MOTION_PRIOR_LK_DIAGNOSTIC_SUMMARY` plus `TrackingV3MotionPriorDiagnostics.csv`. These record LK candidate validity, diagnostic-only/usable state, confidence, actual confidence, inlier ratio, residual, overlap, correspondence count, tracked/inlier counts, and failure reason.

## 2026-05-26 Stage 145 Grounded GICP Boundary

- Existing PCL/GICP code was already inside `PriorPoseFineAligner`, but it could still evaluate or recover after point-map fallback. That violated the Phase 3 rule that GICP / robust ICP candidates must be evaluated only against grounded selected references.
- Stage 145 uses the existing `ReferenceResult::supportsLargeUpdateRecovery` flag as the grounded-reference boundary. This flag is set by selected mesh/TSDF raycast/map-projective/guide references, but not by raw point-map fallback.
- The implemented boundary is `pclGicpRequireGroundedReference=true` by default. When a selected reference is not grounded, PCL/GICP is skipped, `pclGicpDecision=UngroundedReference`, and run-level diagnostics count `alignPclGicpRejectUngrounded`.
- This keeps the active `legacyRaycastParticleReferenceRescue` bridge preset intact while preventing blind nearest-neighbor point-cloud GICP from becoming a hidden recovery path.

## 2026-05-26 Stage 145 0..800 Data Smoke

- Re-ran V3 only on the fixed `0..800 step=2` segment in `dist/tracking-v3-smoke40/current_v3`; `legacy_compare` was reused and not refreshed.
- The run confirmed the Stage 145 boundary is active on real data: `enablePclGicp=true`, `adoptPclGicp=false`, `pclGicpRequireGroundedReference=true`, `alignPclGicpCandidate=17`, `alignPclGicp=0`, `alignPclGicpRecovery=0`, and `alignPclGicpRejectUngrounded=42`. `TrackingV3PoseDiagnostics.csv` has `pclGicpDecision=10` on `42` rows.
- The real-data result is negative for default promotion. V3 world poses dropped to `286/401` versus the Phase 2 closure baseline's `328/401`, with missing rows `1-3;11;91;100;105;143;188;239;261-262;276-293;312-317;323-401`.
- Fusion admission is still not the immediate bottleneck for accepted poses: `evaluated=286`, `eligible=286`, `integrated=286`, `skipped=0`.
- New V3 mesh: `TrackingV3OctreeTsdfFusionMesh.ply`, `158864` vertices / `298136` faces / PCA `74.298 x 57.390 x 35.458`. Fixed legacy mesh remains `142873` vertices / `274167` faces / PCA `70.035 x 54.005 x 34.945`.
- Direct world-RT comparison against fixed legacy over `274` common poses averaged `5.455mm / 7.166deg`, median `5.022mm / 5.115deg`, p90 `8.410mm / 23.109deg`, max `29.746mm / 42.200deg`. The first threshold hit remains frame `111` / sourceIndex `220` at `4.869mm / 5.829deg`.
- Relative-motion comparison over `273` adjacent common pairs averaged `0.703mm / 0.621deg`; first threshold hit moved to `254 -> 255` at `5.276mm / 21.647deg`. The carried `256 -> 257` pair is no longer a relative-motion hit in this run (`0.205mm / 0.000deg`), but the cross-hole jump `275 -> 294` is still large (`20.881mm / 12.016deg`) and new accepted rows around `318..322` have severe direct RT error.
- Conclusion: grounded-only GICP is useful as a diagnostic boundary, but this smoke does not justify adopting PCL/GICP or treating Stage 145 as an accuracy improvement. The next evidence target should inspect why the run loses `323..401` after recovering from part of the previous `276..320` gap, not broaden GICP into point-map fallback.
