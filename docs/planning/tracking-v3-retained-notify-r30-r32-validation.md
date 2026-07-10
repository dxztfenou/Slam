# Tracking V3 Retained-Notify r30-r32 Validation

Date: 2026-07-09

Commit before validation: `2714975 perf(tracking-v3): 默认复用 retained motion prior 通知`

## Scope

- Repository scope: `D:\code\slam-refactor` only.
- Harness: built-in `SlamSample` only.
- V3 default path now uses `reuseRetainedFrameForMotionPriorNotify=true`.
- Machine was not idle during validation; `slam-framework` optimization/evaluation and `DentalScanSystem.exe` were active. Treat absolute timing as load-contaminated, but same-run ratios are still useful directional evidence.
- RT is a diagnostic signal. Mesh visual acceptance remains the primary quality gate for this efficiency phase.

## r30 Default-Path Smoke

- `bareEquip04_upper 000_300`: source-neutral runtime `8.720s` vs legacy no-feed `10.223s`, ratio `0.853x`.
- Valid poses: V3 `290/301`, legacy `274/301`.
- Adjacent RT max: `4.514006mm / 2.260324deg`; first hit `202->203` source `202`.
- Pipeline: `[2026-07-09 18:26:44.567] [info] TRACKING_V3_PIPELINE_RUNTIME_SUMMARY frames=301 referenceBuilds=312 coarseCalls=37 fineCalls=355 validationCalls=355 mapUpdates=290 retainedSnapshots=290 totalSec=8.568 preprocessSec=0.000 qualitySec=0.000 motionPriorSec=1.176 referenceSec=1.097 coarseSec=0.598 initializerSec=0.000 fineSec=4.221 validationSec=0.001 relocSec=0.006 stateCommitSec=0.000 mapUpdateSec=0.861 retainSnapshotSec=0.363 motionPriorNotifySec=0.183 schedulerSec=0.000 metricsSec=0.001 publishSec=0.000`

## r31 Pure Tracking Controls (`--skip-v3-tsdf-mesh`)

### bareEquip01_upper 000_300

- Source-neutral runtime: V3 `27.632s` vs legacy `11.061s`, ratio `2.498x`.
- Valid poses: V3 `216/301`, legacy `276/301`.
- Direct RT mean/p95/max: `7.465670 / 11.204244 / 16.817735 mm`.
- Adjacent RT mean/p95/max: `0.370357 / 1.396696 / 4.229444 mm`.
- First adjacent hit: `13->14` source `13` `2.351797mm / 1.550788deg`.
- Fine attempt rows: `688`, unique frames `301`, extra attempts `387`.
- Attempt kind counts: `{'0': 677, '3': 4, '10': 2, '12': 5}`.
- Prior source counts: `{'2': 267, '5': 293, '1': 128}`.
- Pipeline: `[2026-07-09 18:28:18.172] [info] TRACKING_V3_PIPELINE_RUNTIME_SUMMARY frames=301 referenceBuilds=357 coarseCalls=229 fineCalls=688 validationCalls=688 mapUpdates=216 retainedSnapshots=216 totalSec=27.478 preprocessSec=0.000 qualitySec=0.000 motionPriorSec=5.342 referenceSec=1.624 coarseSec=6.856 initializerSec=0.000 fineSec=12.158 validationSec=0.001 relocSec=0.005 stateCommitSec=0.000 mapUpdateSec=0.596 retainSnapshotSec=0.306 motionPriorNotifySec=0.303 schedulerSec=0.000 metricsSec=0.000 publishSec=0.000`

### bareEquip02_lower 000_300

- Source-neutral runtime: V3 `59.321s` vs legacy `9.337s`, ratio `6.353x`.
- Valid poses: V3 `100/301`, legacy `88/301`.
- Direct RT mean/p95/max: `4.906035 / 5.724465 / 6.948399 mm`.
- Adjacent RT mean/p95/max: `0.763620 / 2.086686 / 7.168183 mm`.
- First adjacent hit: `9->10` source `9` `2.251034mm / 1.508608deg`.
- Fine attempt rows: `1147`, unique frames `301`, extra attempts `846`.
- Attempt kind counts: `{'0': 1140, '3': 7}`.
- Prior source counts: `{'2': 232, '5': 717, '1': 198}`.
- Pipeline: `[2026-07-09 18:29:33.161] [info] TRACKING_V3_PIPELINE_RUNTIME_SUMMARY frames=301 referenceBuilds=423 coarseCalls=526 fineCalls=1147 validationCalls=1147 mapUpdates=100 retainedSnapshots=100 totalSec=59.190 preprocessSec=0.000 qualitySec=0.000 motionPriorSec=14.763 referenceSec=2.393 coarseSec=16.470 initializerSec=0.001 fineSec=25.163 validationSec=0.002 relocSec=0.012 stateCommitSec=0.000 mapUpdateSec=0.180 retainSnapshotSec=0.118 motionPriorNotifySec=0.050 schedulerSec=0.000 metricsSec=0.001 publishSec=0.000`

### bareEquip03_upper 000_300

- Source-neutral runtime: V3 `5.468s` vs legacy `7.118s`, ratio `0.768x`.
- Valid poses: V3 `301/301`, legacy `284/301`.
- Direct RT mean/p95/max: `4.090035 / 5.242926 / 7.813789 mm`.
- Adjacent RT mean/p95/max: `0.662800 / 1.588984 / 3.185104 mm`.
- First adjacent hit: `69->70` source `69` `3.185104mm / 1.805940deg`.
- Fine attempt rows: `344`, unique frames `301`, extra attempts `43`.
- Attempt kind counts: `{'0': 335, '12': 5, '3': 4}`.
- Prior source counts: `{'2': 339, '5': 5}`.
- Pipeline: `[2026-07-09 18:29:55.067] [info] TRACKING_V3_PIPELINE_RUNTIME_SUMMARY frames=301 referenceBuilds=304 coarseCalls=7 fineCalls=344 validationCalls=344 mapUpdates=301 retainedSnapshots=301 totalSec=5.347 preprocessSec=0.000 qualitySec=0.000 motionPriorSec=0.478 referenceSec=0.825 coarseSec=0.068 initializerSec=0.000 fineSec=2.482 validationSec=0.001 relocSec=0.000 stateCommitSec=0.000 mapUpdateSec=0.831 retainSnapshotSec=0.420 motionPriorNotifySec=0.165 schedulerSec=0.000 metricsSec=0.000 publishSec=0.000`

### bareEquip04_upper 000_300

- Source-neutral runtime: V3 `7.428s` vs legacy `7.550s`, ratio `0.984x`.
- Valid poses: V3 `289/301`, legacy `274/301`.
- Direct RT mean/p95/max: `5.635729 / 8.228253 / 9.664147 mm`.
- Adjacent RT mean/p95/max: `0.418009 / 1.083253 / 1.843128 mm`.
- First adjacent hit: `` source `` `mm / deg`.
- Fine attempt rows: `375`, unique frames `301`, extra attempts `74`.
- Attempt kind counts: `{'0': 356, '3': 8, '10': 6, '12': 5}`.
- Prior source counts: `{'2': 318, '5': 57}`.
- Pipeline: `[2026-07-09 18:30:16.576] [info] TRACKING_V3_PIPELINE_RUNTIME_SUMMARY frames=301 referenceBuilds=314 coarseCalls=42 fineCalls=375 validationCalls=375 mapUpdates=289 retainedSnapshots=289 totalSec=7.294 preprocessSec=0.000 qualitySec=0.000 motionPriorSec=1.059 referenceSec=0.843 coarseSec=0.534 initializerSec=0.000 fineSec=3.735 validationSec=0.001 relocSec=0.002 stateCommitSec=0.000 mapUpdateSec=0.630 retainSnapshotSec=0.296 motionPriorNotifySec=0.140 schedulerSec=0.000 metricsSec=0.000 publishSec=0.000`

## r32 Mesh-Enabled Visual Check Outputs

Rows with large RT offsets are listed here for visual judgment before calling them quality failures.

User visual review result on 2026-07-10: all three V3 meshes below were confirmed to have no visible issue. Their RT offsets must not be treated as quality failures.

### bareEquip01_upper 000_300

- Source-neutral runtime with mesh enabled: V3 `24.187s` vs legacy `8.055s`, ratio `3.003x`.
- V3 mesh extract: `1.950s`; legacy mesh extract `0.147s`.
- Direct RT mean/p95/max: `7.412257 / 10.951494 / 17.404741 mm`.
- Adjacent RT mean/p95/max: `0.390898 / 1.061631 / 4.166879 mm`.
- First adjacent hit: `205->206` source `205` `1.916952mm / 5.827568deg`.
- V3 PLY: `D:\code\slam-refactor\dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Legacy PLY: `D:\code\slam-refactor\dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip01_upper\000_300\legacy\FinalFusionFront.ply`
- User visual confirmation: no issue.

### bareEquip02_lower 000_300

- Source-neutral runtime with mesh enabled: V3 `58.720s` vs legacy `10.685s`, ratio `5.496x`.
- V3 mesh extract: `1.198s`; legacy mesh extract `0.114s`.
- Direct RT mean/p95/max: `5.275099 / 6.264500 / 7.070519 mm`.
- Adjacent RT mean/p95/max: `0.797371 / 2.181251 / 7.504119 mm`.
- First adjacent hit: `9->10` source `9` `2.342356mm / 1.603782deg`.
- V3 PLY: `D:\code\slam-refactor\dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip02_lower\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Legacy PLY: `D:\code\slam-refactor\dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip02_lower\000_300\legacy\FinalFusionFront.ply`
- User visual confirmation: no issue.

### bareEquip03_upper 000_300

- Source-neutral runtime with mesh enabled: V3 `5.306s` vs legacy `10.215s`, ratio `0.519x`.
- V3 mesh extract: `3.334s`; legacy mesh extract `0.112s`.
- Direct RT mean/p95/max: `16.967021 / 25.269566 / 26.348715 mm`.
- Adjacent RT mean/p95/max: `0.732650 / 1.592822 / 21.600241 mm`.
- First adjacent hit: `56->57` source `56` `2.284108mm / 1.211814deg`.
- V3 PLY: `D:\code\slam-refactor\dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip03_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Legacy PLY: `D:\code\slam-refactor\dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip03_upper\000_300\legacy\FinalFusionFront.ply`
- User visual confirmation: no issue.

## Conclusion

- Backup commit `2714975` is in place.
- Default retained-notify is active and verified by r30/r31/r32 logs.
- r32 visual quality is accepted on `bareEquip01_upper`, `bareEquip02_lower`, and `bareEquip03_upper`; the observed RT offsets are diagnostic differences, not visible reconstruction failures.
- Healthy rows: `bareEquip03_upper 000_300` and `bareEquip04_upper 000_300` now show low coarse/fine attempt overhead and source-neutral ratios near or below legacy. r31 `bareEquip03_upper` reached `0.768x`; r32 mesh-enabled `bareEquip03_upper` reached `0.519x` source-neutral runtime.
- Problem rows: `bareEquip01_upper` and especially `bareEquip02_lower` still fail the speed goal because of recovery/fine/coarse attempt explosion, not because of visual quality, motion-prior notification, or mesh export.
- Next optimization direction: collapse repeated recovery topology on attempt-explosion rows. Evidence target is reducing `fineCalls` and `coarseCalls` on `bareEquip01_upper` / `bareEquip02_lower` without judging by RT alone before mesh visual QA.
