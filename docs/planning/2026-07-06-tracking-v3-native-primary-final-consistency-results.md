# Tracking V3 Native Primary + Final Consistency Results

Date: 2026-07-06

## Scope

This iteration continued the repo-local `SlamSample` Tracking V3 speed work under the existing `slam-refactor-rt-arbitration-analysis` workflow.

Constraints preserved:

- Only `D:\code\slam-refactor` and built-in `SlamSample` were used.
- No downstream project was used.
- No commit was made.
- Dirty worktree was preserved.
- No `PointImage` / `RangeImage` was introduced into V3 core.
- No parameter trial-and-error was used; the change combines two structural switches already present in the current implementation.

## Implemented Candidate

Enabled the V3-native primary initializer arbiter in `SlamSample/algPara.json`:

```json
"enableNativePrimaryInitializerArbiter": true,
"nativePrimaryInitializerMaxConsecutiveBypassAccepted": 8
```

This was combined with the already-current candidate:

```json
"skipFinalFusionConsistencyAfterTrackingReferenceReady": true
```

Interpretation:

- Native primary initializer arbiter reduces routine legacy-particle primary coarse calls on stable raycast-reference frames.
- Final-fusion consistency skip removes final-fusion frame-consistency filtering only after the dedicated tracking-reference TSDF is ready.
- Tracking-reference TSDF continuity remains populated; routine tracking-reference updates are not suppressed.

## Verification Commands

```powershell
git diff --check
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-efficiency-1p5-native-primary-final-consistency-bench --datasets bareEquip04_upper --ranges 201_500 --mode-set both --timeout-sec 600 --finish-timeout-ms 600000 --no-plot --prune-extra-ply
python tools\plot_world_pose_rt_comparison.py --v3-csv dist\tracking-v3-efficiency-1p5-native-primary-final-consistency-bench\bareEquip04_upper\201_500\v3\TrackingV3WorldPoseDiagnostics.csv --legacy-csv dist\tracking-v3-efficiency-1p5-native-primary-final-consistency-bench\bareEquip04_upper\201_500\legacy\LegacyWorldPoseDiagnostics.csv --out-dir dist\tracking-v3-efficiency-1p5-native-primary-final-consistency-bench\bareEquip04_upper\201_500\analysis --label native_primary_final_consistency --top-n 30
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-efficiency-1p5-native-primary-final-consistency-controls --datasets bareEquip01_upper bareEquip02_lower bareEquip03_upper bareEquip04_upper --ranges 201_500 --mode-set both --timeout-sec 600 --finish-timeout-ms 600000 --no-plot --prune-extra-ply
```

Build and contract test passed.

## Focused Result

Output root:

```text
dist\tracking-v3-efficiency-1p5-native-primary-final-consistency-bench
```

Focused `bareEquip04_upper 201_500` result:

| Case | V3 total | Legacy total | Ratio | V3 valid / missing | Legacy valid / missing |
| --- | ---: | ---: | ---: | ---: | ---: |
| Current combined candidate | `25.763s` | `23.938s` | `1.076x` | `299 / 1` | `262 / 38` |

Focused bucket movement versus current rebaseline:

| Bucket | Rebaseline | Combined candidate | Movement |
| --- | ---: | ---: | ---: |
| `coarseSec` | `5.069s` | `2.633s` | `-2.436s` |
| `mapUpdateSec` | `12.036s` | `9.874s` | `-2.162s` |
| `integrateFinalFusionMapSec` | `4.960s` | `2.232s` | `-2.728s` |
| `integrateTrackingReferenceMapSec` | `4.159s` | `4.484s` | `+0.325s` |
| `referenceSec` | `6.633s` | `7.284s` | `+0.651s` |

Focused RT:

```text
Common valid frames: 262
Direct mean/p95/max: 0.572215 / 1.169038 / 3.553725 mm, 0.621910 / 1.775108 / 2.153644 deg
Adjacent relative mean/p95/max: 0.232280 / 0.642094 / 2.857285 mm, 0.087804 / 0.465472 / 1.864419 deg
First adjacent hit: 296->297 @sourceIndex=497, 2.852557mm / 1.864419deg
```

The focused run still has a `sourceIndex=497` adjacent translation hit, but the control rerun below did not reproduce that hit on the same row. This matches the earlier observation that legacy itself is unstable around this source index and single-run 497 outliers should not be over-weighted.

## Four-Row Controls

Output root:

```text
dist\tracking-v3-efficiency-1p5-native-primary-final-consistency-controls
```

| Dataset | V3 total | Legacy total | Ratio | V3 valid / missing | Legacy valid / missing | Common | Adjacent max mm / deg | First adjacent hit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `bareEquip01_upper` | `30.753s` | `24.249s` | `1.268x` | `298 / 2` | `290 / 10` | `289` | `1.100254 / 1.003764` | none |
| `bareEquip02_lower` | `27.259s` | `23.984s` | `1.137x` | `300 / 0` | `273 / 27` | `273` | `0.987285 / 1.399818` | none |
| `bareEquip03_upper` | `26.226s` | `23.815s` | `1.101x` | `300 / 0` | `281 / 19` | `281` | `1.175126 / 0.693430` | none |
| `bareEquip04_upper` | `24.812s` | `23.705s` | `1.047x` | `299 / 1` | `263 / 37` | `263` | `1.145682 / 0.721346` | none |

Control conclusion:

```text
Minimum target <=1.5x legacy: met on all four 201_500 controls.
Preferred target <=0.8x legacy: not met.
Adjacent RT 2mm / 2deg gate: passed on all four controls.
```

## Decision

Keep this candidate as the current best speed baseline.

It is materially better than the previous focused best rows:

- `current-rebaseline`: `28.834s / 23.427s = 1.231x`
- `final-consistency-skip-ready`: `28.497s / 23.513s = 1.212x`
- `pointimage-move2-native-primary-max8`: `25.962s / 23.404s = 1.109x`
- current combined control row for `bareEquip04_upper`: `24.812s / 23.705s = 1.047x`

This is not enough for the requested `<=0.8x` target. The remaining repeated floor is still:

- `referenceSec ~= 7s..8s`
- `mapUpdateSec ~= 9.7s..12.0s`
- `integrateTrackingReferenceMapSec ~= 4.4s..5.4s`
- `integrateFinalFusionMapSec ~= 2.2s..2.7s`

## Next Optimization Direction

Do not repeat rejected paths:

- routine tracking-reference suppression,
- final-guide suppression,
- same-frame raycast cache,
- PointImage cache/reuse,
- async/deferred final-fusion shortcuts,
- tracking-reference map as final mesh,
- shallow CUDA prepass/readback paths,
- hard primary-coarse defer / fast accept.

The next credible speed work must remove a full lifecycle stage or replace a full boundary:

1. **Device-resident tracking-reference TSDF** preserving guided raycast semantics.
2. **V3-native primary initializer/reference boundary** that preserves legacy correction without post-hoc bypass guard stacking.
3. **Final-fusion decoupling after tracking-reference quality is preserved**, not by starving guide/history updates.

Current status against user goal:

```text
<=1.5x legacy: achieved on focused controls.
<=0.8x legacy: not achieved.
RT adjacent stability: achieved on current four-row controls.
```
