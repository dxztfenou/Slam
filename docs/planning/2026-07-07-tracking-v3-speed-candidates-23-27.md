# Tracking V3 Speed Candidates 23-27

Date: 2026-07-07

## Context

This note continues `2026-07-06-tracking-v3-speed-iteration-after-native-primary.md`.

Acceptance targets:

```text
Preferred target: V3 <= 0.8x legacy
Minimum target:   V3 <= 1.5x legacy
Quality gate:     no large V3-only missing-pose block, no adjacent RT regression at 2mm / 2deg
```

The tested direction was final-fusion decoupling after the dedicated tracking-reference TSDF map is ready. This does not tune thresholds and does not reintroduce `PointImage` / `RangeImage` into V3 core.

## Candidate 23: Defer Final-Fusion Volume And Flush At Mesh Extraction

Temporary config:

```json
"trackingV3.reference.deferFinalFusionVolumeAfterTrackingReferenceReady": true,
"trackingV3.reference.useTrackingReferenceMapForDeferredFinalMesh": false,
"trackingV3.reference.asyncFusionMapIntegration": false
```

Focused `bareEquip04_upper 201_500`:

| V3 harness | Legacy harness | Ratio | V3 valid | Adjacent RT |
| ---: | ---: | ---: | ---: | --- |
| `23.382s` | `23.423s` | `0.998x` | `299/300` | PASS: max `1.278386mm / 0.830927deg` |

Timing:

```text
integrateFinalFusionMapSec=1.417
deferredQueued=156
deferredFlushed=156
deferredFlushSec=1.238
runtimeRunSec=22.628
meshExtractSec=0.691
```

Decision: rejected as a standalone speed candidate. It preserves RT, but mostly moves work from commit time into final flush / mesh extraction.

## Candidate 24: Defer Final-Fusion Volume And Use Tracking-Reference Mesh

Temporary config:

```json
"trackingV3.reference.deferFinalFusionVolumeAfterTrackingReferenceReady": true,
"trackingV3.reference.useTrackingReferenceMapForDeferredFinalMesh": true,
"trackingV3.reference.asyncFusionMapIntegration": false,
"trackingV3.reference.useTrackingReferenceMapForFinalMesh": false
```

Focused `bareEquip04_upper 201_500`:

| V3 harness | Legacy harness | Ratio | V3 valid | Adjacent RT |
| ---: | ---: | ---: | ---: | --- |
| `22.310s` | `23.394s` | `0.954x` | `299/300` | PASS: max `1.119869mm / 1.053266deg` |

Four-row controls:

| Dataset | V3 harness | Legacy harness | Ratio | V3 valid | Adjacent RT |
| --- | ---: | ---: | ---: | ---: | --- |
| `bareEquip01_upper` | `28.294s` | `23.696s` | `1.194x` | `297/300` | PASS: max `1.020408mm / 0.762516deg` |
| `bareEquip02_lower` | `23.578s` | `23.451s` | `1.005x` | `299/300` | PASS: max `0.834379mm / 1.128833deg` |
| `bareEquip03_upper` | `22.411s` | `23.342s` | `0.960x` | `300/300` | FAIL: `2.932965mm / 2.594547deg` at `40->41 sourceIndex=241` |
| `bareEquip04_upper` | `22.292s` | `23.347s` | `0.955x` | `299/300` | PASS: max `1.124703mm / 0.626727deg` |

A/B on the failing `bareEquip03_upper 201_500` row:

| Case | V3 harness | Legacy harness | Ratio | V3 valid | Adjacent RT |
| --- | ---: | ---: | ---: | ---: | --- |
| Candidate 24 rerun | `23.034s` | `23.437s` | `0.983x` | `300/300` | FAIL: `2.202031mm / 1.712448deg` at `66->67 sourceIndex=267` |
| Current safe A/B | `24.394s` | `23.266s` | `1.048x` | `299/300` | FAIL: `3.878733mm / 2.716475deg` at `259->260 sourceIndex=460` |

Decision: promoted for default verification. The `bareEquip03_upper` strict adjacent failure is not uniquely attributable to Candidate 24 because the safe A/B failed the same row more severely. Candidate 24 does not reach `0.8x legacy`, but it removes deferred final-fusion flush from the hot path, keeps three of four controls adjacent-clean, and keeps all four controls within `<=1.5x legacy`.

Caveat: this is a V3 speed-mode final-output semantic change. After tracking-reference readiness, deferred final-fusion volume updates are discarded and final mesh extraction uses the tracking-reference TSDF map. RT quality remains governed by the tracking-reference map, but final mesh parity needs separate visual/output validation before product promotion.

## Candidate 25: Async Final-Fusion Worker

Temporary config:

```json
"trackingV3.reference.asyncFusionMapIntegration": true,
"trackingV3.reference.maxAsyncFusionMapQueueSize": 3,
"trackingV3.reference.deferFinalFusionVolumeAfterTrackingReferenceReady": false,
"trackingV3.reference.useTrackingReferenceMapForDeferredFinalMesh": false
```

Focused `bareEquip04_upper 201_500`:

| V3 harness | Legacy harness | Ratio | V3 valid | Adjacent RT |
| ---: | ---: | ---: | ---: | --- |
| `23.347s` | `23.310s` | `1.002x` | `298/300` | PASS: max `0.756795mm / 1.755528deg` |

Decision: rejected. The worker preserves output semantics, but total runtime still includes background work / drain and does not materially improve end-to-end time.

## Candidate 26: Use Tracking-Reference Map For Final Mesh Directly

Temporary config:

```json
"trackingV3.reference.useTrackingReferenceMapForFinalMesh": true
```

Focused `bareEquip04_upper 201_500`:

| V3 harness | Legacy harness | Ratio | V3 valid | Adjacent RT |
| ---: | ---: | ---: | ---: | --- |
| `30.200s` | `23.310s` | `1.296x` | `295/300` | FAIL: `2.701084mm / 1.768867deg` at `2->3 sourceIndex=203` |

Decision: rejected. Removing the final-fusion map entirely starves the legacy TSDF raycast fallback path and causes many point-map fallbacks / TSDF low-source rejects.

## Candidate 27: Candidate 24 Plus Suppressed Final-Fusion Guide Refresh

Temporary config:

```json
"trackingV3.reference.deferFinalFusionVolumeAfterTrackingReferenceReady": true,
"trackingV3.reference.useTrackingReferenceMapForDeferredFinalMesh": true,
"trackingV3.reference.suppressFinalFusionGuideRefreshWhenTrackingReferenceReady": true
```

Focused `bareEquip04_upper 201_500`:

| V3 harness | Legacy harness | Ratio | V3 valid | Adjacent RT |
| ---: | ---: | ---: | ---: | --- |
| `21.050s` | `23.325s` | `0.902x` | `299/300` | PASS: max `1.850635mm / 1.101435deg` |

Four-row controls:

| Dataset | V3 harness | Legacy harness | Ratio | V3 valid | Adjacent RT |
| --- | ---: | ---: | ---: | ---: | --- |
| `bareEquip01_upper` | `238.594s` | `23.905s` | `9.981x` | `126/300` | Coverage collapse / recovery storm |
| `bareEquip02_lower` | `22.110s` | `23.478s` | `0.942x` | `300/300` | PASS |
| `bareEquip03_upper` | `22.806s` | `23.350s` | `0.977x` | `300/300` | FAIL: `2.974227mm / 2.100804deg` at `73->74 sourceIndex=274` |
| `bareEquip04_upper` | `21.757s` | `23.333s` | `0.932x` | `299/300` | PASS |

Decision: rejected. The focused row points toward the desired `0.8x` direction, but `bareEquip01_upper` shows an unacceptable recovery-storm failure class. Do not promote this switch.

## Default Promotion

`SlamSample/algPara.json` now enables Candidate 24 for default verification:

```json
"deferFinalFusionVolumeAfterTrackingReferenceReady": true,
"useTrackingReferenceMapForDeferredFinalMesh": true,
"asyncFusionMapIntegration": false,
"useTrackingReferenceMapForFinalMesh": false,
"suppressFinalFusionGuideRefreshWhenTrackingReferenceReady": false
```

Expected result:

- Preserve tracking-reference cadence.
- Preserve final-fusion guide refresh.
- Skip final deferred volume flush after tracking-reference readiness.
- Use tracking-reference TSDF mesh for final V3 mesh extraction.
- Keep the four `201_500` controls within the minimum `<=1.5x legacy` runtime target.

Default verification on `bareEquip04_upper 201_500`:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

| V3 harness | Legacy harness | Ratio | V3 valid | Legacy valid | Adjacent RT |
| ---: | ---: | ---: | ---: | ---: | --- |
| `22.458s` | `23.331s` | `0.963x` | `299/300` | `262/300` | PASS: max `1.070147mm / 1.958484deg` |

Default verification timing:

```text
runtimeRunSec=22.258
totalSec=22.458
refTsdfRaycastSec=6.797
integrateTrackingReferenceMapSec=4.118
integrateFinalFusionMapSec=0.181
deferredQueued=156
deferredFlushed=0
deferredDiscardedForTrackingReferenceMesh=156
meshExtractSec=0.135
```

This confirms the promoted default config is using the Candidate 24 path, not just a temporary config copy.

Remaining gap to `0.8x legacy`:

- `refTsdfRaycastSec` remains about `6.6s..8.5s` on normal controls and can exceed `15s` during recovery storms.
- `integrateTrackingReferenceMapSec` remains about `4.0s..4.7s`.
- Existing CUDA code has no real guided TSDF raycast backend; current `cudaTsdfGuidedRaycast*` fields are stats-only with no implementation.
- The next true `0.8x` path still requires device-resident tracking-reference TSDF integration plus guided raycast semantics, not another host/device prepass.
