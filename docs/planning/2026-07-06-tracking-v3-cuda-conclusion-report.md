# Tracking V3 CUDA Conclusion Report

Date: 2026-07-06

## Final Status

The current CUDA optimization round did not achieve the requested targets, so no code commit should be made from this state.

Targets:

```text
Preferred: V3 <= 0.8x legacy
Minimum:   V3 <= 1.5x legacy
Quality:   no large RT / pose coverage regression versus legacy
```

Observed focused results on `bareEquip04_upper 201_500`:

| Case | V3 total | Legacy total | Ratio | Valid / missing | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| CUDA contribution aggregate on | `48.560s` | `23.605s` | `2.057x` | `299 / 1` | not fast enough |
| CUDA tracking-reference surface off | `40.722s` | `23.903s` | `1.703x` | `299 / 1` | not fast enough |
| CUDA tracking-reference surface on | `160.356s` | `23.903s` | `6.709x` | `19 / 281` | speed and quality failed |

Conclusion:

```text
Current runtime is not within 1.5x legacy.
Current runtime is far from the preferred 0.8x legacy target.
The CUDA tracking-reference-surface path also has a large V3-only missing-pose regression.
```

## RT Quality Conclusion

For the CUDA tracking-reference-surface run, RT statistics are only available on 16 common valid frames:

```text
common_frames=16
direct translation mean/p95/max = 0.463157 / 1.443274 / 1.501175 mm
direct rotation mean/p95/max    = 0.301553 / 0.847898 / 1.025001 deg
relative translation mean/p95/max = 0.331848 / 1.292492 / 2.032841 mm
relative rotation mean/p95/max    = 0.213487 / 0.875020 / 1.086620 deg
```

These numbers do not prove acceptance because coverage collapsed:

```text
V3 CUDA reference on: 19 valid / 281 missing
Legacy:               264 valid / 36 missing
CUDA off control:     299 valid / 1 missing
```

The failure is therefore quality coverage first, not just RT drift on common frames.

## Root Cause

The failed CUDA paths answer two different questions:

1. CUDA can compute TSDF contribution math cheaply.
2. The current CPU/GPU boundary and reference semantics are wrong for total runtime.

Evidence:

```text
Contribution aggregate combined CUDA kernel time: 0.042s
Contribution aggregate combined transfer time:   1.484s
mapUpdateSec regressed: 20.333s -> 22.645s
```

The contribution path still returns to CPU grouping and CPU octree mutation, so it cannot remove the structural bottleneck.

For the tracking-reference surface attempt:

```text
referenceSec improved: 10.201s -> 3.934s
mapUpdateSec improved: 17.173s -> 0.705s
fineSec regressed:     2.661s -> 58.766s
relocSec regressed:    0.372s -> 67.016s
```

This means the speedup was not semantically valid. The replacement surface did not preserve legacy TSDF guided raycast behavior, and the weak reference drove the pipeline into repeated recovery.

## Decision

Do not promote either CUDA switch:

```text
enableCudaTsdfIntegrationPrepass=true
enableCudaTrackingReferenceSurfaceMap=true
```

Both should remain default-off experimental scaffolds until replaced or proven by a stronger device-resident TSDF backend.

## Next Iteration

The next iteration has been documented in:

```text
docs\planning\2026-07-06-tracking-v3-cuda-next-iteration-plan.md
```

The required direction is a real device-resident tracking-reference TSDF backend with guided raycast semantics:

1. persistent GPU voxel/block TSDF state,
2. in-place GPU integration for accepted frames,
3. guided raycast from device TSDF using current guide/history rays,
4. ordered reference readback only,
5. CPU final mesh path preserved initially,
6. JSON switch default-off,
7. no `PointImage` / `RangeImage` in V3 core.

The next acceptance gate remains:

```text
Focused row first: bareEquip04_upper 201_500
Minimum: V3 <= 1.5x legacy
Preferred: V3 <= 0.8x legacy
Quality: no V3-only missing block and no adjacent RT 2mm / 2deg regression
```
