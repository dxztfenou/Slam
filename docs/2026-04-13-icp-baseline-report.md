# ICP Baseline Report

**Date:** 2026-04-13
**Branch:** `feature/icp-optimization`
**Dataset:** `D:\Data\output260327_ yiguanshi\Upper`
**Frame Range:** `0~1445`
**Executable:** `D:\code\slam_frame\dist\bin\Release\SlamSample.exe`
**Config:** `D:\code\slam_frame\build\algPara.json`
**Raw Log:** `build/docs/2026-04-13-icp-baseline-run.log`

---

## Run Summary

From `SLAMSAMPLE_SUMMARY`:

```text
attempted=1446
fed=1446
skippedMissing=0
skippedReadFail=0
totalMs=127520.148
avgInputMs=88.188
```

Interpretation:
- Input path and frame range are valid.
- No missing files and no image read failures occurred.
- This run is usable as the benchmark baseline.

---

## ICP Summary

From `ICP_SUMMARY`:

```text
attempted=1445
success=190
failure=1255
successRate=13.15%
rejectRet=1255
rejectUnstable=0
rejectRotation=0
relocTriggered=0
relocSuccess=0
relocFailure=0
relocSuccessRate=0.00%
preFrameSuccess=0
avgResidualAll=431141.950412
avgResidualSuccess=0.014859
p50Residual=0.274100
p95Residual=1000000.000000
maxResidual=1000000.000000
avgOverlapFix=0.0314
avgOverlapMove=0.0487
avgFineMs=6.915
p95FineMs=18.399
maxFineMs=31.999
avgTrackMs=6.915
p95TrackMs=18.399
maxTrackMs=31.999
```

---

## Key Findings

1. Current fine ICP baseline is extremely weak on this dataset.
- Success rate is only `13.15%`.
- Failures dominate the sequence: `1255 / 1445`.

2. Nearly all failures collapse into one mode.
- `rejectRet=1255`
- `rejectUnstable=0`
- `rejectRotation=0`

This means the current dominant failure is not post-check rejection by stability or rotation gate. It is the ICP routine itself returning a non-OK status, overwhelmingly `ret=7` in sampled logs.

3. ReLOC is not participating at all.
- `relocTriggered=0`
- `relocSuccess=0`
- `relocFailure=0`

This is a major observation. Before optimizing fancy recovery logic, we need to understand why the expected failure recovery path is not activating on this run.

4. Residual distribution is highly pathological.
- `avgResidualSuccess=0.014859` is reasonable for successful frames.
- But overall residual is dominated by sentinel-like bad values.
- `p95Residual=1000000.000000`
- `maxResidual=1000000.000000`

This strongly suggests the current implementation often emits a fallback or sentinel residual on hard failure.

5. Overlap is very poor overall.
- `avgOverlapFix=0.0314`
- `avgOverlapMove=0.0487`

This matches the hypothesis that most failures are driven by low-overlap or broken correspondence generation.

6. Timing is not the immediate bottleneck.
- `avgFineMs=6.915`
- `p95FineMs=18.399`

The system is failing fast, not spending too long trying. So robustness should clearly remain the first optimization target.

---

## Representative Frame Evidence

### Early catastrophic mismatch

```text
frameId=13 success=false icpRet=7 stable=true residual=0.345148 corrCount=0 overlapFix=0.0000 overlapMove=0.0000 stepT=155.920
```

Meaning:
- correspondence fully collapsed
- huge motion estimate
- hard ICP failure before later gates matter

### Low-overlap but finite-correspondence failure

```text
frameId=202 success=false icpRet=7 stable=false residual=0.012579 corrCount=2623 overlapFix=0.0155 overlapMove=0.1821 stepT=1.125
```

Meaning:
- some correspondences exist
- overlap against refer frame is still tiny
- failure is not only about large motion; it can also happen in weak-overlap local minima

### Large-motion collapse with some correspondences

```text
frameId=217 success=false icpRet=7 stable=false residual=0.034131 corrCount=1036 overlapFix=0.0061 overlapMove=0.0072 stepT=73.454
```

Meaning:
- correspondence count is non-zero but functionally unusable
- the system still drifts into very large step estimates

### Persistent late-sequence failure

```text
frameId=1000 success=false icpRet=7 stable=true residual=1000000.000000 corrCount=0 overlapFix=0.0000 overlapMove=0.0000 stepT=23.176
frameId=1400 success=false icpRet=7 stable=true residual=1000000.000000 corrCount=0 overlapFix=0.0000 overlapMove=0.0000 stepT=53.409
```

Meaning:
- this is not a small local bad patch only
- failure persists deep into the sequence

---

## Baseline Conclusion

This baseline confirms three things:

1. The optimization work must stay **robustness-first**.
2. The first improvement tasks should target:
- correspondence validity
- overlap preservation
- ICP failure-mode diagnosis
- ReLOC trigger path visibility
3. Multi-hypothesis tracking is still relevant, but before committing to it we need to understand why the current system never triggers ReLOC on this benchmark run.

---

## Updated Priority After Baseline

Based on actual run data, the practical execution priority should be:

1. Benchmark logging and failure classification
2. Diagnose why `ret=7` dominates and why `ReLOC` is never triggered
3. Improve correspondence robustness and overlap preservation
4. Improve degeneracy handling and convergence logic
5. Prototype multi-hypothesis tracking only after the above baseline failure mode is better understood

---

## Commit Guidance For Subsequent Tasks

For every future task, compare against this baseline.

Only commit a task if one or more of the following improve on the same run:
- `successRate`
- `rejectRet`
- `relocSuccessRate` if ReLOC starts participating
- `p95Residual`
- `avgOverlapFix` / `avgOverlapMove`

If a task does not improve metrics, record whether the cause is:
- algorithm problem
- implementation problem
- test environment problem
- measurement problem
