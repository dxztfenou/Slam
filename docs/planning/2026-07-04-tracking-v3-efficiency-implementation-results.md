# Tracking V3 Efficiency Implementation Results

Date: 2026-07-04

This note records the implementation pass that followed the efficiency
brainstorm. The goal was to execute the proposed improvement families in order
and switch candidates automatically when the current path failed the same
repo-local `SlamSample` evidence gate.

Scope stayed limited to `D:\code\slam-refactor` and built-in `SlamSample`.
No downstream project was used, no threshold sweep was performed, and
`PointImage` / `RangeImage` were not introduced into V3 core.

## Verification

Code verification passed after the implementation changes:

```powershell
git diff --check
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

## Implemented Code Candidates

### Track 1: Native Primary Initializer Arbiter

Implemented a default-off pipeline option:

```text
trackingV3.pipeline.enableNativePrimaryInitializerArbiter
```

The candidate bypasses primary legacy-particle coarse only when the normal
V3-native prior is contiguous, reference coverage is sufficient, and the prior
update is within the existing primary-coarse arbiter step bounds. It adds
separate runtime counters and CSV flags for native-primary bypass / large-update
reject diagnostics.

Focused result:

- Output root:
  `dist\tracking-v3-efficiency-1p5-native-primary-initializer-focused-20260704`
- V3 `37.305s`, legacy `23.336s`, ratio about `1.599x`.
- V3 valid `299/300`, legacy valid `266/300`.
- Adjacent RT was clean.
- Runtime buckets: `referenceSec=10.549`, `coarseSec=3.111`,
  `mapUpdateSec=13.011`, `fineSec=2.711`, `relocSec=3.043`.
- Native initializer summary: `considered=298`, `bypassed=180`,
  `largeUpdateRejected=111`, `bypassAccepted=179`.

Decision:

- Useful but insufficient as a standalone path.
- Do not tune thresholds. The remaining cost is still mostly
  `mapUpdate + reference + final lifecycle`, not primary coarse alone.

### Track 2: Final-Fusion Guide Refresh Suppression

Implemented a default-off reference option:

```text
trackingV3.reference.suppressFinalFusionGuideRefreshWhenTrackingReferenceReady
```

It suppresses final-fusion map guide refresh after the dedicated
tracking-reference TSDF map is ready. The tracking-reference map still owns the
tracking guide/reference lifecycle; the final-fusion map stops paying a second
guide-refresh cost. A compatibility spelling is also accepted:

```text
trackingV3.reference.suppressFinalFusionGuideAfterTrackingReferenceReady
```

Focused baseline-only result:

- Output root:
  `dist\tracking-v3-efficiency-1p5-final-guide-suppress-focused-20260704`
- V3 `36.800s`, legacy `23.305s`, ratio about `1.579x`.
- Adjacent RT was clean.
- `integrateFusionGuideUpdateSec` dropped to `0.000`.
- `guideRefreshSuppressedAfterTrackingReferenceReady=119`.

Decision:

- This is a real structural lifecycle cut, but standalone it still misses the
  `1.5x` target.
- Keep as a default-off candidate/diagnostic boundary, not as an accepted
  default.

### Track 1 + Track 2: Native Primary Plus Final-Guide Suppression

Focused result:

- Output root:
  `dist\tracking-v3-efficiency-1p5-native-primary-plus-final-guide-suppress-focused-20260704`
- V3 `32.630s`, legacy run in same matrix, focused adjacent RT clean.
- `integrateFusionGuideUpdateSec=0.000`.

Controls rejected it:

- Output root:
  `dist\tracking-v3-efficiency-1p5-native-primary-plus-final-guide-suppress-controls-20260704`
- `bareEquip01_upper`: V3 valid only `150/300`, `relocSec=158.118`,
  total `243.329s`; adjacent hit at `151->152 @sourceIndex=352`,
  `5.865127mm / 3.707469deg`.
- `bareEquip04_upper`: adjacent hit at `296->297 @sourceIndex=497`,
  `5.448055mm / 3.623604deg`.

Decision:

- Rejected. The combination hits focused runtime but moves failure into
  recovery/reloc and control-row branch risk.

### Track 1 Old Arbiter + Track 2 Final-Guide Suppression

Focused result:

- Output root:
  `dist\tracking-v3-efficiency-1p5-arbiter-plus-final-guide-suppress-focused-20260704`
- V3 `32.013s`, legacy `23.371s`, ratio `1.370x`.
- V3 valid `299/300`, adjacent RT clean.
- `coarseCalls=121`, `coarseSec=2.781`.
- `integrateFusionGuideUpdateSec=0.000`.

Controls rejected it:

- Output root:
  `dist\tracking-v3-efficiency-1p5-arbiter-plus-final-guide-suppress-controls-20260704`
- `bareEquip01_upper`: V3 valid `148/300`, total `252.294s`,
  `relocSec=152.954`.
- `bareEquip02_lower`: first adjacent hit at `185->186 @sourceIndex=386`,
  `9.695036mm / 6.477433deg`.
- `bareEquip03_upper`: first adjacent hit at `66->67 @sourceIndex=267`,
  `2.167094mm / 1.275533deg`.
- `bareEquip04_upper`: adjacent RT clean and fast, but this does not rescue
  the failed controls.

Decision:

- Rejected as default behavior. The focused row is excellent, but the same
  control failure class that rejected the old arbiter remains.

### Track 3: Async Final-Fusion Scheduling

Tested the existing async final-fusion scheduling config:

```text
dist\tracking-v3-efficiency-1p5-configs\algPara.v3.async-final-fusion.json
```

Focused result:

- Output root:
  `dist\tracking-v3-efficiency-1p5-async-final-fusion-focused-20260704`
- V3 `39.105s`, legacy `23.399s`, ratio about `1.671x`.
- Adjacent hit at `295->296 @sourceIndex=496`,
  `1.937503mm / 4.438518deg`.
- `asyncFusionQueued=157`, `asyncFusionIntegrated=157`, but
  `integrateFusionGuideUpdateSec=1.941` and total wall time stayed high.

Decision:

- Rejected. It misses the focused runtime target and introduces an adjacent RT
  rotation hit.

## Final Conclusion

All brainstormed implementation families were executed at least once:

- V3-native primary initializer: implemented and measured, useful but not
  enough alone.
- Reference/fusion lifecycle split: final-fusion guide suppression implemented
  and measured, real cut but not enough alone.
- Combined primary-coarse cuts with lifecycle cut: focused wins, control
  failures.
- Scheduling/overlap: focused failure.

The strongest conclusion is that the remaining `1.5x` path cannot be reached
by stacking small guard/cadence/suppression switches. The safe route needs a
deeper replacement boundary:

1. A V3-native primary initializer that preserves the useful correction role of
   legacy particle coarse without broad post-hoc probes.
2. A deeper TSDF reference/fusion state split that removes lifecycle work rather
   than moving it into guide, ReLOC, or recovery.

Do not continue with threshold tuning, cooldowns, accepted probes, routine
tracking-reference hard suppression, or async final-fusion as standalone
solutions.
