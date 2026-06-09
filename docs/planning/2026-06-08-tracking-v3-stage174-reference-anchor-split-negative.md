# 2026-06-08 Tracking V3 Stage 174 Reference / Anchor / Fusion Split Negative Result

## Scope

Stage 174 tested whether `SurfaceMapUpdateResult` should distinguish:

- `referenceIntegrated`: accepted into the reference map;
- `fusionIntegrated`: accepted into TSDF fusion;
- guide/reference anchor promotion: whether the pipeline may advance its reference anchor.

The goal was structural: fix the Stage 173 anchor-freeze root cause without adding another dataset-specific threshold.

## Retained Code

Retained:

- `SurfaceMapUpdateResult.referenceIntegrated`
- `SurfaceMapUpdateResult.fusionIntegrated`
- producer wiring in `PointCloudSurfaceMap`, `LegacyOctreeTsdfBackend`, and `TrackingFusionSurfaceMap`
- contract assertions that fusion eligibility skip can still mean reference-map acceptance but not TSDF fusion

Not retained:

- using `referenceIntegrated` directly to advance `BasicTrackingPipeline` reference anchor
- provisional reference-only projective history for all fusion-skipped full updates
- consecutive reference-only anchor graduation
- legacy-projective-only reference-only anchor graduation

## Experiments

### 1. Direct Reference-Map Anchor Promotion

Code behavior:

- `BasicTrackingPipeline` promoted the reference anchor when `mapUpdate.referenceIntegrated == true`.

Output:

- `dist/tracking-v3-stage174-reference-anchor-split-03-201-500`
- `dist/tracking-v3-stage174-reference-anchor-split-controls`

Target result, `bareEquip03_upper 201_500`:

- V3 `296/300`, legacy `280/300`, common `278`
- direct mean/p95/max `0.743/1.720/6.289mm`, `0.887/1.867/4.432deg`
- adjacent mean/p95/max `0.436/1.563/5.945mm`, `0.235/1.123/3.718deg`
- reference diagnostics confirmed `lastAcceptedFrameId` no longer froze at `39`; frames `70..76` advanced frame by frame.

Control regression:

- `bareEquip03_upper 301_600`: direct mean `7.505mm / 8.687deg`
- `bareEquip04_upper 301_600`: direct mean `9.526mm / 10.226deg`

Conclusion:

- This proves anchor freeze is real, but one-frame reference-map acceptance is too weak to become guide/reference anchor ownership.
- Rejected.

### 2. Reference-Only Projective History Without Anchor Promotion

Output:

- `dist/tracking-v3-stage174-anchor-promotion-split-03-201-500`

Result:

- direct mean/p95/max `7.208/13.823/14.451mm`, `3.828/7.423/7.689deg`
- relative max `10.952mm / 7.055deg`

Conclusion:

- Provisional history alone does not recover the correct branch on `bareEquip03_upper 201_500`.
- Rejected.

### 3. Consecutive Reference-Only Graduation

Output:

- `dist/tracking-v3-stage174-reference-only-graduation-03-201-500`

Result:

- direct mean/p95/max `7.034/13.453/14.127mm`, `3.720/7.109/7.426deg`
- relative max `7.680mm / 4.496deg`

Conclusion:

- A confirmation-count graduation rule still graduates the wrong branch or too late.
- Rejected.

### 4. Legacy-Projective-Only Reference-Only Anchor

Output:

- `dist/tracking-v3-stage174-legacy-projective-anchor-03-201-500`

Result:

- direct mean/p95/max `2.792/6.817/9.167mm`, `3.420/7.218/10.125deg`
- relative max `6.111mm / 4.230deg`

Conclusion:

- Better than generic graduation, but still worse than the Stage 173 retained target run and not control-validated.
- Rejected.

### 5. Final Retained Diagnostic-Only Split

Output:

- `dist/tracking-v3-stage174-result-fields-retained-03-201-500`

Result:

- direct mean/p95/max `7.153/13.720/14.421mm`, `3.832/7.428/7.671deg`
- relative max `11.133mm / 7.190deg`

Conclusion:

- This result is consistent with the known repeat-run guide/TSDF phase instability from Stage 171-172.
- Do not count Stage 174 as a tracking-quality improvement.

## Root-Cause Update

The Stage 173 hypothesis was partially correct:

- stale guide/reference anchor can directly cause large guide/map-projective risk steps;
- forcing low-point reference-map acceptance to promote anchor can unfreeze that state.

But the missing structural boundary is earlier than anchor promotion:

- bad low-support raw internal ICP / point-map accepted frames can be reference-map integrated;
- if those frames become anchors, 301..600 controls drift badly;
- if they never become anchors, `bareEquip03_upper 201_500` can stay frozen or fall into the known bad phase.

The next work should move one layer earlier into candidate selection and ownership:

- separate raw internal ICP, legacy-projective, TSDF raycast, guide-frame, and map-projective candidates before final pose selection;
- only candidates with explicit grounded ownership may update reference anchor/fusion;
- low-support accepted poses may advance tracking continuity, but should not implicitly become future reference anchors.

## Verification

Passed:

```powershell
git diff --check
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

`git diff --check` still reports the pre-existing CRLF warning for `src/Interface/SlamInterface.cpp`.
