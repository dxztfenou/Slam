# Tracking V3 Stage 159 Trusted Matrix

Date: 2026-06-06

Scope: repo-local `SlamSample` only. This refresh used the Stage 157 runner
contract with absolute split config paths and PLY pruning.

Output root:

`dist\tracking-v3-stage159-trusted-matrix`

Configs:

- V3:
  `D:\code\slam-refactor\dist\tracking-v3-retained-frame-fix\algPara.trackingv3-interface.json`
- legacy:
  `D:\code\slam-refactor\SlamSample\algPara.json`

Run:

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe `
  --v3-config D:\code\slam-refactor\dist\tracking-v3-retained-frame-fix\algPara.trackingv3-interface.json `
  --legacy-config D:\code\slam-refactor\SlamSample\algPara.json `
  --output-root D:\code\slam-refactor\dist\tracking-v3-stage159-trusted-matrix `
  --prune-extra-ply `
  --timeout-sec 600 `
  --finish-timeout-ms 600000
```

All 24 runs exited `0`; no case timed out. Matrix elapsed time was
`3154.297s`. `comparison_results.csv` has 12 plot rows with
`plotReturnCode=0`.

## Current Counts

Counting must include coverage, not only RT on the common subset.

- Loose close-to-legacy: `4/12`.
- Strict coverage plus adjacent-safe: `1/12`.
- Raw adjacent no-hit only: `3/12`, but two are not real close cases:
  - `bareEquip01_upper 201_500` has only `18/300` V3 valid poses.
  - `bareEquip01_upper 301_600` misses the tail `257..300`.

Loose close cases:

- `bareEquip02_lower 201_500`
- `bareEquip04_upper 000_300`
- `bareEquip04_upper 201_500`
- `bareEquip04_upper 301_600`

Strict coverage plus adjacent-safe case:

- `bareEquip04_upper 000_300`

## Priority Table

Sorted by stability/coverage first, then adjacent-relative divergence, then
direct drift and interpretability.

| # | Pair | Valid V3/legacy/common | Direct mean/p95/max | Adjacent relative mean/p95/max | First adjacent hit | V3 missing | Current read |
|---:|---|---:|---|---|---|---|---|
| 1 | `bareEquip01_upper 201_500` | 18/284/17 | 0.717/4.513/6.290 mm; 0.648/3.786/4.795 deg | 0.111/0.213/0.229 mm; 0.091/0.231/0.305 deg | none | `17..27,29..30,32..300` | Highest-priority coverage failure. The clean adjacent subset is misleading because V3 dies after source `231`. Start with validator/reference/recovery logs, not direct RT. |
| 2 | `bareEquip03_upper 201_500` | 297/276/274 | 7.115/13.470/14.495 mm; 3.812/7.190/8.053 deg | 0.448/1.554/7.716 mm; 0.266/1.363/4.490 deg | `40->41 @src 241 3.666mm/3.195deg` | `126,260,276` | Strong `201..500` adjacent split plus accumulated drift; best precision root-cause sample after the coverage collapse. |
| 3 | `bareEquip03_upper 301_600` | 295/265/260 | 1.064/2.246/6.567 mm; 1.850/2.806/10.002 deg | 0.266/0.837/7.607 mm; 0.134/0.686/8.155 deg | `177->178 @src 478 7.607mm/8.155deg` | `26,160..161,207,298` | True adjacent branch split remains; use as the control for any recovery/graduation change. |
| 4 | `bareEquip02_lower 301_600` | 295/274/272 | 2.276/4.691/7.152 mm; 2.344/2.747/8.006 deg | 0.300/0.842/6.409 mm; 0.173/0.744/6.644 deg | `9->10 @src 310 6.409mm/6.644deg` | `91,130,191,262,293` | Early adjacent split, direct p95 still high. Worth diagnosing after `03` because coverage is otherwise good. |
| 5 | `bareEquip03_upper 000_300` | 300/287/286 | 4.682/10.156/10.814 mm; 6.061/8.920/9.476 deg | 0.409/1.325/6.967 mm; 0.194/0.871/9.488 deg | `96->97 @src 96 6.967mm/9.488deg` | `189` | Clear adjacent split and high direct drift; not as urgent as `03 201/301` because it is outside the old 201..500 focus. |
| 6 | `bareEquip01_upper 000_300` | 298/282/281 | 11.051/21.779/22.333 mm; 8.624/15.711/15.945 deg | 0.197/0.638/3.803 mm; 0.091/0.390/2.524 deg | `228->229 @src 228 2.097mm/1.584deg` | `5,218,234` | Large direct drift with only a late adjacent threshold hit. Likely accumulated/systematic offset after earlier divergence. |
| 7 | `bareEquip02_lower 000_300` | 99/102/89 | 8.347/9.062/23.689 mm; 3.026/3.384/13.281 deg | 0.657/0.699/18.369 mm; 0.405/0.479/11.640 deg | `66->67 @src 66 4.127mm/4.762deg` | `3,9,102..301` | Noisy baseline: both chains have very poor coverage. Keep as a stability sentinel, not the first fix target. |
| 8 | `bareEquip01_upper 301_600` | 254/290/245 | 1.046/1.726/20.492 mm; 0.909/1.264/25.853 deg | 0.205/0.559/1.000 mm; 0.087/0.464/1.403 deg | none | `254..255,257..300` | Adjacent-safe on the common subset, but V3 misses the tail. Diagnose after the more severe `01 201_500` coverage collapse. |
| 9 | `bareEquip04_upper 301_600` | 288/250/248 | 1.115/1.821/4.587 mm; 1.219/2.350/3.156 deg | 0.385/1.018/3.220 mm; 0.254/0.974/2.503 deg | `49->50 @src 350 2.208mm/1.217deg` | `172,209,211,213..214,220,235,249..250,256,258,263` | Loose-close but not strict. Residual adjacent issue remains after the local-anchor provisional work. |
| 10 | `bareEquip02_lower 201_500` | 296/274/272 | 1.449/2.526/4.236 mm; 1.159/1.582/3.097 deg | 0.312/1.075/3.197 mm; 0.192/0.859/2.605 deg | `158->159 @src 359 1.863mm/2.605deg` | `68,191,230,291` | Loose-close. Remaining issue is small rotation-heavy adjacent outlier plus direct p95 translation. |
| 11 | `bareEquip04_upper 201_500` | 299/271/270 | 0.807/2.354/3.511 mm; 0.956/2.483/3.319 deg | 0.277/0.877/2.353 mm; 0.125/0.588/2.351 deg | `149->150 @src 350 2.154mm/1.139deg` | `272` | Loose-close. Original large tail failure is gone; remaining outlier is small enough to defer. |
| 12 | `bareEquip04_upper 000_300` | 300/277/276 | 1.360/2.368/2.679 mm; 0.917/1.579/1.997 deg | 0.222/0.756/1.775 mm; 0.077/0.458/1.694 deg | none | `143` | Best current strict case. Keep as regression guard. |

## Immediate Next Targets

1. `bareEquip01_upper 201_500`: investigate why V3 stops producing world poses
   after `frameId=31/sourceIndex=231`. This is a stability/coverage regression
   and should be handled before more precision work.
2. `bareEquip03_upper 201_500`: diagnose adjacent split at
   `40->41/sourceIndex=241`; compare legacy particle/ICP behavior around that
   window.
3. `bareEquip03_upper 301_600`: keep as control for any structural recovery or
   reference-graduation change.

Do not tune thresholds for these cases until the validator/reference/recovery
state explains the failure mode.
