# SlamSample Current 12x Matrix

Date: 2026-07-20

Scope: repo-local `SlamSample` only. This rerun uses the existing default CPU
Release `Slam.dll` / `SlamSample.exe` and the default `SlamSample/algPara.json`.
No code or config was changed for this run.

Command:

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\slamsample-dataset-matrix\current-20260720 --timeout-sec 900 --finish-timeout-ms 600000 --legacy-feed-sleep-ms 0
```

Output root:

```text
D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720
```

Artifacts:

- Run CSV: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\run_results.csv`
- Compare CSV: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\comparison_results.csv`
- Summary: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\summary.md`

Build preflight:

```powershell
cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1
```

Result: passed. Existing warnings only:

- `src\DataStructures\CloudWithWeight.h(116,1)` C4172
- `src\ReLoc\ReLOC_LRF.cpp(304,21)` C4477

## Timing And RT Summary

| Case | V3 sec | Legacy sec | Ratio | V3/legacy valid | Direct mean mm/deg | Relative max mm/deg | First adjacent hit |
|---|---:|---:|---:|---:|---:|---:|---|
| `bareEquip01_upper 000_300` | 32.266 | 11.219 | 2.88x | 282/275 | 5.247714/1.410987 | 2.745812/1.720094 | 109->110 2.513882mm/1.687183deg |
| `bareEquip01_upper 201_500` | 35.140 | 12.672 | 2.77x | 263/282 | 1.393420/1.811173 | 2.474804/1.923434 | 44->45 2.474804mm/1.521150deg |
| `bareEquip01_upper 301_600` | 32.844 | 11.468 | 2.86x | 265/243 | 0.875094/0.536038 | 0.794814/0.671159 | none |
| `bareEquip02_lower 000_300` | 30.079 | 8.921 | 3.37x | 86/106 | 4.683880/1.852419 | 4.366659/3.824437 | 8->9 4.366659mm/3.824437deg |
| `bareEquip02_lower 201_500` | 30.250 | 9.765 | 3.10x | 284/271 | 0.865220/0.575644 | 1.281526/0.943266 | none |
| `bareEquip02_lower 301_600` | 26.000 | 11.016 | 2.36x | 279/278 | 0.531122/0.304437 | 2.287655/2.147870 | 102->103 2.287655mm/2.147870deg |
| `bareEquip03_upper 000_300` | 22.656 | 9.313 | 2.43x | 276/248 | 12.006657/8.907598 | 11.748825/12.646141 | 106->107 11.748825mm/12.646141deg |
| `bareEquip03_upper 201_500` | 29.047 | 11.422 | 2.54x | 273/277 | 0.530525/0.286596 | 1.791898/1.517889 | none |
| `bareEquip03_upper 301_600` | 25.125 | 10.282 | 2.44x | 267/268 | 0.268397/0.206758 | 0.920818/0.853858 | none |
| `bareEquip04_upper 000_300` | 29.000 | 15.531 | 1.87x | 274/271 | 13.173219/7.939101 | 6.063781/3.858851 | 2->3 3.224913mm/1.937429deg |
| `bareEquip04_upper 201_500` | 26.234 | 12.015 | 2.18x | 272/265 | 0.815828/0.509884 | 1.241135/0.950014 | none |
| `bareEquip04_upper 301_600` | 32.484 | 9.578 | 3.39x | 190/217 | 0.477145/0.543801 | 1.849692/1.239549 | none |

Metric-only interpretation:

- All 24 runs returned `0` and produced the expected main PLY.
- Current V3 remains substantially slower than legacy in this export-on matrix:
  process elapsed ratio ranges from `1.87x` to `3.39x`.
- V3 TSDF mesh extraction is still a major timing component, ranging from
  `2.671s` to `12.976s`, while legacy mesh extraction is `0.107s` to `0.177s`.
- RT remains poor on `bareEquip03_upper 000_300` and `bareEquip04_upper 000_300`
  because direct mean drift is large and an adjacent hit exists.
- `bareEquip01_upper 000_300`, `bareEquip01_upper 201_500`,
  `bareEquip02_lower 000_300`, and `bareEquip02_lower 301_600` also have
  adjacent threshold hits.
- The cleanest current rows are `bareEquip01_upper 301_600`,
  `bareEquip02_lower 201_500`, `bareEquip03_upper 201_500`,
  `bareEquip03_upper 301_600`, `bareEquip04_upper 201_500`, and
  `bareEquip04_upper 301_600`.

## Visual Acceptance Override

User visual review on 2026-07-20 is authoritative for front-end scan stability.
If this rerun has occasional large RT deviation, do not classify that row as a
front-end stability loss when the visual tooth coverage review says otherwise.

Visual outcome by case:

| Case | Visual outcome | User observation |
|---|---|---|
| `bareEquip01_upper 000_300` | V3 wins | V3 has 2 more teeth |
| `bareEquip01_upper 201_500` | tie | no visible coverage loss |
| `bareEquip01_upper 301_600` | tie | no visible coverage loss |
| `bareEquip02_lower 000_300` | V3 loses | V3 misses 1 tooth |
| `bareEquip02_lower 201_500` | tie | no visible coverage loss |
| `bareEquip02_lower 301_600` | tie | no visible coverage loss |
| `bareEquip03_upper 000_300` | V3 loses | V3 misses 1 tooth |
| `bareEquip03_upper 201_500` | V3 wins | V3 has 1 more tooth |
| `bareEquip03_upper 301_600` | tie | no visible coverage loss |
| `bareEquip04_upper 000_300` | V3 wins | V3 has 3 more teeth |
| `bareEquip04_upper 201_500` | V3 wins | V3 has half a tooth more |
| `bareEquip04_upper 301_600` | tie | no visible coverage loss |

Front-end stability conclusion:

- V3 does not lose to legacy on front-end scan stability in this 12-case matrix.
- Net visual result is 4 V3 wins, 2 V3 losses, and 6 ties.
- The remaining quality-critical visual failures are `bareEquip02_lower 000_300`
  and `bareEquip03_upper 000_300`.
- RT outliers remain useful for diagnosing internal pose consistency, but they
  are not the acceptance source of truth for visible tooth coverage in this
  matrix.

## PLY Paths

Path convention:

- V3 mesh: `<case>\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Legacy mesh: `<case>\legacy\FinalFusionFront.ply`

Concrete paths:

- `bareEquip01_upper 000_300`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip01_upper\000_300\legacy\FinalFusionFront.ply`
- `bareEquip01_upper 201_500`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip01_upper\201_500\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip01_upper\201_500\legacy\FinalFusionFront.ply`
- `bareEquip01_upper 301_600`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip01_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip01_upper\301_600\legacy\FinalFusionFront.ply`
- `bareEquip02_lower 000_300`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip02_lower\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip02_lower\000_300\legacy\FinalFusionFront.ply`
- `bareEquip02_lower 201_500`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip02_lower\201_500\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip02_lower\201_500\legacy\FinalFusionFront.ply`
- `bareEquip02_lower 301_600`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip02_lower\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip02_lower\301_600\legacy\FinalFusionFront.ply`
- `bareEquip03_upper 000_300`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip03_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip03_upper\000_300\legacy\FinalFusionFront.ply`
- `bareEquip03_upper 201_500`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip03_upper\201_500\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip03_upper\201_500\legacy\FinalFusionFront.ply`
- `bareEquip03_upper 301_600`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip03_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip03_upper\301_600\legacy\FinalFusionFront.ply`
- `bareEquip04_upper 000_300`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip04_upper\000_300\legacy\FinalFusionFront.ply`
- `bareEquip04_upper 201_500`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip04_upper\201_500\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip04_upper\201_500\legacy\FinalFusionFront.ply`
- `bareEquip04_upper 301_600`
  - V3: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip04_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy: `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\bareEquip04_upper\301_600\legacy\FinalFusionFront.ply`
