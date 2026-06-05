# Tracking V3 12-Pair Catch-Up Table

Date: 2026-06-05

Scope: repo-local `SlamSample` only. This table combines the anchor-split
`201..500` focused reruns and the non-`201..500` matrix rerun.

Primary output roots:

- `dist\tracking-v3-anchor-split-201-500-04`
- `dist\tracking-v3-anchor-split-201-500-02`
- `dist\tracking-v3-anchor-split-201-500-01-03`
- `dist\tracking-v3-anchor-split-non201-matrix`

## First-Round Minimal Recheck Set

The matrix is already complete enough for prioritization. Do not rerun all 12
pairs before the next hypothesis. The first live recheck set is:

1. `bareEquip04_upper 301_600`: strongest remaining adjacent-relative failure.
2. `bareEquip03_upper 301_600`: second strongest adjacent-relative failure.
3. `bareEquip03_upper 201_500`: `201..500` control with a true adjacent split.

## Priority Table

Sorted by adjacent-relative severity first, then direct drift and interpretability.

| # | Pair | Valid V3/legacy/common | Direct mean/p95/max | Adjacent relative mean/p95/max | First adjacent hit | Top relative outlier | V3 missing | Current read |
|---:|---|---:|---|---|---|---|---|---|
| 1 | `bareEquip04_upper 301_600` | 292/232/230 | 2.230/12.526/18.673 mm; 2.431/16.642/18.255 deg | 0.451/1.118/8.345 mm; 0.319/0.839/19.904 deg | `49->50 src=350 2.203mm/1.216deg` | `264->270 src=570 gap=6 10.264mm/13.077deg`; adjacent peaks at `275->276`, `283->284` | `172,209,211,213..214,220,258,263` | Highest-priority adjacent split. Tail outliers are mostly V3 large steps while legacy particle+ICP stays normal. |
| 2 | `bareEquip03_upper 301_600` | 293/270/263 | 1.004/2.180/6.233 mm; 1.632/2.327/10.081 deg | 0.329/1.022/7.276 mm; 0.197/0.951/8.286 deg | `11->12 src=312 2.888mm/1.885deg` | `177->178 src=478 gap=1 7.276mm/8.286deg` | `26,160..161,207..208,298..299` | True adjacent split; useful second root-cause sample. |
| 3 | `bareEquip01_upper 301_600` | 298/282/280 | 0.933/2.216/5.021 mm; 0.556/1.276/3.173 deg | 0.231/0.615/5.330 mm; 0.092/0.420/3.511 deg | `47->48 src=348 5.330mm/3.511deg` | `47->48 src=348 gap=1 5.330mm/3.511deg` | `254..255` | Single early adjacent split; lower direct drift than top two. |
| 4 | `bareEquip02_lower 000_300` | 99/101/86 | 8.087/8.681/9.161 mm; 2.889/3.105/4.045 deg | 0.216/0.447/4.052 mm; 0.128/0.349/4.852 deg | `66->67 src=66 4.052mm/4.852deg` | `64->66 src=65 gap=2 4.058mm/4.861deg` | `3,9,102..301` | Both chains have low coverage; not a clean V3-lag sample. |
| 5 | `bareEquip03_upper 000_300` | 300/281/280 | 9.396/15.576/16.319 mm; 7.610/10.824/11.500 deg | 0.386/0.928/3.614 mm; 0.173/0.682/3.094 deg | `58->59 src=58 3.614mm/3.094deg` | `95->98 src=97 gap=3 13.984mm/11.761deg` | `189` | Adjacent split exists, but the largest relative row crosses missing frames. |
| 6 | `bareEquip03_upper 201_500` | 297/283/281 | 7.070/14.583/16.407 mm; 4.148/8.043/8.357 deg | 0.415/1.447/3.687 mm; 0.205/1.065/2.697 deg | `64->65 src=265 3.120mm/2.056deg` | `136->138 src=338 gap=2 7.706mm/4.463deg` | `126,260,276` | Strong `201..500` control for adjacent split and accumulated drift. |
| 7 | `bareEquip04_upper 201_500` | 299/270/269 | 0.512/1.098/4.073 mm; 0.515/1.255/2.800 deg | 0.299/0.848/3.512 mm; 0.171/0.754/2.169 deg | `149->150 src=350 2.127mm/1.130deg` | `277->278 src=478 gap=1 3.512mm/2.169deg` | `272` | Anchor split fixed the original long-tail failure; only small residual outliers remain. |
| 8 | `bareEquip01_upper 000_300` | 300/277/277 | 9.388/13.089/13.532 mm; 6.560/7.386/7.686 deg | 0.156/0.388/0.647 mm; 0.057/0.298/2.226 deg | `199->200 src=199 0.152mm/2.226deg` | `218->219 src=218 gap=1 0.647mm/0.431deg` | `5` | Mostly clean adjacent translation; direct drift suggests accumulated/systematic offset. |
| 9 | `bareEquip04_upper 000_300` | 300/275/274 | 1.603/3.014/3.554 mm; 1.077/1.815/2.226 deg | 0.217/0.733/2.311 mm; 0.095/0.485/1.809 deg | `153->154 src=153 2.311mm/1.809deg` | `153->154 src=153 gap=1 2.311mm/1.809deg` | `143` | Small adjacent threshold hit. |
| 10 | `bareEquip02_lower 301_600` | 294/279/276 | 1.415/2.732/3.301 mm; 1.611/2.105/3.344 deg | 0.275/0.655/1.806 mm; 0.122/0.717/2.212 deg | `86->87 src=387 1.688mm/2.212deg` | `275->276 src=576 gap=1 1.806mm/0.968deg` | `55,91,130,191,262,293` | Mostly below translation threshold; small rotation exceedance. |
| 11 | `bareEquip02_lower 201_500` | 295/273/271 | 1.042/1.860/3.454 mm; 0.988/1.439/2.268 deg | 0.283/0.992/1.673 mm; 0.170/0.916/2.202 deg | `6->7 src=207 1.575mm/2.012deg` | `186->187 src=387 gap=1 1.673mm/2.202deg` | `68,155,191,230,291` | Anchor split fixed the previous translation outlier; only small rotation exceedance remains. |
| 12 | `bareEquip01_upper 201_500` | 300/264/264 | 4.679/6.657/6.968 mm; 3.172/4.025/4.278 deg | 0.192/0.476/0.991 mm; 0.084/0.395/1.034 deg | none | `152->176 src=376 gap=24 3.122mm/1.621deg` | none | Clean adjacent; direct drift is accumulated/systematic, not a fresh branch split. |

## Legacy Behavior At Current Top Outliers

### `bareEquip04_upper 301_600`

At the largest adjacent tail outliers, legacy does not depend on ReLOC:

- `frame 276/sourceIndex 576`: legacy `initSource=particle`, `success=true`,
  `reloc=false`, `roughResidual=0.026183`, `residual=0.008984`,
  `corrCount=48582`, `stepT=1.518`.
- `frame 284/sourceIndex 584`: legacy `initSource=particle`, `success=true`,
  `reloc=false`, `roughResidual=0.022917`, `residual=0.011407`,
  `corrCount=47453`, `stepT=0.685`.

V3 at the same frames selected `tsdfRaycast` after guide-frame risk rejection and
accepted large refined steps:

- `frame 276`: V3 `stepTranslationMm=9.060727`, `residual=0.224621`,
  `corr=13427`.
- `frame 284`: V3 `stepTranslationMm=8.822971`, `residual=0.169483`,
  `corr=19753`.

There is one real legacy ReLOC event near `frame 197`, but the main tail
outliers above are normal particle-initialized ICP success in legacy.

### `bareEquip03_upper 301_600`

Legacy again uses particle initialization plus normal ICP at the main outliers:

- `frame 176/sourceIndex 476`: legacy `initSource=particle`, `success=true`,
  `reloc=false`, `residual=0.017722`, `corrCount=2914`, `stepT=0.887`.
- `frame 177/sourceIndex 477`: legacy `initSource=particle`, `success=true`,
  `reloc=false`, `residual=0.009720`, `corrCount=17751`, `stepT=3.049`.
- `frame 178/sourceIndex 478`: legacy `initSource=particle`, `success=true`,
  `reloc=false`, `residual=0.015881`, `corrCount=32230`, `stepT=1.017`.

V3 around the same window uses constant-velocity / particle priors, guide risk is
rejected for `177/178`, and TSDF/projective paths can still commit large steps.

## Rejected Experiments From This Pass

1. Hardening `legacyProjectiveMaxStepFromLastAccepted*` into an unconditional
   projective hard gate was too broad. Output:
   `dist\tracking-v3-projective-step-hardgate-301-600-03-04`. It regressed
   `bareEquip03_upper 301_600` to direct mean `28.044mm / 23.864deg` with only
   `208` common frames.
2. Enabling `enableLegacyIcpReferenceAlignment=true` was not a clean fix. Output:
   `dist\tracking-v3-legacy-icp-ref-301-600-03-04`. It improved
   `bareEquip04_upper 301_600` direct p95, but worsened adjacent max
   (`11.681mm / 9.993deg`) and made `bareEquip03_upper 301_600` direct mean
   worse (`2.416mm / 3.498deg`).
3. Removing TSDF raycast rescue from `LegacyRaycastParticleReferenceRescue` was
   also too broad. Output:
   `dist\tracking-v3-particle-policy-no-tsdf-rescue-301-600-03-04`. It regressed
   both `03/04_upper 301_600` direct metrics, proving TSDF rescue is still needed
   for coverage/trajectory even though it participates in the outlier path.

## Current Root-Cause Direction

The top failures are not missing ReLOC and not a simple need for global legacy
ICP adoption. The common pattern is:

1. The guide-frame reference is rejected by risk gates.
2. TSDF raycast rescue becomes the selected grounded reference.
3. Legacy-projective alignment can accept a large from-last-accepted step because
   the current step gate mainly triggers arbitration, not final candidate
   ownership.
4. Simple removal of either projective large-step acceptance or TSDF rescue
   causes wider regressions.

Next work should inspect how TSDF/guide/projective ownership should be expressed
when guide is risk-rejected, rather than adding another single numeric threshold.
