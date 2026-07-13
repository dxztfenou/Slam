# Tracking V3 r31 Recovery / Fine / Coarse Structural Analysis

Date: 2026-07-10

Evidence root:

```text
dist\tracking-v3-default-retained-notify-controls-r31
```

## Executive Conclusion

`bareEquip01_upper` and `bareEquip02_lower` are not slow because one ICP kernel is
slightly inefficient. They are slow because one tracking failure changes the
pipeline topology from one normal attempt per frame into a repeated candidate
matrix:

```text
primary runPoseAttempt
  + optional alternate-prior fine
legacy-ICP-reference rescue runPoseAttempt
  + optional alternate-prior fine
particle-prior retry runPoseAttempt
  + optional alternate-prior fine
ReLOC attempt
```

The resulting long failure tails repeatedly execute four or six fine-alignment
calls per source frame. The same tails also execute two or three coarse particle
searches and a forced particle motion-prior estimate per frame.

The decisive evidence is:

- `bareEquip01_upper` enters a continuous rejected tail at frame `218..301`
  (`84` frames). Most tail frames execute `4` or `6` fine calls.
- `bareEquip02_lower` enters a continuous rejected tail at frame `102..301`
  (`200` frames). Exactly `78` tail frames execute `4` fine calls and `120`
  execute `6` fine calls; the remaining two execute `3`.
- Particle retry acceptance is nearly zero:
  - 01: `87` attempted, `1` accepted.
  - 02: `202` attempted, `0` accepted.
- ReLOC acceptance is zero:
  - 01: `85` attempted, `0` accepted.
  - 02: `201` attempted, `0` accepted.
- ReLOC itself costs only `0.005s / 0.012s`; it is not the direct hotspot.
  Its repeated input failure proves that the recovery planner keeps scheduling
  a branch whose required surface-map input is unavailable.

Therefore the next optimization must replace the attempt topology. It must not
be another threshold, retry budget, or per-dataset gate.

## Timing Reliability

The machine was not idle during r31. Absolute wall time is load-contaminated.
The following evidence remains reliable enough for structural diagnosis:

- same-run source-neutral V3/legacy ratios;
- internal scoped stage timers from one V3 process;
- call counts and branch counts;
- per-frame CSV multiplicity;
- accepted/rejected and branch-result counts.

No conclusion below depends on a small wall-time delta.

## Dataset Evidence

| Dataset | V3 / legacy | Accepted | Fine calls | Coarse calls | Motion prior | Coarse | Fine | Pipeline total |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| bareEquip01_upper | `2.498x` | `216/301` | `688` | `229` | `5.342s` | `6.856s` | `12.158s` | `27.478s` |
| bareEquip02_lower | `6.353x` | `100/301` | `1147` | `526` | `14.763s` | `16.470s` | `25.163s` | `59.190s` |
| bareEquip03_upper | `0.768x` | `301/301` | `344` | `7` | `0.478s` | `0.068s` | `2.482s` | `5.347s` |
| bareEquip04_upper | `0.984x` | `289/301` | `375` | `42` | `1.059s` | `0.534s` | `3.735s` | `7.294s` |

For the two slow rows:

- 01: motion prior + coarse + fine is `24.356s`, or `88.6%` of pipeline time.
- 02: motion prior + coarse + fine is `56.396s`, or `95.3%` of pipeline time.

Reference, validation, map commit, retained snapshot, and ReLOC execution are
not the dominant buckets in these runs.

## Per-Frame Attempt Multiplicity

### bareEquip01_upper

Fine rows per frame:

| Fine rows | Frames |
|---:|---:|
| 1 | 192 |
| 2 | 22 |
| 3 | 1 |
| 4 | 32 |
| 5 | 3 |
| 6 | 51 |

Rejected-frame runs:

```text
frame 200
frames 218..301
```

The long tail contains the repeated recovery topology. Its dominant patterns
are:

- `51` frames: rejected primary + particle retry + ReLOC, `6` fine rows.
- `32` frames: rejected primary + particle retry + ReLOC, `4` fine rows.

The difference between four and six rows is whether the forced particle branch
produces a usable prior/reference and reaches `runPoseAttempt`.

### bareEquip02_lower

Fine rows per frame:

| Fine rows | Frames |
|---:|---:|
| 1 | 95 |
| 2 | 4 |
| 3 | 4 |
| 4 | 78 |
| 6 | 120 |

Rejected-frame runs:

```text
frame 47
frames 102..301
```

The `200`-frame long tail is almost perfectly explained by:

- `120` frames with six fine rows;
- `78` frames with four fine rows;
- `2` frames with three fine rows.

This is a stable execution pattern, not random timing noise.

## Coarse Cost Amplification

The coarse aligner is invoked once by each full `runPoseAttempt`, except when
the primary normal path is deferred or bypassed. Alternate-prior hypotheses
reuse the coarse result but still run another fine alignment.

### bareEquip01_upper

| Coarse attempt kind | Calls | Time |
|---|---:|---:|
| Primary | 85 | `2.492s` |
| TSDF retry | 1 | `0.000s` |
| Particle-prior retry | 55 | `1.680s` |
| Legacy-ICP rescue | 88 | `2.684s` |

The explicitly duplicated recovery branches account for `143` coarse calls and
`4.364s`. The `85` primary coarse calls are also concentrated in the lost tail:
after the previous frame is no longer accepted, primary coarse defer cannot
apply, so primary itself becomes a recovery-cost path.

### bareEquip02_lower

| Coarse attempt kind | Calls | Time |
|---|---:|---:|
| Primary | 201 | `6.376s` |
| TSDF retry | 1 | `0.000s` |
| Particle-prior retry | 121 | `3.811s` |
| Legacy-ICP rescue | 203 | `6.283s` |

The explicitly duplicated recovery branches account for `324` coarse calls and
`10.094s`. Primary contributes another `201` calls / `6.376s` because every
frame in the persistent lost tail is treated as a fresh full primary attempt.

The legacy-ICP rescue branch receives the same reference and prior candidate set
as the current attempt, but calls `runPoseAttempt` again. It therefore rebuilds
coarse work even though the branch distinction is a fine-aligner route choice.
This is structurally redundant.

## Fine Cost Amplification

### bareEquip01_upper

| Fine sub-path | Attempts / candidates | Used | Time |
|---|---:|---:|---:|
| Ordered-reference ICP | 685 | 233 | `3.321s` |
| Legacy projective | 450 | 0 | `1.738s` |
| Legacy ICP | 454 | 4 | `7.065s` |

Total fine time is `12.157s`. Legacy ICP plus legacy projective consume
`8.803s` (`72.4%`) while producing only four selected legacy-ICP results and
zero selected projective results.

### bareEquip02_lower

| Fine sub-path | Attempts / candidates | Used | Time |
|---|---:|---:|---:|
| Ordered-reference ICP | 1144 | 123 | `5.188s` |
| Legacy projective | 1026 | 0 | `4.964s` |
| Legacy ICP | 1032 | 6 | `14.922s` |

Total fine time is `25.162s`. Legacy ICP plus legacy projective consume
`19.886s` (`79.0%`) while producing only six selected legacy-ICP results and
zero selected projective results.

The failure route is therefore doing more than rerunning the same algorithm. A
single fine call can evaluate ordered-reference ICP, legacy projective, and
legacy ICP candidates before selecting or rejecting a result. Repeating that
fine call four or six times multiplies a multi-candidate evaluation.

## Motion-Prior Amplification

The slow rows spend `5.342s / 14.763s` in motion prior, versus `0.478s / 1.059s`
on the healthy rows.

The forced particle retry path performs:

1. a new forced particle motion-prior estimate;
2. a new reference acquisition;
3. a full `runPoseAttempt`;
4. another alternate-prior fine evaluation when an alternative candidate is
   available.

Its measured acceptance rate is `1/87` on 01 and `0/202` on 02. This is not a
useful default per-frame recovery route in the persistent lost tail.

## ReLOC Is Not The Direct Hotspot

The CSV reports `85 / 201` ReLOC attempts on 01/02, all rejected. The V3 logs
show the repeated failure:

```text
legacy feature ReLOC requires a current frame and surface map
```

Measured ReLOC time is only `0.005s / 0.012s`. Removing only the ReLOC call
would not materially improve runtime.

The important issue is that the scheduler reaches ReLOC only after paying for
the primary, legacy-rescue, and particle branches. ReLOC then proves that no
recoverable surface-map context exists, but the next frame repeats the entire
sequence.

## State-Lifecycle Evidence

The map update counts equal accepted-frame counts:

```text
bareEquip01_upper: mapUpdates=216, accepted=216
bareEquip02_lower: mapUpdates=100, accepted=100
```

After frames `218` and `102`, respectively, the accepted map stops advancing.
However, V3 continues building references and evaluating attempts:

```text
bareEquip01_upper: referenceBuilds=357
bareEquip02_lower: referenceBuilds=423
```

The repeated branches are therefore operating against a stale accepted state.
There is no recovery-episode lifecycle that changes the execution plan after
the first no-yield recovery sequence.

## Legacy Comparison

Legacy does not use the V3 candidate-matrix topology.

### bareEquip01_upper

- `294` `ICP_METRIC` rows for `294` unique frame IDs.
- All use `initSource=particle`.
- `277` succeed and `17` fail.
- No `RELOC_METRIC` execution.
- Summed log timing: rough `1.406s`, fine `6.686s`, tracking `8.092s`.
- Example: frames 9 and 10 fail, frame 11 returns to a normal successful
  particle-initialized ICP. Legacy does not run four or six same-frame fine
  candidates before moving on.

### bareEquip02_lower

- `199` `ICP_METRIC` rows for `150` unique frame IDs.
- `150` particle-initialized rows and `49` `reloc_particle` rows.
- `51` ReLOC metrics are emitted and all fail.
- Summed logged ICP timing is `3.300s`.

This row's legacy tracker also loses the tail (`88/301` valid world poses, last
valid source index `100`), so its `3.300s` ICP sum is not a full successful
301-frame tracking baseline. It is still valid topology evidence: even here,
legacy expands from 150 unique frames to 199 ICP calls (`1.33` calls per
processed frame), not to V3's `1147` fine calls for 301 frames (`3.81` calls per
frame).

The key difference is architectural:

- legacy executes a primary particle rough registration plus one ICP, with a
  bounded relocation retry when triggered;
- V3 materializes multiple full attempt branches and nests an alternate-prior
  fine evaluation inside each branch.

## Root Causes

### 1. Candidate arbitration owns execution

`runPoseAttempt` is both a candidate factory and the complete execution unit.
As a result, asking for another candidate automatically repeats coarse, fine,
and validation even when most inputs are shared.

### 2. Alternate prior is nested inside every attempt

After the selected initializer is refined, `runPoseAttempt` may refine a second
prior hypothesis with the same reference and coarse result. A recovery branch
therefore commonly means two fine calls, not one.

### 3. Legacy rescue is modeled as a full attempt

The legacy-ICP reference rescue changes the fine route, but it re-enters
`runPoseAttempt` and repeats coarse alignment. It should be a fine-only
escalation over shared frame/reference/initializer context.

### 4. Particle retry recreates the whole frame context

The particle branch repeats motion prior, reference acquisition, coarse, fine,
and optional alternate-prior fine. Its near-zero acceptance rate makes it the
largest no-yield recovery branch.

### 5. Recovery has no episode-level state

After a persistent failure, every new frame starts the same full branch matrix
against the same last accepted map state. The pipeline does not distinguish:

- first recoverable failure;
- continued recovery with new evidence;
- lost tracking with no usable surface-map recovery input.

### 6. Fine route evaluates non-winning legacy candidates

On the slow rows, legacy projective is selected zero times and legacy ICP is
selected only `4 / 6` times, but together they consume `72% / 79%` of fine
time. Diagnostic candidate evaluation has leaked into the production failure
path.

## Structural Replacement Plan

### Phase A: Add row-level execution identity

Before behavior changes, extend diagnostics with:

- `attemptKind` for each fine row;
- `parentAttemptKind`;
- `recoveryEpisodeId`;
- shared reference/coarse context IDs;
- fine route executed and winning route;
- whether the fine row was selected-initializer or alternate-prior evaluation.

The current CSV repeats frame-summary final-attempt fields on every fine row.
It cannot directly attribute each row to primary, rescue, or particle retry.
The aggregate conclusion above is rigorous because call counts, multiplicity,
and code topology match, but the next implementation should remove this
observability gap.

### Phase B: Introduce a shared FrameTrackingContext

Build once per frame:

- frame quality;
- motion-prior candidate set;
- selected reference;
- coarse candidate for that reference;
- retained source/reference views required by fine alignment.

Recovery routes receive this context instead of calling `runPoseAttempt` from
the top.

Required ownership rule:

```text
one reference build per reference state
one coarse evaluation per reference/prior state
multiple fine routes may read the shared context
```

This keeps `PointImage` / `RangeImage` private to legacy adapters. The shared
V3 context must use V3-native frame/reference handles and opaque adapter-owned
scratch state.

### Phase C: Replace branch matrix with progressive escalation

Normal route:

```text
selected initializer -> ordered-reference ICP -> validate
```

Recovery escalation:

```text
if ordered route is recoverable:
  run one explicit fine fallback on the shared context
  choose between primary and fallback
```

Do not automatically run an alternate-prior fine inside every attempt. Rank or
select the initializer before expensive fine evaluation. A second fine route
must represent a distinct recovery ownership decision, not an implicit nested
comparison.

### Phase D: Make legacy rescue fine-only

Replace:

```text
legacy rescue -> runPoseAttempt -> coarse -> fine -> optional second fine
```

with:

```text
legacy rescue -> legacy ICP fine route using shared reference/initializer
```

Expected direct saving from r31 coarse timers:

- 01: up to `2.684s` from legacy-rescue coarse work.
- 02: up to `6.283s` from legacy-rescue coarse work.

Fine savings should be larger because the rescue route must stop evaluating
unrelated projective/ordered candidates once its route is explicitly chosen.

### Phase E: Make particle recovery episode-scoped

Create explicit lifecycle states:

```text
Healthy
Recovering
Lost
```

- `Healthy`: normal single-route tracking.
- `Recovering`: one escalated recovery plan using the current frame's new
  evidence and shared context.
- `Lost`: no accepted map progress and no executable ReLOC context; use a
  lightweight reacquisition path instead of replaying primary + rescue +
  particle on every frame.

Transitions must be based on actual branch results and capability availability,
not tuned residual or motion thresholds.

The particle prior should be computed when entering or materially advancing a
recovery episode, not once per branch and not blindly once per lost-tail frame.

### Phase F: Remove production-only diagnostic candidate work

- Legacy projective evaluation must not remain an always-evaluated candidate
  when its adoption count is zero.
- Legacy ICP should execute only as the selected explicit fallback route.
- Optional comparative diagnostics may remain behind an existing explicit
  diagnostic/test configuration, not the default production route.

## Expected Saving Range

The measured removable pools are:

### bareEquip01_upper

- duplicate recovery coarse: `4.364s`;
- legacy projective + legacy ICP fine evaluation: `8.803s`;
- excess forced-particle motion prior above healthy-row scale: several seconds.

The practical structural saving range is approximately `10s..15s`. Reducing
pipeline time from `27.478s` toward `12s..17s` would place this row near the
initial `1.5x` target against legacy runtime `11.061s`.

### bareEquip02_lower

- duplicate recovery coarse: `10.094s`;
- legacy projective + legacy ICP fine evaluation: `19.886s`;
- forced-particle motion-prior amplification: more than `10s` above healthy
  rows.

This row cannot be fixed only by making individual kernels faster. The
`200`-frame lost tail must stop replaying the full attempt matrix. A
lightweight lost/reacquisition lifecycle is required to approach `1.5x`.

## Verification Gates

No parameter sweep is required.

1. Build and contract:

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

2. Rerun the same four `000_300` controls with feed-neutral and mesh-skipped
   timing.

3. Structural gates:

- no persistent `4`/`6` fine-row tail after tracking loss;
- legacy rescue performs zero additional coarse calls;
- particle retry acceptance and execution are reported per recovery episode;
- projective and legacy-ICP execution counts reflect selected routes rather
  than speculative candidates;
- healthy 03/04 rows do not gain extra attempts.

4. Timing gate:

- 01/02 motion prior + coarse + fine time must fall materially;
- primary goal remains V3 `<= 1.5x` legacy;
- retain the longer-term `<= 0.8x` ambition only after the branch matrix is
  removed.

5. Quality gate:

- generate mesh-enabled outputs after the structural timing run;
- provide V3 and legacy PLY paths for user visual inspection;
- use RT differences to locate inspection regions, not as an automatic reject.

## Explicit Non-Solutions

- no threshold tuning;
- no per-dataset exception;
- no retry-count budget layered onto the current branch matrix;
- no broad disabling of recovery without a replacement lifecycle;
- no CUDA-first optimization of duplicated work;
- no `PointImage` / `RangeImage` in V3 core.

CUDA can accelerate an individual coarse or ICP call, but it cannot fix a frame
executing four or six fine calls. Remove execution multiplicity first, then
profile the surviving single-route kernels.

## 2026-07-10 Implementation Evidence: r33-r35

### r33 rejected: shared primary coarse plus legacy-only rescue

r33 tested two assumptions together:

- legacy rescue could reuse the primary coarse result;
- legacy rescue could execute legacy ICP only.

Output root:

```text
dist\tracking-v3-recovery-shared-coarse-r33
```

The result was rejected:

- `bareEquip01_upper` valid poses fell from r31 `216` to `114`;
- `bareEquip02_lower` valid poses fell from r31 `100` to `28`;
- the accepted-state chain diverged much earlier than the r31 long tails.

The new row-level attempt identity proved that explicit legacy-only rescue was
not producing the missing recovery:

- 01 legacy-only rescue rows: only `3` successful rows, with most rows failing;
- 02 legacy-only rescue rows: `0` successful rows.

This disproved the assumption that the old branch was a pure legacy-ICP
fallback. The old `legacyIcpReferenceRescue` name hid a composite execution
path with a new coarse seed, ordered-reference evaluation, legacy ICP, and
possibly an alternate prior.

### r34 rejected: independent recovery coarse plus legacy-only rescue

r34 restored the independent recovery coarse call while keeping legacy-only
fine execution.

Output root:

```text
dist\tracking-v3-explicit-legacy-rescue-r34
```

Pose coverage remained `114 / 28`. Therefore shared coarse was not the only
cause. The legacy-only fine route itself removed recovery behavior that the old
composite branch relied on. The experiment was removed from the code.

Important corrected conclusion:

```text
The second recovery coarse is not proven redundant.
The old legacy rescue is not actually a legacy-ICP-only route.
Do not optimize it by renaming the old composite behavior and deleting its
other candidate semantics.
```

The temporary requested-route enum/field was also removed after this result.
The CSV retains row-level `attemptKind`, `parentAttemptKind`, and
`alternatePriorHypothesis`; actual fine execution is already observable through
the ordered/projective/legacy attempted/used/failed fields.

### r35 retained candidate: accepted-state lost episode

r35 replaced the persistent branch matrix instead of modifying the first
recovery attempt.

Implementation:

- a frame is considered a continuing lost episode when the last accepted frame
  no longer immediately precedes the current frame;
- the first recoverable failure still receives the existing full escalation;
- continuing lost frames execute one primary attempt only;
- alternate-prior fine, legacy rescue, TSDF retry, and particle retry are not
  replayed on every continuing-lost frame;
- the primary attempt still performs normal coarse plus fine alignment, so each
  new frame remains a real reacquisition attempt;
- no residual, motion, dataset, or retry-count threshold was added.

New aggregate counters:

```text
lostRecoveryFrames
lostRecoveryEscalationsSuppressed
```

Contract coverage uses three consecutive frames:

- frame 1 accepted;
- frame 2 is the first recoverable failure and keeps full escalation;
- frame 3 is continuing lost and executes one primary fine row.

Output root:

```text
dist\tracking-v3-lost-episode-r35
```

Structural result:

| Dataset | r31 fine | r35 fine | r31 coarse | r35 coarse | Lost frames | Suppressed escalations |
|---|---:|---:|---:|---:|---:|---:|
| bareEquip01_upper | `688` | `336` | `229` | `238` | `188` | `187` |
| bareEquip02_lower | `1147` | `358` | `526` | `279` | `200` | `194` |

Fine rows per frame changed from persistent `4 / 6` tails to predominantly one:

- 01: `287/301` frames had one fine row;
- 02: `279/301` frames had one fine row.

Pose coverage:

- 01: `112/301`, lower than the r31 run's `216/301`;
- 02: `102/301`, close to the r31 run's `100/301`.

The 01 difference cannot yet be classified as a visible regression. Tracking
on this row has shown run-to-run branch variation, and the current phase uses
mesh inspection as the quality gate. A mesh-enabled r35-equivalent run is still
required before promotion.

### Timing is currently blocked by external load

r35 absolute timing is not acceptance evidence:

- 01 source-neutral runtime `50.742s`;
- 02 source-neutral runtime `62.993s`;
- input producer load rose to `23.853s / 25.605s`, versus r31
  `15.153s / 13.178s`.

The machine is currently running an unrelated `slam-framework` twelve-hour
Optuna/SLAM loop:

```text
python -m tools.bayes_opt.run_plan_a_auto_loop
repo-root D:/code/slam-framework
```

Observed CPU sampling after r35:

```text
min 20.8%
average 28.5%
max 42.9%
```

Do not compare r35 wall time against r31 or legacy until that workload is
paused or completed.

### Next verification

When the machine is available:

1. rerun `bareEquip01_upper` and `bareEquip02_lower` with mesh export enabled;
2. provide V3/legacy PLY paths for visual review;
3. run all four `000_300` controls with no legacy feed sleep and V3 mesh
   extraction disabled;
4. judge timing from same-run source-neutral V3/legacy ratios;
5. retain r35 only if healthy 03/04 rows do not gain attempts and the 01/02
   meshes remain visually acceptable.

## 2026-07-10 Correction: r36 rejected, build/config scope fixed

The r35 promotion condition was not met. The user visually rejected both r36
meshes:

- `bareEquip01_upper`: tracking stops after only a short initial segment.
- `bareEquip02_lower`: the final reconstruction is missing roughly one sixth.

The initial diagnosis over-attributed this result to the lost-episode
suppression. The run metadata exposed a more fundamental validation mistake:

- accepted r32 used
  `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.cuda-resident-reference-smoke.json`;
- r36 used `SlamSample\algPara.json`;
- r32 enabled deferred primary coarse, lightweight prior, and CUDA resident
  reference;
- r36 disabled deferred primary coarse, suppressed LK during primary coarse,
  and did not enable CUDA resident reference.

Therefore r36 is a valid rejection of that CPU/default configuration, but it
is not a valid A/B result for the r32 CUDA-resident path.

An attempted same-config rerun with the CPU build was also invalid. Its log
reported:

```text
TRACKING_V3_CUDA_BACKEND_SUMMARY compiledWithCuda=false available=false
TRACKING_V3_CUDA_TSDF_STATE_SUMMARY status=DeviceUnavailable
```

The CUDA-resident reference config then failed every resident reference request
and retained only the bootstrap frame. Future CUDA-resident verification must
build from `dist\build\x64-cuda`; building `dist\build\x64` immediately before
the run silently replaces `dist\bin\Release\SlamSample.exe` with a CPU binary.

## 2026-07-10 r39-r40 bounded lost recovery

After rebuilding with:

```powershell
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

r39 tested one forced-particle retry on every continuing-lost frame. It
restored the correct CUDA execution path, but the lost-tail particle work was
still structurally wasteful:

- `bareEquip01_upper`: `301/301` valid, `324` fine rows.
- `bareEquip02_lower`: `98/301` valid, `758` fine rows.
- `bareEquip02_lower`: `200` continuing-lost particle retries, `0` accepted.

r40 therefore retained only the low-cost alternate-prior hypothesis that
shares the primary reference and coarse result. Continuing-lost frames no
longer repeat legacy rescue, TSDF retry, or forced-particle retry.

Output root:

```text
dist\tracking-v3-lost-primary-alternate-cuda-meshcheck-r40
```

Structural and quality evidence:

| Dataset | Valid poses | Fine rows | Coarse calls | Pipeline total | Mesh vertices / faces |
| --- | ---: | ---: | ---: | ---: | ---: |
| `bareEquip01_upper` | `301/301` | `307` | `7` | `4.721s` | `86,563 / 164,766` |
| `bareEquip02_lower` | `98/301` | `535` | `212` | `23.630s` | `44,607 / 84,271` |

Compared with r39 on `bareEquip02_lower`:

- fine rows: `758 -> 535`, down `29.4%`;
- coarse calls: `333 -> 212`, down `36.3%`;
- pipeline total: `38.702s -> 23.630s`, down `38.9%`;
- valid-pose distribution and mesh scale remained unchanged.

Compared with accepted r32 on `bareEquip02_lower`:

- fine rows: `1151 -> 535`, down `53.5%`;
- mesh scale stayed close:
  - r32 `44,691 / 84,416`;
  - r40 `44,607 / 84,271`.

This is the retained structural direction pending visual review:

```text
first recoverable failure:
  existing full recovery escalation

continuing lost frame:
  primary reference/coarse/fine
  + at most one alternate-prior fine using shared context
  no repeated legacy rescue / TSDF retry / forced-particle retry
```

No threshold, dataset exception, retry budget, or legacy image type was added.
Do not use r36 or the non-CUDA r38 run as quality evidence for this candidate.

Visual-review PLYs:

```text
D:\code\slam-refactor\dist\tracking-v3-lost-primary-alternate-cuda-meshcheck-r40\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply

D:\code\slam-refactor\dist\tracking-v3-lost-primary-alternate-cuda-meshcheck-r40\bareEquip02_lower\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply
```

Do not claim the final V3/legacy ratio until:

1. the user visually accepts these r40 meshes;
2. V3 and no-feed legacy are rerun in the same idle measurement window.
