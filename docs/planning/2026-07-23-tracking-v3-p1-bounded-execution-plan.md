# Tracking V3 P1 Bounded Execution Plan

Date: 2026-07-23

Purpose: give the next conversation a bounded P1 queue that can be completed
without reopening P0 or drifting into endless closeout.

## 0. Source of Truth

Read these files first, in this order:

1. `AGENTS.md`
2. `docs/planning/task_plan.md`
3. `docs/planning/progress.md`
4. This document
5. `docs/planning/2026-07-21-tracking-v3-remaining-work-assessment.md`
6. `docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md`
7. `docs/planning/2026-07-20-tracking-v3-follow-up-todo.md`
8. `docs/planning/findings.md`

Terminology lock:

- "P1" in this document means the architecture P1 list from
  `2026-07-21-tracking-v3-remaining-work-assessment.md`.
- The older follow-up P1 for `sourceIndex=460` accepted false-positive is
  closed. Do not continue P1D/P1E unless a new risk representative reproduces
  the same public false-positive.
- P0 bounded closure is closed. Do not reopen P0-2/P0-3/P0-4/P0-5 unless the
  exact committed accepted/recovery truth regresses.

## 1. Global Execution Rules

These rules apply to every P1 slice:

1. Open exactly one owner boundary at a time.
2. Before any code change, append to `docs/planning/progress.md`:
   - target,
   - non-target,
   - touched files,
   - no more than three exit criteria.
3. Exit criteria must be grep/build/test-verifiable. If they pass, close the
   slice immediately.
4. New findings go to backlog. They do not expand the current slice.
5. Evidence-close is allowed. If current code already satisfies the boundary,
   record the evidence and do not patch.
6. Do not run a real-data matrix unless the slice changes tracking/map behavior.
7. Do not tune thresholds, add dataset gates, add product environment variables,
   edit ReLOC internals, implement CUDA output fusion, or add broad CUDA RAII
   frameworks inside P1 by default.
8. Do not stage, commit, push, or delete dirty worktree content unless the user
   explicitly asks.

Default verification:

- Docs-only: `git diff --check`
- C++ public/API/contract touched:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract --parallel 1 -- /p:CL_MPCount=1`
  - `dist\bin\Release\SlamInterfacePublicApiContract.exe`
  - `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  - `git diff --check`

Run only the subset relevant to the touched surface. Do not use extra
verification as a substitute for a clear owner boundary.

## 2. P1-0: Handoff and Dirty Scope Baseline

Status: complete (recorded in `progress.md` on 2026-07-23).

Target:

- Confirm the current branch, HEAD, dirty files, and excluded generated/manual
  artifacts.
- Confirm whether any files changed after the P0 bounded closure record.
- Decide whether the next slice can start from the current dirty tree or must
  first do commit hygiene.

Non-target:

- No code edits.
- No staging, commit, push, reset, or generated artifact cleanup.
- No behavior runs.

Touched files:

- `docs/planning/progress.md` only if the baseline is recorded.

Exit:

1. `git status --short --branch` is recorded or summarized.
2. Any new dirty files after the last progress entry are classified.
3. If the tree is not safe to continue, stop and report the exact blocker; do
   not start P1 code.

## 3. P1-1: Public API Semantics and Output Owner

Status: complete (P1-1A through P1-1D closed on 2026-07-23).

This is the first code-capable P1 item. It is split into bounded sub-slices.
Do not merge them into a broad lifecycle rewrite.

### P1-1A: Public API Semantic Table

Target:

- Write the current and intended semantics for:
  - `Start()`
  - `Pause()`
  - `Finish()`
  - `Stop()`
  - `OutputPointClouds()`
  - `GetFusionData(isMesh=true)`
  - `SaveTsdfVolume()` / `LoadTsdfVolume()`
  - `GlobalOptimization()`
- Separate "implemented now", "explicit unsupported", and "P1 gap".

Non-target:

- No code edits unless a contract already contradicts the documented current
  behavior.
- No tracking, pose, map, ReLOC, CUDA, or threshold changes.

Touched files:

- `docs/planning/progress.md`
- The chosen semantic table doc, preferably this document or a small linked doc
  under `docs/planning/`.

Exit:

1. Every listed API has a current behavior and target behavior row.
2. Gaps are mapped to P1-1B, P1-1C, or backlog; no uncategorized "later" items.
3. `git diff --check` passes.

### P1-1B: Pause/Finish Lifecycle Effect Contract

Target:

- Close only public lifecycle command semantics:
  - `Finish()` from `Paused` must be accepted or explicitly rejected with a
    contract-visible reason.
  - `Finish()` must either perform the existing drain/flush/output catch-up
    effect or report that the effect is unsupported; it must not silently
    pretend success.
  - `Pause()` must have a documented effect boundary: stop input, snapshot-only,
    or unsupported resource sync.

Non-target:

- No worker-model rewrite.
- No async queue redesign.
- No downstream project work.
- No full resume-quality implementation.
- No real-data matrix.

Touched files:

- `docs/planning/progress.md`
- `src/Interface/SlamInterface.*` only if public shell behavior is wrong.
- `src/TrackingV3/Runtime/*` / `src/TrackingV3/Workflow/*` only if they own the
  actual lifecycle state/effect.
- `tests/*PublicApiContract*` or focused lifecycle contract tests.

Exit:

1. Contract covers `Pause()` then `Finish()` and the selected success/failure
   semantics.
2. Public API does not return a successful no-op for an unsupported effect.
3. Focused public API/contract build and `git diff --check` pass.

### P1-1C: Output Freshness and Owner Contract

Target:

- Make the public output owner explicit:
  - `OutputPointClouds()` point-map freshness source.
  - `GetFusionData(isMesh=true)` output-fusion projection source.
  - committed ordinal / output projection ordinal relation.
- If current behavior already matches the intended split, evidence-close with
  contract/doc only.

Non-target:

- No CUDA output fusion.
- No final mesh algorithm rewrite.
- No TSDF persistence rewrite.
- No visual or RT matrix unless output behavior changes.

Touched files:

- `docs/planning/progress.md`
- `src/TrackingV3/Runtime/*`
- `src/TrackingV3/Map/*`
- `src/Interface/SlamInterface.*`
- focused public API / projection contract tests.

Exit:

1. Public output contract states which owner serves each output and at what
   freshness/ordinal.
2. Tests or grep evidence prove output projection catch-up is not bypassed.
3. Focused contract/build and `git diff --check` pass.

### P1-1D: Save/Load Mesh Cache and Resume Boundary

Target:

- Clarify product semantics for `SaveTsdfVolume()` / `LoadTsdfVolume()`:
  - mesh-cache compatibility layer,
  - true resume-from-volume status,
  - relation to committed/output ordinal.
- Patch only if public API currently lies about resume quality.

Non-target:

- No true TSDF volume serializer unless explicitly approved as a new task.
- No downstream UI run.
- No CUDA output/resident persistence work.

Touched files:

- `docs/planning/progress.md`
- `src/Interface/SlamInterface.*`
- `src/TrackingV3/Runtime/*`
- focused public API contract tests.

Exit:

1. Contract/doc states mesh-cache compatibility versus true resume support.
2. Unsupported or compatibility-only behavior is visible, not silent success.
3. Focused public API/contract check and `git diff --check` pass.

Close P1-1 only after P1-1A through P1-1D are either complete or explicitly
evidence-closed. P1-1 is closed; do not add P1-1E.

## 4. P1-2: TrackingResult Error Model

Status: complete. P1-2A classified the failure-value surface; P1-2B selected
owners were either cleaned or evidence-closed one owner at a time. The
remaining 120 production direct `failure.value` writes have recorded
reader/diagnostic ownership and no P1-2 owner remains open.

Do not start by changing `TrackingResult<T>` itself. First classify current
callers; changing the template before migrating readers only creates fake
progress.

### P1-2A: Failure Value Audit

Target:

- Find writers/readers of `failure.value` and classify each as:
  - domain rejection,
  - degraded retry/projection result,
  - system error.

Non-target:

- No template change.
- No mass migration.
- No behavior change.

Exit:

1. Classified caller list is recorded in `progress.md` or a linked doc.
2. First migration owner is selected.
3. `git diff --check` passes if docs changed.

### P1-2B+: One Owner at a Time

Target:

- Migrate one selected owner so system errors no longer carry business values.
- Domain rejection must use domain-specific result state, not fake successful
  values.

Non-target:

- No cross-repo API redesign.
- No bulk mechanical edit across all Tracking V3 code.

Exit:

1. `rg "failure.value"` count decreases only for the selected owner.
2. Contract covers the selected owner error/rejection distinction.
3. Focused contract/build and `git diff --check` pass.

Repeat P1-2B only for the next selected owner. Stop after each owner; do not
auto-chain the next migration.

## 5. P1-3: Metrics and Trace Boundary

Status: complete (`P1-3A` schema catch-up and `P1-3B` stable-summary consumer
audit are evidence-closed).

### P1-3A: Schema Catch-up

Target:

- Update `TrackingLogSchema.md` for current session backend, resident reference
  summary, attempt diagnostics, and committed pose history boundaries.

Non-target:

- No field deletion.
- No CSV format break.
- No behavior run.

Exit:

1. Schema distinguishes stable summary from typed diagnostic trace.
2. Current CUDA/resident reference summary fields are documented.
3. `git diff --check` passes.

### P1-3B: Stable Summary Shrink

Target:

- Remove or demote only fields proven to be phase-era algorithm details and not
  consumed by scripts/contracts.

Non-target:

- No broad logging rewrite.
- No breaking existing comparison scripts without a replacement.

Exit:

1. Consumers are checked before any field removal.
2. Removed/demoted fields move to typed diagnostics or are documented as
   deleted.
3. Relevant tests/scripts and `git diff --check` pass.

## 6. P1-4: Contract and CMake Boundary

Status: complete. `P1-4A` contract groups are independently filterable and
`P1-4B` closed the real duplicated CMake source-list ownership without adding
an unnecessary library target.

### P1-4A: Targeted Contract Entry Points

Target:

- Make lifecycle, frame-storage, commit/projection, backend, and public API
  contracts independently runnable or filterable.

Non-target:

- No source-tree move.
- No library target split yet.
- No broad CMake refactor.

Exit:

1. A developer can run the selected contract surface without running unrelated
   contract groups.
2. Existing aggregate `TrackingV3ContractTest` still works.
3. Focused build/test and `git diff --check` pass.

### P1-4B: CMake Source Ownership Split

Target:

- Split only if duplicated source lists are still causing real maintenance
  cost after P1-4A.
- Prefer existing CMake object/static-library patterns already in the repo.

Non-target:

- No dependency graph redesign.
- No test behavior changes.
- No CUDA default policy changes.

Exit:

1. `TrackingV3Core`, legacy adapter, and CUDA boundaries exist only if they
   reduce duplicated source ownership.
2. Main target and contract targets link the shared boundary instead of copying
   the same source list.
3. Release `SlamSample`, aggregate contracts, and `git diff --check` pass.

## 6.1. P1 Closure

Status: complete. P1-0 through P1-4 are closed; current active owner is none.
Do not reopen P1 only to reduce counts or relabel completed boundaries. New
work must start from a P2 owner boundary.

## 7. Backlog Stop-lines

These are not P1 by default:

- CUDA output fusion implementation.
- Typed CUDA RAII buffer/stream framework beyond a proven current owner split.
- True TSDF volume serializer / full resume-from-volume.
- Downstream DentalScanSystem validation.
- Full real-data matrix.
- Threshold tuning or dataset-specific gates.
- ReLOC internals rewrite.
- Reopening P0-3 without committed accepted/recovery regression.

If one becomes necessary, write a new bounded plan first. Do not attach it to
the currently open P1 slice.

## 8. New Conversation Opening Prompt

Use this exact handoff:

```text
In D:\code\slam-refactor, read AGENTS.md and docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md first.
P0 bounded closure is complete; do not reopen P0.
Old P1 sourceIndex=460 false-positive is closed; architecture P1 starts from P1-0 dirty scope baseline, then P1-1 public API/output owner.
Before any code edit, update docs/planning/progress.md with target/non-target/touched files/max 3 exit criteria.
Open one owner boundary only. Evidence-close if current code already satisfies it.
```
