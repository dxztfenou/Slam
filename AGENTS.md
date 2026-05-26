# AGENTS.md

This file is the canonical agent guidance for this repository. Codex and other agents should read this file first; agent-specific notes should defer here instead of duplicating repository rules.

## Overview

This is a C++17 SLAM / tracking / fusion repository for dental scan data. The main library target is `Slam`; the integrated command-line harness is `SlamSample`. Current planning work is focused on a Tracking V3 refactor: keep public API semantics stable while moving the internal tracking path toward explicit pipeline, lifecycle state machine, replaceable reference provider, replaceable motion prior, standardized metrics, and optimization scheduler interfaces.

## Build Commands

Dependencies are resolved from `AIDITE_SLAM_THIRDPARTY`. The top-level `CMakeLists.txt` fails configuration if this environment variable is not set.

```powershell
# Configure
cmake -B dist/build/x64 -S . -DCMAKE_BUILD_TYPE=Release

# Build Release SlamSample
cmake --build dist/build/x64 --config Release --target SlamSample
```

The Release executable is normally written under:

```text
dist/bin/Release/SlamSample.exe
```

The build copies `SlamSample/algPara.json` beside the executable as `algPara.json`.

## Runtime Configuration

Runtime algorithm configuration is JSON-based. Do not add a second runtime configuration path unless the user explicitly asks.

Important configuration file:

```text
SlamSample/algPara.json
```

`SlamSample.exe` accepts:

```text
SlamSample.exe <data_path> <start_idx> <end_idx> [config_path] [end_mode] [log_tag] [finish_timeout_ms]
```

Where:

- `data_path`: directory containing numbered frame folders
- `start_idx` / `end_idx`: source frame index range; `SlamSample` currently steps by 2 internally
- `config_path`: optional JSON config path; defaults to executable-local `algPara.json`
- `end_mode`: `finish` or `stop`
- `log_tag`: optional log tag passed to logging initialization
- `finish_timeout_ms`: timeout used by `Finish()`

Useful environment toggles already used by `SlamSample`:

- `SLAM_SAMPLE_PRINT_PARAMS`
- `SLAM_SAMPLE_ENABLE_VTK`
- `SLAM_SAMPLE_EXPORT_MESH`

Do not add new environment-variable behavior for product logic unless the user explicitly asks. Prefer JSON configuration for reproducible experiments.

## Running

For focused verification, prefer `SlamSample` with explicit data, config, end mode, log tag, and timeout. Keep runs scoped to the user's current phase.

For tracking / ReLOC failure diagnosis, use no-`Pause()` full-length runs when the user is asking for failure-segment analysis. If logs are insufficient, instrument first and rerun second.

Avoid enabling VTK display or PLY export in benchmark-style runs unless the user asks for visual artifacts; those outputs can distort timing.

For Tracking V3 real-data smoke checks, do not judge V3 output in isolation. Unless the current task is a narrower crash/build check, run the same source segment through the legacy chain and compare at least vertices/faces and PCA bounding-box dimensions from the PLY summaries. For the current aggressive refactor, a meaningful default local segment is 40 input frames at `SlamSample`'s fixed `step=2`, for example `startIdx=0, endIdx=78`; if V3 and legacy PCA bbox are clearly different on the same segment, treat that as a V3 bug until proven otherwise. PCA bbox alone is not sufficient evidence of correct tracking/fusion: if the V3 PLY visually remains a stacked raw-frame "layer cake" while the legacy chain produces a fused tooth surface, treat V3 as wrong even when bbox dimensions look close. Interpret vertex counts carefully because V3 `PointCloudSurfaceMap` is currently a raw point-map while legacy `FinalFusionFront.ply` is a TSDF mesh.

For active Tracking V3 smoke work, avoid creating a new dated or stage-named output directory for every run. Reuse fixed generated folders under `dist/tracking-v3-smoke40/`: `current_v3` for V3 output and `legacy_compare` for the one legacy comparison output. Clear those folders before each rerun so generated PLY/log/CSV artifacts overwrite the previous attempt. Keep `dist/build`, `dist/bin`, `dist/include`, and `dist/lib` intact.

## Output Files

Do not track generated logs, PLY files, meshes, `dist/`, `build/`, `.vs/`, or other generated artifacts unless the user explicitly asks to preserve a specific file.

Planning and investigation conclusions should be captured under `docs/` or `docs/planning/`, not in arbitrary data directories.

## Architecture Notes

Important current modules:

- `src/Interface/SlamInterface.*`: public lifecycle and host-facing API
- `src/Core/FusionAlgoManagerTeeth.*`: current manager / callback wiring
- `src/Core/TeethSlam.*`: current tracking, raycast, particle, ICP, ReLOC, state commit path
- `src/Core/Workers/*`: current worker model for frame input, tracking, fusion, and optimization updates
- `src/Registration/*`: registration and optimization logic
- `src/ReLOC/*`: legacy relocation module
- `SlamSample/SlamSample.cpp`: command-line harness and replay driver

Current Tracking V3 direction:

- Public API semantics such as `Start()`, `Stop()`, `Pause()`, `Finish()`, and `GlobalOptimization()` must remain compatible.
- The legacy tracking path is now mainly a comparison baseline and regression reference. During the approved aggressive Tracking V3 refactor, do not keep steering implementation back to the old chain except when measuring behavior, preserving public API semantics, or validating output parity.
- When V3 repeatedly fails on the same class of tracking/fusion issue, inspect the legacy chain's underlying algorithmic principle and borrow selectively. Keep the borrowed idea behind V3 adapters/interfaces; do not reintroduce legacy worker/manager ownership or `PointImage` / `RangeImage` as V3 core data types.
- Prefer bold architectural replacement over small defensive patches when an internal design is unreasonable. Do not spend the refactor phase papering over flawed worker/manager/state ownership patterns; replace them with the planned pipeline, explicit lifecycle, adapter boundaries, and clear data ownership.
- "Minimal change" is not the default goal for Tracking V3 internals. Keep external behavior stable, but be willing to make large internal cuts when that is the clean path to the approved architecture.
- For this aggressive refactor, TDD is not a hard style requirement. Use it when it helps, but do not let a strict red/green ritual block straightforward implementation or small doc/code alignment work; prefer the smallest useful verification that keeps momentum.
- Internals may be aggressively refactored from worker/manager sprawl toward pipeline plus lifecycle state machine.
- `raycast` is replaceable as an implementation detail, but the map-to-frame reference concept must remain.
- LK is the preferred replacement direction for particle-filter motion prior; KLT is only a historical or umbrella term.
- Particle tracking can remain as fallback and benchmark comparison during transition.
- ReLOC internals should remain frozen unless explicitly approved. Only adapter, trigger entry, result integration, and logging are normal refactor surfaces.
- OptimizationScheduler should exist as an interface boundary from the first Tracking V3 phase, but optimization algorithms are not part of the current tracking-only phase.
- CUDA must be considered in interfaces from the first phase: define backend, data residency, and CPU fallback boundaries before writing GPU algorithms.
- Continue using the existing logging methods (`LogInfo`, `LogWarn`, `LogError`, `LogDebug`, `LogTrace`). Default info logs should not print per-point, per-iteration, or per-candidate spam.

## Verification Guidance

When the user asks for implementation work, run the smallest relevant check unless they explicitly say not to. For documentation-only changes, use at least:

```powershell
git diff --check
```

For C++ changes, prefer a targeted build:

```powershell
cmake --build dist/build/x64 --config Release --target SlamSample
```

If the user is asking for tracking / ReLOC diagnosis, preserve the phase boundary. Do not drift back into grouping / pair / downweight tuning unless the user reopens that topic.

## Commit Preparation Rules

When preparing a commit message, do not commit automatically unless the user explicitly asks to commit.

The user's default preference for this repository is Chinese commit messages. Use Conventional Commits:

```text
type(scope): short summary

body explaining what changed and why
```

Commit summaries must be based on explicit Git inspection, not conversation context alone. Before summarizing, run professional Git review commands such as `git status`, `git diff --stat`, `git diff`, and `git diff --cached` as applicable, and use those results as the source of truth.

Before proposing a commit message or creating a commit, list:

- Files intended to be included in the commit, grouped as added/modified/deleted.
- Files intentionally excluded from the commit, with reasons.
- Any untracked files or generated artifacts that should not be committed.

Prefer a single combined commit first. Only propose split commits when there is a clear review or risk-control benefit, or when the user asks for splitting.

Never include unrelated generated artifacts in a commit. If planning files are staged from a prior step, explicitly mention that state before adding new files to the same commit.

## Planning Files

File-based planning notes for this repository live under `docs/planning/`, not the repository root:

- `docs/planning/task_plan.md`
- `docs/planning/findings.md`
- `docs/planning/progress.md`

Do not create or update root-level `task_plan.md`, `findings.md`, or `progress.md` unless explicitly requested.
