# Standalone Tracking Refactor Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Define a full-replacement tracking architecture that abandons the legacy tracking core, builds a standalone tracking runner first, and only integrates back into the product after the new system proves maintainability and benchmark potential.

**Architecture:** This plan does not continue incremental repair of the current tracking core. Instead, it freezes the legacy architecture as a compatibility reference, designs a new standalone tracking system outside `TeethSLAM`, and uses the existing dataset benchmark pipeline only as a verification harness. The first milestone is not production integration, but a clean, testable, independently runnable tracking prototype that can later replace the old core behind a thin adapter.

**Tech Stack:** C++17, CMake, MSVC, Eigen, OpenCV, TBB where needed, existing SLAM dataset format, project benchmark logs, standalone executable/tooling added within this repository.

---

## Background And Decision Record

This document records explicit user decisions made before implementation. These are design constraints, not suggestions.

1. The current tracking architecture is considered fundamentally unacceptable and should not be preserved as the long-term base.
2. The user does **not** want a conservative migration plan centered on patching the old tracking chain.
3. The selected direction is to perform a **large-scale architectural replacement** of the tracking core.
4. `TeethSLAM` may remain temporarily as a shell/orchestrator in the product, but the new tracking system must be designed independently from it.
5. The preferred path is to first build a **standalone tracking runner**, validate it independently, and only then connect it back to the main product.
6. The desired first-priority property of the new architecture is **maintainability**.
7. The long-term intent is still to beat the old system on robustness and performance, but the first phase prioritizes a clean architecture over short-term micro-optimizations.
8. The intended future branch name for execution is `standalone-tracking-refactor`, but **no new branch should be created until this plan is reviewed and approved**.

---

## Review Of Prior Approaches

### Rejected Direction: Continue Incremental Repair

Incremental repair of the old tracking stack was useful for diagnosis and benchmark setup, but it is not the selected long-term path.

Why it is rejected:
- The current core mixes orchestration, tracking state, recovery, logging, and map access in the same control flow.
- The old code has hidden state coupling that makes local fixes expensive and fragile.
- Each small improvement must fight the surrounding legacy structure.
- Even when metrics improve, the architecture remains hard to reason about, test, and evolve.

### Rejected Direction: Overly Conservative Compatibility-First Refactor

A soft-migration, old-architecture-preserving design was reviewed and intentionally not selected as the primary plan.

Why it is rejected:
- It keeps the old architecture in the critical path too long.
- It optimizes for safe migration rather than architectural reset.
- It risks spending the month preserving technical debt instead of building the replacement core.

### Accepted Direction: Standalone Replacement First

The selected strategy is:
- Build a new tracking system as an independent executable/module.
- Use the current repository only as a source of data formats, algorithm references, and benchmark harnesses.
- Treat old tracking code as reference material, not as the skeleton of the new design.

---

## Target System Vision

The new tracking system should be a self-contained subsystem with the following properties:

1. It can run independently on a dataset directory without going through the full legacy SLAM runtime.
2. Its runtime state is explicit, local, and inspectable.
3. It has clearly separated modules for:
- frame ingestion and preprocessing
- reference selection
- registration
- recovery / relocalization
- decision and state update
- metrics and diagnostics
4. It exposes a small, stable API for later product integration.
5. It can be benchmarked on the same dataset range used during current ICP evaluation.
6. It supports algorithm replacement without entangling the surrounding system.

This means the first milestone is **not** “replace `TeethSLAM` immediately”. The first milestone is “create a new tracking core that no longer needs `TeethSLAM` to exist as an algorithm host”.

---

## Recommended New Architecture

The new system should be designed as a stateful tracking pipeline, not as a pile of helper functions and not as a fake pure function API.

### Core Modules

#### 1. `tracking_v3::Runner`

Standalone executable entry point for dataset replay and benchmark execution.

Responsibilities:
- load dataset frames
- build per-frame input bundles
- call session processing
- write structured logs and summary reports

This executable is the first delivery target.

#### 2. `tracking_v3::TrackingSession`

The main runtime state container.

Responsibilities:
- hold tracking state across frames
- coordinate normal tracking, degraded tracking, and recovery
- own counters, mode flags, and last-good-state snapshots
- output a decision object after each frame

This replaces the hidden state scattering in the old architecture.

#### 3. `tracking_v3::FrameBundle`

A clean input model for one frame.

Contains only what the tracking system needs:
- depth / normal / color pointers or references
- derived point image / cloud representation
- frame id / timestamp / metadata
- optional external hints

This prevents the new system from depending directly on legacy SLAM containers.

#### 4. `tracking_v3::ReferenceManager`

Responsible for all reference-frame logic.

Responsibilities:
- maintain active references
- decide when to use tracked reference, map-derived reference, or fallback reference
- provide candidate references for recovery
- manage lifecycle and confidence of references

This is critical because reference management is one of the main architectural weaknesses in the old system.

#### 5. `tracking_v3::RegistrationPipeline`

Encapsulates registration flow.

Responsibilities:
- coarse alignment
- fine alignment
- confidence scoring
- convergence/failure classification

In phase 1, this module may wrap existing ICP implementations.
In later phases, it becomes the main place for replacement algorithms.

#### 6. `tracking_v3::RecoveryManager`

Dedicated recovery / ReLOC subsystem.

Responsibilities:
- decide when normal tracking has failed
- generate recovery attempts
- evaluate candidate poses
- decide whether to accept, reject, or continue degraded mode

The recovery chain must be its own subsystem, not a side branch in a giant tracking function.

#### 7. `tracking_v3::MapPort`

Abstract interface for querying map-derived data.

Responsibilities:
- provide raycast / reference generation hooks
- isolate map access from tracking orchestration
- allow standalone mode to use adapters or mocks

This avoids tightly coupling new tracking logic to legacy map ownership.

#### 8. `tracking_v3::MetricsSink`

Unified metrics and logging surface.

Responsibilities:
- emit per-frame structured tracking metrics
- emit recovery metrics
- emit benchmark summaries
- keep log schema stable for comparison across implementations

---

## Key Architectural Principles

1. **New state model, not hidden globals**

All tracking state must be owned by `TrackingSession` or its sub-objects. No implicit reach-back into legacy members.

2. **No direct dependency on `TeethSLAM` internals**

The new core must define its own input/output models. Integration later should happen through adapters.

3. **Recovery is a first-class pipeline, not a failure side effect**

ReLOC/recovery logic should be modeled explicitly as state transitions and candidate evaluation.

4. **Map access goes through a port boundary**

The new tracking system can use map-derived references, but only through narrow interfaces.

5. **Benchmarkability is mandatory**

Every phase must preserve the ability to run on the known dataset benchmark and compare against the old system.

6. **Replace architecture first, replace algorithms second**

Phase 1 should focus on structure, testability, and observability.
Algorithm upgrades should be layered on top of the new structure rather than mixed into initial scaffolding.

---

## Phase Plan

### Phase 0: Plan Approval

Status: current phase.

Output:
- approved architecture direction
- approved module boundaries
- approved branch strategy

No new branch should be created before this phase is accepted.

---

### Phase 1: Standalone Skeleton

Goal:
- create a new independent tracking runner and module tree
- prove clean execution path on dataset replay
- establish structured metrics in the new system

Success criteria:
- new standalone executable can read dataset frames
- session lifecycle works end-to-end
- metrics output is stable and comparable
- no dependency on `TeethSLAM` as algorithm orchestrator

Non-goals:
- beating old metrics immediately
- full production integration

---

### Phase 2: Legacy Algorithm Adaptation

Goal:
- wrap old ICP / coarse alignment / recovery candidate generation into new module boundaries

Success criteria:
- new runner can execute meaningful tracking attempts using adapted existing algorithms
- normal tracking and recovery paths are both observable in new logs

Non-goals:
- permanent retention of old algorithm wrappers

---

### Phase 3: Architecture Validation Benchmark

Goal:
- compare new runner against old benchmark harness on the agreed dataset

Success criteria:
- benchmark replay is reproducible
- failure modes are easier to classify than in old system
- the new architecture is maintainable enough to support rapid algorithm iteration

---

### Phase 4: Algorithm Replacement And Performance Push

Goal:
- begin replacing wrapped legacy algorithms with better implementations
- target superiority over the old system

Primary future targets:
- >85% success rate on agreed dataset benchmark
- much higher ReLOC quality
- lower ambiguity in failure classification
- performance improvements after architectural stabilization

---

### Phase 5: Product Reintegration

Goal:
- connect the new tracking system back to the main SLAM product via a thin adapter

Success criteria:
- `TeethSLAM` becomes an orchestration shell, not the tracking core
- runtime can switch to the new tracking backend cleanly
- old tracking implementation can be frozen and later removed

---

## Proposed Repository Layout

This is a proposal, not yet implemented.

```text
src/
  tracking_v3/
    core/
      TrackingSession.h
      TrackingSession.cpp
      TrackingState.h
      TrackingDecision.h
    model/
      FrameBundle.h
      TrackingInput.h
      TrackingOutput.h
      ReferenceState.h
    reference/
      ReferenceManager.h
      ReferenceManager.cpp
    registration/
      RegistrationPipeline.h
      RegistrationPipeline.cpp
      RegistrationBackend.h
    recovery/
      RecoveryManager.h
      RecoveryManager.cpp
    ports/
      IMapPort.h
      IRegistrationBackend.h
      IMetricsSink.h
    adapters/
      LegacyMapPortAdapter.h
      LegacyMapPortAdapter.cpp
      LegacyRegistrationAdapter.h
      LegacyRegistrationAdapter.cpp
    metrics/
      TrackingMetricsSink.h
      TrackingMetricsSink.cpp

tools/
  standalone_tracking_runner/
    main.cpp
    DatasetLoader.h
    DatasetLoader.cpp
```

This layout intentionally separates:
- state
- model
- ports
- adapters
- algorithm modules
- standalone tooling

---

## Validation Strategy

The existing benchmark work is still useful, but only as a verification harness.

### Required benchmark baseline

Reference dataset remains:
- `D:\Data\output260327_ yiguanshi\Upper`
- frame range: `0~1445`

### Validation expectations by phase

#### Phase 1
- runner starts and consumes dataset correctly
- frame ingestion and logging are correct

#### Phase 2
- adapted old algorithms run under new architecture
- structured tracking outcomes are produced per frame

#### Phase 3+
- direct metric comparison to old baseline
- success rate, failure classification, ReLOC behavior, and timing tracked consistently

### Important rule

Do not declare architecture success just because code looks cleaner.
The new system must remain benchmarkable from the beginning.

---

## Risks

### Risk 1: Rebuilding too much before first runnable prototype

Mitigation:
- prioritize a thin, runnable skeleton first
- avoid overdesigning optional abstractions before dataset replay works

### Risk 2: New architecture accidentally drags in old state coupling

Mitigation:
- force all legacy access through adapters
- keep new model types independent from old SLAM containers

### Risk 3: Standalone runner becomes a throwaway prototype

Mitigation:
- design runner around the same session/core modules intended for later product integration
- only the outer executable should be disposable

### Risk 4: Architecture reset delays measurable metric gains

Mitigation:
- accept this explicitly as part of the chosen strategy
- keep benchmark instrumentation in place from day one so improvement work can start immediately after skeleton stabilization

---

## What This Plan Explicitly Does Not Do

1. It does not continue optimizing the old tracking chain as the primary path.
2. It does not attempt to keep every old helper/function alive forever.
3. It does not promise immediate production replacement in the first milestone.
4. It does not assume the current `TeethSLAM` structure is the right long-term home for tracking.

---

## Branch Strategy

Planned future branch name:
- `standalone-tracking-refactor`

Current instruction:
- **Do not create this branch yet.**
- Wait for explicit user approval of this plan document.

---

## Next Step After Approval

After approval, the next deliverable should be a more detailed execution plan that breaks Phase 1 into concrete tasks for creating:
- the standalone runner
- the `tracking_v3` module skeleton
- the legacy adapter boundaries
- the first benchmark-compatible metrics pipeline

That execution plan should be written only after this higher-level architecture direction is accepted.

---

Plan complete and saved to `docs/plans/2026-04-15-standalone-tracking-refactor-plan.md`. Two execution options:

**1. Subagent-Driven (this session)** - I dispatch fresh subagent per task, review between tasks, fast iteration

**2. Parallel Session (separate)** - Open new session with executing-plans, batch execution with checkpoints

Which approach?
