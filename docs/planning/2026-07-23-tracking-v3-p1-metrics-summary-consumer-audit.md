# Tracking V3 P1 Metrics Stable-Summary Consumer Audit

Date: 2026-07-23

## Scope

This is the P1-3B readiness audit. It classifies direct consumers of
`TrackingFrameSummary`; it does not remove fields, change a CSV, or alter
logging/runtime behavior.

The audit used direct source references to `TrackingFrameSummary`,
`publishFrameSummary()`, and `frameSummaries()` under `src/`, `SlamSample/`,
and `tests/`.

## Consumer Classification

| Consumer | Classification | Evidence / P1-3B consequence |
|---|---|---|
| `StreamingTrackingMetricsSink` | stable summary + typed trace | It immediately projects the raw carrier through `frameDecisionSummary()` and `frameDiagnosticTrace()` and retains no raw `TrackingFrameSummary`. The stable surface is already limited to decision fields. |
| `TrackingV3DiagnosticMetricsTee` in `SlamSample` | replay forwarding | It forwards the same carrier to the primary streaming sink and a collecting diagnostic sink; it owns no field interpretation. |
| `CollectingTrackingMetricsSink` | diagnostic/test carrier | It stores raw summaries for offline writers and contracts. It is not a product stable-summary owner. |
| `WriteTrackingV3PoseDiagnosticsCsv()` | offline CSV compatibility | It reads committed projection, retry, reference, recovery, and quality facts from the raw carrier. Any field removal would break the existing CSV schema and requires an explicit replacement/migration boundary. |
| `TrackingFramePublicationWorkflow` / accepted/rejected workflows | producer/forwarder | They build the raw carrier and publish it, but do not define a separate public stable summary. The final workflow is where full attempt and accepted-projection facts are assembled. |
| `TrackingV3ConcretePipelineContract` | contract-only committed-projection consumer | It asserts commit/projection ordinal, status, and accepted-handle invariants through the collecting sink. Those fields are safety evidence, not candidates for blind deletion. |
| `TrackingV3MetricsContract` | contract-only projection consumer | It proves stable and trace projections separately, and proves collecting retains diagnostic facts. |
| `TrackingV3PipelineBehaviorContract`, `TrackingV3PipelineRetryContract`, `TrackingV3RecoveryPipelineContract`, `TrackingV3RelocPipelineContract` | test-only diagnostic consumers | These cover attempt/retry/recovery/ReLOC facts; audit them before any field demotion that affects their asserted behavior. |

No additional production consumer of raw `TrackingFrameSummary` was found in
the active source paths. `StreamingTrackingMetricsSink` is installed as the
primary replay metrics sink in `SlamSample`; the collecting sink is an explicit
diagnostic tee for the CSV writer.

## Decision

P1-3B is evidence-closed for the **stable public summary**: it is already the
explicit `TrackingFrameDecisionSummary` projection, while the raw carrier is
retained for typed diagnostics, offline CSV compatibility, and contracts.

There is no independent stable-summary field to remove in this slice. Removing
raw fields would be a different owner boundary: first define a replacement
trace/CSV projection for one coherent field family, then migrate its CSV and
contract consumers. Do not use P1-3B to delete attempt, committed-projection,
or ReLOC diagnostic fields mechanically.

## Backlog

- If P1 later opens a trace-carrier split, audit one field family at a time:
  committed projection facts, per-attempt retry facts, or ReLOC diagnostics.
- That future boundary must preserve existing `TrackingV3PoseDiagnostics.csv`
  compatibility or explicitly version/replacement-map it; it is not authorized
  by this P1-3B evidence closure.
