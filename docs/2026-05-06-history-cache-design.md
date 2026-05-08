# PointImage Cache Redesign Proposal

Date: 2026-05-06

## Context

The current new baseline keeps two historical frame pools in `FusionAlgoManagerTeeth`:

- `_rangeImgs`: `RangeImage*` used by `TeethScanOptDirectImpl::registration()`.
- `_pointImgs`: deep-copied `PointImage*` used later by clean re-fusion.

The current recording path is `FusionAlgoManagerTeeth::record_track_result(PointImage* pImg, RigidMatrix rt, int frameId)`:

1. Convert the input `PointImage` into a new `RangeImage`.
2. Store the `RangeImage` in `_rangeImgs`.
3. Deep-copy the input `PointImage` using `new PointImage(*pImg)`.
4. Store the copied `PointImage` in `_pointImgs`.

The re-fusion path in `TeethSLAM::global_optimization()` calls `get_record_track_result(historicalFrames, historicalPointFrames)`. If a cached `PointImage` exists for a surviving frame, re-fusion uses it directly. If not, it calls `RangeImage_convert_to_PointImage()` for every surviving frame.

Idle-machine REG9 replay showed the tradeoff clearly:

- With `_pointImgs`: re-fusion prepare is approximately `0 ms` because `cachedPointImages=975` and `fallbackConversions=0`.
- Without `_pointImgs`: registration preparation gets faster, but re-fusion prepare costs `5258~5873 ms` because `cachedPointImages=0` and `fallbackConversions=980/981`.

So the cache is useful, but the current implementation pays its cost in the wrong way.

## Evidence From Idle Replay

For old/new REG9 idle replay, new is still slower inside registration after eliminating busy-machine interference.

Average registration delta:

- `REG2 total_ms`: `+406.078 ms`
- `finder_prep_ms`: `+392.279 ms`
- `grouper_build_ms`: `+14.321 ms`
- `exec_ms`: `-21.339 ms`

The stable regression is mostly inside `FinderForRangeImage::set_data()`:

- `init map_build_ms`: `+125.077 ms`
- `add_frame_loop_ms`: `+246.065 ms`
- `add_frame box`: `+115.124 ms`
- `add_frame map`: `+83.535 ms`
- `add_frame gbuf`: `+24.040 ms`

The no-point single-variable experiment disabled only the `_pointImgs` deep-copy/return path while keeping registration input based on `_rangeImgs`. Compared with new baseline, key registration internals improved:

- `init map_build_ms`: `-186.277 ms`
- `add_frame_loop_ms`: `-387.290 ms`
- `REG9 total_query_ms`: `-51.478 ms`

This strongly suggests that the current `_pointImgs` cache affects registration indirectly through memory pressure, heap layout, cache locality, or allocator contention. The experiment does not prove that caching is bad. It proves that the current deep-copy based cache shape is bad for registration.

## Design Goal

Keep both benefits:

1. Registration should behave close to the no-point experiment.
2. Re-fusion should behave close to the cached baseline.

The target is not to remove `PointImage` caching. The target is to remove avoidable deep-copy and double-pool memory pressure from the hot scan path.

Success criteria:

- `FinderForRangeImage::set_data()` recovers most of the no-point improvement.
- `TeethSLAM::global_optimization()` still reports near-zero fallback conversions for surviving frames.
- `PauseSlam` total time does not regress due to re-fusion fallback conversion.
- Frame deletion and reset still free all historical frame resources safely.
- Registration and re-fusion keep matched frame order and frame IDs.

## Recommended Architecture: Shared Frame Record With One Owner

Replace parallel raw pointer vectors with one historical frame record container.

Conceptual structure:

```cpp
struct HistoricalFrameRecord {
    int frameId = -1;
    RigidMatrix rt;
    std::unique_ptr<RangeImage> range;
    std::shared_ptr<const PointImage> pointForRefusion;
};
```

`FusionAlgoManagerTeeth` should own:

```cpp
std::vector<HistoricalFrameRecord> _historyFrames;
```

The old public read APIs can remain initially for minimal integration risk:

```cpp
void get_record_track_result(std::vector<RangeImage*>& rImgs);
void get_record_track_result(std::vector<RangeImage*>& rImgs, std::vector<const PointImage*>& pImgs);
```

Internally, these APIs build pointer views from `_historyFrames` rather than returning two independently maintained raw-pointer pools.

Why this helps:

- One vector keeps frame metadata, `RangeImage`, and optional `PointImage` association together.
- Deletion cannot desynchronize `_rangeImgs` and `_pointImgs`.
- Ownership becomes explicit and reset/delete logic becomes simpler.
- Re-fusion can still use cached `PointImage` pointers.
- Future instrumentation can measure per-frame range/point memory without correlating two arrays by index.

This alone does not remove deep copy. It creates the structure needed to remove it safely.

## Preferred Cache Strategy: Retain Original PointImage By Shared Ownership

The best end-state is for the frame producer to hand `record_track_result()` a shareable immutable frame object rather than a raw pointer that must be copied.

Preferred future signature:

```cpp
void record_track_result(std::shared_ptr<const PointImage> pImg, RigidMatrix rt, int frameId);
```

Recording would do:

1. Deduplicate by `frameId`.
2. Convert `*pImg` to a new `RangeImage` for registration.
3. Store `range->set_rigidMatrix(rt)`.
4. Store `pointForRefusion = std::move(pImg)`.
5. Do not deep-copy `PointImage`.

This makes the cached `PointImage` almost free in the recording path: only a refcount update and pointer storage. It also keeps re-fusion fast because the original point frame is still available.

Important contract:

- The cached `PointImage` must be treated as immutable after being recorded.
- The producing worker must not reuse or mutate the same object after publication.
- If the producer currently reuses `PointImage` instances from a pool, the pool must publish an owning `shared_ptr` or transfer ownership before reuse.

This is the cleanest design, but it requires checking the producer lifecycle in `FusionTrackWorker`, `PoseFusionWorker`, and frame buffers.

## Transitional Strategy: Lazy Deep Copy Only When Required

If changing producer ownership is too risky immediately, use a transitional cache object that avoids deep copy during the registration hot path.

Conceptual structure:

```cpp
struct HistoricalFrameRecord {
    int frameId = -1;
    RigidMatrix rt;
    std::unique_ptr<RangeImage> range;
    const PointImage* borrowedPoint = nullptr;
    mutable std::unique_ptr<PointImage> ownedPointForRefusion;
};
```

Recording path:

1. Convert input `PointImage` to `RangeImage` as today.
2. Store a borrowed pointer only if its lifetime is known to cover pause/global optimization.
3. Do not deep-copy immediately.

Re-fusion prepare path:

1. If `ownedPointForRefusion` exists, use it.
2. Else if `borrowedPoint` is still valid, use it.
3. Else convert from `RangeImage` as fallback.

This can reduce registration pressure, but it is only safe if the borrowed pointer lifetime is proven. If lifetime cannot be proven, do not use this approach. A dangling cached pointer would be worse than the current performance regression.

A safer transitional variation is delayed copy:

- Do not deep-copy in `record_track_result()`.
- On pause, before registration or after registration, batch-copy only the surviving or required frames.

Delayed copy moves the cost out of the continuous tracking/registration buildup path, but it may still add pause latency. It should be tested only if shared ownership cannot be introduced quickly.

## Alternative: Store PointImage Payload In RangeImage-Compatible Shared Buffers

A deeper redesign is to make `RangeImage` and `PointImage` views over shared immutable frame payload buffers.

Conceptual payload:

```cpp
struct FramePayload {
    std::vector<Eigen::Vector3f> coords;
    std::vector<Eigen::Vector3f> normals;
    std::vector<Color> colors;
    std::vector<float> weights;
    CameraInParam camera;
    int width;
    int height;
    int sampleX;
    int sampleY;
};
```

Then `RangeImage` and `PointImage` hold `std::shared_ptr<const FramePayload>` plus view-specific metadata.

This is likely the best long-term memory model because it removes conversion copies and duplicate large arrays. However, it is also the highest-risk option because many existing methods probably mutate internal vectors directly. It should not be the first implementation unless the simpler shared-ownership design is blocked.

## Recommended Implementation Path

### Phase 1: Measurement Before Final Code

Add temporary instrumentation around `record_track_result()` in a dedicated experiment branch:

- Time `PointImage_convert_to_RangeImage()`.
- Time `new PointImage(*pImg)`.
- Log `vCoords`, `vNrvs`, `vWeights` sizes and capacities.
- Log `data()` pointer low bits or page alignment for `RangeImage` and `PointImage` vectors.
- Log total `_rangeImgs` and `_pointImgs` capacity growth.

This verifies whether the cost is direct copy time, allocator pressure, changed placement of `RangeImage`, or a combination.

### Phase 2: Introduce HistoricalFrameRecord Without Behavior Change

Refactor the two parallel vectors into a single record vector while still deep-copying `PointImage`.

Expected result:

- Behavior remains equivalent.
- Deletion/reset ownership becomes safer.
- If performance changes, it reveals that vector layout/desynchronization contributes to the issue.

Verification:

- Replay preserves `frame_count=975` and `pair_count=974` under frame-eq replay.
- Re-fusion still reports `cachedPointImages=975`, `fallbackConversions=0`.
- Registration and PauseSlam output mesh remain in the same expected range.

### Phase 3: Replace Deep Copy With Shared Ownership

Change the producer path so `record_track_result()` receives `std::shared_ptr<const PointImage>` or equivalent ownership token.

Expected result:

- `_pointImgs` cache remains available for re-fusion.
- Recording no longer performs `new PointImage(*pImg)`.
- Registration moves toward the no-point experiment numbers.
- Re-fusion stays near cached baseline.

Verification:

- REG9 idle ABBA: `new`, `new-shared`, `new-shared`, `new`.
- Required metrics: `finder_prep_ms`, `init map_build_ms`, `add_frame_loop_ms`, `grouper total_query_ms`, `Prepared surviving frames`, `PauseSlam`.
- `cachedPointImages` stays equal to surviving frame count.
- `fallbackConversions` remains zero for normal cached frames.

### Phase 4: Remove Compatibility Code

After shared ownership is verified, remove the old raw `_pointImgs` path and any transitional fallback that is no longer needed.

Do not keep two cache mechanisms long-term. That would recreate the same memory pressure problem and make ownership unclear.

## API Migration Sketch

Initial safe compatibility layer:

```cpp
class FusionAlgoManagerTeeth {
public:
    void record_track_result(PointImage* pImg, RigidMatrix rt, int frameId);
    void record_track_result(std::shared_ptr<const PointImage> pImg, RigidMatrix rt, int frameId);

    void get_record_track_result(std::vector<RangeImage*>& rImgs);
    void get_record_track_result(std::vector<RangeImage*>& rImgs, std::vector<const PointImage*>& pImgs);

private:
    std::vector<HistoricalFrameRecord> _historyFrames;
};
```

During migration, the raw-pointer overload can deep-copy only as a compatibility fallback. New producer code should call the shared-pointer overload.

Once all producers use the shared-pointer overload, delete the raw-pointer overload or make it convert at the caller boundary where ownership is explicit.

## Risks

1. Producer lifetime may not currently support shared ownership.

If `PointImage` objects are reused by a buffer after `record_track_result()`, storing raw or borrowed pointers is unsafe. Use `shared_ptr` ownership, not borrowed pointers.

2. `PointImage` mutability may be assumed elsewhere.

If later code mutates recorded point frames, `shared_ptr<const PointImage>` will expose that bug at compile time. That is good, but it may require changing callers.

3. Re-fusion applies updated RTs.

Current cached `PointImage` path uses the cached point frame and separately pushes `r->get_rigidMatrix()` into `rts`. The cached `PointImage` stored RT must not become the authority after optimization. The re-fusion path should continue using the optimized `rts` vector from `RangeImage` poses.

4. Frame filtering must preserve index alignment.

Any filtering, replay membership, truncation, padding, or deletion must operate on complete `HistoricalFrameRecord` entries rather than separate range/point vectors.

5. Transitional lazy copy can hide lifetime bugs.

Do not use borrowed pointer lazy caching unless the lifetime is proven. Prefer shared ownership.

## Final Recommendation

Implement the shared-frame-record design and migrate to shared ownership for cached `PointImage` frames.

Do not solve this by deleting `_pointImgs`. Deleting it improves registration but causes multi-second re-fusion fallback conversion. The correct fix is to keep the cache but stop paying for it through per-frame deep copy and double history pools.

The desired final behavior is:

- registration memory profile close to no-point;
- re-fusion prepare behavior close to cached baseline;
- one frame history container, not parallel `_rangeImgs` / `_pointImgs` ownership;
- no raw owning pointers for historical frames.
