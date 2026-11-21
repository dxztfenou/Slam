"""Measure one DSSI Tracking V3 local replay. Frame and chunk events are not render events."""

import argparse
import csv
import re
from datetime import datetime, timedelta
from pathlib import Path
from statistics import fmean, median, quantiles


def read_log(path):
    frames, chunks, renders, sent, submit = {}, {}, {}, {}, {}
    sessions = 0
    cutoff = None
    for line_no, line in enumerate(path.read_text(encoding="utf-8-sig", errors="replace").splitlines(), 1):
        if "[LocalScanner] imgPath=" in line:
            sessions += 1
        if not sessions or not line.startswith("["):
            continue
        if (cutoff is None and ("[LocalScanner] Reached max source frames:" in line
                                or "[StopScannerAsync] queued pause task" in line)):
            cutoff = datetime.fromisoformat(line[1:24])
        if not any(tag in line for tag in ("TRACKING_V3_INTERFACE_FRAME frameId=",
                                            "TRACKING_V3_INTERFACE_CHUNK_CALLBACK ",
                                            "[PipeLag] stage=render ", "[LocalScanner] dispatched ",
                                            "[LocalScanner] submit ")):
            continue
        t = datetime.fromisoformat(line[1:24])
        kv = dict(re.findall(r"(\w+)=([^ ,\]]+)", line))
        if "[LocalScanner] dispatched" in line:
            sent[int(kv["sessionFrameId"])] = t
        elif "[LocalScanner] submit " in line:
            submit[int(kv["sessionFrameId"])] = (
                t, int(kv["sourceFrameId"]), float(kv["readMs"]),
                float(kv["readyAgeMs"]), float(kv["latenessMs"]),
            )
        elif "TRACKING_V3_INTERFACE_FRAME " in line and "accepted" in kv:
            f = int(kv["frameId"])
            if f in frames:
                raise ValueError(f"duplicate V3 result for session frame {f}, line {line_no}")
            start = t - timedelta(milliseconds=float(kv["inputToResultMs"])) if "inputToResultMs" in kv else None
            frames[f] = (t, kv["accepted"] == "true", line_no, start)
        elif ("TRACKING_V3_INTERFACE_CHUNK_CALLBACK " in line and int(kv.get("chunks", 0)) > 0
              and (cutoff is None or t < cutoff)):
            chunks[int(kv["frameId"])] = (t, int(kv["vertices"]), int(kv["faces"]))
        elif "[PipeLag] stage=render " in line and "renderMs" in kv:
            renders.setdefault(int(kv["frameId"]), []).append((t, float(kv["renderMs"])))
    if sessions != 1 or not frames:
        raise ValueError("expected exactly one local replay with V3 frame results")
    return frames, chunks, renders, sent, submit, cutoff


def ms(end, start):
    return round((end - start).total_seconds() * 1000, 3)


def describe(name, values, cadence=False):
    if not values:
        print(f"{name}: n=0")
        return
    p95 = quantiles(values, n=100, method="inclusive")[94] if len(values) > 1 else values[0]
    mean = fmean(values)
    print(f"{name}: n={len(values)} P50={median(values):.2f} P95={p95:.2f} "
          f"mean={mean:.2f} max={max(values):.2f} ms"
          + (f" ({1000/mean:.3f} Hz)" if cadence and mean > 0 else ""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--first", type=int, help="first session frame ID, inclusive")
    parser.add_argument("--last", type=int, help="last session frame ID, inclusive")
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    frames, chunks, renders, sent, submit, cutoff = read_log(args.log)
    lo = min(frames) if args.first is None else args.first
    hi = max(frames) if args.last is None else args.last
    ids = sorted(i for i in frames if lo <= i <= hi)
    if not ids:
        parser.error("no results in requested interval")
    rows, publication_gaps, visible, input_to_render = [], [], [], []
    last_publication = None
    for i in ids:
        t, accepted, line, input_start = frames[i]
        gap = ms(t, frames[i - 1][0]) if i > lo and i - 1 in frames else None
        chunk = chunks.get(i)
        render = None
        if chunk:
            if last_publication is not None:
                publication_gaps.append(ms(chunk[0], last_publication))
            last_publication = chunk[0]
            render = next((r for r in renders.get(i, []) if r[0] >= chunk[0]
                           and (cutoff is None or r[0] < cutoff)), None)
            if render:
                visible.append((ms(render[0], chunk[0]), render[1]))
                if input_start:
                    input_to_render.append(ms(render[0], input_start))
        dispatch = submit.get(i)
        rows.append(dict(frame=i, source_frame=dispatch[1] if dispatch else None,
                         accepted=int(accepted), result_line=line,
                         submit_time=dispatch[0].isoformat(timespec="milliseconds") if dispatch else None,
                         read_ms=dispatch[2] if dispatch else None,
                         ready_age_ms=dispatch[3] if dispatch else None,
                         submit_lateness_ms=dispatch[4] if dispatch else None,
                         result_time=t.isoformat(timespec="milliseconds"), result_gap_ms=gap,
                         chunk_vertices=chunk[1] if chunk else None, chunk_faces=chunk[2] if chunk else None,
                         callback_to_render_ms=ms(render[0], chunk[0]) if render else None,
                         input_to_render_ms=ms(render[0], input_start) if render and input_start else None,
                         render_call_ms=render[1] if render else None))
    print(f"session frames {ids[0]}..{ids[-1]}: {len(ids)} results, "
          f"{sum(r['accepted'] for r in rows)} accepted, {sum(i in chunks for i in ids)} chunk callbacks")
    gaps = [r for r in rows if r["result_gap_ms"] is not None]
    describe("adjacent result gaps", [r["result_gap_ms"] for r in gaps], cadence=True)
    for flag, label in ((True, "with"), (False, "without")):
        describe(f"adjacent result gaps ending {label} chunk", [r["result_gap_ms"] for r in gaps
                 if (r["chunk_vertices"] is not None) == flag])
    describe("chunk publication gaps", publication_gaps, cadence=True)
    displayed = sorted(r[0] for i in ids for r in renders.get(i, [])
                       if cutoff is None or r[0] < cutoff)
    describe("rendered batch gaps before stop",
             [ms(b, a) for a, b in zip(displayed, displayed[1:])], cadence=True)
    describe("callback to first matching render return before stop", [v[0] for v in visible])
    describe("matched render call", [v[1] for v in visible])
    describe("SDK input to first matching render return before stop", input_to_render)
    submitted = [submit[i] for i in ids if i in submit]
    if submitted:
        print(f"pre-SDK submit: {len(submitted)} samples, source {submitted[0][1]}..{submitted[-1][1]}")
        describe("pre-SDK submit gaps", [ms(b[0], a[0]) for a, b in zip(submitted, submitted[1:])
                                         if b[1] == a[1] + 1], cadence=True)
        for j, label in ((2, "read"), (3, "ready to submit"), (4, "submit lateness")):
            describe(label, [row[j] for row in submitted])
    disp = sorted(i for i in sent if lo <= i <= hi)
    if len(disp) >= 2 and ms(sent[disp[-1]], sent[disp[0]]) > 0:
        print(f"post-InputFrameMat dispatch, session {disp[0]}..{disp[-1]}: "
              f"{1000 * (disp[-1]-disp[0]) / ms(sent[disp[-1]], sent[disp[0]]):.3f} Hz")
    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="", encoding="utf-8") as handle:
            w = csv.DictWriter(handle, fieldnames=rows[0].keys())
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
