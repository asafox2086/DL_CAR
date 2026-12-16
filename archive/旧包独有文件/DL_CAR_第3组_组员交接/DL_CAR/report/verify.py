"""Offline checks for the figures and tables, Python 3.9+ standard library."""
import csv
import hashlib
import json
from pathlib import Path
from statistics import median

data = Path(__file__).resolve().parents[1] / "data"
rec, trial, robot = (data / p for p in ("recognition", "trial", "robot"))


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def check(actual, expected):
    if actual != expected:
        raise ValueError(f"got {actual!r}, expected {expected!r}")


motion = load(robot / "movement-summary.json")
check(round(sum(motion[i]["cm"] for i in (0, 1, 3)), 3), 13.778)
check(motion[2]["degrees"], 13.335)
check([row["final_speeds"] for row in motion], [[0, 0]] * 4)
free = {}
for path in (data / "maps").glob("*/map.pgm"):
    fmt, dims, scale, cells = path.read_bytes().split(b"\n", 3)
    w, h = map(int, dims.split())
    check((fmt, scale, len(cells)), (b"P5", b"255", w*h))
    check(path.with_suffix(".yaml").is_file(), True)
    free[path.parent.name] = cells.count(254)
check(len(free), 8)
check([free[k] for k in ("before", "20261212_102359", "after")], [11981, 13685, 14404])
print("Movement and maps:", free)
teaching = load(robot / "teaching.json")
check(teaching["sealed"], True)
check([p["14"] for p in teaching["poses"]], [1651, 1676, 1702, 1728, 1753, 1779, 1812])
check((teaching["jaw_open"], teaching["jaw_closed"]), (5213, 6297))
with (robot / "elbow-continuous.tsv").open(encoding="utf-8-sig") as f:
    elbow = list(csv.DictReader(f, delimiter="\t"))
check(len(elbow), 253)
check(round(max(float(r["deg"]) for r in elbow), 2), 16.26)
live = load(rec / "live-45.json")
check(len(live), 45)
check(sum(bool(r["bottles"]) for r in live), 45)
check(median(r["latency_ms"] for r in live), 23.13)
check(median(r["round_trip_ms"] for r in live), 184.7)
for n, expected in enumerate([(14, 13, .8520), (14, 12, .7212), (42, 28, .8750)], 1):
    folder = rec / f"E05_table_run{n}"
    frames, summary = load(folder / "frames.json"), load(folder / "result.json")
    score = median(b["confidence"] for r in frames for b in r["bottles"])
    check((len(frames), summary["paired"], round(score, 4)), expected)
    check(sum(bool(r["bottles"]) for r in frames), len(frames))
check(len(list((rec / "live-rgb").glob("src*.jpg"))), 45)
cross = load(rec / "cross-scene.json")
for entry in cross:
    check(hashlib.sha256((rec / entry["file"]).read_bytes()).hexdigest(), entry["sha256"])
check((len(cross), sum(bool(r["bottles"]) for r in cross)), (19, 16))
for test in sorted(rec.glob("conf_test_*/samples.json")):
    sample = load(test)
    check((len(sample), len({r["ns"] for r in sample})), (50, 50))
    thresholds = sorted({float(k) for r in sample for k in r.get("confirmed", {})})
    results = {}
    for t in thresholds:
        num = sum(sum(b["confidence"] >= t for b in r["box"] if b["label"] == "bottle") == 1 for r in sample)
        results[t] = num, sum(str(t) in r.get("confirmed", {}) for r in sample)
    check(results[.9], (50, 47))
    if .93 in results:
        check(results[.93], (33, 31))
    print(test.parent.name, results)

with (trial / "frames.csv").open(encoding="utf-8-sig") as f:
    rows = list(csv.DictReader(f))
events = [json.loads(s) for s in (trial / "detections.jsonl").read_text(encoding="utf8").splitlines()]
check((len(rows), len(events), len({r["image"] for r in rows})), (376, 376, 376))
confidence = []
for n, (row, event) in enumerate(zip(rows, events), 1):
    check((event["seq"], event["source_ns"], event["image"]), (n, int(row["source_ns"]), row["image"]))
    check(int(row["seq"]), n)
    check((trial / row["image"]).is_file(), True)
    peak = max(b["confidence"] for b in event["atlas"]["detections"] if b["label"] == "bottle")
    check(peak, float(row["max_bottle_confidence"]))
    confidence.append(peak)
check([events[i-1]["atlas"]["detections"][0]["bbox"][3] for i in (161, 201, 261)], [477, 451, 478])
check([round((events[i-1]["source_ns"] - events[0]["source_ns"])/1e9, 1) for i in (161, 201, 261)], [40.9, 51.1, 66.4])
check([sum(v >= t for v in confidence) for t in (.4, .6, .7, .8, .85, .9)], [376, 372, 355, 312, 245, 0])
check((min(confidence), max(confidence), 1+confidence.index(min(confidence))), (.5404, .8927, 208))
for k in ("max_bottle_confidence", "inference_ms", "round_trip_ms"):
    values = [float(r[k]) for r in rows]
    print(k, min(values), median(values), max(values))
print("Verified 376 trial records and source images.")
