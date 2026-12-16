"""Rebuild the monochrome report figures from the archived measurements."""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
from PIL import Image

REPORT = Path(__file__).resolve().parent
DATA = REPORT.parent / "data"
OUT = REPORT / "figures"
OUT.mkdir(exist_ok=True)
plt.rcParams.update({"font.size": 8.8, "axes.edgecolor": "0.72", "axes.linewidth": 0.45,
                     "text.color": "0.14", "pdf.fonttype": 42, "path.simplify": False})


def save(fig, name):
    for ext in ("png", "pdf"):
        fig.savefig(OUT / f"{name}.{ext}", dpi=360, facecolor="white")
    plt.close(fig)


def plot_line_chart(x_values, values, name, xticks, yticks, label, notes):
    x, y = np.asarray(x_values), np.asarray(values)
    if x.ndim != 1 or y.shape != x.shape or not np.isfinite([x, y]).all() or not (np.diff(x) > 0).all():
        raise ValueError("Check chronological order and finite sample values")
    fig, ax = plt.subplots(figsize=(6.55, 1.82))
    fig.subplots_adjust(left=.065, right=.975, bottom=.215, top=.83)
    ax.set(xticks=xticks, yticks=yticks, xlim=(0, xticks[-1]), ylim=(yticks[0], yticks[-1]))
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.tick_params(length=0, pad=5, colors="0.35")
    ax.grid(axis="y", lw=.43, color="0.86")
    ax.text(0, 1.13, label, transform=ax.transAxes, ha="left", color="0.25")
    ax.text(1, 1.13, "Time (s)", transform=ax.transAxes, ha="right", color="0.25")
    ax.plot(x, y, color="0.12", lw=.8 if name == "elbow" else .65, zorder=3, clip_on=False)
    for i, caption, dx, dy, align in notes:
        ax.scatter(x[i], y[i], s=13, color="0.1", edgecolors="white", linewidths=.45, zorder=4)
        ax.annotate(caption, (x[i], y[i]), xytext=(dx, dy), textcoords="offset points",
                    ha=align, va="center", fontsize=8.4, color="0.1")
    save(fig, name)


def detection_pair():
    rec = DATA / "recognition"
    run = rec / "E05_table_run1"
    first = json.loads((rec / "photo-response.txt").read_text(encoding="utf8").splitlines()[2])
    stamp = json.loads((run / "result.json").read_text(encoding="utf8"))["confirmed"]["stamp_ns"]
    sample = next(r for r in json.loads((run / "frames.json").read_text(encoding="utf8")) if r["ns"] == stamp)
    fig = plt.figure(figsize=(6.55, 2.4))
    for idx, (path, obj) in enumerate([(rec / "photo.jpg", first["detections"][0]),
                                       (run / f"{stamp}.jpg", sample["bottles"][0])]):
        ax = fig.add_axes([idx * .512, 0, .488, 1])
        ax.set_axis_off()
        with Image.open(path) as img:
            ax.imshow(np.asarray(img.convert("L")), cmap="gray", vmin=0, vmax=255)
        x, y, r, b = obj["bbox"]
        for color, size in [("0.08", 1.45), ("white", .72)]:
            ax.add_patch(Rectangle((x, y), r-x, b-y, fill=False, lw=size, ec=color))
        ax.annotate(f"bottle   {obj['confidence']:.4f}", (x, y), xytext=(1, 4),
                    textcoords="offset points", fontsize=7.7, bbox=dict(fc="white", ec="none", pad=1.6))
    save(fig, "recognition")


if __name__ == "__main__":
    with (DATA / "robot/elbow-continuous.tsv").open(encoding="utf-8-sig") as f:
        arm = list(csv.DictReader(f, delimiter="\t"))
    deg = [float(r["deg"]) for r in arm]
    plot_line_chart([float(r["t"]) for r in arm], deg, "elbow", [0, 4, 8, 12, 16, 20, 23],
                    [0, 5, 10, 15, 20], "Elbow displacement (°)",
                    [(np.argmax(deg), f"{max(deg):.2f}°", 0, 8, "center"),
                     (-1, f"{deg[-1]:.2f}°", -2, 8, "right")])
    with (DATA / "trial/frames.csv").open(encoding="utf-8-sig") as f:
        trial = list(csv.DictReader(f))
    conf = [float(r["max_bottle_confidence"]) for r in trial]
    t = [(int(r["source_ns"]) - int(trial[0]["source_ns"])) / 1e9 for r in trial]
    plot_line_chart(t, conf, "confidence", range(0, 97, 12), [.5, .6, .7, .8, .9], "Bottle confidence",
                    [(np.argmin(conf), f"#{np.argmin(conf)+1}   {min(conf):.4f}", 6, 1, "left")])
    detection_pair()
