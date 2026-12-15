"""用 Python 标准库核对课程记录，输出报告里的关键数据。"""
from hashlib import sha256
import json
from pathlib import Path
from statistics import mean


ROOT = Path(__file__).resolve().parent
BOARD = ROOT / "records" / "board"
LOCAL = ROOT / "records" / "local"


def read(path):
    return json.loads(path.read_bytes())


def check(value, source):
    if not value:
        raise ValueError(f"记录不一致或不完整，请核对 {source}")


def board_results():
    for lab, count in [("cnn", 2), ("transformer", 3)]:
        records = sorted((BOARD / lab).glob("*.json"))
        preds = [item for path in records for item in read(path)["predictions"]]
        check(len(preds) == count, lab)
        print(lab, ", ".join(f"{p['label']} {p['score']:.2%}" for p in preds))

    scenarios = []
    for path in sorted((BOARD / "diffusion").glob("*-1.json")):
        record = read(path)
        image = path.with_name(path.name.replace("-1.json", "-0.png"))
        check(sha256(image.read_bytes()).hexdigest() == record["png_sha256"], path)
        check(len(record["timesteps"]) == record["steps"], path)
        scenarios.append((record["seed"], record["steps"]))
    check(scenarios == [(42, 32), (42, 8), (43, 32)], "diffusion")
    print("DDIM (seed, steps)", scenarios)

    detection = BOARD / "detection"
    labels = read(ROOT / "yolo26_lab/coco_val32.json")["images"]
    samples = sorted((ROOT / "assets/yolo26").glob("*.jpg"))
    check(len(samples) == 5, "assets/yolo26")
    for source in samples:
        check(sha256(source.read_bytes()).hexdigest() == labels[source.stem]["image_sha256"], source)
        records = sorted(detection.glob(f"detection-{source.stem}-*-0.json"))
        check(records, source)
        for path in records:
            result = read(path)
            check(result["count"] == len(result["detections"]), path)
            check(path.with_name(path.name.replace("-0.json", "-1.png")).is_file(), path)
    timing = [read(detection / f"timing/192047-{i}.json") for i in range(1, 4)]
    check(all(item["backend"] == "onnxruntime-cpu" for item in timing), "timing")
    print(f"YOLO26n 板端 3 次平均推理 {mean(item['inference_ms'] for item in timing):.3f} ms")


def local_results():
    models = ROOT / "models"
    entries = (models / "SHA256SUMS").read_text(encoding="ascii").splitlines()
    check(len(entries) == 3, "models/SHA256SUMS")
    for line in entries:
        digest, name = line.split()
        check(sha256((models / name).read_bytes()).hexdigest() == digest, name)
    print("已核对两个训练检查点和一个 ONNX 文件的 SHA-256")

    manifest = read(LOCAL / "split_manifest.json")
    train, val = (set(manifest[split]["image_ids"]) for split in ["train", "val"])
    check(len(train) == 128 and len(val) == 32 and train.isdisjoint(val), "split_manifest")
    previous = None
    for variant in ["baseline", "relu"]:
        summary = read(LOCAL / "yolo26-compare" / variant / "summary.json")
        check((summary["train_images"], summary["val_images"]) == (len(train), len(val)), variant)
        if previous:
            for key in ["initial_model_state_sha256", "weights_sha256", "data_yaml_sha256",
                        "epochs", "batch", "imgsz", "seed", "device"]:
                check(previous[key] == summary[key], key)
        previous = summary
        m = summary["metrics"]
        print(f"{variant} recall {m['recall']:.2%}, mAP50 {m['mAP50']:.2%}")

    for variant in ["baseline", "relu", "onnx"]:
        images = read(LOCAL / "inspection" / variant / "predictions.json")["images"]
        check(len(images) == len(val) and {Path(i["file"]).stem for i in images} == val, variant)
    for run in ["before", "gamma045", "gamma060"]:
        totals = read(LOCAL / "low-light" / run / "summary.json")["totals"]
        check(all(item["tp"] + item["fn"] == 328 for item in totals.values()), run)
        print(run, {name: row["tp"] for name, row in totals.items()})
    for run in ["default", "moved"]:
        folder = LOCAL / "traffic" / run
        data = read(folder / "summary.json")
        check(data["frames"] == 200 and data["count"] == len(data["events"]), run)
        check((folder / "counted.mp4").is_file(), folder)
        print(f"车流 y={data['gate']['y']:.2f}，共 {data['count']} 次过线")


if __name__ == "__main__":
    board_results()
    local_results()
