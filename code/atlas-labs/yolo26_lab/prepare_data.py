"""Prepare the fixed COCO128-training and COCO val2017 classroom split."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from http.client import HTTPException
from io import BytesIO
import json
from pathlib import Path
import re
import tempfile
from urllib.request import Request, urlopen
from zipfile import BadZipFile, ZipFile


COCO128_URL = "https://github.com/ultralytics/assets/releases/download/v0.0.0/coco128.zip"
COCO128_SHA256 = "61e5e3028863d8ffc3b81d6a514603954889f0edd5e4b44c4ce60b2da99aeb8e"
# Both images are present in COCO128 and have no train2017 box labels.
BACKGROUND_IDS = {"000000000250", "000000000508"}
VAL_IMAGE_URLS = (
    "http://images.cocodataset.org/val2017",
    "https://s3.amazonaws.com/images.cocodataset.org/val2017",
    "https://s3.us-east-1.amazonaws.com/images.cocodataset.org/val2017",
    "https://s3-external-1.amazonaws.com/images.cocodataset.org/val2017",
)
VAL_MANIFEST = Path(__file__).with_name("coco_val32.json")
OFFLINE_DATA_DIR = Path(__file__).with_name("offline_data")
BOARD_ASSETS_PORT = 5568
CLASSES = (
    "person|bicycle|car|motorcycle|airplane|bus|train|truck|boat|traffic light|"
    "fire hydrant|stop sign|parking meter|bench|bird|cat|dog|horse|sheep|cow|"
    "elephant|bear|zebra|giraffe|backpack|umbrella|handbag|tie|suitcase|frisbee|"
    "skis|snowboard|sports ball|kite|baseball bat|baseball glove|skateboard|"
    "surfboard|tennis racket|bottle|wine glass|cup|fork|knife|spoon|bowl|banana|"
    "apple|sandwich|orange|broccoli|carrot|hot dog|pizza|donut|cake|chair|couch|"
    "potted plant|bed|dining table|toilet|tv|laptop|mouse|remote|keyboard|cell phone|"
    "microwave|oven|toaster|sink|refrigerator|book|clock|vase|scissors|teddy bear|"
    "hair drier|toothbrush"
).split("|")


def download(urls, max_bytes):
    last_exc = None
    for url in urls:
        for _ in range(2):
            request = Request(url, headers={"User-Agent": "Atlas-YOLO26-Classroom/1.0"})
            try:
                with urlopen(request, timeout=25) as response:
                    data = response.read(max_bytes + 1)
            except (OSError, HTTPException) as exc:
                last_exc = exc
            else:
                if len(data) > max_bytes:
                    raise ValueError(f"Response exceeds {max_bytes} bytes: {url}")
                return data
    raise OSError(f"Cannot download {urls[-1]}: {last_exc}") from last_exc


def parse_boxes(label, source):
    counts = {}
    for row in label.splitlines():
        category, *box = row.split()
        index = int(category)
        coordinates = [float(x) for x in box]
        if not (
            0 <= index < len(CLASSES)
            and len(coordinates) == 4
            and all(0 <= value <= 1 for value in coordinates)
            and all(value > 0 for value in coordinates[2:])
        ):
            raise ValueError(f"Invalid normalized YOLO box in {source}: {row!r}")
        counts[index] = counts.get(index, 0) + 1
    return counts


def stage_example(root, split, image_id, image, label, class_totals):
    if not image.startswith(b"\xff\xd8\xff"):
        raise ValueError(f"Downloaded image {image_id}.jpg is not a JPEG")
    image_path = root / "images" / split / f"{image_id}.jpg"
    label_path = root / "labels" / split / f"{image_id}.txt"
    for index, count in parse_boxes(label, label_path.name).items():
        class_totals[index] = class_totals.get(index, 0) + count
    image_path.write_bytes(image)
    label_path.write_text(label, encoding="utf-8")


def board_http_base(board):
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from atlas_ssh import atlas_forward
    return atlas_forward(board, BOARD_ASSETS_PORT)


def prepare(output, archive_file, validation_directory, board=None, fetch_source=None):
    if output.exists():
        # A failed download never replaces a dataset which may already be in use.
        raise ValueError(f"输出目录已存在：{output}。如已准备好可直接使用，如需重建请先删除或换新目录。")

    if archive_file is None and board is None and (OFFLINE_DATA_DIR / "coco128.zip").is_file():
        archive_file = OFFLINE_DATA_DIR / "coco128.zip"
    if validation_directory is None and board is None and (OFFLINE_DATA_DIR / "val32").is_dir():
        validation_directory = OFFLINE_DATA_DIR / "val32"

    from contextlib import nullcontext
    tunnel = board_http_base(board) if board else nullcontext(None)
    with tunnel as endpoint:
        board_base = endpoint.replace("tcp://", "http://") + "/yolo26" if endpoint else None
        if board_base and fetch_source is not None:
            print("Fetching Ultralytics v8.4.215 source bundle from Atlas board…", flush=True)
            bundle_bytes = download((f"{board_base}/ultralytics-v8.4.215.bundle",), 16_000_000)
            fetch_source.parent.mkdir(parents=True, exist_ok=True)
            fetch_source.write_bytes(bundle_bytes)
            print(f"Saved source bundle: {fetch_source}", flush=True)

        print("Preparing COCO128 training images…", flush=True)
        if archive_file:
            archive = archive_file.read_bytes()
        elif board_base:
            archive = download((f"{board_base}/coco128.zip",), 8_000_000)
        else:
            archive = download((COCO128_URL,), 8_000_000)
        if sha256(archive).hexdigest() != COCO128_SHA256:
            raise ValueError("COCO128 ZIP differs from the classroom source archive")
        validation = json.loads(VAL_MANIFEST.read_text(encoding="utf-8"))
        entries = validation["images"]
        if len(entries) != 32 or any(not re.fullmatch(r"\d{12}", image_id) for image_id in entries):
            raise ValueError("Expected 32 valid COCO val2017 image IDs")
        output.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="yolo26-data-", dir=output.parent) as temp:
            root = Path(temp) / "prepared"
            for split in ("train", "val"):
                (root / "images" / split).mkdir(parents=True)
                (root / "labels" / split).mkdir(parents=True)
            train_counts = {}
            train_ids = []
            train_hashes = set()
            with ZipFile(BytesIO(archive)) as coco:
                for item in sorted(coco.namelist()):
                    match = re.fullmatch(r"coco128/images/train2017/(\d{12})\.jpg", item)
                    if not match:
                        continue
                    image_id = match.group(1)
                    image = coco.read(item)
                    label = "" if image_id in BACKGROUND_IDS else coco.read(
                        f"coco128/labels/train2017/{image_id}.txt"
                    ).decode("utf-8")
                    stage_example(root, "train", image_id, image, label, train_counts)
                    train_ids.append(image_id)
                    train_hashes.add(sha256(image).hexdigest())
            if len(set(train_ids)) != 128 or set(train_ids).intersection(entries):
                raise ValueError("Expected 128 training IDs, disjoint from validation")

            print("Preparing the fixed 32 COCO val2017 images…", flush=True)

            def validation_image(image_id):
                filename = f"{image_id}.jpg"
                if validation_directory is not None:
                    image = (validation_directory / filename).read_bytes()
                elif board_base:
                    image = download((f"{board_base}/val32/{filename}",), 2_000_000)
                else:
                    urls = tuple(f"{base}/{filename}" for base in VAL_IMAGE_URLS)
                    image = download(urls, 2_000_000)
                digest = sha256(image).hexdigest()
                if digest != entries[image_id]["image_sha256"] or digest in train_hashes:
                    raise ValueError(f"Unexpected or duplicate validation JPEG: {filename}")
                return image_id, image

            val_counts = {}
            with ThreadPoolExecutor(max_workers=6) as pool:
                for image_id, image in pool.map(validation_image, sorted(entries)):
                    stage_example(root, "val", image_id, image, entries[image_id]["labels"], val_counts)
            config = {
                "path": str(output),
                "train": "images/train",
                "val": "images/val",
                "names": {index: name for index, name in enumerate(CLASSES)},
            }
            manifest = {
                "training_source": f"{board_base}/coco128.zip" if board_base else (
                    str(archive_file) if archive_file else COCO128_URL
                ),
                "training_archive_sha256": COCO128_SHA256,
                "validation_source": f"{board_base}/val32" if board_base else (
                    str(validation_directory) if validation_directory else VAL_IMAGE_URLS[0]
                ),
                "validation_annotations": validation["annotation_source"],
                "coco_terms": "https://cocodataset.org/#termsofuse",
                "train": {
                    "coco_split": "train2017",
                    "image_ids": train_ids,
                    "images_without_boxes": sorted(BACKGROUND_IDS),
                    "class_instance_counts": train_counts,
                },
                "val": {
                    "coco_split": "val2017",
                    "image_ids": sorted(entries),
                    "class_instance_counts": val_counts,
                },
            }
            for filename, payload in (("data.yaml", config), ("labels.json", CLASSES),
                                      ("split_manifest.json", manifest)):
                (root / filename).write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
            root.rename(output)
    print(f"Train: {len(train_ids)} images. Validation: {len(entries)} images.")
    print(f"Dataset file: {output / 'data.yaml'}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="new dataset directory")
    parser.add_argument("--board", metavar="USER@IP", help="fetch pre-staged dataset directly from your Atlas board")
    parser.add_argument("--fetch-source", type=Path, help="with --board, also download ultralytics-v8.4.215.bundle")
    parser.add_argument("--archive", type=Path, help="local copy of official coco128.zip")
    parser.add_argument("--val-images", type=Path, help="local directory with the 32 val2017 JPEGs")
    options = parser.parse_args()
    try:
        prepare(
            options.output.expanduser().resolve(),
            options.archive,
            options.val_images,
            board=options.board,
            fetch_source=options.fetch_source.expanduser().resolve() if options.fetch_source else None,
        )
    except (OSError, BadZipFile, ValueError, KeyError, RuntimeError) as exc:
        parser.exit(1, f"Dataset preparation failed: {exc}\n")


if __name__ == "__main__":
    main()
