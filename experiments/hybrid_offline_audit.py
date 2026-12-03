"""Audit the existing course data view and saved simulator replay without running inference or training."""

import argparse
import csv
import hashlib
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inspect_dataset(data, near_duplicates):
    split_details = {}
    pixels_by_file = {}
    by_digest = defaultdict(lambda: defaultdict(list))
    by_pixels = defaultdict(lambda: defaultdict(list))
    input_manifest = hashlib.sha256()
    issues = []
    for split in ("train", "val"):
        image_dir = data / split / "images"
        label_dir = data / split / "labels"
        images = sorted(path for path in image_dir.iterdir() if path.suffix.lower() in (".jpg", ".png", ".jpeg"))
        labels = {path.stem: path for path in label_dir.glob("*.txt")}
        if not images:
            raise ValueError(f"No images found in {image_dir}")
        classes = Counter()
        source_directories = Counter()
        stems = Counter(path.stem for path in images)
        for label_stem in sorted(labels.keys() - stems.keys()):
            issues.append((split, labels[label_stem].name, "label_without_image"))
        for image in images:
            key = f"{split}/images/{image.name}"
            if stems[image.stem] > 1:
                issues.append((split, image.name, "multiple_images_for_label"))
            if not image.is_file():
                issues.append((split, image.name, "missing_image"))
                continue
            source_directories[str(image.resolve().parent)] += 1
            contents = image.read_bytes()
            image_digest = hashlib.sha256(contents).hexdigest()
            by_digest[image_digest][split].append(key)
            input_manifest.update(f"{key}\t{image_digest}\n".encode())
            pixels = cv2.imdecode(np.frombuffer(contents, dtype=np.uint8), cv2.IMREAD_UNCHANGED) if contents else None
            if pixels is None:
                issues.append((split, image.name, "undecodable_image"))
            else:
                pixel_digest = hashlib.sha256(np.ascontiguousarray(pixels)).hexdigest()
                fingerprint = (pixels.shape, str(pixels.dtype), pixel_digest)
                pixels_by_file[key] = fingerprint
                by_pixels[fingerprint][split].append(key)
            label = labels.get(image.stem)
            if label is None or not label.is_file():
                issues.append((split, image.name, "missing_label"))
                continue
            label_contents = label.read_bytes()
            label_digest = hashlib.sha256(label_contents).hexdigest()
            input_manifest.update(f"{split}/labels/{label.name}\t{label_digest}\n".encode())
            try:
                rows = label_contents.decode("utf-8-sig").splitlines()
            except UnicodeDecodeError:
                issues.append((split, label.name, "invalid_label_encoding"))
                continue
            if not rows:
                issues.append((split, image.name, "empty_label"))
            for line, row in enumerate(rows, 1):
                fields = row.split()
                try:
                    class_id = int(fields[0])
                    coords = [float(field) for field in fields[1:]]
                    valid = (len(coords) == 12 and 0 <= class_id < 14 and
                             all(math.isfinite(x) and 0 <= x <= 1 for x in coords) and
                             coords[2] > 0 and coords[3] > 0)
                except (ValueError, IndexError):
                    valid = False
                if valid:
                    classes[class_id] += 1
                else:
                    issues.append((split, image.name, f"invalid_label_line_{line}"))
        split_details[split] = {"images": len(images), "labels": len(labels),
                                "class_instances": {i: classes[i] for i in range(14)},
                                "source_directories": dict(sorted(source_directories.items()))}

    candidates = json.loads(near_duplicates.read_text())["pairs"]
    case_counts = Counter()
    validation_images = set()
    training_images = set()
    exact_pixels = []
    unavailable = []
    for pair in candidates:
        first = pixels_by_file.get(pair["train"])
        second = pixels_by_file.get(pair["val"])
        if first is None or second is None:
            unavailable.append(pair)
            continue
        validation_images.add(pair["val"])
        training_images.add(pair["train"])
        case_counts[pair["phash_distance"]] += 1
        if first == second:
            exact_pixels.append(pair)
    identical_bytes = [{"sha256": digest, **dict(paths)} for digest, paths in by_digest.items()
                       if "train" in paths and "val" in paths]
    identical_pixels = [{"shape": shape, "dtype": dtype, "sha256": digest, **dict(paths)}
                        for (shape, dtype, digest), paths in by_pixels.items() if "train" in paths and "val" in paths]
    return {"splits": split_details, "decoded_images": len(pixels_by_file),
            "capture_sequence_ids": None,
            "image_and_label_manifest_sha256": input_manifest.hexdigest(), "label_and_file_issues": issues,
            "cross_split_identical_files": identical_bytes,
            "cross_split_identical_pixels": identical_pixels,
            "near_duplicate_candidates": {"listed_pairs": len(candidates),
                                          "checked_pairs_by_phash_distance": dict(case_counts),
                                          "training_images_checked": len(training_images),
                                          "validation_images_checked": len(validation_images),
                                          "exact_decoded_pixel_pairs": exact_pixels,
                                          "unavailable_pairs": unavailable}}


def inspect_replay(replay, cases_csv):
    summary = json.loads((replay / "summary.json").read_text())
    tolerance = summary["reference_tolerance_px"]
    groups = defaultdict(Counter)
    scenes = defaultdict(Counter)
    captures = defaultdict(Counter)
    frames_by_condition = defaultdict(dict)
    outcomes = ("correct", "unknown", "wrong_class", "not_located")
    fields = ("capture", "scene", "condition", "source", "expected_id", "observed_id", "outcome")
    with cases_csv.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for batch in json.loads((replay / "manifest.json").read_text()):
            capture, scene = batch["capture"], batch["scene"]
            condition, expected = batch["condition"], batch["class_id"]
            log_path = replay / condition / f"{capture}_{scene}" / "hybrid.jsonl"
            rows = [json.loads(line) for line in log_path.read_text().splitlines()]
            if len(rows) != len(batch["cases"]):
                raise ValueError(f"Expected one replay row per manifest case: {log_path}")
            for case, row in zip(batch["cases"], rows):
                if row["image"] != case["image"]:
                    raise ValueError(f"Replay rows do not match the manifest order: {log_path}")
                source = case["source"]
                if source in frames_by_condition[condition]:
                    raise ValueError(f"Repeated input for {condition}: {source}")
                frames_by_condition[condition][source] = (capture, scene, expected, case["reference_center"])
                nearest = min(row["detections"], key=lambda d: math.dist(d["center"], case["reference_center"]),
                              default=None)
                observed = None
                if nearest is None or math.dist(nearest["center"], case["reference_center"]) > tolerance:
                    outcome = "not_located"
                else:
                    observed = nearest["class_id"]
                    if observed == expected:
                        outcome = "correct"
                    elif observed == -1:
                        outcome = "unknown"
                    else:
                        outcome = "wrong_class"
                groups[condition][outcome] += 1
                scenes[f"{condition}/{scene}"][outcome] += 1
                captures[f"{condition}/{capture}/{scene}"][outcome] += 1
                writer.writerow(dict(zip(fields, (capture, scene, condition, source, expected, observed, outcome))))
    baseline = frames_by_condition.get("baseline")
    if (not baseline or frames_by_condition.keys() != summary["conditions"].keys()
            or any(frames != baseline for frames in frames_by_condition.values())):
        raise ValueError("The replay conditions must contain the same source frames")
    for condition, data in summary["conditions"].items():
        observed = groups[condition]
        published = data["hybrid"]
        if (sum(observed.values()) != published["frames"] or observed["correct"] != published["correct_reference_class"]
                or published["frames"] - observed["not_located"] != published["reference_located"]):
            raise ValueError(f"Counts disagree with original replay summary: {condition}")
    return {"unique_source_frames": len(baseline), "center_tolerance_px": tolerance,
            "by_condition": {key: {outcome: counts[outcome] for outcome in outcomes}
                             for key, counts in groups.items()},
            "by_condition_and_scene": {key: {outcome: counts[outcome] for outcome in outcomes}
                                       for key, counts in scenes.items()},
            "by_condition_capture_and_scene": {key: {outcome: counts[outcome] for outcome in outcomes}
                                               for key, counts in captures.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True, help="Existing train/val data view")
    parser.add_argument("--near-duplicates", type=Path, required=True, help="Existing perceptual-hash candidate JSON")
    parser.add_argument("--replay", type=Path, required=True, help="Existing appearance replay directory")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(2)
    dataset = inspect_dataset(args.data, args.near_duplicates)
    args.out.mkdir(parents=True, exist_ok=False)
    replay = inspect_replay(args.replay, args.out / "replay_cases.csv")
    report = {"inputs": {"data_view": str(args.data.resolve()),
                         "candidate_list_sha256": sha256(args.near_duplicates),
                         "replay_manifest_sha256": sha256(args.replay / "manifest.json")},
              "dataset": dataset, "replay": replay}
    (args.out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
