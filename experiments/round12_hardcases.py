"""Replay the same labelled Daedalus frames with controlled digital image changes."""

import argparse
import json
import math
import os
import subprocess
from collections import Counter
from pathlib import Path

import cv2
import numpy as np


EVIDENCE = Path(__file__).resolve().parents[1] / "submission/lesson04_evidence"
CONDITIONS = ("baseline", "dim", "bright", "shadow", "blur", "noise", "background_lights")
SCENES = {0: ("static", 2), 1: ("translation", 3)}
REFERENCE_TOLERANCE_PX = 8


def transform(image, condition, center, seed):
    if condition == "dim":
        return cv2.convertScaleAbs(image, alpha=0.45)
    if condition == "bright":
        return cv2.convertScaleAbs(image, alpha=1.60, beta=12)
    if condition == "shadow":
        width = image.shape[1]
        scale = np.clip((np.arange(width, dtype=np.float32) - center[0]) / 12 + 0.675, 0.35, 1)
        return np.rint(image * scale[None, :, None]).astype(np.uint8)
    if condition == "blur":
        return cv2.blur(image, (9, 1))
    if condition == "noise":
        noise = np.random.default_rng(seed).normal(0, 10, image.shape)
        return np.clip(np.rint(image + noise), 0, 255).astype(np.uint8)
    if condition == "background_lights":
        modified = image.copy()
        for x in (277, 325, 1095, 1143):
            color = (250, 85, 25) if x < image.shape[1] // 2 else (25, 80, 245)
            cv2.rectangle(modified, (x - 2, 425), (x + 2, 447), color, -1)
        return modified
    return image


def capture_groups():
    for capture in ("run02", "run04"):
        root = EVIDENCE / capture
        (dataset,) = root.glob("part2c2_dataset_*")
        rows = json.loads((root / "validation.json").read_text())["frames"]
        for scene, (label, class_id) in SCENES.items():
            verified = [row for row in rows if row["ros_exact_stamp_matched"]
                        and row["geometry"] and row["geometry"]["scene"] == scene]
            yield capture, label, class_id, [(dataset / "images" / (r["frame_uid"] + ".png"),
                                              r["geometry"]["projected_gt"]) for r in verified[::10]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--pose-model", type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(2)
    args.out.mkdir(parents=True, exist_ok=False)
    manifest = []
    totals = {name: {mode: Counter() for mode in ("opencv", "hybrid")} for name in CONDITIONS}
    for capture, scene, class_id, frames in capture_groups():
        for condition in CONDITIONS:
            folder = args.out / condition / f"{capture}_{scene}"
            folder.mkdir(parents=True)
            cases = []
            for seed, (source, center) in enumerate(frames):
                image = cv2.imread(str(source))
                if image is None or image.shape[:2] != (1080, 1440):
                    raise ValueError(f"Expected a 1440×1080 PNG: {source}")
                image_path = source.resolve()
                if condition != "baseline":
                    image_path = (folder / source.name).resolve()
                    if not cv2.imwrite(str(image_path), transform(image, condition, center, seed)):
                        raise OSError(f"Cannot write {image_path}")
                cases.append({"image": str(image_path), "source": str(source), "reference_center": center})
            image_list = folder / "inputs.txt"
            image_list.write_text("".join(row["image"] + "\n" for row in cases))
            manifest.append({"capture": capture, "scene": scene, "class_id": class_id,
                             "condition": condition, "cases": cases})
            for mode in ("opencv", "hybrid"):
                env = dict(os.environ, RM_DETECTOR=mode)
                env.pop("RM_POSE_SOCKET", None)
                if mode == "hybrid":
                    env["RM_POSE_MODEL"] = str(args.pose_model.resolve())
                raw = subprocess.check_output([args.binary.resolve(), image_list.resolve()], env=env, text=True)
                (folder / f"{mode}.jsonl").write_text(raw)
                observed = [json.loads(line) for line in raw.splitlines()]
                if len(observed) != len(cases):
                    raise ValueError(f"Incomplete replay for {folder} {mode}: "
                                     f"{len(observed)} != {len(cases)}")
                counts = totals[condition][mode]
                for case, row in zip(cases, observed):
                    counts["frames"] += 1
                    matches = [d for d in row["detections"]
                               if math.dist(case["reference_center"], d["center"]) <= REFERENCE_TOLERANCE_PX]
                    counts["reference_located"] += bool(matches)
                    counts["outside_reference_candidates"] += len(row["detections"]) - len(matches)
                    if mode == "hybrid":
                        nearest = min(matches, key=lambda d: math.dist(case["reference_center"], d["center"]),
                                      default=None)
                        counts["correct_reference_class"] += nearest is not None and nearest["class_id"] == class_id
                    counts["in_background_test_regions"] += sum(
                        415 <= d["center"][1] <= 457
                        and (270 <= d["center"][0] <= 333 or 1088 <= d["center"][0] <= 1151)
                        for d in row["detections"])
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (args.out / "summary.json").write_text(json.dumps({"reference_tolerance_px": REFERENCE_TOLERANCE_PX,
                                                       "conditions": totals}, indent=2) + "\n")


if __name__ == "__main__":
    main()
