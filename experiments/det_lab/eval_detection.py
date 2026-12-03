"""det-lab 离线检测评测器：把 det_replay 的检测结果与 gt_project 的 GT 标签比对。

指标（只统计 GT 的 bench 评分窗口帧）：
  * frame_coverage   : 至少匹配到一块 GT 板的帧 / 有 GT 板的帧（目标级覆盖）
  * primary_recall   : 最正对相机那块板（yaw_deg 最小）被检出的帧占比
  * plate_recall     : 所有可见 GT 板中被检出的比例（micro）
  * corner_err       : 匹配对上的 GT 四角 vs 检测四角误差（TL,BL,BR,TR 语义，
                       检测角点顺序 TL,TR,BR,BL -> 重排）
  * fp_rate          : 未匹配到任何 GT 板的检测 / 总检测数；fp_per_frame
分桶：按 GT 距离、按主板偏角（0-15/…/75-90°，>50° 是粘连高发区）。
用法:
  python3 eval_detection.py --dataset /tmp/rm-gtds/rotation \
      --detections /tmp/runs/det_rotation_base.jsonl --out /tmp/runs/base.json
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

PERCENTILES = (50.0, 90.0, 95.0)
YAW_BINS = [(0, 15), (15, 30), (30, 45), (45, 60), (60, 75), (75, 91)]
DISTANCE_BINS = [(0.0, 3.5), (3.5, 4.5), (4.5, 5.5), (5.5, 99.0)]


def poly_iou(a, b):
    """两个四点多边形的 IoU（用 OpenCV 凸多边形求交）。"""
    a = np.ascontiguousarray(np.asarray(a, dtype=np.float32))
    b = np.ascontiguousarray(np.asarray(b, dtype=np.float32))
    area_a = abs(cv2.contourArea(a))
    area_b = abs(cv2.contourArea(b))
    if area_a < 1.0 or area_b < 1.0:
        return 0.0
    inter, _ = cv2.intersectConvexConvex(a, b)
    union = area_a + area_b - inter
    return float(inter / union) if union > 1e-6 else 0.0


def det_corners_to_gt_order(corners):
    """检测角点顺序 TL,TR,BR,BL -> GT 顺序 TL,BL,BR,TR。"""
    corners = np.asarray(corners, dtype=float)
    return corners[[0, 3, 2, 1]]


def gt_center(plate):
    return np.asarray(plate["corners_px"], dtype=float).mean(axis=0)


def corner_error(gt_plate, det):
    gt = np.asarray(gt_plate["corners_px"], dtype=float)
    det_ordered = det_corners_to_gt_order(det["corners"])
    return float(np.mean(np.linalg.norm(gt - det_ordered, axis=1)))


def load_gt(dataset):
    path = dataset / "labels_gt.jsonl"
    frames = {}
    with open(path) as f:
        for line in f:
            row = json.loads(line)
            frames[str(row["stamp_ns"])] = row
    return frames


def load_detections(path):
    frames = {}
    with open(path) as f:
        for line in f:
            row = json.loads(line)
            frames[str(row["stamp_ns"])] = row
    return frames


def match_frame(gt_plates, dets, iou_threshold=0.25):
    """按 IoU 贪心匹配，返回 (matches, unmatched_gt_indices, unmatched_det_indices)。"""
    pairs = []
    for gi, gt in enumerate(gt_plates):
        gt_poly = np.asarray(gt["corners_px"], dtype=np.float32)
        for di, det in enumerate(dets):
            det_poly = np.asarray(det["corners"], dtype=np.float32)
            iou = poly_iou(gt_poly, det_poly)
            if iou >= iou_threshold:
                pairs.append((iou, gi, di))
    pairs.sort(key=lambda p: -p[0])
    used_gt, used_det = set(), set()
    matches = []
    for iou, gi, di in pairs:
        if gi in used_gt or di in used_det:
            continue
        used_gt.add(gi); used_det.add(di)
        matches.append((gi, di, iou))
    unmatched_gt = [i for i in range(len(gt_plates)) if i not in used_gt]
    unmatched_det = [i for i in range(len(dets)) if i not in used_det]
    return matches, unmatched_gt, unmatched_det


def summarize_errors(values):
    if not values:
        return {"n": 0}
    arr = np.asarray(values, dtype=float)
    out = {"n": int(len(arr))}
    for q in PERCENTILES:
        out[f"p{q:g}"] = float(np.percentile(arr, q))
    out["mean"] = float(arr.mean())
    return out


def evaluate(dataset, detections_path, out_path, label=""):
    gt = load_gt(dataset)
    det = load_detections(detections_path)
    common = [s for s in gt if s in det]
    acc = {
        "frames": 0, "frames_with_gt": 0, "covered_frames": 0,
        "primary_frames": 0, "primary_hits": 0,
        "gt_plates": 0, "matched_plates": 0,
        "detections": 0, "false_detections": 0, "frames_with_fp": 0,
        "corner_errors": [], "det_per_frame": [],
    }
    bins = {"yaw": {}, "distance": {}}
    for key in [f"{lo:g}-{hi:g}" for lo, hi in YAW_BINS]:
        bins["yaw"][key] = {"frames": 0, "primary_frames": 0, "primary_hits": 0,
                            "gt_plates": 0, "matched_plates": 0, "corner_errors": []}
    for key in [f"{lo:g}-{hi:g}" for lo, hi in DISTANCE_BINS]:
        bins["distance"][key] = {"frames": 0, "primary_frames": 0, "primary_hits": 0,
                                 "gt_plates": 0, "matched_plates": 0, "corner_errors": []}
    for stamp in common:
        row = gt[stamp]
        plates = row.get("plates") or []
        dets = det[stamp].get("detections") or []
        acc["frames"] += 1
        acc["det_per_frame"].append(len(dets))
        if not plates:
            continue
        acc["frames_with_gt"] += 1
        matches, unmatched_gt, unmatched_det = match_frame(plates, dets)
        matched_gt = {gi for gi, _, _ in matches}
        if matches:
            acc["covered_frames"] += 1
        primary = min(range(len(plates)), key=lambda i: plates[i]["yaw_deg"])
        acc["primary_frames"] += 1
        if primary in matched_gt:
            acc["primary_hits"] += 1
        acc["gt_plates"] += len(plates)
        acc["matched_plates"] += len(matches)
        acc["detections"] += len(dets)
        acc["false_detections"] += len(unmatched_det)
        if unmatched_det:
            acc["frames_with_fp"] += 1
        for gi, di, _ in matches:
            err = corner_error(plates[gi], dets[di])
            acc["corner_errors"].append(err)
        # 分桶
        pd = float(plates[primary]["distance_m"])
        py = float(plates[primary]["yaw_deg"])
        for bins_ in (bins["yaw"], bins["distance"]):
            for key, entry in bins_.items():
                lo, hi = key.split("-")
                lo, hi = float(lo), float(hi)
                if bins_ is bins["yaw"]:
                    inside = lo <= py < hi
                else:
                    inside = lo <= pd < hi
                if not inside:
                    continue
                entry["frames"] += 1
                entry["primary_frames"] += 1
                if primary in matched_gt:
                    entry["primary_hits"] += 1
                entry["gt_plates"] += len(plates)
                entry["matched_plates"] += len(matches)
                for gi, di, _ in matches:
                    entry["corner_errors"].append(corner_error(plates[gi], dets[di]))
        # 按主板偏角分桶的 corner error 已在上面统一累计（每匹配对都计入所有命中桶）
    def ratio(a, b):
        return float(a) / float(b) if b else 0.0
    result = {
        "label": label,
        "dataset": str(dataset),
        "detections": str(detections_path),
        "frames_total": len(gt),
        "frames_evaluated": acc["frames"],
        "frames_with_gt": acc["frames_with_gt"],
        "frame_coverage": ratio(acc["covered_frames"], acc["frames_with_gt"]),
        "primary_recall": ratio(acc["primary_hits"], acc["primary_frames"]),
        "plate_recall": ratio(acc["matched_plates"], acc["gt_plates"]),
        "corner_error": summarize_errors(acc["corner_errors"]),
        "detections": acc["detections"],
        "false_detections": acc["false_detections"],
        "fp_rate": ratio(acc["false_detections"], acc["detections"]),
        "fp_per_frame": ratio(acc["false_detections"], acc["frames"]),
        "frames_with_fp_rate": ratio(acc["frames_with_fp"], acc["frames"]),
        "det_per_frame": float(np.mean(acc["det_per_frame"])) if acc["det_per_frame"] else 0.0,
        "bins": {"yaw": {}, "distance": {}},
    }
    for kind in ("yaw", "distance"):
        for key, entry in bins[kind].items():
            result["bins"][kind][key] = {
                "frames": entry["frames"],
                "primary_recall": ratio(entry["primary_hits"], entry["primary_frames"]),
                "plate_recall": ratio(entry["matched_plates"], entry["gt_plates"]),
                "corner_error": summarize_errors(entry["corner_errors"]),
            }
    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(result, indent=1))
    print(f"[{label or dataset.name}] frames={result['frames_evaluated']} "
          f"coverage={result['frame_coverage']*100:.2f}% "
          f"primary_recall={result['primary_recall']*100:.2f}% "
          f"plate_recall={result['plate_recall']*100:.2f}% "
          f"corner_p50={result['corner_error'].get('p50', float('nan')):.2f}px "
          f"corner_p90={result['corner_error'].get('p90', float('nan')):.2f}px "
          f"fp_rate={result['fp_rate']*100:.2f}% det/frame={result['det_per_frame']:.2f}")
    print("   yaw bins: " + "  ".join(
        f"{k}:{v['primary_recall']*100:.1f}%/{v['corner_error'].get('p50', 0):.1f}px"
        for k, v in result["bins"]["yaw"].items()))
    print("   dist bins: " + "  ".join(
        f"{k}:{v['primary_recall']*100:.1f}%/{v['corner_error'].get('p50', 0):.1f}px"
        for k, v in result["bins"]["distance"].items()))
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--detections", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--label", default="")
    args = parser.parse_args()
    evaluate(args.dataset, args.detections, args.out, args.label)


if __name__ == "__main__":
    main()
