"""Daedalus 训练场景离线 GT 投影器（det-lab）。

把仿真器按 scripts 记录的运行会话（bench --observe-only --images 产物）投影成
逐帧装甲板真值标签。数据来源全部是**可离线复核的物理量**：

  * 相机内参 / 相机->云台外参 : configs/simulation.yaml（camera_matrix /
    distort_coeffs / R_camera2gimbal / t_camera2gimbal）；
  * 云台姿态                 : aim.jsonl 每帧 imu (x,y,z,w) 四元数；
  * 目标运动                 : simulator/src/training.rs::pose_at 的解析式
    （targets_x / translation_amplitude / translation_period / rotation_speed）；
  * 装甲几何                 : simulation/simulator/assets/vehicle.glb（gt_geometry.py）。

不使用 capture-audit 的 part2c2 元数据（其同步性未验证）。

投影链路（与 lessons/lesson04_runtime.cpp 一致）：
    p_imu = q * (R_cg * p_cam + t_cg)          # IMU 稳定系、相对枪口原点
    p_map = muzzle_map + p_imu,  muzzle_map = O + q * m
    camera_map = O + q * (m + t_cg),  R_map_cam = q * R_cg
其中 (O, m) 为每台机器固定的 6 个标定量：O = 云台旋转中心在 map 系的坐标，
m = 枪口在云台系的偏移。它们由 static 场景（目标静止、位姿完全已知）用
"GT 板心 = O + q(m + p_imu)" 的最小二乘一次性标定，四个会话共用。

时间对齐：ROS 图像 stamp 是系统时钟，仿真时间 t_sim = stamp - c，其中 c 是
"仿真器启动时刻的系统时钟"（未知常数）。rotation/translation 场景对 c 做一维
网格搜索（板心投影像素残差），static 场景与 c 无关，用于标定 (O,m) 并验证。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from gt_geometry import load_vehicle_geometry  # noqa: E402

REPO = HERE.parents[1]

# simulator/src/training.rs 的运动学常量
LANE_SPACING = 2.0
TARGETS_Y = 0.0
PARKED_HEIGHT = 50.0
# simulator/src/ros2/prelude.rs: M_ALIGN_MAT3（Bevy 世界 -> ROS map）
M_ALIGN = np.array([[0.0, 0.0, -1.0],
                    [-1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0]])

SCENES = {
    "static_near": {"kind": 0, "targets_x": -8.0, "class_name": "B3", "number": 3,
                    "color": "blue"},
    "static_far": {"kind": 0, "targets_x": -5.0, "class_name": "B3", "number": 3,
                   "color": "blue"},
    "translation": {"kind": 1, "targets_x": -6.5, "class_name": "B4", "number": 4,
                    "color": "blue", "translation_amplitude": 0.5,
                    "translation_period": math.pi},
    "rotation": {"kind": 2, "targets_x": -6.5, "class_name": "B2", "number": 2,
                 "color": "blue", "rotation_speed": 2.0},
}


# ---------------------------------------------------------------------------
# 基础工具
# ---------------------------------------------------------------------------
def quat_to_matrix(q):
    x, y, z, w = [float(v) for v in q]
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def slerp(q0, q1, t):
    q0 = np.asarray(q0, float); q1 = np.asarray(q1, float)
    d = float(q0 @ q1)
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + t * (q1 - q0)
        return q / np.linalg.norm(q)
    theta = math.acos(max(-1.0, min(1.0, d)))
    s = math.sin(theta)
    return (math.sin((1 - t) * theta) * q0 + math.sin(t * theta) * q1) / s


def percentile(values, q):
    if len(values) == 0:
        return float("nan")
    return float(np.percentile(np.asarray(values, dtype=float), q))


def read_sim_config(path):
    """从 simulation.yaml 读取 K / R_camera2gimbal / t_camera2gimbal（避免依赖 PyYAML）。"""
    text = Path(path).read_text()
    def numbers(key, count):
        m = re.search(rf"^{key}\s*:\s*\[([^\]]*)\]", text, re.M | re.S)
        if not m:
            raise RuntimeError(f"simulation.yaml 缺少 {key}")
        vals = [float(v) for v in re.findall(r"[-+0-9.eE]+", m.group(1))]
        if len(vals) != count:
            raise RuntimeError(f"{key} 期望 {count} 个数，实际 {len(vals)}")
        return np.array(vals, dtype=float)
    K = numbers("camera_matrix", 9).reshape(3, 3)
    R_cg = numbers("R_camera2gimbal", 9).reshape(3, 3)
    t_cg = numbers("t_camera2gimbal", 3)
    return {"K": K, "R_cg": R_cg, "t_cg": t_cg}


def load_aim(path):
    frames = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                frames.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return frames


def image_stamps(dataset):
    images = sorted((dataset / "images").glob("*.jpg")) + sorted((dataset / "images").glob("*.png"))
    out = []
    for p in images:
        try:
            stamp = int(p.stem)
        except ValueError:
            continue
        out.append((stamp, p))
    out.sort(key=lambda x: x[0])
    return out


def build_imu_lookup(frames):
    """按 ros_stamp_ns 精确匹配；缺失的图像 stamp 用相邻 aim 帧按单调时间 slerp。

    aim.jsonl 的 capture_t 是 CLOCK_MONOTONIC 采样时刻，ros_stamp 是系统时钟。
    两者相差常数 E = stamp - (capture_t 秒)；用中位数估计 E 后即可把任意图像
    stamp 映射回单调时间轴，做四元数插值。
    """
    rows = []
    offsets = []
    for a in frames:
        if "ros_stamp_ns" not in a or "imu" not in a:
            continue
        rows.append(a)
        if "capture_t" in a:
            offsets.append(a["ros_stamp_ns"] * 1e-9 - a["capture_t"])
    if not rows:
        raise RuntimeError("aim.jsonl 没有可用帧")
    epoch_offset = float(np.median(offsets)) if offsets else 0.0
    rows.sort(key=lambda a: a["capture_t"])
    mono = np.array([a["capture_t"] for a in rows], dtype=float)
    quats = np.array([a["imu"] for a in rows], dtype=float)

    exact = {}
    for a in frames:
        exact.setdefault(int(a["ros_stamp_ns"]), a)

    def at(stamp_ns):
        a = exact.get(int(stamp_ns))
        if a is not None:
            return a, np.asarray(a["imu"], dtype=float)
        if len(rows) == 0:
            raise RuntimeError("没有 imu 可用")
        t = stamp_ns * 1e-9 - epoch_offset
        idx = int(np.searchsorted(mono, t))
        if idx <= 0:
            return rows[0], quats[0]
        if idx >= len(rows):
            return rows[-1], quats[-1]
        span = mono[idx] - mono[idx - 1]
        frac = 0.0 if span <= 0 else float((t - mono[idx - 1]) / span)
        frac = max(0.0, min(1.0, frac))
        q = slerp(quats[idx - 1], quats[idx], frac)
        return None, q

    return at, epoch_offset


# ---------------------------------------------------------------------------
# 运动模型 / 投影
# ---------------------------------------------------------------------------
def target_pose(kind, targets_x, t, cfg):
    """simulator/src/training.rs::pose_at 的 solo_target + selected 分支。"""
    p = np.array([targets_x, TARGETS_Y, 0.0])
    angle = math.pi / 2.0
    if kind == 1:
        p[2] += cfg["translation_amplitude"] * math.sin(
            2.0 * math.pi * t / cfg["translation_period"])
    if kind == 2:
        angle += cfg["rotation_speed"] * t
    return p, angle


def armor_world_map(kind, targets_x, t, cfg, geometries):
    """返回 4 块装甲板在 map 系的 (center, corners_plate, corners_bar, normal)。"""
    root_bevy, yaw = target_pose(kind, targets_x, t, cfg)
    R_bevy = rot_y(yaw)
    out = []
    for g in geometries:
        # 整板四角（marker 平面）= 检测器角点语义的"板外角"。
        plate_bevy = np.array([root_bevy + R_bevy @ c for c in g.plate_corners_local()])
        center_bevy = root_bevy + R_bevy @ g.center
        normal_bevy = R_bevy @ g.normal
        bar_local = g.bar_endpoints_local(cfg["color"])
        bars_bevy = np.array([root_bevy + R_bevy @ c for c in bar_local])
        out.append({
            "center_map": M_ALIGN @ center_bevy,
            "plate_map": (M_ALIGN @ plate_bevy.T).T,
            "bar_map": (M_ALIGN @ bars_bevy.T).T,
            "normal_map": M_ALIGN @ normal_bevy,
        })
    return out


def camera_pose(q, calib, sim):
    """q: gimbal->map 旋转（四元数 x,y,z,w）。返回 (R_map_cam, C_cam_map)。"""
    R_q = quat_to_matrix(q)
    R_wc = R_q @ sim["R_cg"]
    C = calib["O"] + R_q @ (calib["m"] + sim["t_cg"])
    return R_wc, C


def project(K, R_wc, C, points):
    pc = (points - C) @ R_wc  # 等价于 R_wc^T @ (p-C)
    z = pc[:, 2]
    hom = pc @ K.T
    uv = np.zeros((len(points), 2))
    good = z > 1e-3
    uv[good] = hom[good, :2] / hom[good, 2:3]
    uv[~good] = np.nan
    return uv, z


def load_attempt_windows(dataset):
    """从 bench run.json 的 F7 start/stop 动作恢复"评分窗口"（epoch 秒）。

    bench.py 在每次 attempt 里按 F7 开始/停止计分窗口，run.json 记录每个动作的
    CLOCK_MONOTONIC 时间。窗口外的帧里靶车可能是静止/停放状态，不属于该场景的
    运动模型；标签与评测都必须限定在窗口内。
    """
    run_path = dataset / "run.json"
    if not run_path.exists():
        return None
    try:
        run = json.loads(run_path.read_text())
    except json.JSONDecodeError:
        return None
    started_mono = run.get("started_monotonic")
    started_epoch = run.get("started_at_epoch")
    attempts = run.get("attempts") or []
    if not isinstance(started_mono, (int, float)) or not isinstance(started_epoch, (int, float)):
        return None
    if not attempts:
        return None
    offset = float(started_epoch) - float(started_mono)
    windows = []
    for attempt in attempts:
        start = attempt.get("start")
        end = attempt.get("end")
        if isinstance(start, (int, float)) and isinstance(end, (int, float)) and end > start:
            windows.append((start + offset, end + offset))
    return windows or None


def in_windows(stamp_epoch, windows):
    if not windows:
        return True
    return any(lo <= stamp_epoch <= hi for lo, hi in windows)


def load_gimbal_origin(dataset):
    """从 gt.jsonl 的 /tf 提取 gimbal 原点（map 系）中位数。

    simulator/src/ros2/plugin.rs: TF 树 map -> odom 的平移就是 gimbal.translation()
    经 M_ALIGN 转换后的 map 坐标（每帧常数）；这里只用它做 (O,m) 标定中的 O，
    不用任何 audit-capture 元数据，也不依赖 armor_N 是否同步。
    """
    path = dataset / "gt.jsonl"
    vals = []
    if path.exists():
        with open(path) as f:
            for line in f:
                try:
                    d = json.loads(line)
                except json.JSONDecodeError:
                    continue
                tf = d.get("tf")
                if not tf or "odom" not in tf or len(tf["odom"]) < 3:
                    continue
                v = np.array(tf["odom"][:3], dtype=float)
                if np.all(np.isfinite(v)):
                    vals.append(v)
    if not vals:
        return None
    return np.median(np.asarray(vals), axis=0)


def order_plate_corners(uv):
    """把 4 个投影点变成 TL, BL, BR, TR（图像系顺序；与 nn-lab 的标签约定一致）。

    规则：按 y 排序，上面两个点按 x 分 TL/TR，下面两个点按 x 分 BL/BR。
    斜视/窄板同样适用；若出现镜像（背面板）则退化为按 x+y 排序，不用于标签。
    """
    pts = np.asarray(uv, dtype=float)
    if not np.all(np.isfinite(pts)):
        return None
    idx = np.argsort(pts[:, 1])
    top = idx[:2]
    bottom = idx[2:]
    tl, tr = top[np.argsort(pts[top, 0])]
    bl, br = bottom[np.argsort(pts[bottom, 0])]
    return np.array([pts[tl], pts[bl], pts[br], pts[tr]])


def order_bar_corners(uv):
    """灯条端点的图像顺序 TL, BL, BR, TR（与整板同一规则）。"""
    return order_plate_corners(uv)


# ---------------------------------------------------------------------------
# (O, m) 标定：static 场景
# ---------------------------------------------------------------------------
def calibrate_from_static(dataset, scene, sim, geometries, verbose=True):
    """static 场景标定枪口偏移 m。

    O（云台原点在 map 系的坐标）直接取 gt.jsonl /tf 的 odom 平移（由 simulator
    ROS2 插件发布、每帧常数；这不是 audit-capture 元数据）；static 场景目标静止，
    GT 板心完全已知，于是
        p_map_plate = O + R_q m + p_imu
    对 m 是线性最小二乘（3 个未知量），鲁棒迭代剔除 PnP outlier。
    """
    cfg = dict(SCENES[scene])
    frames = load_aim(dataset / "aim.jsonl")
    rows = [a for a in frames if "position" in a and "imu" in a]
    if not rows:
        raise RuntimeError(f"{scene}: 没有带 position 的 aim 帧")
    O = load_gimbal_origin(dataset)
    if O is None:
        O = M_ALIGN @ np.array([-11.0, 0.01, 0.0])
        if verbose:
            print(f"  [{scene}] gt.jsonl 缺 odom，O 退化为观察位 {np.round(O, 4)}")
    gt_centers = np.array([g["center_map"] for g in
                           armor_world_map(cfg["kind"], cfg["targets_x"], 0.0, cfg, geometries)])
    m = np.array([0.0107, 0.0018, 0.1103])
    inlier = np.ones(len(rows), dtype=bool)
    residuals = np.full(len(rows), np.nan)
    for iteration in range(12):
        A, b = [], []
        for a, use in zip(rows, inlier):
            if not use:
                continue
            R_q = quat_to_matrix(a["imu"])
            p_imu = np.array(a["position"], dtype=float)
            pred = O + p_imu[None, :] + (R_q @ m)[None, :]
            d = np.linalg.norm(gt_centers - pred, axis=1)
            k = int(np.argmin(d))
            if d[k] > 0.35:
                continue
            A.append(R_q)
            b.append(gt_centers[k] - p_imu - O)
        if len(A) < 30:
            raise RuntimeError(f"{scene}: 标定内点太少 ({len(A)})")
        A = np.vstack(A); b = np.concatenate(b)
        m, *_ = np.linalg.lstsq(A, b, rcond=None)
        for i, a in enumerate(rows):
            R_q = quat_to_matrix(a["imu"])
            p_imu = np.array(a["position"], dtype=float)
            pred = O + p_imu[None, :] + (R_q @ m)[None, :]
            residuals[i] = np.linalg.norm(gt_centers - pred, axis=1).min()
        finite = np.isfinite(residuals)
        floor = percentile(residuals[finite], 50)
        inlier = finite & (residuals < floor + 3.0 * max(0.01, floor * 1.4826))
        if verbose:
            print(f"  [{scene}] iter {iteration:2d} 内点 {int(inlier.sum())}/{len(rows)} "
                  f"残差 p50={percentile(residuals[finite], 50)*100:.2f}cm "
                  f"p90={percentile(residuals[finite], 90)*100:.2f}cm "
                  f"O={np.round(O, 4)} m={np.round(m, 4)}")
    calib = {"O": O.tolist(), "m": m.tolist(), "scene": scene,
             "residual_p50_m": percentile(residuals[inlier], 50),
             "residual_p90_m": percentile(residuals[inlier], 90),
             "inliers": int(inlier.sum()), "frames": len(rows)}
    return calib


def refine_m_from_gt(dataset, scene, sim, geometries, O, m, c, verbose=True):
    """已知 c 后，用 3D 板心残差再精修 m（rotation/translation 场景自校验用）。"""
    cfg = dict(SCENES[scene])
    frames = load_aim(dataset / "aim.jsonl")
    rows = [a for a in frames if "position" in a and "imu" in a and "ros_stamp_ns" in a]
    inlier = np.ones(len(rows), dtype=bool)
    residuals = np.full(len(rows), np.nan)
    for iteration in range(6):
        A, b = [], []
        for a, use in zip(rows, inlier):
            if not use:
                continue
            R_q = quat_to_matrix(a["imu"])
            p_imu = np.array(a["position"], dtype=float)
            t_sim = a["ros_stamp_ns"] * 1e-9 - c
            gt = np.array([g["center_map"] for g in
                           armor_world_map(cfg["kind"], cfg["targets_x"], t_sim, cfg, geometries)])
            pred = O + p_imu[None, :] + (R_q @ m)[None, :]
            d = np.linalg.norm(gt - pred, axis=1)
            k = int(np.argmin(d))
            if d[k] > 0.4:
                continue
            A.append(R_q)
            b.append(gt[k] - p_imu - O)
        if len(A) < 20:
            break
        A = np.vstack(A); b = np.concatenate(b)
        m, *_ = np.linalg.lstsq(A, b, rcond=None)
        for i, a in enumerate(rows):
            R_q = quat_to_matrix(a["imu"])
            p_imu = np.array(a["position"], dtype=float)
            t_sim = a["ros_stamp_ns"] * 1e-9 - c
            gt = np.array([g["center_map"] for g in
                           armor_world_map(cfg["kind"], cfg["targets_x"], t_sim, cfg, geometries)])
            pred = O + p_imu[None, :] + (R_q @ m)[None, :]
            residuals[i] = np.linalg.norm(gt - pred, axis=1).min()
        finite = np.isfinite(residuals)
        floor = percentile(residuals[finite], 50)
        inlier = finite & (residuals < floor + 3.0 * max(0.01, floor * 1.4826))
        if verbose:
            print(f"  [{scene}] m 精修 iter {iteration}: 内点 {int(inlier.sum())}/{len(rows)} "
                  f"3D 残差 p50={percentile(residuals[finite], 50)*100:.2f}cm "
                  f"p90={percentile(residuals[finite], 90)*100:.2f}cm m={np.round(m, 4)}")
    return m, percentile(residuals[inlier], 50), percentile(residuals[inlier], 90)


def validate_calibration_on_static(dataset, scene, sim, geometries, calib, verbose=True):
    """static 场景：GT 板心投影 vs aim 检测框中心（像素残差）。"""
    cfg = dict(SCENES[scene])
    frames = load_aim(dataset / "aim.jsonl")
    rows = [a for a in frames if "corners" in a and "imu" in a]
    targets_x = cfg["targets_x"]
    gt = armor_world_map(cfg["kind"], targets_x, 0.0, cfg, geometries)
    residual = []
    for a in rows:
        R_wc, C = camera_pose(a["imu"], calib, sim)
        det_center = np.mean(np.asarray(a["corners"], dtype=float), axis=0)
        best = 1e9
        for g in gt:
            uv, _ = project(sim["K"], R_wc, C, g["center_map"][None, :])
            if np.all(np.isfinite(uv)):
                best = min(best, float(np.linalg.norm(uv[0] - det_center)))
        if best < 1e8:
            residual.append(best)
    out = {"scene": scene, "frames": len(residual),
           "px_p50": percentile(residual, 50), "px_p90": percentile(residual, 90),
           "frac_lt10px": float(np.mean(np.asarray(residual) < 10.0)) if residual else 0.0}
    if verbose:
        print(f"  [{scene}] GT 板心投影 vs 检测框中心: n={out['frames']} "
              f"p50={out['px_p50']:.2f}px p90={out['px_p90']:.2f}px "
              f"<10px={out['frac_lt10px']*100:.1f}%")
    return out, rows


# ---------------------------------------------------------------------------
# 时间偏移 c 的网格搜索（rotation / translation）
# ---------------------------------------------------------------------------
def fit_time_offset(dataset, scene, sim, geometries, calib, run_start_epoch,
                    coarse_step=0.001, fine_step=0.0002, verbose=True):
    """网格搜索仿真时间偏移 c（sim_time = ros_stamp_epoch - c）。

    残差 = 每帧 aim 检测四角 vs 按 c 预测的**灯条端点**四角（像素），取最近板。
    投影链路与 GT 标签完全一致（r = p_map - C，pc = R_wc^T r）。
    优化窗口取物理可行域 [run_start-0.2s, 首帧 stamp-0.05s]（仿真器启动必然
    早于首帧、晚于 bench 进程启动）；objective 用中位数，对少量伪检测鲁棒。
    rotation 4 重对称 => c 平移 π/(2ω) 得到近似相同位形，等价候选会一并打印。
    """
    cfg = dict(SCENES[scene])
    frames = load_aim(dataset / "aim.jsonl")
    rows = [a for a in frames if "corners" in a and "imu" in a and "ros_stamp_ns" in a]
    if len(rows) < 50:
        raise RuntimeError(f"{scene}: 可用于时间对齐的帧太少 ({len(rows)})")
    rows = rows[:: max(1, len(rows) // 300)]
    N = len(rows)
    stamps = np.array([a["ros_stamp_ns"] * 1e-9 for a in rows])
    K = sim["K"]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    bar_loc = np.array([g.bar_endpoints_local(cfg["color"]) for g in geometries])
    B = bar_loc.reshape(16, 3)
    roots = np.array([cfg["targets_x"], TARGETS_Y, 0.0])
    R_wc = np.zeros((N, 3, 3)); C = np.zeros((N, 3))
    DET = np.zeros((N, 4, 2))
    for i, a in enumerate(rows):
        R_wc[i], C[i] = camera_pose(a["imu"], calib, sim)
        DET[i] = np.asarray(a["corners"], dtype=float)  # TL,TR,BR,BL

    def mean_corner_residual(c):
        """返回 (median, mean) 的每帧最近板四角平均误差（px）。"""
        if cfg["kind"] == 2:
            theta = math.pi / 2.0 + cfg["rotation_speed"] * (stamps - c)
            roots_n = np.tile(roots, (N, 1))
        elif cfg["kind"] == 1:
            theta = np.full(N, math.pi / 2.0)
            z = cfg["translation_amplitude"] * np.sin(
                2.0 * math.pi * (stamps - c) / cfg["translation_period"])
            roots_n = np.column_stack([np.full(N, cfg["targets_x"]), np.zeros(N), z])
        else:
            theta = np.full(N, math.pi / 2.0)
            roots_n = np.tile(roots, (N, 1))
        cc, ss = np.cos(theta), np.sin(theta)
        bx = cc[:, None] * B[None, :, 0] + ss[:, None] * B[None, :, 2]
        by = np.broadcast_to(B[None, :, 1], (N, 16))
        bz = -ss[:, None] * B[None, :, 0] + cc[:, None] * B[None, :, 2]
        pts = np.stack([bx, by, bz], axis=-1) + roots_n[:, None, :]
        world = pts @ M_ALIGN.T
        pc = np.einsum("nkj,nji->nki", world - C[:, None, :], R_wc)
        z = pc[..., 2]
        zz = np.where(z > 0.5, z, 1.0)
        uv = np.stack([pc[..., 0] / zz * fx + cx,
                       pc[..., 1] / zz * fy + cy], axis=-1).reshape(N, 4, 4, 2)
        d = np.linalg.norm(uv - DET[:, None, :, :], axis=-1).mean(axis=2)
        bad = z.reshape(N, 4, 4).min(axis=2) < 0.5
        d = np.where(bad, 1e9, d).min(axis=1)
        valid = d < 40.0  # 只统计未被伪检测污染的帧
        if valid.sum() < 20:
            return 1e9, 1e9, 0
        return float(np.median(d[valid])), float(np.mean(d[valid])), int(valid.sum())

    first_stamp = stamps[0]
    lo = run_start_epoch - 0.2
    hi = first_stamp - 0.05
    if hi <= lo:
        hi = lo + 1.0
    best = None
    for c in np.arange(lo, hi, coarse_step):
        med, mean, n = mean_corner_residual(float(c))
        if best is None or med < best[0]:
            best = (med, mean, float(c), n)
    # 细化
    c0 = best[2]
    for c in np.arange(c0 - coarse_step * 3, c0 + coarse_step * 3, fine_step):
        med, mean, n = mean_corner_residual(float(c))
        if med < best[0]:
            best = (med, mean, float(c), n)
    best_c, best_med, best_mean, best_n = best[2], best[0], best[1], best[3]
    if verbose:
        print(f"  [{scene}] c 搜索: c={best_c:.4f} (run+{best_c - run_start_epoch:.3f}s, "
              f"首帧 t_sim={first_stamp - best_c:.3f}s) 中位四角残差={best_med:.2f}px "
              f"均值={best_mean:.2f}px n={best_n}")
        if cfg["kind"] == 2:
            period = (math.pi / 2.0) / cfg["rotation_speed"]
            print(f"  [rotation] 4 重对称等价 c (period={period:.4f}s): " +
                  ", ".join(f"run+{cc - run_start_epoch:.3f}:{mean_corner_residual(cc)[0]:.2f}px"
                            for k in range(-4, 5)
                            for cc in [best_c + k * period] if lo <= cc <= hi))
        if cfg["kind"] == 1:
            period = cfg["translation_period"]
            print(f"  [translation] 平移周期 {period:.3f}s：窗口内 c 唯一（窗口宽度 "
                  f"{hi - lo:.2f}s < 周期）")
    return best_c, {"median_px": best_med, "mean_px": best_mean, "frames": best_n}


# ---------------------------------------------------------------------------
# 标签生成
# ---------------------------------------------------------------------------
def build_labels(dataset, scene, sim, geometries, calib, c, out_path, vis_dir,
                 vis_count=8, verbose=True):
    cfg = dict(SCENES[scene])
    aim_frames = load_aim(dataset / "aim.jsonl")
    at, _ = build_imu_lookup(aim_frames)
    aim_by_stamp = {int(a["ros_stamp_ns"]): a for a in aim_frames if "ros_stamp_ns" in a}
    all_images = image_stamps(dataset)
    windows = load_attempt_windows(dataset)
    images = [(s, p) for s, p in all_images if in_windows(s * 1e-9, windows)]
    if verbose:
        print(f"  [{scene}] 图像 {len(all_images)} 帧，评分窗口内 {len(images)} 帧，c={c:.4f}")

    labels = []
    vis_pool = []
    for stamp, image_path in images:
        a, q = at(stamp)
        R_wc, C = camera_pose(q, calib, sim)
        t_sim = stamp * 1e-9 - c
        gt = armor_world_map(cfg["kind"], cfg["targets_x"], t_sim, cfg, geometries)
        plates_out = []
        for g in gt:
            to_cam = C - g["center_map"]
            distance = float(np.linalg.norm(to_cam))
            if distance < 0.3:
                continue
            cos_facing = float(g["normal_map"] @ to_cam / distance)
            yaw_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos_facing))))
            plate_uv, plate_z = project(sim["K"], R_wc, C, g["plate_map"])
            if not np.all(np.isfinite(plate_uv)) or np.any(plate_z < 0.2):
                continue
            # 可见性：法线朝向相机（<100°）且板中心在画面内。
            center_uv, center_z = project(sim["K"], R_wc, C, g["center_map"][None, :])
            if not np.all(np.isfinite(center_uv)) or center_z[0] < 0.2:
                continue
            h, w = 1080, 1440
            if not (0 <= center_uv[0, 0] < w and 0 <= center_uv[0, 1] < h):
                continue
            if cos_facing <= 0.10 or yaw_deg >= 96.0:
                continue
            plate_ordered = order_plate_corners(plate_uv)
            if plate_ordered is None:
                continue
            bar_uv, bar_z = project(sim["K"], R_wc, C, g["bar_map"])
            bar_ordered = order_bar_corners(bar_uv) if np.all(np.isfinite(bar_uv)) else None
            plate = {
                "corners_px": [[round(float(u), 3), round(float(v), 3)]
                               for u, v in plate_ordered],
                "class_id": 0,  # 由 color+number 决定，见下
                "class_name": cfg["class_name"],
                "color": cfg["color"],
                "large": False,
                "distance_m": round(distance, 4),
                "yaw_deg": round(yaw_deg, 2),
                "kind": scene.split("_")[0],
                "visible": bool(cos_facing > 0.25),
            }
            if bar_ordered is not None:
                plate["bar_corners_px"] = [[round(float(u), 3), round(float(v), 3)]
                                           for u, v in bar_ordered]
            # 类别下标（nn-lab 顺序 B1..B5,BO,BS,R1..R5,RO,RS）
            prefix = "B" if cfg["color"] == "blue" else "R"
            number = cfg["number"]
            plate["class_id"] = (number - 1) if prefix == "B" else (7 + number - 1)
            plates_out.append(plate)
        row = {
            "stamp_ns": int(stamp),
            "img": image_path.name,
            "plates": plates_out,
            "num_plates": len(plates_out),
        }
        if a is not None:
            row["aim_t"] = a.get("t")
            row["aim_observed"] = a.get("observed")
        labels.append(row)
        vis_pool.append((row, image_path))

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w") as f:
        for row in labels:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")
    if verbose:
        total_plates = sum(r["num_plates"] for r in labels)
        print(f"  [{scene}] 写出 {out_path} : {len(labels)} 帧 / {total_plates} 板次")
    if vis_dir is not None:
        make_visualizations(vis_pool, labels, vis_dir, vis_count, cfg,
                            aim_by_stamp=aim_by_stamp)
    return labels


def make_visualizations(vis_pool, labels, vis_dir, count, cfg, aim_by_stamp=None):
    """把 GT 四角点画到 JPEG 上，供人工目检对齐。

    绿 = GT 整板四角(TL,BL,BR,TR)；红 = GT 灯条端点；蓝 = aim.jsonl 里的检测四角。
    同时输出 2 倍放大的局部裁剪，便于检查亚像素级对齐。
    """
    try:
        import cv2
    except ImportError:
        print("  [vis] 缺少 cv2，跳过可视化")
        return
    vis_dir.mkdir(parents=True, exist_ok=True)
    rng = random.Random(20261130)
    n = min(count, len(vis_pool))
    picked = rng.sample(range(len(vis_pool)), n) if len(vis_pool) > n else range(len(vis_pool))
    for i in picked:
        row, path = vis_pool[i]
        img = cv2.imread(str(path))
        if img is None:
            continue
        det = None
        if aim_by_stamp is not None:
            a = aim_by_stamp.get(int(row["stamp_ns"]))
            if a is not None and "corners" in a:
                det = np.asarray(a["corners"], dtype=np.float32)
        rects = []
        for plate in row["plates"]:
            pts = np.array(plate["corners_px"], dtype=np.float32)
            cv2.polylines(img, [np.round(pts).astype(int)], True, (0, 255, 0), 2)
            if "bar_corners_px" in plate:
                b = np.array(plate["bar_corners_px"], dtype=np.float32)
                cv2.polylines(img, [np.round(b).astype(int)], True, (0, 0, 255), 1)
            cv2.putText(img, f"{plate['class_name']} {plate['yaw_deg']:.0f}deg "
                             f"{plate['distance_m']:.2f}m",
                        tuple(np.round(pts[0]).astype(int)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
            x0, y0 = pts.min(axis=0); x1, y1 = pts.max(axis=0)
            rects.append((x0, y0, x1, y1))
        if det is not None:
            cv2.polylines(img, [np.round(det).astype(int)], True, (255, 120, 0), 1)
        out = vis_dir / (path.stem + "_gt.jpg")
        cv2.imwrite(str(out), img, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
        # 2x 放大裁剪（以 GT 框为中心，至少 480x360）
        if rects:
            x0 = min(r[0] for r in rects); y0 = min(r[1] for r in rects)
            x1 = max(r[2] for r in rects); y1 = max(r[3] for r in rects)
            cx, cy = (x0 + x1) * 0.5, (y0 + y1) * 0.5
            hw = max(240.0, (x1 - x0) * 1.8)
            hh = max(180.0, (y1 - y0) * 2.6)
            x0 = int(max(0, cx - hw)); x1 = int(min(img.shape[1], cx + hw))
            y0 = int(max(0, cy - hh)); y1 = int(min(img.shape[0], cy + hh))
            crop = img[y0:y1, x0:x1]
            if crop.size > 0:
                crop = cv2.resize(crop, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_NEAREST)
                cv2.imwrite(str(vis_dir / (path.stem + "_gt_zoom.jpg")), crop,
                            [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    print(f"  [vis] {n} 张 GT 叠加图 (+zoom) -> {vis_dir}")


def cross_check_against_aim(dataset, scene, sim, geometries, calib, c, verbose=True):
    """GT 与 aim.jsonl 检测角点交叉核对（评分窗口内，<10px 占比）。

    同时区分：检测框与最近 GT 框 <=15px 的"可信匹配"帧占比，以及 >25px 的
    "找不到对应 GT 板"帧——后者是检测端伪配对/错误关联（正是改进目标），不是
    GT 误差。
    """
    cfg = dict(SCENES[scene])
    frames = load_aim(dataset / "aim.jsonl")
    by_stamp = {int(a["ros_stamp_ns"]): a for a in frames if "ros_stamp_ns" in a}
    windows = load_attempt_windows(dataset)
    images = [(s, p) for s, p in image_stamps(dataset) if in_windows(s * 1e-9, windows)]
    per_frame = []
    for stamp, _ in images:
        a = by_stamp.get(int(stamp))
        if a is None or "corners" not in a or "imu" not in a:
            continue
        R_wc, C = camera_pose(a["imu"], calib, sim)
        det = np.asarray(a["corners"], dtype=float)  # aim 顺序: TL,TR,BR,BL
        det = det[[0, 3, 2, 1]]                     # -> TL,BL,BR,TR
        det_center = det.mean(axis=0)
        t_sim = stamp * 1e-9 - c
        gt = armor_world_map(cfg["kind"], cfg["targets_x"], t_sim, cfg, geometries)
        best = None
        for g in gt:
            plate_uv, z = project(sim["K"], R_wc, C, g["plate_map"])
            if not np.all(np.isfinite(plate_uv)) or np.any(z < 0.2):
                continue
            uv = order_plate_corners(plate_uv)
            if uv is None:
                continue
            d = float(np.mean(np.linalg.norm(uv - det, axis=1)))
            if best is None or d < best[0]:
                best = (d, float(np.linalg.norm(uv.mean(axis=0) - det_center)))
        if best is not None:
            per_frame.append(best[0])
    arr = np.asarray(per_frame, dtype=float) if per_frame else np.array([])
    trusted = arr[arr <= 15.0] if len(arr) else arr
    out = {"scene": scene, "frames": len(per_frame),
           "mean_corner_p50_px": percentile(trusted, 50) if len(trusted) else float("nan"),
           "mean_corner_p90_px": percentile(trusted, 90) if len(trusted) else float("nan"),
           "frac_lt10px": float(np.mean(arr < 10.0)) if len(arr) else 0.0,
           "frac_lt15px": float(np.mean(arr < 15.0)) if len(arr) else 0.0,
           "frac_no_gt_match_gt25px": float(np.mean(arr > 25.0)) if len(arr) else 0.0,
           "attempt_windows": len(windows or [])}
    if verbose:
        print(f"  [{scene}] GT 四角 vs aim 检测四角(评分窗口内): n={out['frames']} "
              f"可信匹配(p50={out['mean_corner_p50_px']:.2f}px p90={out['mean_corner_p90_px']:.2f}px) "
              f"<10px={out['frac_lt10px']*100:.1f}% <15px={out['frac_lt15px']*100:.1f}% "
              f"无对应GT(>25px)={out['frac_no_gt_match_gt25px']*100:.1f}%")
    return out


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Daedalus 训练场景离线 GT 投影")
    parser.add_argument("--dataset", type=Path, required=True,
                        help="会话目录（含 images/ aim.jsonl config.toml provenance.json）")
    parser.add_argument("--scene", choices=list(SCENES), required=True)
    parser.add_argument("--sim-yaml", type=Path, default=REPO / "configs/simulation.yaml")
    parser.add_argument("--calib", type=Path, default=Path("/tmp/rm-gtds/calibration.json"),
                        help="static 场景标定出的 (O,m)；不存在则先跑 static_near/static_far")
    parser.add_argument("--out", type=Path, default=None,
                        help="默认 /tmp/rm-gtds/<scene>/labels_gt.jsonl")
    parser.add_argument("--vis", type=int, default=8, help="可视化抽样帧数")
    parser.add_argument("--color", default="blue", choices=["blue", "red"])
    parser.add_argument("--targets-x", type=float, default=None)
    parser.add_argument("--translation-amplitude", type=float, default=None)
    parser.add_argument("--translation-period", type=float, default=None)
    parser.add_argument("--rotation-speed", type=float, default=None)
    parser.add_argument("--time-offset", type=float, default=None,
                        help="直接指定 c（仿真启动时刻的系统时钟秒）；默认网格搜索")
    parser.add_argument("--no-vis", action="store_true")
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    sim = read_sim_config(args.sim_yaml)
    geometries = load_vehicle_geometry(verbose=args.verbose)
    report_extra = {}
    cfg = dict(SCENES[args.scene])
    cfg["color"] = args.color
    if args.targets_x is not None:
        cfg["targets_x"] = args.targets_x
    if args.translation_amplitude is not None:
        cfg["translation_amplitude"] = args.translation_amplitude
    if args.translation_period is not None:
        cfg["translation_period"] = args.translation_period
    if args.rotation_speed is not None:
        cfg["rotation_speed"] = args.rotation_speed
    SCENES[args.scene].update(cfg)

    dataset = args.dataset
    out_path = args.out or (dataset / "labels_gt.jsonl")
    vis_dir = None if args.no_vis else (dataset / "vis")

    # ---- 读取/标定 (O, m) ----
    calib = None
    if args.calib.exists():
        calib = json.loads(args.calib.read_text())
        calib["O"] = np.array(calib["O"], dtype=float)
        calib["m"] = np.array(calib["m"], dtype=float)
        print(f"载入标定 {args.calib}: O={np.round(calib['O'],4)} m={np.round(calib['m'],4)}")
    if calib is None:
        if cfg["kind"] != 0:
            raise SystemExit(f"缺少 {args.calib}；请先运行 --scene static_near 生成标定")
        print("未找到标定文件：用 static 场景标定 (O, m)")
        calib = calibrate_from_static(dataset, args.scene, sim, geometries,
                                      verbose=args.verbose or True)
        args.calib.parent.mkdir(parents=True, exist_ok=True)
        args.calib.write_text(json.dumps({k: (v.tolist() if isinstance(v, np.ndarray) else v)
                                          for k, v in {**calib, "O": calib["O"],
                                                       "m": calib["m"]}.items()}, indent=1))
        print(f"标定写入 {args.calib}")
        calib["O"] = np.asarray(calib["O"], dtype=float)
        calib["m"] = np.asarray(calib["m"], dtype=float)
        validate_calibration_on_static(dataset, args.scene, sim, geometries, calib)
        print("继续生成标签……")

    # ---- 时间偏移 c ----
    provenance = json.loads((dataset / "provenance.json").read_text())
    run_start_epoch = float(provenance.get("started_at_epoch", 0.0))
    if args.time_offset is not None:
        c = args.time_offset
        print(f"使用指定 c={c:.4f}")
    elif cfg["kind"] == 0:
        c = run_start_epoch  # static 与 c 无关，仅记录
        print(f"static 场景：c 不影响 GT（记录 c={c:.4f}）")
    else:
        c, fit_stats = fit_time_offset(dataset, args.scene, sim, geometries, calib,
                                       run_start_epoch, verbose=True)
        report_extra["time_fit"] = fit_stats

    # ---- 标签 + 自检 ----
    labels = build_labels(dataset, args.scene, sim, geometries, calib, c,
                          out_path, vis_dir, vis_count=args.vis,
                          verbose=True)
    cc = cross_check_against_aim(dataset, args.scene, sim, geometries, calib, c)
    report = {"scene": args.scene, "dataset": str(dataset), "c": c, **report_extra,
              "calib": {"O": np.asarray(calib["O"]).tolist(),
                        "m": np.asarray(calib["m"]).tolist()},
              "frames": len(labels),
              "plates": int(sum(r["num_plates"] for r in labels)),
              "cross_check": cc}
    (dataset / "labels_gt_meta.json").write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
