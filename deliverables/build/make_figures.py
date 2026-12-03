
# -*- coding: utf-8 -*-
"""Generate diagrams for the auto-aim dossier (part 1: conceptual diagrams)."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle, Polygon, Rectangle, Arc
from matplotlib.lines import Line2D
import numpy as np

OUT = "/home/minsu/RM/hnurmvision_edu/deliverables/figures"
os.makedirs(OUT, exist_ok=True)

import matplotlib.font_manager as fm
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["font.size"] = 11

NAVY = "#0F2B4C"; BLUE = "#1F4E79"; MID = "#2E75B6"; CYAN = "#159FB8"
ORANGE = "#D97706"; GREEN = "#2E7D5B"; RED = "#B03A2E"; GRAY = "#5B6B7F"
BG1 = "#EAF3FB"; BG2 = "#FFF4E5"; BG3 = "#EAF7EF"; BG4 = "#F3F4F6"; BG5 = "#FDECEC"

def box(ax, x, y, w, h, text, fc=BG1, ec=BLUE, fs=10, bold=False, tc="#12263A", lw=1.2, rounding=1.5, va="center"):
    p = FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0.25,rounding_size={rounding}",
                       linewidth=lw, edgecolor=ec, facecolor=fc, zorder=2)
    ax.add_patch(p)
    ax.text(x + w/2, y + h/2, text, ha="center", va=va, fontsize=fs,
            fontweight=("bold" if bold else "normal"), color=tc, zorder=3, linespacing=1.35)
    return p

def arrow(ax, x1, y1, x2, y2, color=GRAY, lw=1.6, style="-|>", rad=0.0, ls="-"):
    a = FancyArrowPatch((x1, y1), (x2, y2), arrowstyle=style, mutation_scale=16,
                        linewidth=lw, color=color, connectionstyle=f"arc3,rad={rad}", zorder=4, linestyle=ls)
    ax.add_patch(a)

def label(ax, x, y, text, fs=9, color=GRAY, ha="center", va="center", style="normal", bold=False):
    ax.text(x, y, text, fontsize=fs, color=color, ha=ha, va=va, style=style,
            fontweight=("bold" if bold else "normal"), zorder=5)

# ============ Fig 02-1 architecture ============
fig, ax = plt.subplots(figsize=(13.2, 8.4))
ax.set_xlim(0, 100); ax.set_ylim(0, 100); ax.axis("off")

# top external world
box(ax, 30, 91, 40, 7, "外部世界：仿真器 / 实车相机、IMU、弹速", fc="#E8EEF7", ec=NAVY, fs=11, bold=True)
arrow(ax, 50, 91, 50, 86, color=NAVY, lw=2)
box(ax, 12, 77, 76, 8, "IO 层  Open · Read · Write · Close\n时间戳映射 / 姿态队列 + slerp 插值 / 单位换算 / 最终安全门控",
    fc="#EAF1FA", ec=BLUE, fs=10.5, bold=False)
# side labels
label(ax, 4, 81, "契约\nSensorData", fs=9, color=BLUE, bold=True)
label(ax, 96, 81, "契约\nCommand", fs=9, color=BLUE, bold=True)

arrow(ax, 50, 77, 50, 72.5, color=NAVY, lw=2)
box(ax, 10, 58, 36, 13.5, "感知层 · 检测前端\n模型 A：OpenCV 几何\n（灯条 → 配对 → 网格精修）", fc=BG2, ec=ORANGE, fs=10, bold=True)
box(ax, 54, 58, 36, 13.5, "感知层 · 检测前端\n模型 B：Hybrid\n几何 + YOLO26n-pose（异步兜底）", fc=BG3, ec=GREEN, fs=10, bold=True)
arrow(ax, 42.5, 58, 42.5, 54, color=NAVY, lw=1.8)
arrow(ax, 61.5, 58, 61.5, 54, color=NAVY, lw=1.8)
label(ax, 50, 55.2, "统一 Armor：四角点 + 大/小 + 编号/置信度", fs=9.5, color=NAVY, bold=True)

box(ax, 6, 26, 88, 27, "", fc="#F7FAFE", ec=BLUE, lw=1.2)
label(ax, 10, 49.5, "共享状态估计与控制后端（A/B 完全相同）", fs=11, color=BLUE, ha="left", bold=True)
stages = [
    ("选板 / 关联\n两遍：预测锚点\n失败重捕", 8),
    ("IPPE PnP\n双解 + 重投影\n法线先验 + 时序", 23),
    ("网格精修\nLM 10 次\n灯条网格残差", 38),
    ("各向异性 KF\nR = 横向20mm\n深度350mm", 53),
    ("运动模型库\nCV / CA / 正弦\n在线验证选型", 68),
    ("旋转整车模型\n转轴/半径/ω/相位\n最正对选板", 83),
]
for i, (txt, x) in enumerate(stages):
    w = 13.2
    box(ax, x, 33, w, 12, txt, fc="#FFFFFF", ec=MID, fs=8.6)
    if i < 5:
        arrow(ax, x + w, 39, x + 14.8, 39, color=MID, lw=1.2)
# arrows from Armor to first stage
arrow(ax, 50, 54, 14, 45.3, color=NAVY, lw=1.6, rad=0.0)

arrow(ax, 50, 26, 50, 21, color=NAVY, lw=2)
box(ax, 18, 10, 64, 10.5, "决策与控制层：提前量（image_age + lead + flight）→ 弹道（重力/25°零位）→ 火控门控 → Command",
    fc=BG3, ec=GREEN, fs=9.8, bold=False)
arrow(ax, 50, 10, 50, 5.2, color=NAVY, lw=2)
box(ax, 26, 0.5, 48, 4.3, "仿真器：云台限速 2.5 rad/s → 射频 10 Hz → 命中判定 → 新的姿态反馈", fc="#E8EEF7", ec=NAVY, fs=8.8)
# feedback loop
arrow(ax, 74, 2.6, 95, 2.6, color=GRAY, lw=1.2, style="-")
arrow(ax, 95, 2.6, 95, 81, color=GRAY, lw=1.2, style="-")
arrow(ax, 95, 81, 88.5, 81, color=GRAY, lw=1.2)
label(ax, 96.8, 48, "闭环反馈\n姿态 / 弹速", fs=8, color=GRAY, style="italic")
# side: evidence
label(ax, 2, 64, "旁路：检测日志\naim.jsonl\n证据链", fs=8.5, color=GRAY, ha="left")
label(ax, 98, 64, "配置：\nsimulation.yaml\ntracking.yaml\n模型权重", fs=8.5, color=GRAY, ha="right")
# title
ax.text(50, 99.5, "自瞄系统总架构：双检测前端 + 统一估计控制后端", ha="center", va="top", fontsize=15, fontweight="bold", color=NAVY)
plt.tight_layout()
plt.savefig(os.path.join(OUT, "fig02_architecture.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()

# ============ Fig 03-1 coordinate frames ============
fig, ax = plt.subplots(figsize=(13.0, 4.6))
ax.set_xlim(0, 100); ax.set_ylim(0, 100); ax.axis("off")
boxes = [
    (3, "像素坐标\n(u, v)", "图像平面\n角点/灯条", BG4, GRAY),
    (23, "相机光学系\nx右 / y下 / z前", "PnP 解算\n(rvec, tvec)", BG1, BLUE),
    (44, "云台 / IMU 稳定系\nx前 / y左 / z上", "枪口原点\n目标位置/速度", BG2, ORANGE),
    (65, "世界系（视觉）\nx/y 不随云台转", "上电初始化\n世界中的目标", BG3, GREEN),
    (85, "控制量\n绝对 yaw / pitch", "Command\n经 IO 发仿真器", "#E8EEF7", NAVY),
]
for x, title, sub, fc, ec in boxes:
    box(ax, x, 35, 14, 24, "", fc=fc, ec=ec, lw=1.4)
    ax.text(x + 7, 52, title, ha="center", va="center", fontsize=9.6, fontweight="bold", color=ec, linespacing=1.3)
    ax.text(x + 7, 41.5, sub, ha="center", va="center", fontsize=8.2, color=GRAY, linespacing=1.25)
# arrows labels
pairs = [
    (17, 35, 42, "K 内参 + 畸变\nπ(K,R,t,P)", "投影 / 反投影"),
    (30, 33, 44, "IPPE PnP\n(R,t)", "4 点 2D-3D"),
    (58, 59, 42, "R_cam→gimbal\n+ t_cam→gimbal", "外参（枪口原点）"),
    (79, 59, 22, "q_imu(t_obs)\n四元数旋转", "时间对齐"),
    (94, 59, 14, "atan2 + 弹道\npitch=25°−θ", "决策"),
]
for x1, y1, rad, top, bottom in [
    (17, 47, 0.0, "K 内参 + 畸变", "投影"),
    (37, 47, 0.0, "IPPE PnP (R,t)", "4 点 2D-3D"),
    (58, 47, 0.0, "R_cam→gimbal + t", "外参（枪口）"),
    (79, 47, 0.0, "q_imu(t_obs)", "图像时刻姿态"),
    (94, 47, 0.0, "yaw=atan2, pitch=25°−θ", "控制"),
]:
    pass
# draw arrows between boxes at y=47
for x1, x2 in [(17, 23), (37, 44), (58, 65), (79, 85)]:
    arrow(ax, x1, 47, x2, 47, color=NAVY, lw=2.0)
labels = ["K 内参 + 畸变\nπ(K,R,t,P)", "IPPE 解算 (R,t)\n4 点 2D-3D", "外参 R_cg, t_cg\n（原点是枪口）", "q_imu(t_obs)\n四元数旋转"]
for i, x in enumerate([20, 40.5, 61.5, 82.2]):
    ax.text(x, 70, labels[i], ha="center", va="bottom", fontsize=8.3, color=BLUE, linespacing=1.25)
# bottom formulas
ax.text(50, 16, "p_world = q_imu · ( R_cam→gimbal · (R_pnp · P_board + t_pnp) + t_cam→gimbal )",
        ha="center", va="center", fontsize=12, color=NAVY,
        bbox=dict(boxstyle="round,pad=0.45", facecolor="#F7FAFE", edgecolor="#C9D8E8"))
ax.text(50, 5, "任何一项用错时刻 / 用错原点，都会变成系统性偏差：外参错 → 4.5 m 静止 0 命中；姿态不同步 → 速度估错；yaw 二义 → 云台反向",
        ha="center", va="center", fontsize=9, color=RED)
ax.text(50, 96, "从像素到世界：四个坐标系与三组变换", ha="center", va="top", fontsize=14.5, fontweight="bold", color=NAVY)
plt.tight_layout()
plt.savefig(os.path.join(OUT, "fig03_frames.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()

# ============ Fig 04-1 detection pipeline ============
fig, ax = plt.subplots(figsize=(13.2, 7.4))
ax.set_xlim(0, 100); ax.set_ylim(0, 100); ax.axis("off")
steps = [
    ("BGR 图像\n1440×1080", 3, 80, BG4, GRAY),
    ("通道差分\n红 R−B / 蓝 B−R", 20, 80, BG1, BLUE),
    ("阈值 + 形态学\n严格 70 / 兜底 40", 37, 80, BG1, BLUE),
    ("轮廓 + minAreaRect\n面积/长宽比/角度", 54, 80, BG1, BLUE),
    ("灯条过滤\n长度/比例/亮度", 71, 80, BG1, BLUE),
    ("灯条配对\n几何一致性", 3, 52, BG2, ORANGE),
    ("装甲板候选\n大/小 + 比例门限", 22, 52, BG2, ORANGE),
    ("跨板伪配对抑制\n全局最优配对", 41, 52, BG3, GREEN),
    ("角点排序\nTL/TR/BR/BL", 60, 52, BG1, BLUE),
    ("IPPE PnP\n双解 + 选解", 78, 52, BG1, BLUE),
]
for txt, x, y, fc, ec in steps:
    box(ax, x, y, 16.5 if x < 78 else 18, 12, txt, fc=fc, ec=ec, fs=8.8)
arrow(ax, 19.5, 86, 20, 86, color=GRAY)
arrow(ax, 36.5, 86, 37, 86, color=GRAY)
arrow(ax, 53.5, 86, 54, 86, color=GRAY)
arrow(ax, 70.5, 86, 71, 86, color=GRAY)
arrow(ax, 79.3, 80, 11.3, 64, color=GRAY, lw=1.4, rad=-0.15)
labels_seq = [(28.2, 88.5, "①"), (45.2, 88.5, "②"), (62.2, 88.5, "③"), (79.2, 88.5, "④")]
# second row arrows
for x1, x2 in [(19.5, 22), (38.5, 41), (57.5, 60), (76.5, 78)]:
    arrow(ax, x1, 58, x2, 58, color=GRAY)
# feedback branches
box(ax, 3, 28, 28, 11, "远距低阈值兜底\n连续空检 12 帧 → 阈值 40", fc=BG5, ec=RED, fs=8.4)
box(ax, 35, 28, 28, 11, "ROI 低阈值兜底\n已锁定 + 空检 + 距离≤5m", fc=BG5, ec=RED, fs=8.4)
box(ax, 67, 28, 30, 11, "网格精修 / 亚像素\nLM 10 次；亚像素默认关", fc=BG2, ec=ORANGE, fs=8.4)
arrow(ax, 17, 64, 17, 39, color=RED, lw=1.2, ls="--")
arrow(ax, 49, 52, 49, 39, color=RED, lw=1.2, ls="--")
arrow(ax, 87, 52, 82, 39, color=ORANGE, lw=1.2, ls="--")
# bottom notes
ax.text(50, 12, "关键判据：灯条长度比、水平差、角度差、间距；装甲板大/小比例；§max_bar_ratio=3.0§；全局配对仅在旋转 hint 下启用",
        ha="center", va="center", fontsize=9.2, color=NAVY)
ax.text(50, 4, "失败模式：跨板伪配对（旋转靶 38.6% 跟踪帧锁伪板心）、场地灯带误检、远距小目标漏检",
        ha="center", va="center", fontsize=9, color=RED)
ax.text(50, 96, "模型 A：OpenCV 传统视觉检测链路", ha="center", va="top", fontsize=15, fontweight="bold", color=NAVY)
plt.tight_layout()
plt.savefig(os.path.join(OUT, "fig04_detection.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()

# ============ Fig 05-1 dual frontends ============
fig, ax = plt.subplots(figsize=(13.2, 7.2))
ax.set_xlim(0, 100); ax.set_ylim(0, 100); ax.axis("off")
box(ax, 4, 78, 92, 8, "同一份输入：SensorData（BGR 图像 + 曝光时间戳 + 图像时刻 IMU + 弹速）", fc="#E8EEF7", ec=NAVY, fs=10.5, bold=True)
# A column
box(ax, 6, 46, 38, 26, "", fc="#FFF8EC", ec=ORANGE, lw=1.4)
ax.text(25, 68, "模型 A · OpenCV 传统视觉线", ha="center", fontsize=12, fontweight="bold", color=ORANGE)
ax.text(25, 58, "B/R 差分 → 阈值 → 轮廓\n灯条配对 → 装甲板候选\n网格精修 → IPPE PnP", ha="center", va="center", fontsize=9.5, color="#5A3A12", linespacing=1.5)
ax.text(25, 49.5, "无权重 / 纯 CPU / p50 8.5 ms", ha="center", fontsize=9.2, color=ORANGE, fontweight="bold")
# B column
box(ax, 56, 46, 38, 26, "", fc="#EFF9F3", ec=GREEN, lw=1.4)
ax.text(75, 68, "模型 B · Hybrid 神经网络线", ha="center", fontsize=12, fontweight="bold", color=GREEN)
ax.text(75, 58.5, "几何检测为主（同 A）\n+ YOLO26n-pose 640 关键点\n（异步编号 + 几何空帧兜底）", ha="center", va="center", fontsize=9.3, color="#1E4D3A", linespacing=1.45)
ax.text(75, 49.5, "权重 + CUDA/torch + p99 28.2 ms", ha="center", fontsize=9.2, color=GREEN, fontweight="bold")
arrow(ax, 25, 78, 25, 72.5, color=NAVY, lw=1.8)
arrow(ax, 75, 78, 75, 72.5, color=NAVY, lw=1.8)
# same backend
box(ax, 14, 22, 72, 15, "共享后端（逐字节相同）\n选板关联 · IPPE PnP · 网格精修 · 各向异性 KF · 运动模型库 · 旋转整车模型 · 弹道 · 火控",
    fc="#F7FAFE", ec=BLUE, fs=10, bold=True)
arrow(ax, 25, 46, 32, 37.5, color=ORANGE, lw=1.8)
arrow(ax, 75, 46, 68, 37.5, color=GREEN, lw=1.8)
box(ax, 26, 5, 48, 9, "统一输出：Command（control / shoot / yaw / pitch）", fc="#E8EEF7", ec=NAVY, fs=10, bold=True)
arrow(ax, 50, 22, 50, 14.5, color=NAVY, lw=2)
# side annotation
ax.text(94, 60, "同二进制\n同配置\n同仿真器\n只换前端\n= 控制变量", ha="center", va="center", fontsize=8.8, color=GRAY, linespacing=1.5,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#F3F4F6", edgecolor="#C9D3E0"))
ax.text(50, 96, "双模型 = 两种“眼睛” + 同一个“大脑”", ha="center", va="top", fontsize=15, fontweight="bold", color=NAVY)
plt.tight_layout()
plt.savefig(os.path.join(OUT, "fig05_dual.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()

# ============ Fig 08-1 rotation geometry ============
fig, ax = plt.subplots(figsize=(8.6, 7.2))
ax.set_xlim(-2.2, 3.2); ax.set_ylim(-2.4, 2.4); ax.set_aspect("equal"); ax.axis("off")
# observer / camera at -1.8, 0
ax.add_patch(Polygon([[-2.0, -0.25], [-1.35, -0.25], [-1.6, 0.15], [-2.0, 0.15]], closed=True, fc="#DCE6F2", ec=BLUE, lw=1.2))
ax.text(-1.75, -0.55, "我方\n相机/枪口", ha="center", va="top", fontsize=9, color=BLUE)
# target center at 1.0,0; radius 0.75 for drawing
cx, cy, R = 1.0, 0.0, 0.78
ax.add_patch(Circle((cx, cy), R, fill=False, ec=GRAY, lw=1.2, ls="--"))
ax.add_patch(Circle((cx, cy), 0.06, fc=NAVY, ec=NAVY))
ax.text(cx, cy - 0.95, "靶车旋转中心\n(转轴，半径 R, 角速度 ω)", ha="center", va="top", fontsize=9, color=NAVY)
angles = [20, 110, 200, 290]
for i, a in enumerate(angles):
    rad = np.deg2rad(a)
    px, py = cx + R*np.cos(rad), cy + R*np.sin(rad)
    # plate orientation: tangent + normal
    tang = a + 90
    L, W = 0.20, 0.05
    corners = []
    for sx, sy in [(-L, -W), (L, -W), (L, W), (-L, W)]:
        tr = np.deg2rad(tang)
        qx = px + sx*np.cos(tr) - sy*np.sin(tr)
        qy = py + sx*np.sin(tr) + sy*np.cos(tr)
        corners.append([qx, qy])
    col = ORANGE if i == 0 else MID
    ax.add_patch(Polygon(corners, closed=True, fc=("#FDE7C8" if i == 0 else "#DCEAF7"), ec=col, lw=1.6))
    # normal arrow pointing outward
    nx, ny = np.cos(rad), np.sin(rad)
    ax.annotate("", xy=(px + 0.36*nx, py + 0.36*ny), xytext=(px, py),
                arrowprops=dict(arrowstyle="-|>", color=col, lw=1.4))
    ax.text(px + 0.46*nx, py + 0.46*ny, f"板{i+1}", fontsize=9, color=col, ha="center", va="center", fontweight="bold")
# line of sight
ax.plot([-1.5, 2.2], [0, 0], color=CYAN, lw=1.0, ls=":")
ax.text(2.15, 0.12, "视线方向", fontsize=8.5, color=CYAN, ha="right")
# angle arc
arc = Arc((cx, cy), 0.5, 0.5, theta1=0, theta2=20, color=ORANGE, lw=1.2)
ax.add_patch(arc)
ax.text(cx + 0.32, cy + 0.18, "φ", fontsize=12, color=ORANGE)
ax.text(1.0, 1.55, "四槽位：φ_i(t) = φ_0 + ωt + i·90°", ha="center", fontsize=11, color=NAVY,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F7FAFE", edgecolor="#C9D8E8"))
ax.text(1.0, -1.75, "选板：预测命中时刻各板朝向，取 facing = cos(板法线, 视线) 最大者；\n迟滞 0.10（≈6°），避免两块板之间来回跳",
        ha="center", va="top", fontsize=9, color=GRAY, linespacing=1.4)
ax.text(0.5, 2.25, "旋转整车模型：不逐板跟踪，而是估计“车”的状态", ha="center", va="top", fontsize=14, fontweight="bold", color=NAVY)
plt.tight_layout()
plt.savefig(os.path.join(OUT, "fig08_rotation.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()
print("figures part1 done")