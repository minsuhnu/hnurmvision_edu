
# -*- coding: utf-8 -*-
"""Regenerate corrected conceptual diagrams."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle, Polygon, Arc
import numpy as np

OUT = "/home/minsu/RM/hnurmvision_edu/deliverables/figures"
plt.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "Noto Sans CJK JP", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
NAVY = "#0F2B4C"; BLUE = "#1F4E79"; MID = "#2E75B6"; CYAN = "#159FB8"
ORANGE = "#D97706"; GREEN = "#2E7D5B"; RED = "#B03A2E"; GRAY = "#5B6B7F"
BG1 = "#EAF3FB"; BG2 = "#FFF4E5"; BG3 = "#EAF7EF"; BG4 = "#F3F4F6"; BG5 = "#FDECEC"

def box(ax, x, y, w, h, text, fc=BG1, ec=BLUE, fs=10, bold=False, tc="#12263A", lw=1.2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.25,rounding_size=1.4",
                                linewidth=lw, edgecolor=ec, facecolor=fc, zorder=2))
    ax.text(x + w/2, y + h/2, text, ha="center", va="center", fontsize=fs,
            fontweight=("bold" if bold else "normal"), color=tc, zorder=3, linespacing=1.35)

def arrow(ax, x1, y1, x2, y2, color=GRAY, lw=1.6, style="-|>", rad=0.0, ls="-"):
    ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle=style, mutation_scale=15,
                linewidth=lw, color=color, connectionstyle=f"arc3,rad={rad}", zorder=4, linestyle=ls))

# ---------- Fig 02 architecture ----------
fig, ax = plt.subplots(figsize=(13.2, 8.6))
ax.set_xlim(0, 100); ax.set_ylim(0, 100); ax.axis("off")
fig.suptitle("自瞄系统总架构：双检测前端 + 统一估计控制后端", fontsize=16, fontweight="bold", color=NAVY, y=0.975)
box(ax, 28, 88, 44, 7, "外部世界：仿真器 / 实车相机、IMU、弹速", fc="#E8EEF7", ec=NAVY, fs=10.5, bold=True)
arrow(ax, 50, 88, 50, 82, color=NAVY, lw=2)
box(ax, 10, 72, 80, 8, "IO 层：Open · Read · Write · Close\n时间戳映射 / 姿态队列 + slerp 插值 / 单位换算 / 最终安全门控",
    fc="#EAF1FA", ec=BLUE, fs=10)
ax.text(5, 76, "契约\nSensorData", ha="center", va="center", fontsize=8.5, color=BLUE, fontweight="bold")
ax.text(95, 76, "契约\nCommand", ha="center", va="center", fontsize=8.5, color=BLUE, fontweight="bold")
arrow(ax, 50, 72, 50, 67, color=NAVY, lw=2)
box(ax, 8, 52, 38, 13, "感知层 · 检测前端\n模型 A：OpenCV 几何\n（灯条 → 配对 → 网格精修）", fc=BG2, ec=ORANGE, fs=9.8, bold=True)
box(ax, 54, 52, 38, 13, "感知层 · 检测前端\n模型 B：Hybrid\n几何 + YOLO26n-pose（异步兜底）", fc=BG3, ec=GREEN, fs=9.8, bold=True)
arrow(ax, 27, 52, 27, 47.5, color=NAVY, lw=1.8)
arrow(ax, 73, 52, 73, 47.5, color=NAVY, lw=1.8)
ax.text(50, 48.4, "统一 Armor：四角点 + 大/小 + 编号/置信度", ha="center", va="center", fontsize=9, color=NAVY, fontweight="bold")
box(ax, 4, 20, 92, 25, "", fc="#F7FAFE", ec=BLUE, lw=1.2)
ax.text(8, 42.2, "共享状态估计与控制后端（A/B 完全相同）", fontsize=10.5, color=BLUE, ha="left", fontweight="bold")
stages = [
    ("选板 / 关联\n两遍：预测锚点\n失败重捕", 6),
    ("IPPE PnP\n双解 + 重投影\n法线先验 + 时序", 21),
    ("网格精修\nLM 10 次\n灯条网格残差", 36),
    ("各向异性 KF\nR = 横向20mm\n深度350mm", 51),
    ("运动模型库\nCV / CA / 正弦\n在线验证选型", 66),
    ("旋转整车模型\n转轴/半径/ω/相位\n最正对选板", 81),
]
for i, (txt, x) in enumerate(stages):
    box(ax, x, 25.5, 13, 12, txt, fc="#FFFFFF", ec=MID, fs=8.3)
    if i < 5:
        arrow(ax, x + 13, 31.5, x + 14.6, 31.5, color=MID, lw=1.1)
arrow(ax, 27, 47.5, 13, 37.5, color=NAVY, lw=1.5)
arrow(ax, 73, 47.5, 87, 37.5, color=NAVY, lw=1.5)
arrow(ax, 50, 20, 50, 15.5, color=NAVY, lw=2)
box(ax, 12, 6, 76, 9, "决策与控制层：提前量（image_age + lead + flight）→ 弹道（重力 / 25° 零位）→ 火控门控 → Command",
    fc=BG3, ec=GREEN, fs=9.5)
arrow(ax, 50, 6, 50, 2.2, color=NAVY, lw=2)
box(ax, 22, -2.2, 56, 4.2, "仿真器：云台限速 2.5 rad/s → 射频 10 Hz → 命中判定 → 新姿态反馈", fc="#E8EEF7", ec=NAVY, fs=8.5)
arrow(ax, 78, -0.1, 98, -0.1, color=GRAY, lw=1.1, style="-")
arrow(ax, 98, -0.1, 98, 76, color=GRAY, lw=1.1, style="-")
arrow(ax, 98, 76, 90, 76, color=GRAY, lw=1.1)
ax.text(99, 39, "闭环反馈\n姿态 / 弹速", ha="center", va="center", fontsize=8, color=GRAY, style="italic", rotation=90)
ax.text(2, 54, "旁路：\n检测日志\naim.jsonl\n证据链", ha="left", va="center", fontsize=8.2, color=GRAY, linespacing=1.5)
ax.text(98, 54, "配置：\nsimulation.yaml\ntracking.yaml\n模型权重", ha="right", va="center", fontsize=8.2, color=GRAY, linespacing=1.5)
plt.tight_layout(rect=[0, 0.02, 1, 0.94])
plt.savefig(os.path.join(OUT, "fig02_architecture.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()

# ---------- Fig 04 detection (snake layout) ----------
fig, ax = plt.subplots(figsize=(13.2, 7.2))
ax.set_xlim(0, 100); ax.set_ylim(0, 100); ax.axis("off")
fig.suptitle("模型 A：OpenCV 传统视觉检测链路", fontsize=16, fontweight="bold", color=NAVY, y=0.975)
row1 = [
    ("BGR 图像\n1440×1080", 3, BG4, GRAY),
    ("通道差分\n红 R−B / 蓝 B−R", 20, BG1, BLUE),
    ("阈值 + 形态学\n严格 70 / 兜底 40", 37, BG1, BLUE),
    ("轮廓 + minAreaRect\n面积/长宽比/角度", 54, BG1, BLUE),
    ("灯条过滤\n长度/比例/亮度", 71, BG1, BLUE),
]
for txt, x, fc, ec in row1:
    box(ax, x, 76, 16, 11, txt, fc=fc, ec=ec, fs=8.6)
for x in [19, 36, 53, 70]:
    arrow(ax, x + 1.5, 81.5, x + 3.0, 81.5, color=GRAY, lw=1.1)
row2 = [
    ("灯条配对\n几何一致性", 71, BG2, ORANGE),
    ("装甲板候选\n大/小 + 比例门限", 54, BG2, ORANGE),
    ("跨板伪配对抑制\n全局最优配对", 37, BG3, GREEN),
    ("角点排序\nTL/TR/BR/BL", 20, BG1, BLUE),
    ("IPPE PnP\n双解 + 选解", 3, BG1, BLUE),
]
for txt, x, fc, ec in row2:
    box(ax, x, 50, 16, 11, txt, fc=fc, ec=ec, fs=8.6)
arrow(ax, 79, 76, 79, 61, color=GRAY, lw=1.6)
for x in [70, 53, 36, 19]:
    arrow(ax, x - 1.5, 55.5, x - 3.0, 55.5, color=GRAY, lw=1.1)
# branches
box(ax, 4, 27, 27, 10, "远距低阈值兜底\n连续空检 12 帧 → 阈值 40", fc=BG5, ec=RED, fs=8.2)
box(ax, 37, 27, 27, 10, "ROI 低阈值兜底\n已锁定 + 空检 + 距离≤5m", fc=BG5, ec=RED, fs=8.2)
box(ax, 68, 27, 28, 10, "网格精修 / 亚像素\nLM 10 次；亚像素默认关", fc=BG2, ec=ORANGE, fs=8.2)
arrow(ax, 79, 50, 17.5, 37.5, color=RED, lw=1.0, ls="--", rad=0.0)
arrow(ax, 45, 50, 50, 37.5, color=RED, lw=1.0, ls="--")
arrow(ax, 11, 50, 11, 37.5, color=RED, lw=1.0, ls="--")
arrow(ax, 82, 50, 82, 37.5, color=ORANGE, lw=1.0, ls="--")
ax.text(50, 13, "关键判据：灯条长度比、水平差、角度差、间距；装甲板大/小比例；max_bar_ratio=3.0；全局配对仅在旋转 hint 下启用",
        ha="center", va="center", fontsize=9, color=NAVY)
ax.text(50, 4, "失败模式：跨板伪配对（旋转靶 38.6% 跟踪帧锁伪板心）、场地灯带误检、远距小目标漏检",
        ha="center", va="center", fontsize=8.8, color=RED)
plt.tight_layout(rect=[0, 0, 1, 0.94])
plt.savefig(os.path.join(OUT, "fig04_detection.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()

# ---------- Fig 05 dual frontends ----------
fig, ax = plt.subplots(figsize=(13.2, 7.0))
ax.set_xlim(0, 100); ax.set_ylim(0, 100); ax.axis("off")
fig.suptitle("双模型 = 两种“眼睛” + 同一个“大脑”", fontsize=16, fontweight="bold", color=NAVY, y=0.975)
box(ax, 3, 79, 94, 8, "同一份输入：SensorData（BGR 图像 + 曝光时间戳 + 图像时刻 IMU + 弹速）", fc="#E8EEF7", ec=NAVY, fs=10.5, bold=True)
box(ax, 6, 45, 38, 26, "", fc="#FFF8EC", ec=ORANGE, lw=1.4)
ax.text(25, 66.5, "模型 A · OpenCV 传统视觉线", ha="center", fontsize=11.5, fontweight="bold", color=ORANGE)
ax.text(25, 57, "B/R 差分 → 阈值 → 轮廓\n灯条配对 → 装甲板候选\n网格精修 → IPPE PnP", ha="center", va="center", fontsize=9.2, color="#5A3A12", linespacing=1.5)
ax.text(25, 48.5, "无权重 / 纯 CPU / p50 8.5 ms", ha="center", fontsize=9, color=ORANGE, fontweight="bold")
box(ax, 56, 45, 38, 26, "", fc="#EFF9F3", ec=GREEN, lw=1.4)
ax.text(75, 66.5, "模型 B · Hybrid 神经网络线", ha="center", fontsize=11.5, fontweight="bold", color=GREEN)
ax.text(75, 57.5, "几何检测为主（同 A）\n+ YOLO26n-pose 640 关键点\n（异步编号 + 几何空帧兜底）", ha="center", va="center", fontsize=9.0, color="#1E4D3A", linespacing=1.45)
ax.text(75, 48.5, "权重 + CUDA/torch + p99 28.2 ms", ha="center", fontsize=9, color=GREEN, fontweight="bold")
arrow(ax, 25, 79, 25, 71.5, color=NAVY, lw=1.8)
arrow(ax, 75, 79, 75, 71.5, color=NAVY, lw=1.8)
box(ax, 14, 21, 72, 14, "共享后端（逐字节相同）\n选板关联 · IPPE PnP · 网格精修 · 各向异性 KF · 运动模型库 · 旋转整车模型 · 弹道 · 火控",
    fc="#F7FAFE", ec=BLUE, fs=9.7, bold=True)
arrow(ax, 25, 45, 33, 35.5, color=ORANGE, lw=1.8)
arrow(ax, 75, 45, 67, 35.5, color=GREEN, lw=1.8)
box(ax, 24, 4, 52, 9, "统一输出：Command（control / shoot / yaw / pitch）", fc="#E8EEF7", ec=NAVY, fs=10, bold=True)
arrow(ax, 50, 21, 50, 13.5, color=NAVY, lw=2)
ax.text(95.5, 58, "同二进制\n同配置\n同仿真器\n只换前端\n= 控制变量", ha="center", va="center", fontsize=8.5, color=GRAY, linespacing=1.5,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#F3F4F6", edgecolor="#C9D3E0"))
plt.tight_layout(rect=[0, 0, 1, 0.94])
plt.savefig(os.path.join(OUT, "fig05_dual.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()

# ---------- Fig 08 rotation ----------
fig, ax = plt.subplots(figsize=(9.2, 7.4))
ax.set_xlim(-2.4, 3.2); ax.set_ylim(-2.5, 2.5); ax.set_aspect("equal"); ax.axis("off")
fig.suptitle("旋转整车模型：不逐板跟踪，而是估计“车”的状态", fontsize=14.5, fontweight="bold", color=NAVY, y=0.97)
ax.add_patch(Polygon([[-2.1, -0.25], [-1.35, -0.25], [-1.6, 0.18], [-2.1, 0.18]], closed=True, fc="#DCE6F2", ec=BLUE, lw=1.2))
ax.text(-1.73, -0.5, "我方\n相机/枪口", ha="center", va="top", fontsize=8.8, color=BLUE)
cx, cy, R = 1.0, 0.05, 0.80
ax.add_patch(Circle((cx, cy), R, fill=False, ec=GRAY, lw=1.1, ls="--"))
ax.add_patch(Circle((cx, cy), 0.055, fc=NAVY, ec=NAVY))
angles = [25, 115, 205, 295]
for i, a in enumerate(angles):
    rad = np.deg2rad(a)
    px, py = cx + R*np.cos(rad), cy + R*np.sin(rad)
    tang = a + 90
    L, W = 0.19, 0.05
    corners = []
    for sx, sy in [(-L, -W), (L, -W), (L, W), (-L, W)]:
        tr = np.deg2rad(tang)
        corners.append([px + sx*np.cos(tr) - sy*np.sin(tr), py + sx*np.sin(tr) + sy*np.cos(tr)])
    col = ORANGE if i == 0 else MID
    ax.add_patch(Polygon(corners, closed=True, fc=("#FDE7C8" if i == 0 else "#DCEAF7"), ec=col, lw=1.6))
    nx, ny = np.cos(rad), np.sin(rad)
    ax.annotate("", xy=(px + 0.33*nx, py + 0.33*ny), xytext=(px, py), arrowprops=dict(arrowstyle="-|>", color=col, lw=1.3))
    lx, ly = px + 0.47*nx, py + 0.47*ny
    ax.text(lx, ly, "板%d" % (i+1), fontsize=8.8, color=col, ha="center", va="center", fontweight="bold")
ax.plot([-1.45, 2.4], [0, 0], color=CYAN, lw=0.9, ls=":")
ax.text(2.35, 0.12, "视线", fontsize=8.4, color=CYAN, ha="right")
ax.add_patch(Arc((cx, cy), 0.5, 0.5, theta1=0, theta2=25, color=ORANGE, lw=1.2))
ax.text(cx + 0.33, cy + 0.16, "φ", fontsize=11, color=ORANGE)
ax.text(cx - 0.02, cy - 0.30, "旋转中心\n(轴 / 半径 R / ω)", ha="center", va="top", fontsize=8.5, color=NAVY)
ax.text(0.4, 1.72, "四槽位：φ_i(t) = φ_0 + ωt + i·90°", ha="center", fontsize=10.5, color=NAVY,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F7FAFE", edgecolor="#C9D8E8"))
ax.text(0.4, -1.55, "选板：预测命中时刻各板朝向，取 facing = cos(板法线, 视线) 最大者；\n迟滞 0.10（≈6°），避免两块板之间来回跳",
        ha="center", va="top", fontsize=8.6, color=GRAY, linespacing=1.45)
plt.tight_layout(rect=[0, 0, 1, 0.94])
plt.savefig(os.path.join(OUT, "fig08_rotation.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()
print("corrected diagrams done")
