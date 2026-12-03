
# -*- coding: utf-8 -*-
import os, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
import numpy as np
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False
OUT = "/home/minsu/RM/hnurmvision_edu/deliverables/figures"
NAVY="#0F2B4C"; BLUE="#1F4E79"; MID="#2E75B6"; ORANGE="#D97706"; GREEN="#2E7D5B"; RED="#B03A2E"; GRAY="#5B6B7F"; CYAN="#159FB8"

# ---- fig07_dps ----
labels = ["近静止\n3 m（20）", "远静止\n6 m（20）", "平移\n4.5 m（25）", "旋转\n4.5 m（35）", "加权原始\nDPS"]
A = [90.89, 90.90, 89.41, 85.43, 88.61]
B = [91.40, 90.90, 89.40, 80.47, 86.97]
x = np.arange(len(labels)); w = 0.34
fig, ax = plt.subplots(figsize=(11.6, 5.2))
b1 = ax.bar(x-w/2, A, w, color=ORANGE, label="模型 A（OpenCV）", edgecolor="white")
b2 = ax.bar(x+w/2, B, w, color=GREEN, label="模型 B（Hybrid）", edgecolor="white")
for bars in (b1, b2):
    for r in bars:
        ax.text(r.get_x()+r.get_width()/2, r.get_height()+0.5, f"{r.get_height():.2f}", ha="center", va="bottom", fontsize=9, color=NAVY)
ax.axhline(91.4, color=RED, ls="--", lw=1.2)
ax.text(4.35, 91.7, "射频物理上限 ≈91.4", color=RED, fontsize=8.5, ha="right")
ax.set_xticks(x); ax.set_xticklabels(labels, fontsize=9.5)
ax.set_ylim(70, 95); ax.set_ylabel("面板原始 DPS（best-of-2）", fontsize=10)
ax.set_title("12-02 同晚同协议：四项与加权原始 DPS（权重 20/20/25/35）", fontsize=13.5, color=NAVY, fontweight="bold")
ax.grid(axis="y", color="#DCE6F2", lw=0.8); ax.set_axisbelow(True)
for s in ["top", "right"]: ax.spines[s].set_visible(False)
ax.legend(loc="lower left", frameon=False, fontsize=9.5)
ax.annotate("旋转差 4.96 = 少打 10 发", xy=(3, 83), xytext=(2.25, 76.5), fontsize=8.5, color=RED,
            arrowprops=dict(arrowstyle="->", color=RED, lw=1))
plt.tight_layout(); plt.savefig(os.path.join(OUT, "fig07_dps.png"), dpi=220, bbox_inches="tight", facecolor="white"); plt.close()

# ---- fig07_latency ----
fig, axes = plt.subplots(1, 2, figsize=(11.4, 4.2), gridspec_kw={"width_ratios": [1.1, 1]})
ax = axes[0]
cats = ["A 旋转", "B 旋转"]
p50 = [8.52, 9.01]; p95 = [13.40, 20.16]; p99 = [16.06, 28.36]
xx = np.arange(2); ww = 0.25
ax.bar(xx-ww, p50, ww, color=MID, label="p50")
ax.bar(xx, p95, ww, color=ORANGE, label="p95")
ax.bar(xx+ww, p99, ww, color=RED, label="p99")
for i, vals in enumerate([p50, p95, p99]):
    for j, v in enumerate(vals):
        ax.text(xx[j]+(i-1)*ww, v+0.5, f"{v:.1f}", ha="center", va="bottom", fontsize=8)
ax.axhline(16.7, color=GRAY, ls="--", lw=1)
ax.text(1.42, 17.1, "60 fps 单帧预算 16.7 ms", ha="right", fontsize=8, color=GRAY)
ax.set_xticks(xx); ax.set_xticklabels(cats, fontsize=9.5); ax.set_ylabel("处理延迟（ms）", fontsize=9.5)
ax.set_title("处理延迟：B 的同步兜底抬高尾部", fontsize=11.5, color=NAVY, fontweight="bold")
ax.set_ylim(0, 32); ax.grid(axis="y", color="#DCE6F2", lw=0.8); ax.set_axisbelow(True)
for s in ["top", "right"]: ax.spines[s].set_visible(False)
ax.legend(frameon=False, fontsize=8.5, ncol=3, loc="upper left")

ax = axes[1]
metrics = ["det>0\n检测覆盖", "observed\n有效观测", "control\n控制占空"]
a_v = [77.0, 93.8, 91.4]; b_v = [96.5, 92.9, 90.3]
y = np.arange(3); hh = 0.32
ax.barh(y+hh/2, a_v, hh, color=ORANGE, label="A")
ax.barh(y-hh/2, b_v, hh, color=GREEN, label="B")
for i in range(3):
    ax.text(a_v[i]+1, y[i]+hh/2, f"{a_v[i]:.1f}%", va="center", fontsize=8.5, color=NAVY)
    ax.text(b_v[i]+1, y[i]-hh/2, f"{b_v[i]:.1f}%", va="center", fontsize=8.5, color=NAVY)
ax.set_yticks(y); ax.set_yticklabels(metrics, fontsize=9); ax.set_xlim(60, 104)
ax.set_title("检测覆盖↑，控制占空反而↓", fontsize=11.5, color=NAVY, fontweight="bold")
ax.grid(axis="x", color="#DCE6F2", lw=0.8); ax.set_axisbelow(True)
for s in ["top", "right"]: ax.spines[s].set_visible(False)
ax.legend(frameon=False, fontsize=8.5, loc="lower right")
plt.suptitle("旋转场景：延迟与控制占空是 B 失分的中介变量", fontsize=13.5, color=NAVY, fontweight="bold", y=1.02)
plt.tight_layout(); plt.savefig(os.path.join(OUT, "fig07_latency.png"), dpi=220, bbox_inches="tight", facecolor="white"); plt.close()

# ---- fig07_loss ----
fig, ax = plt.subplots(figsize=(8.8, 4.6))
cases = ["rot_1（DPS 70.04）", "rot_2（DPS 67.61）"]
control = [15.16, 15.50]; hit = [3.97, 6.96]; other = [21.36-15.16-3.97, 23.79-15.50-6.96]
xx = np.arange(2); ww = 0.42
p1 = ax.bar(xx, control, ww, color=ORANGE, label="控制占空损失")
p2 = ax.bar(xx, hit, ww, bottom=control, color=MID, label="命中率损失")
p3 = ax.bar(xx, other, ww, bottom=np.array(control)+np.array(hit), color=GRAY, label="其他（QF/关联上限等）")
for i in range(2):
    total = control[i]+hit[i]+other[i]
    ax.text(xx[i], total+0.4, f"距上限 {total:.1f}", ha="center", fontsize=9, color=NAVY, fontweight="bold")
    ax.text(xx[i], control[i]/2, f"{control[i]:.1f}", ha="center", va="center", color="white", fontsize=9, fontweight="bold")
    ax.text(xx[i], control[i]+hit[i]/2, f"{hit[i]:.1f}", ha="center", va="center", color="white", fontsize=9, fontweight="bold")
ax.set_xticks(xx); ax.set_xticklabels(cases, fontsize=9.5)
ax.set_ylabel("DPS 损失（相对 91.4 上限）", fontsize=9.5); ax.set_ylim(0, 27)
ax.set_title("历史基线旋转失分归因：控制占空是主因（rot_lab，QF 已修复）", fontsize=12, color=NAVY, fontweight="bold")
ax.grid(axis="y", color="#DCE6F2", lw=0.8); ax.set_axisbelow(True)
for s in ["top", "right"]: ax.spines[s].set_visible(False)
ax.legend(frameon=False, fontsize=8.5, loc="upper left")
plt.tight_layout(); plt.savefig(os.path.join(OUT, "fig07_loss.png"), dpi=220, bbox_inches="tight", facecolor="white"); plt.close()
print("data figures done")
