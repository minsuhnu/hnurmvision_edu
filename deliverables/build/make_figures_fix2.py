
# -*- coding: utf-8 -*-
import os, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
OUT = "/home/minsu/RM/hnurmvision_edu/deliverables/figures"
import matplotlib.font_manager as fm
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False
NAVY="#0F2B4C"; BLUE="#1F4E79"; MID="#2E75B6"; ORANGE="#D97706"; GREEN="#2E7D5B"; RED="#B03A2E"; GRAY="#5B6B7F"
BG1="#EAF3FB"; BG2="#FFF4E5"; BG3="#EAF7EF"; BG4="#F3F4F6"; BG5="#FDECEC"

def box(ax, x, y, w, h, text, fc=BG1, ec=BLUE, fs=10, bold=False, lw=1.2):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.25,rounding_size=1.4",linewidth=lw,edgecolor=ec,facecolor=fc,zorder=2))
    ax.text(x+w/2,y+h/2,text,ha="center",va="center",fontsize=fs,fontweight=("bold" if bold else "normal"),color="#12263A",zorder=3,linespacing=1.35)

def arrow(ax,x1,y1,x2,y2,color=GRAY,lw=1.4,rad=0.0,ls="-"):
    ax.add_patch(FancyArrowPatch((x1,y1),(x2,y2),arrowstyle="-|>",mutation_scale=14,linewidth=lw,color=color,connectionstyle=f"arc3,rad={rad}",zorder=4,linestyle=ls))

# fig02 fix bottom clip: redraw with ylim -8..100
fig, ax = plt.subplots(figsize=(13.2, 8.8))
ax.set_xlim(0, 100); ax.set_ylim(-8, 100); ax.axis("off")
fig.suptitle("自瞄系统总架构：双检测前端 + 统一估计控制后端", fontsize=16, fontweight="bold", color=NAVY, y=0.975)
box(ax, 28, 87, 44, 7, "外部世界：仿真器 / 实车相机、IMU、弹速", fc="#E8EEF7", ec=NAVY, fs=10.5, bold=True)
arrow(ax, 50, 87, 50, 81, color=NAVY, lw=2)
box(ax, 10, 71, 80, 8, "IO 层：Open · Read · Write · Close\n时间戳映射 / 姿态队列 + slerp 插值 / 单位换算 / 最终安全门控", fc="#EAF1FA", ec=BLUE, fs=10)
ax.text(5, 75, "契约\nSensorData", ha="center", va="center", fontsize=8.5, color=BLUE, fontweight="bold")
ax.text(95, 75, "契约\nCommand", ha="center", va="center", fontsize=8.5, color=BLUE, fontweight="bold")
arrow(ax, 50, 71, 50, 66, color=NAVY, lw=2)
box(ax, 8, 51, 38, 13, "感知层 · 检测前端\n模型 A：OpenCV 几何\n（灯条 → 配对 → 网格精修）", fc=BG2, ec=ORANGE, fs=9.8, bold=True)
box(ax, 54, 51, 38, 13, "感知层 · 检测前端\n模型 B：Hybrid\n几何 + YOLO26n-pose（异步兜底）", fc=BG3, ec=GREEN, fs=9.8, bold=True)
arrow(ax, 27, 51, 27, 46.5, color=NAVY, lw=1.8)
arrow(ax, 73, 51, 73, 46.5, color=NAVY, lw=1.8)
ax.text(50, 47.4, "统一 Armor：四角点 + 大/小 + 编号/置信度", ha="center", va="center", fontsize=9, color=NAVY, fontweight="bold")
box(ax, 4, 19, 92, 25, "", fc="#F7FAFE", ec=BLUE, lw=1.2)
ax.text(8, 41.2, "共享状态估计与控制后端（A/B 完全相同）", fontsize=10.5, color=BLUE, ha="left", fontweight="bold")
stages = [("选板 / 关联\n两遍：预测锚点\n失败重捕",6),("IPPE PnP\n双解 + 重投影\n法线先验 + 时序",21),
          ("网格精修\nLM 10 次\n灯条网格残差",36),("各向异性 KF\nR = 横向20mm\n深度350mm",51),
          ("运动模型库\nCV / CA / 正弦\n在线验证选型",66),("旋转整车模型\n转轴/半径/ω/相位\n最正对选板",81)]
for i,(txt,x) in enumerate(stages):
    box(ax, x, 24.5, 13, 12, txt, fc="#FFFFFF", ec=MID, fs=8.3)
    if i < 5: arrow(ax, x+13, 30.5, x+14.6, 30.5, color=MID, lw=1.1)
arrow(ax, 27, 46.5, 13, 36.5, color=NAVY, lw=1.5)
arrow(ax, 73, 46.5, 87, 36.5, color=NAVY, lw=1.5)
arrow(ax, 50, 19, 50, 14.5, color=NAVY, lw=2)
box(ax, 12, 5, 76, 9, "决策与控制层：提前量（image_age + lead + flight）→ 弹道（重力 / 25° 零位）→ 火控门控 → Command", fc=BG3, ec=GREEN, fs=9.5)
arrow(ax, 50, 5, 50, 0.2, color=NAVY, lw=2)
box(ax, 20, -6.0, 60, 5.2, "仿真器：云台限速 2.5 rad/s → 射频 10 Hz → 命中判定 → 新姿态反馈", fc="#E8EEF7", ec=NAVY, fs=8.6)
arrow(ax, 80, -3.4, 97, -3.4, color=GRAY, lw=1.1, rad=0)
arrow(ax, 97, -3.4, 97, 75, color=GRAY, lw=1.1)
arrow(ax, 97, 75, 90, 75, color=GRAY, lw=1.1)
ax.text(98.5, 38, "闭环反馈\n姿态 / 弹速", ha="center", va="center", fontsize=8, color=GRAY, style="italic", rotation=90)
ax.text(2, 53, "旁路：\n检测日志\naim.jsonl\n证据链", ha="left", va="center", fontsize=8.2, color=GRAY, linespacing=1.5)
ax.text(98, 53, "配置：\nsimulation.yaml\ntracking.yaml\n模型权重", ha="right", va="center", fontsize=8.2, color=GRAY, linespacing=1.5)
plt.tight_layout(rect=[0, 0.01, 1, 0.94])
plt.savefig(os.path.join(OUT, "fig02_architecture.png"), dpi=200, bbox_inches="tight", facecolor="white")
plt.close()

# fig04 fix branch arrow directions
fig, ax = plt.subplots(figsize=(13.2, 7.2))
ax.set_xlim(0,100); ax.set_ylim(0,100); ax.axis("off")
fig.suptitle("模型 A：OpenCV 传统视觉检测链路", fontsize=16, fontweight="bold", color=NAVY, y=0.975)
row1=[("BGR 图像\n1440×1080",3,BG4,GRAY),("通道差分\n红 R−B / 蓝 B−R",20,BG1,BLUE),("阈值 + 形态学\n严格 70 / 兜底 40",37,BG1,BLUE),
      ("轮廓 + minAreaRect\n面积/长宽比/角度",54,BG1,BLUE),("灯条过滤\n长度/比例/亮度",71,BG1,BLUE)]
for txt,x,fc,ec in row1: box(ax,x,76,16,11,txt,fc=fc,ec=ec,fs=8.6)
for x in [19,36,53,70]: arrow(ax,x+1.5,81.5,x+2.8,81.5,color=GRAY,lw=1.1)
row2=[("灯条配对\n几何一致性",71,BG2,ORANGE),("装甲板候选\n大/小 + 比例门限",54,BG2,ORANGE),("跨板伪配对抑制\n全局最优配对",37,BG3,GREEN),
      ("角点排序\nTL/TR/BR/BL",20,BG1,BLUE),("IPPE PnP\n双解 + 选解",3,BG1,BLUE)]
for txt,x,fc,ec in row2: box(ax,x,50,16,11,txt,fc=fc,ec=ec,fs=8.6)
arrow(ax,79,76,79,61,color=GRAY,lw=1.6)
for x in [70,53,36,19]: arrow(ax,x-1.5,55.5,x-2.8,55.5,color=GRAY,lw=1.1)
box(ax,4,26,27,10,"远距低阈值兜底\n连续空检 12 帧 → 阈值 40",fc=BG5,ec=RED,fs=8.2)
box(ax,37,26,27,10,"ROI 低阈值兜底\n已锁定 + 空检 + 距离≤5m",fc=BG5,ec=RED,fs=8.2)
box(ax,68,26,28,10,"网格精修 / 亚像素\nLM 10 次；亚像素默认关",fc=BG2,ec=ORANGE,fs=8.2)
# upward arrows: trigger / feed back into pipeline
arrow(ax,17.5,36,44.5,75.5,color=RED,lw=1.2,rad=-0.25,ls="--")
arrow(ax,50,36,78.5,75.5,color=RED,lw=1.2,rad=0.18,ls="--")
arrow(ax,82,36,11.5,50.0,color=ORANGE,lw=1.2,rad=0.28,ls="--")
ax.text(50,12,"关键判据：灯条长度比、水平差、角度差、间距；装甲板大/小比例；max_bar_ratio=3.0；全局配对仅在旋转 hint 下启用",ha="center",va="center",fontsize=9,color=NAVY)
ax.text(50,3,"失败模式：跨板伪配对（旋转靶 38.6% 跟踪帧锁伪板心）、场地灯带误检、远距小目标漏检",ha="center",va="center",fontsize=8.8,color=RED)
plt.tight_layout(rect=[0,0,1,0.94])
plt.savefig(os.path.join(OUT,"fig04_detection.png"),dpi=200,bbox_inches="tight",facecolor="white")
plt.close()
print("patched")
