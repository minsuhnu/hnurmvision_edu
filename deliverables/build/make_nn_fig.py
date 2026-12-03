
# -*- coding: utf-8 -*-
import os, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
import matplotlib.font_manager as fm
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False
OUT = "/home/minsu/RM/hnurmvision_edu/deliverables/figures"
NAVY="#0F2B4C"; BLUE="#1F4E79"; MID="#2E75B6"; ORANGE="#D97706"; GREEN="#2E7D5B"; GRAY="#5B6B7F"
BG1="#EAF3FB"; BG2="#FFF4E5"; BG3="#EAF7EF"; BG4="#F3F4F6"

def box(ax,x,y,w,h,text,fc=BG1,ec=BLUE,fs=9,bold=False,lw=1.2):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.22,rounding_size=1.2",linewidth=lw,edgecolor=ec,facecolor=fc,zorder=2))
    ax.text(x+w/2,y+h/2,text,ha="center",va="center",fontsize=fs,fontweight=("bold" if bold else "normal"),color="#12263A",zorder=3,linespacing=1.3)

def arrow(ax,x1,y1,x2,y2,color=GRAY,lw=1.4,rad=0.0):
    ax.add_patch(FancyArrowPatch((x1,y1),(x2,y2),arrowstyle="-|>",mutation_scale=14,linewidth=lw,color=color,connectionstyle=f"arc3,rad={rad}",zorder=4))

fig, ax = plt.subplots(figsize=(13.0, 6.2))
ax.set_xlim(0,100); ax.set_ylim(0,100); ax.axis("off")
fig.suptitle("YOLO26n-pose 网络契约：从 640 输入到 4 关键点 + 14 类", fontsize=15, fontweight="bold", color=NAVY, y=0.97)
box(ax,3,40,18,20,"输入\n1×3×640×640\nletterbox pad=114\nRGB /255",fc=BG4,ec=GRAY,fs=8.6)
arrow(ax,21,50,27,50,color=NAVY,lw=1.8)
box(ax,27,34,20,32,"YOLO26n-pose\nBackbone + Neck\n2.71M 参数\n6.4 GFLOPs",fc=BG1,ec=BLUE,fs=8.8,bold=True)
arrow(ax,47,50,53,50,color=NAVY,lw=1.8)
# heads
heads=[("P3 80×80×26",53,65),("P4 40×40×26",53,48),("P5 20×20×26",53,31)]
for txt,x,y in heads:
    box(ax,x,y,15,11,txt,fc=BG2,ec=ORANGE,fs=8.4)
    arrow(ax,68,y+5.5,74,y+5.5,color=GRAY,lw=1.1)
box(ax,74,30,23,49,"逐格解码\n4 box 距离\n+ 14 类概率\n+ 8 关键点偏移\n\n关键点顺序（训练）\nTL, BL, BR, TR\nC++ 转 TL/TR/BR/BL",fc=BG3,ec=GREEN,fs=8.1)
arrow(ax,85.5,30,85.5,24,color=GREEN,lw=1.8)
box(ax,62,10,47,13,"NMS 0.45 + 几何门限\n高≥2 px、宽高比 1.2–6.0、凸、面积≥4 px²\n→ 4 角点 Armor（进同一套 PnP/跟踪）",fc="#E8EEF7",ec=NAVY,fs=8.4,bold=True)
arrow(ax,62,16.5,47,16.5,color=NAVY,lw=1.6)
box(ax,20,10,26,13,"几何检测（同模型 A）\n作为主路径\nNN 仅兜底/分类",fc=BG2,ec=ORANGE,fs=8.4)
arrow(ax,33,23,33,34,color=ORANGE,lw=1.4)
ax.text(50,4,"触发门控：几何整帧为空 + 已有跟踪 + 旋转模型连续有效 + phase≠Lost；非旋转场景结构性零行为变化",
        ha="center",va="center",fontsize=8.6,color=GRAY)
plt.tight_layout(rect=[0,0,1,0.94])
plt.savefig(os.path.join(OUT,"fig05_nn_contract.png"),dpi=220,bbox_inches="tight",facecolor="white")
plt.close()
print("nn contract done")
