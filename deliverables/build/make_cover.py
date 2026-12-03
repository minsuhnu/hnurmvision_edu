
# -*- coding: utf-8 -*-
"""Generate an A4 cover image for the auto-aim dossier."""
import math, random
from PIL import Image, ImageDraw, ImageFont, ImageFilter

W, H = 2480, 3508
random.seed(20261205)

def lerp(a, b, t):
    return tuple(int(a[i] + (b[i] - a[i]) * t) for i in range(3))

# ---- background gradient ----
base = Image.new("RGB", (W, H), (6, 16, 31))
d = ImageDraw.Draw(base)
top = (7, 18, 36); bot = (10, 38, 66)
for y in range(H):
    t = y / (H - 1)
    t = t ** 0.85
    c = lerp(top, bot, t)
    d.line([(0, y), (W, y)], fill=c)

# subtle grid
grid = Image.new("RGBA", (W, H), (0, 0, 0, 0))
gd = ImageDraw.Draw(grid)
for x in range(0, W, 80):
    gd.line([(x, 0), (x, H)], fill=(120, 200, 255, 9))
for y in range(0, H, 80):
    gd.line([(0, y), (W, y)], fill=(120, 200, 255, 9))
for i in range(-H, W, 160):
    gd.line([(i, 0), (i + H, H)], fill=(80, 170, 220, 7))
base = Image.alpha_composite(base.convert("RGBA"), grid)

# ---- decorative reticle / armor geometry (right side) ----
glow = Image.new("RGBA", (W, H), (0, 0, 0, 0))
gg = ImageDraw.Draw(glow)
cx, cy, R = 1780, 1120, 520
CYAN = (40, 214, 238); AMBER = (245, 158, 11); WHITE = (235, 245, 255)
for r, a, wd in [(R, 26, 3), (R-34, 14, 1), (R-120, 10, 1)]:
    gg.ellipse([cx-r, cy-r, cx+r, cy+r], outline=CYAN + (a,), width=wd)
for ang in range(0, 360, 15):
    rad = math.radians(ang)
    r1 = R - (46 if ang % 90 == 0 else 22)
    r2 = R - 3
    gg.line([(cx + r1*math.cos(rad), cy + r1*math.sin(rad)),
             (cx + r2*math.cos(rad), cy + r2*math.sin(rad))], fill=CYAN + (30,), width=2)
for dx, dy in [(1,0),(-1,0),(0,1),(0,-1)]:
    gg.line([(cx+dx*170, cy+dy*170), (cx+dx*(R+70), cy+dy*(R+70))], fill=CYAN + (55,), width=2)

# armor plate (isometric-ish) centered in reticle
pcx, pcy = cx, cy + 20
plate_w, plate_h = 430, 250
skew = 55
plate = [(pcx-plate_w, pcy-plate_h+skew), (pcx+plate_w, pcy-plate_h-skew+20),
         (pcx+plate_w-10, pcy+plate_h-skew), (pcx-plate_w+10, pcy+plate_h+skew)]
gg.line(plate + [plate[0]], fill=WHITE + (170,), width=4, joint="curve")
# inner plate
inner = [(pcx-320, pcy-120), (pcx+320, pcy-150), (pcx+320, pcy+120), (pcx-320, pcy+150)]
gg.line(inner + [inner[0]], fill=CYAN + (90,), width=2)
# light bars (two vertical bars)
for sx in (-1, 1):
    bx = pcx + sx * 250
    bar = [(bx-22, pcy-155), (bx+22, pcy-155), (bx+22, pcy+165), (bx-22, pcy+165)]
    gd_bar = Image.new("RGBA", (W, H), (0,0,0,0))
    bd = ImageDraw.Draw(gd_bar)
    bd.polygon(bar, fill=CYAN + (28,), outline=CYAN + (190,))
    bd.line(bar + [bar[0]], fill=CYAN + (220,), width=4, joint="curve")
    glow = Image.alpha_composite(glow, gd_bar)
# corner keypoints
for px, py in plate:
    gg.ellipse([px-11, py-11, px+11, py+11], fill=(5, 18, 34, 255), outline=AMBER + (255,), width=4)
# center crosshair
gg.line([(pcx-40, pcy), (pcx+40, pcy)], fill=AMBER + (200,), width=3)
gg.line([(pcx, pcy-40), (pcx, pcy+40)], fill=AMBER + (200,), width=3)

# soft glow layer
glow_blur = glow.filter(ImageFilter.GaussianBlur(9))
base = Image.alpha_composite(base, glow_blur)
base = Image.alpha_composite(base, glow)

# ---- bottom title panel ----
panel = Image.new("RGBA", (W, H), (0, 0, 0, 0))
pd = ImageDraw.Draw(panel)
pd.rectangle([0, 2050, W, H], fill=(4, 12, 24, 150))
# accent line
pd.rectangle([150, 2075, 150+220, 2081], fill=AMBER + (255,))
base = Image.alpha_composite(base, panel)

def font(path, size):
    return ImageFont.truetype(path, size)
bold = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
reg = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
d = ImageDraw.Draw(base)

def text(xy, s, f, fill, spacing=0):
    if spacing == 0:
        d.text(xy, s, font=f, fill=fill)
    else:
        x, y = xy
        for ch in s:
            d.text((x, y), ch, font=f, fill=fill)
            x += d.textlength(ch, font=f) + spacing

# eyebrow
text((150, 2135), "ROBOMASTER  ·  AUTO-AIM  SYSTEM  DOSSIER", font(bold, 42), (120, 200, 230, 235), spacing=3)
# title
text((150, 2230), "从像素到命中", font(bold, 208), (245, 250, 255, 255))
# subtitle
text((150, 2520), "RoboMaster 自瞄系统全解析", font(bold, 104), (70, 220, 245, 255))
# third line
text((150, 2675), "第二阶段双模型设计 · 性能分析 · 答辩指南", font(reg, 58), (190, 208, 228, 255))
# info
text((150, 2790), "跃鹿战队算法组  ·  2026 年 12 月", font(reg, 44), (150, 172, 196, 255))
# bottom hairline
d.rectangle([150, 2905, W-150, 2908], fill=(90, 130, 170, 120))
# bottom tags
text((150, 2940), "OpenCV 传统视觉  ×  YOLO26-pose 混合检测  ×  旋转整车建模  ×  可复现证据链", font(reg, 34), (120, 150, 180, 255))
# page corner marks
for (ax, ay, sx, sy) in [(90,90,1,1),(W-90,90,-1,1),(90,H-90,1,-1),(W-90,H-90,-1,-1)]:
    pd2 = ImageDraw.Draw(base)
    pd2.line([(ax, ay), (ax+sx*60, ay)], fill=CYAN + (110,), width=3)
    pd2.line([(ax, ay), (ax, ay+sy*60)], fill=CYAN + (110,), width=3)

base.convert("RGB").save("/home/minsu/RM/hnurmvision_edu/deliverables/assets/cover.png", quality=95)
print("cover saved", base.size)
