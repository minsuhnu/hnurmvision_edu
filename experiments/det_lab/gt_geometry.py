"""Daedalus 训练靶 vehicle.glb 的装甲几何（离线 GT 投影用）。

只读解析 simulation/simulator/assets/vehicle.glb，把四块 *_ARMOR 节点 bake 到
vehicle 根坐标系，并导出：
  * 每块装甲板的 marker 平面（宽轴/高轴/法线/中心）——整板外角点用；
  * 每块装甲板的蓝色 / 红色 LED 灯条矩形（同样在 vehicle 根坐标系）——检测角点用。

坐标约定：
  * 与 simulator/src/training.rs 一致：vehicle 根坐标系 y 向上，root yaw 绕 +y；
  * 台账宽轴 = marker 四角的长边（±0.06688 m），高轴 = 短边（±0.02694 m），
    与 capture-audit 的 POSITION_O_planar_m 同一块 marker 几何（这里不使用 audit
    元数据，只用 glb 自身的 mesh 几何）。

导入 round13/gt_armor.py 的 glb 读取器（只读、无副作用），避免重复实现 GLB 解析。
"""
from __future__ import annotations

import struct
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
GLB = REPO / "simulation/simulator/assets/vehicle.glb"
sys.path.insert(0, str(REPO / "experiments/round13"))
import gt_armor as _glb  # noqa: E402  (只读的 glb 解析器)

ARMOR_ROOTS = ("1_ARMOR", "2_ARMOR", "3_ARMOR", "_ARMOR")


def _buffer(j, blob):
    _, _, length = struct.unpack("<III", blob[:12])
    off, chunks = 12, []
    while off < length:
        clen, ctype = struct.unpack("<II", blob[off:off + 8])
        off += 8
        chunks.append((ctype, blob[off:off + clen]))
        off += clen
    return chunks[1][1]


def _vertices(j, data, mesh_index):
    prim = j["meshes"][mesh_index]["primitives"][0]
    acc = j["accessors"][prim["attributes"]["POSITION"]]
    bv = j["bufferViews"][acc["bufferView"]]
    start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    stride = bv.get("byteStride", 12)
    out = np.zeros((acc["count"], 3))
    for k in range(acc["count"]):
        out[k] = struct.unpack_from("<fff", data, start + k * stride)
    return out


class ArmorGeometry:
    """一块装甲板在 vehicle 根坐标系中的几何。"""

    def __init__(self, name, center, ax, ay, normal,
                 half_width, half_height, bars):
        self.name = name
        self.center = center          # (3,) 板 marker 平面中心
        self.ax = ax                  # (3,) 单位宽轴（对应 plate 的 +x / 图像左右）
        self.ay = ay                  # (3,) 单位高轴（对应 plate 的 +y / 图像上下）
        self.normal = normal          # (3,) 单位法线（朝车外）
        self.half_width = half_width  # m
        self.half_height = half_height
        self.bars = bars              # {"blue": {"left":(p_top,p_bottom),"right":...}, "red":...}

    def plate_corners_local(self):
        """整板四角（TL,TR,BR,BL 的局部坐标，按宽轴/高轴正负）。"""
        c, ax, ay = self.center, self.ax, self.ay
        w, h = self.half_width, self.half_height
        return np.array([
            c - ax * w - ay * h,  # (-x,-y)
            c + ax * w - ay * h,  # (+x,-y)
            c + ax * w + ay * h,  # (+x,+y)
            c - ax * w + ay * h,  # (-x,+y)
        ])

    def bar_endpoints_local(self, color):
        """灯条端点（检测器角点语义）: 每色 4 个点，顺序 TL,TR,BR,BL（相对图像上下）。"""
        bars = self.bars[color]
        left, right = bars["left"], bars["right"]
        # 约定 +y 为图像“下”方向（与检测层 direction 指向下一致）。
        return np.array([left[0], right[0], right[1], left[1]])


def load_vehicle_geometry(glb_path: Path = GLB, verbose: bool = False):
    j = _glb.load_glb(str(glb_path))
    blob = open(glb_path, "rb").read()
    data = _buffer(j, blob)
    nodes = j["nodes"]
    parent = {}
    for i, n in enumerate(nodes):
        for c in n.get("children", []):
            parent[c] = i

    def world_tf(i):
        M = np.eye(4)
        cur = i
        while cur is not None:
            M = _glb._node_tr(nodes[cur]) @ M
            cur = parent.get(cur)
        return M

    names = {n.get("name", ""): i for i, n in enumerate(nodes)}
    out = []
    for root in ARMOR_ROOTS:
        ridx = names.get(root)
        if ridx is None:
            raise RuntimeError(f"vehicle.glb 缺少节点 {root}")
        # ---- marker 平面：4 个顶点 -> 中心 + 宽轴/高轴/法线 ----
        marker = names.get(root + "_MARKER")
        if marker is None:
            raise RuntimeError(f"vehicle.glb 缺少节点 {root}_MARKER")
        M = world_tf(marker)
        v = _vertices(j, data, nodes[marker]["mesh"])
        vh = np.concatenate([v, np.ones((len(v), 1))], axis=1)
        w = (M @ vh.T).T[:, :3]
        if len(w) != 4:
            raise RuntimeError(f"{root}_MARKER 顶点数 {len(w)} != 4")
        center = w.mean(axis=0)
        # 两条对边向量里较长者为宽轴；较短者为高轴。
        e02 = w[2] - w[0]
        e01 = w[1] - w[0]
        e13 = w[3] - w[1]
        if np.linalg.norm(e02) < 1e-6:
            e02 = w[3] - w[1]
        if np.linalg.norm(e01) < 1e-6:
            e01 = w[2] - w[0]
        if np.linalg.norm(e02) >= np.linalg.norm(e01):
            long_e, short_e = e02, e01
        else:
            long_e, short_e = e01, e13 if np.linalg.norm(e13) > 1e-6 else e02
        ax = long_e / np.linalg.norm(long_e)
        ay = short_e - ax * float(short_e @ ax)
        ay /= np.linalg.norm(ay)
        normal = np.cross(ax, ay)
        normal /= np.linalg.norm(normal)
        # 让法线朝车外：装甲中心相对 vehicle 原点（或 root 节点 x 轴）判断。
        if float(normal @ (center - np.zeros(3))) < 0:
            normal = -normal
        half_width = float(np.abs((w - center) @ ax).max())
        half_height = float(np.abs((w - center) @ ay).max())

        # ---- LED 灯条：L_L / L_R（蓝），L_L_RED / L_R_RED（红）----
        bars = {}
        for color, suffix in (("blue", ""), ("red", "_RED")):
            cur = {}
            for side in ("L", "R"):
                node_name = f"{root}_L_{side}{suffix}"
                ni = names.get(node_name)
                if ni is None:
                    raise RuntimeError(f"vehicle.glb 缺少节点 {node_name}")
                Mi = world_tf(ni)
                vi = _vertices(j, data, nodes[ni]["mesh"])
                wh = np.concatenate([vi, np.ones((len(vi), 1))], axis=1)
                wi = (Mi @ wh.T).T[:, :3]
                rel = wi - center
                u = rel @ ax   # 宽轴坐标
                vv = rel @ ay  # 高轴坐标
                # 灯条矩形：x 取中值，y 取上下极值；端点位于灯条中心线上。
                x_mid = float((u.min() + u.max()) * 0.5)
                y_top, y_bot = float(vv.min()), float(vv.max())
                top = center + ax * x_mid + ay * y_top
                bottom = center + ax * x_mid + ay * y_bot
                cur["left" if side == "L" else "right"] = (top, bottom)
            bars[color] = cur
        out.append(ArmorGeometry(root, center, ax, ay, normal,
                                 half_width, half_height, bars))
        if verbose:
            print(f"{root}: center={np.round(center, 4)} half_w={half_width*1000:.2f}mm "
                  f"half_h={half_height*1000:.2f}mm normal={np.round(normal, 3)}")
    return out


if __name__ == "__main__":
    for a in load_vehicle_geometry(verbose=True):
        for color in ("blue", "red"):
            b = a.bar_endpoints_local(color)
            print(f"  {a.name} {color} bar endpoints (vehicle root):")
            print(np.round(b, 4))
