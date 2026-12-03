"""Offline ground-truth armour reconstruction for the Daedalus training scene.

Reads simulation/simulator/assets/vehicle.glb, bakes the four *_ARMOR meshes into the
vehicle root frame, and rebuilds their world pose at an arbitrary simulation time using
the target motion that src/training.rs::pose_at prescribes.  Used only for offline
diagnosis of recorded runs; never linked into the online control path.
"""
import json
import struct
import numpy as np

GLB = "/home/minsu/RM/hnurmvision_edu/simulation/simulator/assets/vehicle.glb"


def _qmat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _node_tr(n):
    if "matrix" in n:
        return np.array(n["matrix"], dtype=float).reshape(4, 4).T
    M = np.eye(4)
    if "translation" in n:
        M[:3, 3] = n["translation"]
    R = np.eye(4)
    if "rotation" in n:
        R[:3, :3] = _qmat(n["rotation"])
    S = np.eye(4)
    if "scale" in n:
        S[:3, :3] = np.diag(n["scale"])
    return M @ R @ S


def load_glb(path=GLB):
    blob = open(path, "rb").read()
    _, _, length = struct.unpack("<III", blob[:12])
    off = 12
    chunks = []
    while off < length:
        clen, ctype = struct.unpack("<II", blob[off:off + 8])
        off += 8
        chunks.append((ctype, blob[off:off + clen]))
        off += clen
    return json.loads(chunks[0][1].decode("utf-8"))


class VehicleModel:
    def __init__(self, path=GLB):
        self.j = j = load_glb(path)
        self.nodes = j["nodes"]
        self.parent = {}
        for i, n in enumerate(self.nodes):
            for c in n.get("children", []):
                self.parent[c] = i
        self.armors = []
        for i, n in enumerate(self.nodes):
            name = n.get("name", "")
            if name.endswith("_ARMOR") and n.get("mesh") is not None:
                self.armors.append(self._armor_geometry(i, name))
        assert len(self.armors) == 4, len(self.armors)

    def _compose(self, i):
        M = np.eye(4)
        cur = i
        while cur is not None:
            M = _node_tr(self.nodes[cur]) @ M
            cur = self.parent.get(cur)
        return M

    def _vertices(self, mesh_index):
        j = self.j
        prim = j["meshes"][mesh_index]["primitives"][0]
        acc = j["accessors"][prim["attributes"]["POSITION"]]
        bv = j["bufferViews"][acc["bufferView"]]
        blob = open(GLB, "rb").read()
        _, _, length = struct.unpack("<III", blob[:12])
        off = 12
        chunks = []
        while off < length:
            clen, ctype = struct.unpack("<II", blob[off:off + 8])
            off += 8
            chunks.append((ctype, blob[off:off + clen]))
            off += clen
        data = chunks[1][1]
        start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        stride = bv.get("byteStride", 12)
        out = np.zeros((acc["count"], 3))
        for k in range(acc["count"]):
            out[k] = struct.unpack_from("<fff", data, start + k * stride)
        return out

    def _armor_geometry(self, node_index, name):
        n = self.nodes[node_index]
        local = np.eye(4)
        cur = node_index
        while cur is not None:
            local = _node_tr(self.nodes[cur]) @ local
            p = self.parent.get(cur)
            if p is None:
                break
            cur = p
        v = self._vertices(n["mesh"])
        vh = np.concatenate([v, np.ones((len(v), 1))], axis=1)
        world = (local @ vh.T).T[:, :3]
        center = world.mean(axis=0)
        normal = local[:3, 0].copy()
        normal /= np.linalg.norm(normal)
        # in-plane axes: local Y = width, local Z = height
        axis_w = local[:3, 1].copy()
        axis_w /= np.linalg.norm(axis_w)
        axis_h = np.cross(normal, axis_w)
        axis_h /= np.linalg.norm(axis_h)
        rel = world - center
        hw = np.abs(rel @ axis_w).max()
        hh = np.abs(rel @ axis_h).max()
        # thickness along normal
        ht = np.abs(rel @ normal).max()
        return {
            "name": name,
            "center": center,
            "normal": normal,
            "axis_w": axis_w,
            "axis_h": axis_h,
            "half_w": hw,
            "half_h": hh,
            "half_t": ht,
            "verts": world,
        }


def target_pose(kind, t, targets_x=-6.5, targets_y=0.0, amplitude=0.5, period=np.pi,
                omega=2.0):
    """Mirror of src/training.rs::pose_at for the selected (non-parked) target."""
    x, y, z = targets_x, targets_y, 0.0
    if kind == 1:
        z += amplitude * np.sin(2 * np.pi * t / period)
    angle = np.pi / 2
    if kind == 2:
        angle += omega * t
    return np.array([x, y, z]), angle


def rot_y(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def armor_world(model, root_pos, root_yaw):
    R = rot_y(root_yaw)
    out = []
    for a in model.armors:
        out.append({
            "name": a["name"],
            "center": root_pos + R @ a["center"],
            "normal": R @ a["normal"],
            "axis_w": R @ a["axis_w"],
            "axis_h": R @ a["axis_h"],
            "half_w": a["half_w"],
            "half_h": a["half_h"],
        })
    return out
