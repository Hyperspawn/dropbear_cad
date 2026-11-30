"""Shared CAD helpers for the final-actuator redesign (tools/cad_redesign.py, tools/cad_sweep.py, tools/fea_parts.py).

Units: metres in every array (the robot data's units); millimetres only in names ending _mm and in the motor tables.
"""
from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data/robot"
FIT = ROOT / "out/actuators/fit.json"
import sys  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paths import DATASHEETS as WEB, FRAMES_JSON, MOTIONS, WBC  # noqa: E402,F401  (WEB: the motor datasheets)

# ---------------------------------------------------------------- motors, from the MyActuator drawings (WEB/*.json)
# profile: (diameter, axial length) segments from the output face backward; flange: output flange bolt circle;
# mount: housing-face bolt circle on the output side (where the motor is bolted to its bracket); all mm.
MOTORS = {
    "X8-120": dict(sheet="x8-120details.json", mass_kg=1.40,
                   profile=[(64.0, 3.0), (96.0, 73.0)],
                   flange=dict(pcd=55.0, n=12, d_tap=4.0, bolt="M4", dowel_n=2, dowel_d=4.0, start_deg=15.0),
                   mount=dict(s=3.0, pcd=88.0, n=10, bolt="M3", pins=2, pin_d=5.0, start_deg=22.5),
                   bore=12.6),
    "X6-60": dict(sheet="x6-60details.json", mass_kg=0.82,
                  profile=[(53.0, 3.0), (80.0, 64.5)],
                  flange=dict(pcd=44.0, n=12, d_tap=4.0, bolt="M4", dowel_n=0, dowel_d=0.0, start_deg=15.0),
                  mount=dict(s=3.0, pcd=72.5, n=10, bolt="M3", pins=2, pin_d=5.0, start_deg=22.5),
                  bore=8.6),
    "X10-200": dict(sheet="x10-200-details.json", mass_kg=1.64,
                    profile=[(85.0, 2.0), (107.0, 7.5), (124.0, 54.0)],
                    flange=dict(pcd=72.0, n=12, d_tap=5.0, bolt="M5", dowel_n=3, dowel_d=4.0, start_deg=15.0),
                    mount=dict(s=9.5, pcd=116.5, n=16, bolt="M4", pins=0, pin_d=0.0, start_deg=11.25),
                    bore=12.0),
}
CLEAR = {"M3": 3.4, "M4": 4.5, "M5": 5.5}          # clearance hole diameters [mm]
HEAD = {"M3": 5.8, "M4": 7.5, "M5": 9.0}           # socket-head counterbore diameters [mm]
CLASS = {0: "printed", 1: "aluminium", 2: "motor", 3: "steel", 4: "hand"}
LEGACY = re.compile(r"^(flank|calf_skin|calf_cover|handle)")   # cosmetic skins the panels replace


def classify(part: str) -> str:
    p = part.lower()
    if p.startswith("aero_"):
        return "hand"
    if "rmd" in p or ("rotor" in p and "bracket" not in p) or "rotot" in p or "stator" in p or "nema" in p \
            or "mg99" in p or p.startswith("act_") or re.match(r"stepper(_|$)", p):
        return "motor"
    if "2020" in p or "_al_" in p or "aluminum" in p or "aluminium" in p or "100m" in p:
        return "aluminium"
    if ("bearing" in p and "adapter" not in p and "block" not in p and "mount" not in p) or "rod" in p \
            or "screw" in p or "shaft" in p or "ujoint" in p or "u_joint" in p:
        return "steel"
    return "printed"


def profile_len(model: str) -> float:
    return sum(L for _, L in MOTORS[model]["profile"]) / 1000.0


def load_parts(data: Path = DATA, world: bool = True):
    """bodies.json and {(body, part): trimesh (world frame at the CAD rest pose, or body frame)}. Cached in .tmp/."""
    import pickle

    bodies = json.loads((data / "bodies.json").read_text(encoding="utf-8"))
    stamp = max(f.stat().st_mtime for f in (data / "mesh").glob("*.npz"))
    cache = ROOT / ".tmp" / f"parts_{data.name}_{'w' if world else 'b'}.pkl"
    if cache.exists() and cache.stat().st_mtime > stamp:
        raw = pickle.loads(cache.read_bytes())
        return bodies, {k: trimesh.Trimesh(v, f, process=False) for k, (v, f) in raw.items()}
    parts = _load_parts(data, bodies, world)
    cache.parent.mkdir(exist_ok=True)
    cache.write_bytes(pickle.dumps({k: (np.asarray(m.vertices), np.asarray(m.faces)) for k, m in parts.items()}))
    return bodies, parts


def _load_parts(data, bodies, world):
    parts = {}
    for b, info in bodies.items():
        f = data / "mesh" / f"{b}.npz"
        if not f.exists():
            continue
        z = np.load(f)
        v = z["verts"].astype(np.float64)
        if world:
            T = np.asarray(info["T_world"])
            v = v @ T[:3, :3].T + T[:3, 3]
        for i, name in enumerate(z["parts"]):
            fi = z["faces"][z["part_id"] == i]
            if len(fi):
                parts[(b, str(name))] = trimesh.Trimesh(v, fi, process=True)
    return parts


def slots():
    return [r for r in json.loads(FIT.read_text(encoding="utf-8")) if "error" not in r]


def frame(anchor, axis):
    """Orthonormal (u, w, axis) around a motor axis."""
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    u = np.cross(axis, [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u)
    return u, np.cross(axis, u), axis


def in_profile(points, anchor, axis, s_out, back, model, grow_mm=0.0, shift=0.0):
    """Depth [m] each point sits inside the motor's turned profile (<= 0: outside). ``shift`` moves the whole motor
    along ``back`` (positive = toward its back) from the slot's output face; ``grow_mm`` inflates it (clearance)."""
    axis = np.asarray(axis, float)
    d = np.asarray(points) - anchor
    s = (d @ axis - s_out) * back - shift          # 0 at the (shifted) output face, + toward the back
    r = np.linalg.norm(d - np.outer(d @ axis, axis), axis=1)
    g = grow_mm / 1000.0
    depth = np.full(len(points), -1.0)
    s0 = 0.0
    for dia, L in MOTORS[model]["profile"]:
        s1 = s0 + L / 1000.0
        R = dia / 2000.0 + g
        inside = (s > s0 - g) & (s < s1 + g) & (r < R)
        dd = np.minimum.reduce([R - r, s - (s0 - g), (s1 + g) - s])
        depth = np.where(inside, np.maximum(depth, dd), depth)
        s0 = s1
    return depth


def hits(parts, slot, model, shift=0.0, own=None, grow_mm=0.0, skip_legacy=True):
    """Every part (not the slot's own motor) with points inside the new motor: [(key, class, depth_mm)]."""
    own = set(own or [tuple(x) for x in slot["own_parts"]])
    anchor, axis = np.asarray(slot["anchor"]), np.asarray(slot["axis"])
    out = []
    for key, m in parts.items():
        if key in own or (skip_legacy and LEGACY.search(key[1])):
            continue
        if np.linalg.norm(m.bounds.mean(0) - anchor) > 0.3:
            continue
        q = np.vstack([m.vertices, m.triangles_center])
        dep = in_profile(q, anchor, axis, slot["out_face_s"], slot["back"], model, grow_mm, shift)
        if (dep > 0.0002).any():
            out.append((key, classify(key[1]), round(float(dep.max()) * 1000, 1)))
    out.sort(key=lambda h: -h[2])
    return out


# ------------------------------------------------------------------ the ankle tie rods, placed by their end points
RODS = {"{s}_290mm_tie_rod_v1_1": ("{s}_Revolute112", "{s}_Revolute117"),     # rod: (top pin on the crank, ball on the foot)
        "{s}_210mm_tie_rod_v1_1": ("{s}_Revolute111", "{s}_Revolute115")}


def _rot_between(u, v):
    w = np.cross(u, v)
    s, c = np.linalg.norm(w), float(np.dot(u, v))
    if s < 1e-12:
        return np.eye(3) if c > 0 else -np.eye(3)
    k = w / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + s * K + (1 - c) * K @ K


class RodPlacer:
    """The simulator closes each ankle linkage with the rod's top pin outside the articulation, so a rod is free to
    spin about its own length (the recordings show up to 180 deg): harmless for a straight rod, wrong for a rod whose
    CAD changed (the 210 mm rod tilts when ankle motor B moves out). This places every tie rod from its end points
    instead: the top pin on its crank (plus the ankle-B offset, out/cad/redesign.json ankle_b_offset) and the ball on
    the foot, its eye turned to the crank's pin axis. T_rest: body -> 4x4 at the CAD rest pose."""

    def __init__(self, T_rest: dict, redesign: dict | None = None):
        fr = json.loads(FRAMES_JSON.read_text(encoding="utf-8"))["joints"]
        off = {}
        ab = (redesign or {}).get("ankle_b_offset")
        if ab:
            for sl in redesign["slots"]:
                if sl["joint"].endswith("_Revolute81") and sl.get("ankle_b_offset_mm"):
                    side = sl["joint"][:2]
                    off[f"{side}_Revolute111"] = -np.asarray(sl["frame"]["R"])[:, 2] * sl["ankle_b_offset_mm"] / 1000.0
        self.rods = []
        for side in ("LL", "RL"):
            for rod_t, (jt, jb) in RODS.items():
                rod, jt, jb = rod_t.format(s=side), jt.format(s=side), jb.format(s=side)
                if rod not in T_rest or jt not in fr or jb not in fr:
                    continue
                tp, bp = fr[jt]["body0"], fr[jb]["body1"]
                top = np.asarray(fr[jt]["anchor0_w"]) + off.get(jt, 0.0)
                bot = np.asarray(fr[jb]["anchor0_w"])
                ax_w = np.asarray(fr[jt].get("axis0_w") or [0, 1, 0], float)
                Tt, Tb = np.asarray(T_rest[tp]), np.asarray(T_rest[bp])
                u0 = (top - bot) / np.linalg.norm(top - bot)
                e0 = ax_w - (ax_w @ u0) * u0
                self.rods.append(dict(rod=rod, tp=tp, bp=bp,
                                      lt=(np.linalg.inv(Tt) @ np.append(top, 1))[:3],
                                      lb=(np.linalg.inv(Tb) @ np.append(bot, 1))[:3],
                                      a_loc=Tt[:3, :3].T @ ax_w, u0=u0, e0=e0 / np.linalg.norm(e0),
                                      c0=(top + bot) / 2, T0=np.asarray(T_rest[rod])))

    def apply(self, TB: dict) -> dict:
        """TB: body -> 4x4 world pose (the simulator's); rod bodies are replaced in place."""
        for r in self.rods:
            if r["tp"] not in TB or r["bp"] not in TB:
                continue
            Tt, Tb = TB[r["tp"]], TB[r["bp"]]
            top = Tt[:3, :3] @ r["lt"] + Tt[:3, 3]
            bot = Tb[:3, :3] @ r["lb"] + Tb[:3, 3]
            u = (top - bot) / np.linalg.norm(top - bot)
            Rm = _rot_between(r["u0"], u)
            e1 = Rm @ r["e0"]
            a = Tt[:3, :3] @ r["a_loc"]
            e2 = a - (a @ u) * u
            n2 = np.linalg.norm(e2)
            if n2 > 1e-9:
                e2 = e2 / n2
                ang = np.arctan2(np.dot(np.cross(e1, e2), u), np.dot(e1, e2))
                K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
                Rm = (np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K) @ Rm
            M = np.eye(4)
            M[:3, :3] = Rm
            M[:3, 3] = (top + bot) / 2 - Rm @ r["c0"]
            TB[r["rod"]] = M @ r["T0"]
        return TB
