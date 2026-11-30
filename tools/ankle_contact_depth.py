r"""How deep the ankle tie rods reach into the X6-60s, at the frames tools/cad_sweep.py flagged (out/cad/ankle_final):
the overlap's extent along the motor axis (z from the old output face) and radius. Prints one line per pair.

    python tools/ankle_contact_depth.py
"""
import json
import sys
from pathlib import Path

import numpy as np
from manifold3d import Manifold, Mesh
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

ROOT = C.ROOT
sw = json.loads((ROOT / "out/cad/ankle_final/sweep.json").read_text(encoding="utf-8"))
red = {s["joint"]: s for s in json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))["slots"]}
bodies, parts = C.load_parts(ROOT / "data/robot_final2", world=False)


def pose(motion, frame):
    z = np.load(C.MOTIONS / motion / "rollout.npz", allow_pickle=True)
    names = [str(x) for x in z["body_names"]]
    P, Q = z["body_pos_w"][frame], z["body_quat_w"][frame]
    T = {}
    for i, n in enumerate(names):
        M = np.eye(4)
        M[:3, :3] = Rot.from_quat(Q[i][[1, 2, 3, 0]]).as_matrix()
        M[:3, 3] = P[i]
        T[n] = M
    return T


def solid(key, T):
    tm = parts[key]
    v = (np.asarray(tm.vertices) @ T[:3, :3].T + T[:3, 3]) * 1000
    return Manifold(Mesh(vert_properties=v.astype(np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))


for p in sw["pairs"]:
    if "ACT_X6-60" not in p["a"] + p["b"]:
        continue
    w = p["worst"]
    a = tuple(p["a"].split("/", 1))
    b = tuple(p["b"].split("/", 1))
    motor = a if "ACT_" in a[1] else b
    rod = b if motor is a else a
    T = pose(w["motion"], w["frame"])
    inter = solid(motor, T[motor[0]]) ^ solid(rod, T[rod[0]])
    me = inter.to_mesh()
    pts = np.asarray(me.vert_properties[:, :3]) / 1000.0
    jn = motor[1].split("ACT_X6-60_")[1]
    fr = red[jn]["frame"]
    # motor frame at this pose: the slot frame rides on the stator body
    Tb_rest = np.asarray(bodies[motor[0]]["T_world"])
    Tb = T[motor[0]]
    O = np.asarray(fr["O_m"])
    R = np.asarray(fr["R"])
    Ol = np.linalg.inv(Tb_rest) @ np.append(O, 1)
    Rl = Tb_rest[:3, :3].T @ R
    Ow = (Tb @ Ol)[:3]
    Rw = Tb[:3, :3] @ Rl
    q = (pts - Ow) @ Rw * 1000
    r = np.hypot(q[:, 0], q[:, 1])
    print(p["a"][-40:], "x", p["b"][-40:], w, "overlap z %.1f..%.1f mm (face %.1f, motor back %.1f), r %.1f..%.1f" % (
        q[:, 2].min(), q[:, 2].max(), red[jn]["output_face_mm"], red[jn]["output_face_mm"] + 67.5, r.min(), r.max()))
