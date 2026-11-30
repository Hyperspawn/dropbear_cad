"""Put the real hand on the CAD model in place of the servo bank at the end of each arm.

usage: python tools/fit_hand.py            (after tools/bl_export_hand.py and tools/fit_rig.py)
       python tools/fit_hand.py --hi-only  only rewrite the full-resolution render copies in data/robot/mesh_hi/

The CAD (USD) ends each arm in a bank of eight MG995 servos on the wrist-roll link.  The rigged Blender model has the
hand that replaces it.  This carries that hand from the rig's rest frame into the CAD through the forearm's fit
(data/rig_fit.json), thins it to a workable size, and writes it as the mesh of the wrist-roll body, so the shell
generator, the clearance audit and the renders all see the hand.  The servo-bank meshes are kept in
data/robot/mesh_servo/ and the original body list in data/robot/bodies_servo.json.
"""
import os, sys, json, shutil
import numpy as np
import fast_simplification

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "data", "robot")
fit = json.load(open(os.path.join(ROOT, "data", "rig_fit.json")))["bodies"]
if not os.path.exists(os.path.join(DATA, "bodies_servo.json")):
    shutil.copy2(os.path.join(DATA, "bodies.json"), os.path.join(DATA, "bodies_servo.json"))
bodies = json.load(open(os.path.join(DATA, "bodies.json")))
os.makedirs(os.path.join(DATA, "mesh_servo"), exist_ok=True)
TARGET = 260000        # triangles per hand
HI_ONLY = "--hi-only" in sys.argv

for side, tag in (("LH", "A"), ("RH", "B")):          # the rig's +X arm is the robot's left
    body = side + "_shoulder_ex_al_interface_1"
    fore = side + "_6mm_bearing__4__1"
    d = np.load(os.path.join(ROOT, "data", "hand", f"hand_{tag}.npz"))
    V, F, PID, parts = d["verts"].astype(np.float64), d["faces"], d["part_id"], [str(p) for p in d["parts"]]
    R, t = np.array(fit[fore]["R"]), np.array(fit[fore]["t"])
    Vc = (V - t) @ R                                   # rig rest -> CAD world (x_rig = R x_cad + t)
    T = np.array(bodies[body]["T_world"])
    Vl = (Vc - T[:3, 3]) @ T[:3, :3]                   # -> body-local
    # full-resolution copy for the renders (tools/bl_build_base.py prefers mesh_hi/ when it has a body)
    os.makedirs(os.path.join(DATA, "mesh_hi"), exist_ok=True)
    np.savez_compressed(os.path.join(DATA, "mesh_hi", body + ".npz"), verts=Vl.astype(np.float32), faces=F.astype(np.int32),
                        part_id=PID, parts=np.array(parts))
    if HI_ONLY:
        print(body, "mesh_hi written:", len(Vl), "verts")
        continue
    # thin each part on its own so the part ids survive (this lighter mesh is what the generator and the audits use)
    oV, oF, oP, n0 = [], [], [], 0
    for pid in range(len(parts)):
        f = F[PID == pid]
        if len(f) == 0:
            continue
        used, inv = np.unique(f, return_inverse=True)
        v = Vl[used].astype(np.float32); f = inv.reshape(-1, 3).astype(np.int32)
        ratio = 1.0 - TARGET / len(F)
        if ratio > 0.05 and len(f) > 2000:
            v, f = fast_simplification.simplify(v, f, target_reduction=float(ratio))
        oV.append(v); oF.append(f + n0); oP.append(np.full(len(f), pid, np.int16)); n0 += len(v)
    V2, F2, P2 = np.concatenate(oV), np.concatenate(oF), np.concatenate(oP)
    src = os.path.join(DATA, "mesh", body + ".npz")
    keep = os.path.join(DATA, "mesh_servo", body + ".npz")
    if not os.path.exists(keep):
        shutil.copy2(src, keep)
    np.savez_compressed(src, verts=V2.astype(np.float32), faces=F2.astype(np.int32), part_id=P2, parts=np.array(parts))
    b = bodies[body]
    b["parts"] = parts; b["n_verts"] = int(len(V2)); b["n_faces"] = int(len(F2))
    b["bbox_local"] = [V2.min(0).tolist(), V2.max(0).tolist()]
    b["note"] = "hand from the rigged model (tools/fit_hand.py); the servo bank it replaces is in mesh_servo/"
    w = V2 @ T[:3, :3].T + T[:3, 3]
    print(f"{body}: {len(V)} -> {len(V2)} verts, {len(F2)} faces; world x {w[:, 0].min():.3f}..{w[:, 0].max():.3f} "
          f"y {w[:, 1].min():.3f}..{w[:, 1].max():.3f} z {w[:, 2].min():.3f}..{w[:, 2].max():.3f}")
if not HI_ONLY:
    json.dump(bodies, open(os.path.join(DATA, "bodies.json"), "w"), indent=1)
    print("bodies.json updated")
