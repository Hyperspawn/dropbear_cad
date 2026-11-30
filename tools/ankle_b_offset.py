r"""Move ankle motor B (the X6-60 at Revolute81) and everything it drives outboard, clear of the 290 mm tie rod.

Why: the 290 mm rod (driven by ankle motor A's crank) runs down past motor B's back. The X6-60 is 16 mm longer than
the X8 Pro it replaces, and with the simulator's recorded poses (dropbear-wbc logs/web_motions, 17 motions; each tie rod
placed from its end points, cadlib.RodPlacer) the rod passes up to 2.9 mm (left) / 5.7 mm (right) into its back while
walking (exact solids: 414 / 613 mm3; tools/ankle_shift_study.py). No catalogue motor short enough has the ankle's
torque and speed, so the drive moves out: 10 mm leaves 6.9 mm (left) / 3.6 mm (right).

What moves (each body's local mesh is rewritten, so every tool that poses the robot picks it up):
* the X6-60 (calf body) and the outboard sensor arm on the crank axis (bearing_sensor_adapter + arm), DELTA along
  the motor axis toward its output;
* the crank body (the 7075 crank and the motor's output flange), the same;
* the motor's printed plate (motor_calf_exal_mount_2): swept from where it was (clamped on the two 2020 rails) to
  where the motor now is, so a solid standoff bridges the gap; minus the motor's exact envelope (radially grown 0.8 mm;
  the bolt seat on the housing face stays), minus the crank's swept volume (+1 mm), minus every other part of the calf;
* printed calf parts the moved motor or crank now run into are cut (0.8 / 1.0 mm clearance), aluminium is reported;
* the 210 mm tie rod: its top end rides on the crank, so it moves DELTA sideways; the rod tilts about its bottom ball
  and is lengthened to keep the linkage the same (well under 0.1 mm at 10 mm: rod ends are threaded).

    python tools/ankle_b_offset.py [delta_mm]     (default 10; re-runnable: starts from the backup)
"""
from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, OpType

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402
import cad_redesign as R  # noqa: E402

DATA = C.ROOT / "data/robot_final2"
BACKUP = C.ROOT / "data/robot_final2_pre_ankle_b"        # the redesign's output before this step (made once)
OUT = C.ROOT / "out/cad"
FRAMES = C.FRAMES_JSON
LEGACY = ("calf_skin", "calf_cover")                     # old cosmetic skins: the panels replace them
DELTA = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0


def load_body(b):
    z = np.load(BACKUP / "mesh" / f"{b}.npz")
    names = [str(x) for x in z["parts"]]
    out = {}
    for i, nm in enumerate(names):
        fi = z["faces"][z["part_id"] == i]
        used = np.unique(fi)
        remap = -np.ones(len(z["verts"]), np.int64)
        remap[used] = np.arange(len(used))
        out[nm] = trimesh.Trimesh(z["verts"][used].astype(np.float64), remap[fi], process=False)
    return names, out


def save_body(b, names, meshes, bodies):
    V, F, P = [], [], []
    nv = 0
    for i, nm in enumerate(names):
        tm = meshes[nm]
        V.append(np.asarray(tm.vertices))
        F.append(np.asarray(tm.faces) + nv)
        P.append(np.full(len(tm.faces), i))
        nv += len(tm.vertices)
    np.savez_compressed(DATA / "mesh" / f"{b}.npz", verts=np.vstack(V).astype(np.float32), faces=np.vstack(F),
                        part_id=np.concatenate(P).astype(np.int32), parts=np.asarray(names))
    bodies[b]["n_verts"], bodies[b]["n_faces"] = int(nv), int(sum(len(x) for x in F))


def to_world_mm(tm, T):
    return trimesh.Trimesh((np.asarray(tm.vertices) @ T[:3, :3].T + T[:3, 3]) * 1000.0, tm.faces, process=False)


def to_local(tm_mm, T):
    Ti = np.linalg.inv(T)
    return trimesh.Trimesh((np.asarray(tm_mm.vertices) / 1000.0) @ Ti[:3, :3].T + Ti[:3, 3], tm_mm.faces, process=False)


def mf(tm):
    return R.to_manifold(tm)


def main() -> int:  # noqa: C901
    if not BACKUP.exists():
        shutil.copytree(DATA, BACKUP)
        shutil.copy2(OUT / "redesign.json", BACKUP / "redesign.json")
        print("backup:", BACKUP)
    red = json.loads((BACKUP / "redesign.json").read_text(encoding="utf-8"))
    bodies = json.loads((BACKUP / "bodies.json").read_text(encoding="utf-8"))
    frames = json.loads(FRAMES.read_text(encoding="utf-8"))["joints"]
    joints = {j["name"]: j for j in json.loads((DATA / "joints.json").read_text(encoding="utf-8"))}
    summary = {"delta_mm": DELTA, "sides": {}}
    (OUT / "parts" / "ankle_b_offset").mkdir(parents=True, exist_ok=True)
    for side in ("LL", "RL"):
        jn = f"{side}_Revolute81"
        slot = next(s for s in red["slots"] if s["joint"] == jn)
        calf, crank = slot["stator_body"], slot["output_body"]
        rod = f"{side}_210mm_tie_rod_v1_1"
        Rf = np.asarray(slot["frame"]["R"])                 # slot frame (world, rest): z toward the motor's back
        Of = np.asarray(slot["frame"]["O_m"])
        a = -Rf[:, 2]                                       # toward the output face (outboard)
        d_mm = a * DELTA
        sf = R.SlotFrame.__new__(R.SlotFrame)               # world (m) <-> slot (mm) with the stored frame
        sf.R, sf.O, sf.ez = Rf, Of, Rf[:, 2]
        Tc, Tk, Tr = (np.asarray(bodies[b]["T_world"]) for b in (calf, crank, rod))
        log = []

        # ---------------------------------------------------------------- calf body
        cnames, cm = load_body(calf)
        motor_nm = f"ACT_X6-60_{jn}"
        mount_nm = slot["mount_part"]["part"]
        sensor = [n for n in cnames if n.startswith("bearing_sensor_adapter")
                  and np.median(sf.to_slot(to_world_mm(cm[n], Tc).vertices / 1000.0)[:, 2]) < 0]
        W = {n: to_world_mm(cm[n], Tc) for n in cnames}          # world mm
        for n in [motor_nm] + sensor:
            W[n] = W[n].copy()
            W[n].apply_translation(d_mm)
        # crank body, moved
        knames, km = load_body(crank)
        KW = {n: to_world_mm(km[n], Tk) for n in knames}
        for n in knames:
            KW[n].apply_translation(d_mm)
        # in the slot frame (mm): motor envelope at its new place, crank swept volume
        shift_new = slot["output_face_mm"] - DELTA
        env_bolt = R.section_env("X6-60", shift_new, R.CLR, front=False)       # radial clearance, bolt seat kept
        env_full = R.section_env("X6-60", shift_new, R.CLR, front=True)
        j = joints.get(jn, {})
        lo, hi = float(j.get("lower", -180.0)), float(j.get("upper", 180.0))
        rng = hi - lo
        angs = np.arange(0, 360, 3.0) if (rng >= 300 or rng <= 0) else \
            np.unique(np.concatenate([np.arange(-rng, rng + 0.1, 2.0), [0.0]]))
        crank_slot = [mf(trimesh.Trimesh(sf.to_slot(KW[n].vertices / 1000.0), KW[n].faces, process=False)) for n in knames]
        crank_slot = [x for x in crank_slot if x is not None]
        sw = R.swept(crank_slot, angs, R.SWEEP_CLR, (-80.0, 30.0), 90.0)

        def slot_mf(tm_mm):
            return mf(trimesh.Trimesh(sf.to_slot(tm_mm.vertices / 1000.0), tm_mm.faces, process=False))

        def from_slot(m):
            t = R.to_trimesh(m)
            return trimesh.Trimesh(sf.to_world(t.vertices) * 1000.0, t.faces, process=False)

        # the plate, swept from its old place to the new one
        base = slot_mf(W[mount_nm])
        n_steps = max(2, int(np.ceil(DELTA / 0.25)))      # 0.25 mm steps: a rounded edge leaves no visible ridges
        copies = [base.translate([0.0, 0.0, -DELTA * k / n_steps]) for k in range(n_steps + 1)]
        plate = Manifold.batch_boolean(copies, OpType.Add)
        others = []
        for n in cnames:
            if n in (mount_nm, motor_nm) or n.startswith(LEGACY):
                continue
            m = slot_mf(W[n])
            if m is not None:
                others.append(m)
        clear_others = Manifold.batch_boolean(others, OpType.Add) if others else Manifold()
        plate = plate - env_bolt - sw - clear_others
        plate, dropped, npieces = R.keep_pieces(plate)
        plate = plate.simplify(0.01)      # the stacked copies leave ~300k sliver triangles (hairlines in a render): 10 um
        vol0, vol1 = base.volume(), plate.volume()
        W[mount_nm] = from_slot(plate)
        log.append(f"{mount_nm}: swept {DELTA:.0f} mm outboard into a standoff; {vol0/1000:.1f} -> {vol1/1000:.1f} cm3 "
                   f"({(vol1 - vol0)/1000*1.24:+.0f} g PLA), {npieces} piece(s)")
        W[mount_nm].export(OUT / "parts" / "ankle_b_offset" / f"{calf}__{mount_nm}.stl")       # world mm, like the rest
        # printed parts the moved motor / crank now run into
        cuts, conflicts = [], []
        moved = {mount_nm, motor_nm, *sensor}
        for n in cnames:
            if n in moved or n.startswith(LEGACY):
                continue
            m = slot_mf(W[n])
            if m is None:
                continue
            hit = (m ^ env_full).volume() + (m ^ sw).volume()
            if hit < 0.5:
                continue
            cls = C.classify(n)
            if cls == "printed":
                m2, _d, _n = R.keep_pieces(m - env_full - sw)
                m2 = m2.simplify(0.01)
                cuts.append({"part": n, "removed_mm3": round(m.volume() - m2.volume(), 1)})
                W[n] = from_slot(m2)
                W[n].export(OUT / "parts" / "ankle_b_offset" / f"{calf}__{n}.stl")
            else:
                conflicts.append({"part": n, "class": cls, "overlap_mm3": round(hit, 1)})
        for n in cnames:
            cm[n] = to_local(W[n], Tc)
        save_body(calf, cnames, cm, bodies)
        for n in knames:
            km[n] = to_local(KW[n], Tk)
        save_body(crank, knames, km, bodies)

        # ---------------------------------------------------------------- 210 mm rod: tilt about the bottom ball
        rnames, rmsh = load_body(rod)
        Pb = np.asarray(frames[f"{side}_Revolute115"]["anchor0_w"]) * 1000.0
        Pt = np.asarray(frames[f"{side}_Revolute111"]["anchor0_w"]) * 1000.0
        Pt2 = Pt + d_mm
        L, L2 = np.linalg.norm(Pt - Pb), np.linalg.norm(Pt2 - Pb)
        u, v = (Pt - Pb) / L, (Pt2 - Pb) / L2
        ax = np.cross(u, v)
        s, c = np.linalg.norm(ax), float(u @ v)
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]]) / (s or 1.0)
        Rot = np.eye(3) + s * K + (1 - c) * K @ K
        for n in rnames:
            w = to_world_mm(rmsh[n], Tr)
            q = (np.asarray(w.vertices) - Pb) @ Rot.T
            q = q + np.outer(q @ v, v) * (L2 / L - 1.0)          # lengthen along the rod
            rmsh[n] = to_local(trimesh.Trimesh(q + Pb, w.faces, process=False), Tr)
        save_body(rod, rnames, rmsh, bodies)
        tilt = float(np.degrees(np.arccos(np.clip(c, -1, 1))))
        log.append(f"{rod}: top end {DELTA:.0f} mm outboard; the rod tilts {tilt:.1f} deg about its bottom ball and is "
                   f"{L2 - L:.2f} mm longer (centre to centre {L:.1f} -> {L2:.1f} mm)")
        # the slot frame moves with the motor
        slot["frame"]["O_m"] = list((Of + a * DELTA / 1000.0).round(6))
        slot["ankle_b_offset_mm"] = DELTA
        summary["sides"][side] = {"log": log, "cuts": cuts, "conflicts": conflicts, "sensor_parts": sensor,
                                  "mount_cm3": [round(vol0 / 1000, 1), round(vol1 / 1000, 1)],
                                  "rod_210": {"tilt_deg": round(tilt, 2), "lengthen_mm": round(L2 - L, 2)}}
        print(side, *log, "cuts", cuts, "conflicts", conflicts, sep="\n  ")
    (DATA / "bodies.json").write_text(json.dumps(bodies, indent=1), encoding="utf-8")
    red["ankle_b_offset"] = summary
    (OUT / "redesign.json").write_text(json.dumps(red, indent=1) + "\n", encoding="utf-8")
    (OUT / "ankle_b_offset.json").write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
