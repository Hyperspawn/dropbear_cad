r"""Strengthen a motor's printed mount ring where the finite elements found it thin, and re-check it the same way.

The ring tools/cad_redesign.py fuses into the old bracket is 10 mm thick (z0 = face - 10 .. the motor's mounting face
z1, slot frame, mm), reaches 2.5 mm past the bolt heads, and the M3 heads are pocketed to 4 mm under the motor face.
On the hip-pitch X8-120 mount the stress sits in that 4 mm web, in the sector the old plate does not back. Variants:

  web<w>    head pockets stop w mm under the motor face (longer bolts: M3 x (w + 5..6) into the housing)
  grow<g>   the ring grows g mm outward
  back<d>   the ring grows d mm deeper (away from the motor face)

Every addition is cut by the motor's envelope + 0.8 mm, the volume the driven body sweeps over the joint range + 1 mm,
and every other part near the slot, as in tools/cad_redesign.py, then the part goes through tools/fea_parts.py's own
analysis (same loads, supports, mesher and criteria).

    python tools/mount_boost.py study LL_hip_joint base web7 grow6 back6 web7+grow6 ...
        -> out/cad/boost/<joint>/<variant>/{part.stl, fea .json/.npz}, out/cad/boost/<joint>/study.json
    python tools/mount_boost.py apply <variant> LL_hip_joint RL_hip_joint
        -> data/robot_final2 (backup: data/robot_final2_pre_boost), out/cad/fea/ re-run for those slots
"""
from __future__ import annotations

import json
import re
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, OpType

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402
import cad_redesign as R  # noqa: E402
import fea_parts as FP  # noqa: E402

ROOT = C.ROOT
DATA = ROOT / "data/robot_final2"
BACKUP = ROOT / "data/robot_final2_pre_boost"
OUTB = ROOT / "out/cad/boost"
HEAD_WEB0 = 4.0          # the generator's web under the bolt heads [mm]


def parse(variant):
    p = {"web": HEAD_WEB0, "grow": 0.0, "back": 0.0, "lim": False}
    if variant != "base":
        for tok in variant.split("+"):
            if tok == "lim":
                p["lim"] = True
                continue
            m = re.fullmatch(r"(web|grow|back)(\d+(?:\.\d+)?)", tok)
            if not m:
                raise SystemExit(f"bad variant token {tok!r}")
            p[m.group(1)] = float(m.group(2))
    return p


LIM_MARGIN = 5.0   # deg past each joint limit the clearance still covers


def turn_sign(s, motion="squat"):
    """+1 / -1: how the driven body turns about the slot's z axis per degree of joint angle, read off a recorded
    motion (the generator did not know, so it cleared +-(upper - lower) about the CAD pose: twice the range)."""
    from scipy.spatial.transform import Rotation as Rot
    bodies = json.loads((DATA / "bodies.json").read_text(encoding="utf-8"))
    z = np.load(FP.MOTIONS / motion / "rollout.npz", allow_pickle=True)
    bn, jnames = [str(x) for x in z["body_names"]], [str(x) for x in z["joint_names"]]
    st, ob = s["stator_body"], s["output_body"]
    Rf = np.asarray(s["frame"]["R"])
    Ts, To = (np.asarray(bodies[b]["T_world"])[:3, :3] for b in (st, ob))
    q = np.degrees(z["joint_pos"][:, jnames.index(s["joint"])])
    a = []
    for t in range(len(q)):
        Rs = Rot.from_quat(z["body_quat_w"][t, bn.index(st)][[1, 2, 3, 0]]).as_matrix()
        Ro = Rot.from_quat(z["body_quat_w"][t, bn.index(ob)][[1, 2, 3, 0]]).as_matrix()
        M = Rf.T @ (Ts @ ((Rs.T @ Ro) @ (Ts.T @ To).T) @ Ts.T) @ Rf
        a.append(np.degrees(np.arctan2(M[1, 0], M[0, 0])))
    k = np.polyfit(q, np.asarray(a), 1)[0]
    if abs(abs(k) - 1.0) > 0.02:
        raise SystemExit(f"{s['joint']}: slot rotation is {k:.3f} x the joint angle, not +-1")
    return float(np.sign(k))


def physical_stops(jn):
    """The joint angles [deg] where the CAD itself stops the joint: the child side (the motor's body and everything
    beyond it, other joints at the CAD pose) turned about the slot axis until it hits the parent side, leaving out
    parts that touch by design (anything already in contact within +-2 deg: bearings, encoder magnets). The mount
    part itself is left out (it must never be the stop). Cached in out/cad/boost/stops.json."""
    cache = OUTB / "stops.json"
    got = json.loads(cache.read_text(encoding="utf-8")) if cache.exists() else {}
    if jn in got:
        return tuple(got[jn]["q_deg"])
    sl = Slot(jn)
    frames = json.loads(C.FRAMES_JSON.read_text(encoding="utf-8"))["joints"]
    moving = R.arm_bodies(frames, jn)
    mov, fix = [], []
    for b, info in sl.bodies.items():
        if not (sl.data / "mesh" / f"{b}.npz").exists():
            continue
        T = np.asarray(info["T_world"])
        names, ms = load_body(sl.data, b)
        for n in names:
            if n.startswith("ACT_") or C.LEGACY.search(n) or n.lower().startswith("aero_") or (b == sl.body and n == sl.part):
                continue
            tm = sl.to_slot(ms[n], T)
            if np.linalg.norm(tm.bounds.mean(0)) > 260:
                continue
            m = R.to_manifold(tm)
            if m is not None:
                (mov if b in moving else fix).append((b, n, m))
    F = Manifold.batch_boolean([m for *_, m in fix], OpType.Add)
    free = [(b, n, m) for b, n, m in mov if max((m.rotate([0, 0, a]) ^ F).volume() for a in (-2, 0, 2)) < 0.05]
    M = Manifold.batch_boolean([m for *_, m in free], OpType.Add)
    sg = turn_sign(sl.s)
    q, who = {}, {}
    for d in (+1, -1):
        for a in range(2, 181):
            if (M.rotate([0, 0, d * a]) ^ F).volume() > 1.0:
                q[d] = -d * a / sg        # the child turned by b in the slot frame = the driven side by -b
                who[d] = [n for b, n, m in free if (m.rotate([0, 0, d * a]) ^ F).volume() > 0.5][:3]
                break
        else:
            q[d], who[d] = (-d * 180 / sg), []
    lo_hi = sorted(q.values())
    got[jn] = {"q_deg": lo_hi, "first_contact": {f"{q[d]:+.0f}": who[d] for d in q}}
    OUTB.mkdir(parents=True, exist_ok=True)
    cache.write_text(json.dumps(got, indent=1) + "\n", encoding="utf-8")
    print(f"{jn}: stops at q {lo_hi} deg ({got[jn]['first_contact']})", flush=True)
    return tuple(lo_hi)


def load_body(data, b):
    z = np.load(data / "mesh" / f"{b}.npz")
    names = [str(x) for x in z["parts"]]
    out = {}
    for i, nm in enumerate(names):
        fi = z["faces"][z["part_id"] == i]
        used = np.unique(fi)
        remap = -np.ones(len(z["verts"]), np.int64)
        remap[used] = np.arange(len(used))
        out[nm] = trimesh.Trimesh(z["verts"][used].astype(np.float64), remap[fi], process=False)
    return names, out


def save_body(data, b, names, meshes, bodies):
    V, F, P, nv = [], [], [], 0
    for i, nm in enumerate(names):
        tm = meshes[nm]
        V.append(np.asarray(tm.vertices))
        F.append(np.asarray(tm.faces) + nv)
        P.append(np.full(len(tm.faces), i))
        nv += len(tm.vertices)
    (data / "mesh").mkdir(parents=True, exist_ok=True)
    np.savez_compressed(data / "mesh" / f"{b}.npz", verts=np.vstack(V).astype(np.float32), faces=np.vstack(F),
                        part_id=np.concatenate(P).astype(np.int32), parts=np.asarray(names))
    bodies[b]["n_verts"], bodies[b]["n_faces"] = int(nv), int(sum(len(x) for x in F))


class Slot:
    """Everything about one slot's mount, in its slot frame (mm)."""

    def __init__(self, jn, data=DATA):
        red = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
        self.s = next(s for s in red["slots"] if s["joint"] == jn)
        self.jn, self.data = jn, data
        fr = self.s["frame"]
        self.Rf, self.Of = np.asarray(fr["R"]), np.asarray(fr["O_m"])
        self.bodies = json.loads((data / "bodies.json").read_text(encoding="utf-8"))
        mp = self.s["mount_part"]
        self.body, self.part = mp["body"], mp["part"]
        self.model = self.s["motor"]
        self.r_in, self.R_ring = mp["ring_r_mm"]
        self.z0, self.z1 = mp["ring_z_mm"]
        self.shift = self.s["output_face_mm"]

    def to_slot(self, tm, T):
        w = np.asarray(tm.vertices) @ T[:3, :3].T + T[:3, 3]
        return trimesh.Trimesh((w - self.Of) @ self.Rf * 1000.0, tm.faces, process=False)

    def to_local(self, tm_slot, T):
        w = np.asarray(tm_slot.vertices) / 1000.0 @ self.Rf.T + self.Of
        Ti = np.linalg.inv(T)
        return trimesh.Trimesh(w @ Ti[:3, :3].T + Ti[:3, 3], tm_slot.faces, process=False)

    def context(self, lim=False):
        """(mount part solid, keep-out solid): the motor, the driven body's sweep + 1 mm, every other part. lim: sweep
        only the joint's real range (+-LIM_MARGIN), turning the right way, instead of the generator's +-range."""
        names, meshes = load_body(self.data, self.body)
        T = np.asarray(self.bodies[self.body]["T_world"])
        P = R.to_manifold(self.to_slot(meshes[self.part], T))
        others = []
        out_body = self.s["output_body"]
        out_parts = []
        for b, info in self.bodies.items():
            Tb = np.asarray(info["T_world"])
            f = self.data / "mesh" / f"{b}.npz"
            if not f.exists():
                continue
            bn, bm = load_body(self.data, b)
            for n in bn:
                if (b == self.body and n == self.part) or n.startswith("ACT_") or C.LEGACY.search(n):
                    continue
                tm = self.to_slot(bm[n], Tb)
                c = tm.bounds.mean(0)
                if np.linalg.norm(c[:2]) > self.R_ring + 80 or not (self.z0 - 60 < c[2] < self.z1 + 90):
                    continue
                m = R.to_manifold(tm)
                if m is None:
                    continue
                (out_parts if b == out_body else others).append(m)
        joints = {j["name"]: j for j in json.loads((self.data / "joints.json").read_text(encoding="utf-8"))}
        j = joints.get(self.jn, {})
        lo, hi = float(j.get("lower", -180.0)), float(j.get("upper", 180.0))
        rng = hi - lo
        angs = np.arange(0, 360, 3.0) if (rng >= 300 or rng <= 0) else \
            np.unique(np.concatenate([np.arange(-rng, rng + 0.1, 2.0), [0.0]]))
        if lim and 0 < rng < 300:
            sg = turn_sign(self.s)
            st = physical_stops(self.jn)          # where the leg really stops, if wider than the simulator's limits
            qlo, qhi = min(lo - LIM_MARGIN, st[0] - 2.0), max(hi + LIM_MARGIN, st[1] + 2.0)
            a0, a1 = sorted([sg * qlo, sg * qhi])
            angs = np.unique(np.concatenate([np.arange(a0, a1 + 0.01, 2.0), [a1, 0.0]]))
            self.sweep_deg = [round(a0, 1), round(a1, 1)]
        else:
            self.sweep_deg = [round(float(angs.min()), 1), round(float(angs.max()), 1)]
        sw = R.swept(out_parts, angs, R.SWEEP_CLR, (self.z0 - 40, self.z1 + 2), self.R_ring + 30) if out_parts else Manifold()
        env = R.section_env(self.model, self.shift)       # as the generator cut its ring: the motor itself
        keep_out =Manifold.batch_boolean([env, sw] + others, OpType.Add)
        self._names, self._meshes, self._T = names, meshes, T
        return P, keep_out

    def variant(self, P, keep_out, p):
        """The mount part with the variant's additions (slot frame) and the added volume [mm3]."""
        mt = C.MOTORS[self.model]["mount"]
        hb, hp = R.housing_layout(self.model)
        cd, hd = C.CLEAR[mt["bolt"]], C.HEAD[mt["bolt"]]
        z0n, Rn = self.z0 - p["back"], self.R_ring + p["grow"]
        adds = []
        if p["web"] > HEAD_WEB0:     # fill the head pockets back up to w under the face
            adds.append(R.ring_holes(mt["pcd"], hb, hd + 0.4 + 0.6, self.z1 - p["web"], self.z1 - HEAD_WEB0 + 0.05) ^
                        (Manifold.cylinder(self.z1 - self.z0, self.R_ring, self.R_ring, 160).translate([0, 0, self.z0])))
        if p["grow"] > 0 or p["back"] > 0 or p["lim"]:     # (lim alone: the ring back where the real range allows)
            ring = Manifold.cylinder(self.z1 - z0n, Rn, Rn, 200).translate([0, 0, z0n]) - \
                Manifold.cylinder(self.z1 - z0n + 2, self.r_in, self.r_in, 200).translate([0, 0, z0n - 1])
            adds.append(ring)
        if not adds:
            return P, 0.0
        add = Manifold.batch_boolean(adds, OpType.Add) - keep_out
        holes = R.ring_holes(mt["pcd"], hb, cd, z0n - 30, self.z1 + 0.1)
        heads = R.ring_holes(mt["pcd"], hb, hd + 0.4, z0n - 30, self.z1 - p["web"])
        pins = R.ring_holes(mt["pcd"], hp, mt["pin_d"] + 0.15, self.z1 - 3.0, self.z1 + 0.1) if hp else Manifold()
        new = (P + add) - holes - heads - pins
        new, _dropped, _n = R.keep_pieces(new)
        new = new.simplify(0.01)
        return new, new.volume() - P.volume()

    def write(self, data_out, new_slot):
        """Put the new part into data_out's copy of the stator body (bodies.json, joints.json alongside)."""
        bodies = json.loads((self.data / "bodies.json").read_text(encoding="utf-8"))
        names, meshes = load_body(self.data, self.body)
        meshes[self.part] = self.to_local(R.to_trimesh(new_slot), np.asarray(bodies[self.body]["T_world"]))
        data_out.mkdir(parents=True, exist_ok=True)
        save_body(data_out, self.body, names, meshes, bodies)
        if data_out != self.data:
            for f in ("bodies.json", "joints.json"):
                shutil.copy2(self.data / f, data_out / f)
        else:
            (data_out / "bodies.json").write_text(json.dumps(bodies, indent=1), encoding="utf-8")


H_STUDY = 1.4     # mm: the default 2.25 mm leaves one element through the 3 mm ledge, and +-20 % scatter between meshes


def _tetra_fixed(tm):
    import pytetwild
    diag = float(np.linalg.norm(tm.extents))
    v, t = pytetwild.tetrahedralize(np.asarray(tm.vertices, np.float64), np.asarray(tm.faces, np.int32), optimize=True,
                                    num_threads=8, edge_length_fac=H_STUDY / diag)
    return np.asarray(v, float), np.asarray(t, np.int64)


def fea(slot_rec, data, out_dir, loads):
    FP.DATA, FP.OUT = data, out_dir
    FP.tetra = _tetra_fixed
    out_dir.mkdir(parents=True, exist_ok=True)
    mp = slot_rec["mount_part"]
    return FP.analyse(slot_rec, "mount", mp["body"], mp["part"], loads)


def slot_loads(slot_rec):
    tq, wr = FP.recorded()
    frames = json.loads(FP.FRAMES.read_text(encoding="utf-8"))["joints"]
    red = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    moved = {b: np.asarray(d) / 1000.0 for b, d in red.get("moved_bodies_mm", {}).items()}
    return FP.slot_loads(slot_rec, tq, wr, frames, moved)


def summary_row(variant, p, add, r):
    pr = r.get("print") or {}
    return {"variant": variant, "params": p, "added_cm3": round(add / 1000, 2), "added_g_pla": round(add / 1000 * 1.24, 1),
            "motion_bulk_MPa": r["motion"]["vm_vol995_MPa"], "stall_bulk_MPa": r["stall"]["vm_vol995_MPa"],
            "screen_margin": round(min(r["motion"]["safety_factor_bulk"], r["stall"]["safety_factor_bulk"]), 2),
            "flat_margin": pr.get("flat_margin_bulk"), "best_margin": pr.get("best_margin_bulk"),
            "worst_dir_margin": pr.get("worst_margin_bulk"), "verdict": r["verdict"], "tets": r["tets"]}


def study(jn, variants):
    sl = Slot(jn)
    loads = slot_loads(sl.s)
    t0 = time.time()
    ctx = {}
    rows = []
    base_dir = OUTB / jn
    if (base_dir / "study.json").exists():
        rows = [r for r in json.loads((base_dir / "study.json").read_text(encoding="utf-8"))["rows"]
                if r["variant"] not in variants]
    for v in variants:
        p = parse(v)
        if p["lim"] not in ctx:
            ctx[p["lim"]] = sl.context(lim=p["lim"])
            print(f"{jn}: context (sweep {sl.sweep_deg} deg) in {time.time() - t0:.0f} s", flush=True)
        P, keep_out = ctx[p["lim"]]
        new, add = sl.variant(P, keep_out, p)
        vd = base_dir / v
        vd.mkdir(parents=True, exist_ok=True)
        R.to_trimesh(new).export(vd / "part_slot_mm.stl")
        sl.write(vd / "data", new)
        r = fea(sl.s, vd / "data", vd, loads)
        if "error" in r:
            print(v, "ERROR", r["error"], flush=True)
            continue
        rows.append(summary_row(v, p, add, r))
        print(f"{v:<22} +{add / 1000:5.1f} cm3  screen {rows[-1]['screen_margin']:4.2f}x  flat {rows[-1]['flat_margin']}x  "
              f"worst-dir {rows[-1]['worst_dir_margin']}x  {r['verdict']}", flush=True)
        (base_dir / "study.json").write_text(json.dumps({"joint": jn, "rows": rows}, indent=1) + "\n", encoding="utf-8")
    return rows


def apply(variant, joints):
    if not BACKUP.exists():
        shutil.copytree(DATA, BACKUP)
        print("backup:", BACKUP)
    p = parse(variant)
    log = {}
    for jn in joints:
        sl = Slot(jn)
        P, keep_out = sl.context(lim=p["lim"])
        new, add = sl.variant(P, keep_out, p)
        sl.write(DATA, new)
        stl = ROOT / "out/cad/parts" / "boost"
        stl.mkdir(parents=True, exist_ok=True)
        w = trimesh.Trimesh(R.to_trimesh(new).vertices / 1000.0 @ sl.Rf.T + sl.Of, R.to_trimesh(new).faces, process=False)
        w.vertices *= 1000.0
        w.export(stl / f"{sl.body}__{sl.part}.stl")
        r = fea(sl.s, DATA, ROOT / "out/cad/fea", slot_loads(sl.s))
        log[jn] = summary_row(variant, p, add, r)
        print(jn, log[jn], flush=True)
    red_p = ROOT / "out/cad/redesign.json"
    red = json.loads(red_p.read_text(encoding="utf-8"))
    for s in red["slots"]:
        if s["joint"] in log:
            s["mount_part"]["boost"] = {"variant": variant, **{k: log[s["joint"]][k] for k in ("added_cm3", "added_g_pla")},
                                        "head_web_mm": p["web"]}
    red_p.write_text(json.dumps(red, indent=1) + "\n", encoding="utf-8")
    (OUTB / "applied.json").write_text(json.dumps(log, indent=1) + "\n", encoding="utf-8")


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    if sys.argv[1] == "study":
        study(sys.argv[2], sys.argv[3:] or ["base"])
    elif sys.argv[1] == "apply":
        apply(sys.argv[2], sys.argv[3:])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
