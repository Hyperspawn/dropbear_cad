"""Structural check of every printed part the new motors load (out/cad/redesign.json): linear-elastic finite
elements, solid PLA, the part's own tetrahedral mesh (fTetWild), quadratic tetrahedra (scikit-fem), direct solve.

Per motor slot, two parts carry the motor's load:
* the MOUNT (stator-side bracket with the new ring): the motor housing pushes on its mounting face with the reaction
  of the joint; it is held where it touches the rest of its body's structure (every face within 0.4 mm of another
  part of the same body: bolted / clamped there, taken as fixed);
* the OUTPUT HUB (driven part with the new pad): the motor's flange pushes on the pad face; held where it touches the
  rest of the driven link.

Loads, applied as a rigid spider over the loaded face (force and moment exactly reproduced, spread by area):
* MOTION: the largest joint force, bending moment and axial torque the joint saw over the recorded motions
  (dropbear-wbc logs/web_motions/*/telemetry.npz, link_wrench of the joint's child link, hw_final + 1 kg hands), each
  taken at its own peak and combined (conservative), in 4 directions 90 degrees apart;
* STALL: the motor's datasheet peak torque about its axis plus the motion forces (a stalled or jammed joint).

PLA (solid print, 100 % infill): E 3.5 GPa, nu 0.35. Allowable 25 MPa: about half the in-plane tensile strength of a
printed PLA part, the strength across layers. Safety factor = 25 MPa / peak von Mises away from the support faces
(the stress right at a fixed face or a single loaded node is a modelling artifact). Fatigue target for parts loaded
every step: under 10 MPa in the motion case.

    python tools/fea_parts.py [slot ...]      -> out/cad/fea/<slot>__<part>.json/.npz, out/cad/fea/FEA.md
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "8")      # gentle on this laptop
os.environ.setdefault("MKL_NUM_THREADS", "8")

import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

ROOT = C.ROOT
DATA = ROOT / os.environ.get("CAD_DATA", "data/robot_final2")
OUT = ROOT / "out/cad/fea"
MOTIONS = C.MOTIONS
E, NU = 3500.0, 0.35            # MPa
ALLOW = 25.0                    # MPa
METALS = {"7075-T6": {"allow": 503.0 / 1.5, "fatigue": 160.0}}   # yield / 1.5, endurance (5e8 cycles), MPa
FATIGUE = 10.0                  # MPa
H_MM = 1.4                      # target tet edge [mm]


FRAMES = C.FRAMES_JSON


def recorded():
    """Per motor joint: peak applied motor torque, and per child link: peak joint force / moment components, over
    every recorded motion (child joint frame, z = joint axis)."""
    tq, wr = {}, {}
    for f in sorted(MOTIONS.glob("*/telemetry.npz")):
        z = np.load(f, allow_pickle=True)
        for k, n in enumerate(str(x) for x in z["motor_names"]):
            v = float(np.abs(z["tau"][:, k]).max())
            if v > tq.get(n, (0.0, ""))[0]:
                tq[n] = (v, f.parent.name)
        names = [str(x) for x in z["link_names"]]
        w = z["link_wrench"]
        for i, n in enumerate(names):
            Fv, Mv = w[:, i, :3], w[:, i, 3:]
            cur = wr.setdefault(n, {"F_rad": 0.0, "F_ax": 0.0, "M_bend": 0.0, "M_ax": 0.0, "motion": {}})
            vals = {"F_rad": float(np.linalg.norm(Fv[:, :2], axis=1).max()), "F_ax": float(np.abs(Fv[:, 2]).max()),
                    "M_bend": float(np.linalg.norm(Mv[:, :2], axis=1).max()), "M_ax": float(np.abs(Mv[:, 2]).max())}
            for k, v in vals.items():
                if v > cur[k]:
                    cur[k] = v
                    cur["motion"][k] = f.parent.name
    return tq, wr


def slot_loads(slot, tq, wr, frames, moved):
    """The design wrench of one motor joint: peak motor torque about the axis, and the bearing force / bending moment
    from the simulator's joint wrench. For a crank that drives a linkage, PhysX reports the loop's forces on the
    closure joint, not here: there the force is the torque over the crank's lever arm (CAD), at the crank pin."""
    jn = slot["joint"]
    fr = slot["frame"]
    t_m, t_src = tq.get(jn, (0.0, ""))
    w = dict(wr.get(fr["child_link"], {"F_rad": 0.0, "F_ax": 0.0, "M_bend": 0.0, "M_ax": 0.0, "motion": {}}))
    out = {"M_ax": max(t_m, w["M_ax"]), "F_rad": w["F_rad"], "F_ax": w["F_ax"], "M_bend": w["M_bend"],
           "source": "joint wrench (PhysX) + peak motor torque", "torque_from": t_src, "motion": w.get("motion", {})}
    if w["M_ax"] < 0.5 * t_m:
        R, O = np.asarray(fr["R"]), np.asarray(fr["O_m"])
        child = fr["child_link"]
        arms = []
        for name, j in frames.items():
            if name == jn or child not in (j.get("body0"), j.get("body1")):
                continue
            a = np.asarray(j["anchor0_w"]) + moved.get(j["body0"], 0.0)
            q = (a - O) @ R * 1000.0
            r = float(np.linalg.norm(q[:2]))
            if r > 8.0:
                arms.append((r, q[2], name))
        if arms:
            r, zq, name = min(arms)
            j = frames[name]
            a = np.asarray(j["anchor0_w"]) + moved.get(j["body0"], 0.0)
            out["pin_mm"] = ((a - O) @ R * 1000.0).tolist()
            F = t_m / (r / 1000.0)
            out.update(F_rad=max(out["F_rad"], F), F_ax=max(out["F_ax"], 0.15 * F),
                       M_bend=max(out["M_bend"], F * abs(zq - fr["flange_face_z_mm"]) / 1000.0),
                       source=f"crank: {t_m:.1f} N m over a {r:.1f} mm arm to {name} (linkage loads are not in the "
                       f"PhysX joint wrench)", crank_arm_mm=round(r, 1))
    return out


def part_mesh_slot(body, part, frame):
    """The part from data/robot_final2, in the slot frame (mm)."""
    bodies = json.loads((DATA / "bodies.json").read_text(encoding="utf-8"))
    z = np.load(DATA / "mesh" / f"{body}.npz")
    names = [str(x) for x in z["parts"]]
    i = names.index(part)
    fi = z["faces"][z["part_id"] == i]
    T = np.asarray(bodies[body]["T_world"])
    v = z["verts"].astype(np.float64) @ T[:3, :3].T + T[:3, 3]
    R, O = np.asarray(frame["R"]), np.asarray(frame["O_m"])
    tm = trimesh.Trimesh((v - O) @ R * 1000.0, fi, process=True)
    # neighbours on the same body (for the support faces), same frame
    others = []
    for j, n in enumerate(names):
        if j == i or n.startswith("ACT_"):
            continue
        fj = z["faces"][z["part_id"] == j]
        if len(fj):
            others.append(trimesh.Trimesh((v - O) @ R * 1000.0, fj, process=False))
    return tm, others


def joined_parts(body, exclude_body, frame):
    """Parts of every body joined to ``body`` by a joint (closures too), except ``exclude_body``: where a crank
    hands its load on (pins, rod ends), slot frame mm."""
    frames = json.loads(FRAMES.read_text(encoding="utf-8"))["joints"]
    bodies = json.loads((DATA / "bodies.json").read_text(encoding="utf-8"))
    nb = set()
    for j in frames.values():
        if body in (j.get("body0"), j.get("body1")):
            o = j["body1"] if j.get("body0") == body else j.get("body0")
            if o and o != exclude_body:
                nb.add(o)
    R, O = np.asarray(frame["R"]), np.asarray(frame["O_m"])
    out = []
    for b in nb:
        f = DATA / "mesh" / f"{b}.npz"
        if not f.exists():
            continue
        z = np.load(f)
        T = np.asarray(bodies[b]["T_world"])
        v = z["verts"].astype(np.float64) @ T[:3, :3].T + T[:3, 3]
        for j, n in enumerate(z["parts"]):
            fj = z["faces"][z["part_id"] == j]
            if len(fj) and not str(n).startswith("ACT_"):
                out.append(trimesh.Trimesh((v - O) @ R * 1000.0, fj, process=False))
    return out


def tetra(tm):
    """fTetWild tets, edge length sized for about 40k tets (1.5 to 3.5 mm)."""
    import pytetwild
    diag = float(np.linalg.norm(tm.extents))
    h = float(np.clip((abs(tm.volume) / (40000 * 0.118)) ** (1 / 3), 1.5, 3.5))
    v, t = pytetwild.tetrahedralize(np.asarray(tm.vertices, np.float64), np.asarray(tm.faces, np.int32), optimize=True, num_threads=8,
                                    edge_length_fac=h / diag)
    return np.asarray(v, float), np.asarray(t, np.int64)


def rigid_loads(P, w, F, M, c):
    """Nodal forces on points P (weights w) that sum to F and whose moment about c is M."""
    r = P - c
    W = w.sum()
    J = (w[:, None, None] * ((r * r).sum(1)[:, None, None] * np.eye(3) - r[:, :, None] * r[:, None, :])).sum(0)
    om = np.linalg.solve(J + 1e-9 * np.eye(3), M)
    return (w / W)[:, None] * F + w[:, None] * np.cross(om, r)


def solve(v, t, fixed_mask_node, load_nodes, load_w, cases):
    """Linear elasticity, P2 tets. Returns per case: displacement (P1 nodes) and element von Mises."""
    from skfem import Basis, ElementTetP2, ElementVector, MeshTet, asm, condense, solve as sk_solve
    from skfem.models.elasticity import lame_parameters, linear_elasticity
    from skfem.helpers import ddot, sym_grad, trace, eye  # noqa: F401

    mesh = MeshTet(v.T, t.T)
    e = ElementVector(ElementTetP2())
    ib = Basis(mesh, e, intorder=2)
    lam, mu = lame_parameters(E, NU)
    K = asm(linear_elasticity(lam, mu), ib)
    # Dirichlet: all dofs at fixed vertices and at edge midpoints between two fixed vertices
    nd = ib.nodal_dofs                   # (3, n_vertices)
    D = [nd[:, fixed_mask_node].ravel()]
    edges = mesh.edges                   # (2, n_edges)
    fe = fixed_mask_node[edges[0]] & fixed_mask_node[edges[1]]
    D.append(ib.edge_dofs[:, fe].ravel())
    D = np.unique(np.concatenate(D))
    try:
        import pypardiso
        solver = lambda A, b: pypardiso.spsolve(A.tocsr(), b)  # noqa: E731
    except Exception:  # noqa: BLE001
        solver = None
    res = []
    for F_nodes in cases:
        f = np.zeros(K.shape[0])
        for k, n in enumerate(load_nodes):
            f[nd[:, n]] += F_nodes[k]
        if solver is not None:
            A, b, x, I = condense(K, f, D=D)
            x[I] = solver(A, b)
            u = x
        else:
            u = sk_solve(*condense(K, f, D=D))
        # stresses at quadrature points
        uh = ib.interpolate(u)
        g = uh.grad                       # (3, 3, nel, nqp)
        eps = 0.5 * (g + np.swapaxes(g, 0, 1))
        tr = eps[0, 0] + eps[1, 1] + eps[2, 2]
        s = 2 * mu * eps
        for a in range(3):
            s[a, a] += lam * tr
        vm = np.sqrt(0.5 * ((s[0, 0] - s[1, 1]) ** 2 + (s[1, 1] - s[2, 2]) ** 2 + (s[2, 2] - s[0, 0]) ** 2)
                     + 3 * (s[0, 1] ** 2 + s[1, 2] ** 2 + s[2, 0] ** 2))
        disp = u[nd].T                    # (n_vertices, 3)
        Sm = s.mean(axis=3)               # element stress tensor, mean over the quadrature points (3, 3, nel)
        S6 = np.stack([Sm[0, 0], Sm[1, 1], Sm[2, 2], Sm[0, 1], Sm[1, 2], Sm[0, 2]], 1).astype(np.float32)
        res.append((disp, vm.max(axis=1), S6))
    return res


def analyse(slot, role, body, part, wr, material=None):
    fr = slot["frame"]
    tm, others = part_mesh_slot(body, part, fr)
    if role == "output":   # the driven part also hands its load to the next link (pins, rod ends)
        others = others + joined_parts(body, slot["stator_body"], fr)
    t0 = time.time()
    v, t = tetra(tm)
    # supports: boundary vertices within 0.4 mm of another part of the same body, outside the loaded face
    surf = trimesh.Trimesh(v, np.vstack([t[:, [0, 2, 1]], t[:, [0, 1, 3]], t[:, [1, 2, 3]], t[:, [0, 3, 2]]]),
                           process=False)
    bnd = np.unique(trimesh.Trimesh(v, surf.faces[trimesh.grouping.group_rows(np.sort(surf.faces, 1), require_count=1)],
                                    process=False).faces)
    near = np.zeros(len(v), bool)
    for o in others:
        pts = np.vstack([o.vertices, o.sample(min(40000, max(2000, int(o.area * 2))))])
        d, _ = cKDTree(pts).query(v[bnd], distance_upper_bound=0.4)
        near[bnd[np.isfinite(d)]] = True
    rr = np.linalg.norm(v[:, :2], axis=1)
    if role == "mount":
        zf = fr["mount_face_z_mm"]
        r0, r1 = fr["ring_r_mm"]
        load = np.isin(np.arange(len(v)), bnd) & (np.abs(v[:, 2] - zf) < 0.35) & (rr > r0 - 0.5) & (rr < r1 + 0.5)
    else:
        zf = fr["flange_face_z_mm"]
        load = np.isin(np.arange(len(v)), bnd) & (np.abs(v[:, 2] - zf) < 0.35) & (rr < fr["flange_r_mm"] + 0.5)
    fixed = near & ~load
    pin_held = False
    if fixed.sum() < 10 and role == "output" and "pin_mm" in wr:   # a crank: held at its rod-end pin
        pin_held = True
        dpin = np.linalg.norm(v - np.asarray(wr["pin_mm"]), axis=1)
        fixed = np.isin(np.arange(len(v)), bnd) & (dpin < max(6.0, float(np.sort(dpin[bnd])[min(40, len(bnd) - 1)])))
    if fixed.sum() < 10 or load.sum() < 10:
        return {"slot": slot["joint"], "role": role, "part": part, "error":
                f"supports {int(fixed.sum())} / loaded nodes {int(load.sum())}: cannot set up the model"}
    # nodal area weights of the loaded face (area of boundary triangles whose vertices are all loaded)
    bf = surf.faces[trimesh.grouping.group_rows(np.sort(surf.faces, 1), require_count=1)]
    lf = bf[load[bf].all(1)]
    w = np.zeros(len(v))
    if len(lf):
        a = np.linalg.norm(np.cross(v[lf[:, 1]] - v[lf[:, 0]], v[lf[:, 2]] - v[lf[:, 0]]), axis=1) / 2
        np.add.at(w, lf.ravel(), np.repeat(a / 3, 3))
    ln = np.nonzero(load & (w > 0))[0]
    if len(ln) < 10:
        ln = np.nonzero(load)[0]
        w = np.ones(len(v))
    lw = w[ln]
    c = np.array([0.0, 0.0, fr["joint_anchor_z_mm"]])     # the joint wrench acts on the axis at the joint
    sign = -1.0 if role == "mount" else 1.0                 # the housing carries the reaction
    cases, names = [], []
    tq_motion = wr["M_ax"] * 1000.0                         # N mm
    pinned = role == "output" and "pin_mm" in wr and pin_held
    for label, tq in (("motion", tq_motion), ("stall", slot["frame"]["peak_torque_Nm"] * 1000.0)):
        for k in range(4):
            ang = np.pi / 2 * k
            dr = np.array([np.cos(ang), np.sin(ang), 0.0])
            # a crank held at its pin: the flange gives the torque, the pin reacts it (adding the pin force here
            # too would count it twice); a side load of 15 % of the pin force stands in for rod misalignment
            f_rad = 0.0 if pinned else wr["F_rad"]
            m_bend = 0.0 if pinned else wr["M_bend"]
            F = sign * (f_rad * dr + np.array([0, 0, wr["F_ax"]]))
            M = sign * (m_bend * 1000.0 * np.cross([0, 0, 1.0], dr) + np.array([0, 0, tq]))
            cases.append(rigid_loads(v[ln], lw, F, M, c))
            names.append(f"{label}_{k * 90}")
    res = solve(v, t, fixed, ln, lw, cases)
    # stress statistics away from the supports (elements with a fixed vertex excluded) and away from the loaded nodes
    away = peak_mask(v, t, fixed, load)
    out = {"slot": slot["joint"], "slot_name": slot["slot"], "motor": slot["motor"], "role": role, "part": part,
           "body": body, "nodes": int(len(v)), "tets": int(len(t)), "supports": int(fixed.sum()),
           "loaded_nodes": int(len(ln)), "held_at": "rod-end pin" if pin_held else "contacts with its link",
           "volume_cm3": round(float(tm.volume) / 1000, 2),
           "loads": {"F_rad_N": round(wr["F_rad"], 1), "F_ax_N": round(wr["F_ax"], 1),
                     "M_bend_Nm": round(wr["M_bend"], 2), "M_ax_Nm": round(wr["M_ax"], 2),
                     "stall_Nm": slot["frame"]["peak_torque_Nm"], "source": wr["source"],
                     "torque_from": wr.get("torque_from"), "from": wr.get("motion", {})},
           "cases": {}}
    allow, fatigue = (METALS[material]["allow"], METALS[material]["fatigue"]) if material in METALS else (ALLOW, FATIGUE)
    worst = {}
    tv = np.abs(np.einsum("ij,ij->i", np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), v[t[:, 3]] - v[t[:, 0]])) / 6
    for nm, (disp, vm, _S) in zip(names, res):
        vm_away = float(vm[away].max()) if away.any() else float(vm.max())
        p995, over = bulk_stats(vm, tv, away, allow)
        out["cases"][nm] = {"vm_max_MPa": round(float(vm.max()), 2), "vm_away_MPa": round(vm_away, 2),
                            "vm_vol995_MPa": round(p995, 2), "over_allow_cm3": round(over, 3),
                            "disp_max_mm": round(float(np.linalg.norm(disp, axis=1).max()), 4)}
        kind = nm.split("_")[0]
        if vm_away > worst.get(kind, (0, None))[0]:
            worst[kind] = (vm_away, nm, vm, disp)
    for kind, (s_, nm, vm, disp) in worst.items():
        c_ = out["cases"][nm]
        out[kind] = {"case": nm, "vm_MPa": round(s_, 2), "vm_vol995_MPa": c_["vm_vol995_MPa"],
                     "over_allow_cm3": c_["over_allow_cm3"], "safety_factor": round(allow / max(s_, 1e-6), 2),
                     "safety_factor_bulk": round(allow / max(c_["vm_vol995_MPa"], 1e-6), 2),
                     "disp_max_mm": c_["disp_max_mm"]}
    out["fatigue_ok"] = out["motion"]["vm_MPa"] < fatigue
    out["material"] = material or "PLA (solid print)"
    out["allowable_MPa"] = allow
    out["verdict"] = verdict(out["motion"], out["stall"])
    out["peak_rule"] = f"away from supports and the loaded face by {SUPPORT_ZONE_MM} mm, no slivers"
    if material not in METALS:
        out["print"] = print_orientation(t, tv, away, [(nm, r_[2]) for nm, r_ in zip(names, res)], np.asarray(fr["R"]))
    out["solve_s"] = round(time.time() - t0, 1)
    OUT.mkdir(parents=True, exist_ok=True)
    stem = f"{slot['joint']}__{role}__{part}"
    s_nm, vm_s = worst["stall"][1], worst["stall"][2]
    np.savez_compressed(OUT / f"{stem}.npz", v=v.astype(np.float32), t=t.astype(np.int32),
                        vm_motion=worst["motion"][2].astype(np.float32), vm_stall=vm_s.astype(np.float32),
                        disp_stall=worst["stall"][3].astype(np.float32), fixed=fixed, load=load,
                        R=np.asarray(fr["R"]), O=np.asarray(fr["O_m"]))
    (OUT / f"{stem}.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return out


SUPPORT_ZONE_MM = 2.0
# printed PLA, solid (100 % infill / 6+ walls), typical values [MPa]: within a layer, across layers, shear between layers
PLA_XY, PLA_Z, PLA_ZS = 50.0, 25.0, 20.0


def _dirs():
    d = [(1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 0), (1, -1, 0), (1, 0, 1), (1, 0, -1), (0, 1, 1), (0, 1, -1),
         (1, 1, 1), (1, 1, -1), (1, -1, 1), (-1, 1, 1)]
    return [np.asarray(x, float) / np.linalg.norm(x) for x in d]


def print_orientation(t, tv, away, cases, R_slot):
    """Which way to print a part. For each candidate build direction n (13: the slot axes, their face and body
    diagonals), every element's failure index under each load case: across the layers a quadratic interaction of
    the tension normal to them and the shear along them, (max(s_nn, 0) / Z)^2 + (tau / ZS)^2, under 1; within the
    layers von Mises over the in-plane strength. Margin = 1 / index (bulk: 99.5 % of the volume; peak: as peak_mask).
    Directions are given in the part's STL coordinates (world frame, the CAD's): the build plate's normal."""
    tot = tv.sum()
    rows = []
    for n in _dirs():
        worst_b, worst_p = 0.0, 0.0
        for _nm, S in cases:
            s = np.zeros((len(S), 3, 3))
            s[:, 0, 0], s[:, 1, 1], s[:, 2, 2] = S[:, 0], S[:, 1], S[:, 2]
            s[:, 0, 1] = s[:, 1, 0] = S[:, 3]
            s[:, 1, 2] = s[:, 2, 1] = S[:, 4]
            s[:, 0, 2] = s[:, 2, 0] = S[:, 5]
            tr = s @ n
            snn = tr @ n
            tau = np.linalg.norm(tr - np.outer(snn, n), axis=1)
            f_z = np.sqrt((np.maximum(snn, 0) / PLA_Z) ** 2 + (tau / PLA_ZS) ** 2)
            vm = np.sqrt(0.5 * ((S[:, 0] - S[:, 1]) ** 2 + (S[:, 1] - S[:, 2]) ** 2 + (S[:, 2] - S[:, 0]) ** 2)
                         + 3 * (S[:, 3] ** 2 + S[:, 4] ** 2 + S[:, 5] ** 2))
            idx = np.maximum(f_z, vm / PLA_XY)
            o = np.argsort(idx)
            b = float(idx[o][np.searchsorted(np.cumsum(tv[o]) / tot, 0.995)])
            p = float(idx[away].max()) if away.any() else float(idx.max())
            worst_b, worst_p = max(worst_b, b), max(worst_p, p)
        rows.append((n, worst_b, worst_p))
    rows.sort(key=lambda r: (r[1], r[2]))
    best, worst = rows[0], rows[-1]
    flat = next(r for r in rows if abs(r[0][2]) > 0.999)            # build axis = the motor axis
    nw = R_slot @ best[0]
    ang = float(np.degrees(np.arccos(min(1.0, abs(best[0][2])))))
    return {"best_build_axis_world": [round(float(x), 3) for x in nw],
            "best_from_motor_axis_deg": round(ang, 1),
            "best_margin_bulk": round(1 / max(best[1], 1e-9), 2), "best_margin_peak": round(1 / max(best[2], 1e-9), 2),
            "flat_margin_bulk": round(1 / max(flat[1], 1e-9), 2), "flat_margin_peak": round(1 / max(flat[2], 1e-9), 2),
            "worst_margin_bulk": round(1 / max(worst[1], 1e-9), 2), "worst_margin_peak": round(1 / max(worst[2], 1e-9), 2),
            "strengths_MPa": {"in_layer": PLA_XY, "across_layers": PLA_Z, "shear_between_layers": PLA_ZS},
            "note": "flat = build axis along the motor axis (layers parallel to the motor's mounting face)"}


def peak_mask(v, t, fixed, load):
    """Elements the peak stress is read from: not touching a support or the loaded face, centre more than
    SUPPORT_ZONE_MM from both (a rigid support or a rigid load spider puts an artificial spike in the next layer of
    elements, Saint-Venant), and not slivers (a near-flat tetrahedron can report any stress: one reported 4e7 MPa;
    shape quality 6*sqrt(2)*V / l_rms^3 is 1 for a regular tetrahedron, under 0.05 is a sliver)."""
    from scipy.spatial import cKDTree

    c = v[t].mean(1)
    ok = ~(fixed[t].any(1) | load[t].any(1))
    for sel in (fixed, load):
        if sel.any():
            ok &= cKDTree(v[sel]).query(c)[0] > SUPPORT_ZONE_MM
    e = np.stack([v[t[:, i]] - v[t[:, j]] for i, j in ((0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3))], 1)
    l_rms = np.sqrt((e ** 2).sum(2).mean(1))
    vol6 = np.abs(np.einsum("ij,ij->i", np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), v[t[:, 3]] - v[t[:, 0]]))
    ok &= np.sqrt(2.0) * vol6 / np.maximum(l_rms ** 3, 1e-12) > 0.05
    return ok if ok.any() else ~(fixed[t].any(1) | load[t].any(1))


def bulk_stats(vm, tv, mask, allow):
    """Bulk stress: what 99.5 % of the part's whole volume stays under, and cm3 above the allowable. Over every element
    (mask is not applied): the zones at the supports and the bolt circle carry real bolt-hole bearing stress as well
    as the model's spikes, and the 0.5 % cut already drops single-element spikes."""
    m = np.ones(len(vm), bool)
    v_, t_ = vm[m], tv[m]
    o = np.argsort(v_)
    cum = np.cumsum(t_[o]) / t_.sum()
    return float(v_[o][min(np.searchsorted(cum, 0.995), len(o) - 1)]), float(t_[v_ > allow].sum() / 1000.0)


def verdict(mo, st):
    if mo["safety_factor"] >= 2.0 and st["safety_factor"] >= 1.0:
        return "ok"
    if mo["safety_factor_bulk"] >= 2.0 and st["safety_factor_bulk"] >= 1.0:
        return "hot spot"      # only a corner is over: a fillet there fixes it
    if mo["safety_factor_bulk"] >= 1.0:
        return "weak"
    return "fails"


def repeak() -> int:
    """Re-read every saved result's peak with peak_mask (no new solve): the saved fields are each kind's worst case."""
    for f in sorted(OUT.glob("*__*.npz")):
        jf = f.with_suffix(".json")
        r = json.loads(jf.read_text(encoding="utf-8"))
        if "error" in r:
            continue
        z = np.load(f)
        v, t = z["v"].astype(np.float64), z["t"]
        ok = peak_mask(v, t, z["fixed"], z["load"])
        allow = r.get("allowable_MPa") or ALLOW
        fatigue = METALS[r["material"]]["fatigue"] if r.get("material") in METALS else FATIGUE
        tv = np.abs(np.einsum("ij,ij->i", np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), v[t[:, 3]] - v[t[:, 0]])) / 6
        for kind, key in (("motion", "vm_motion"), ("stall", "vm_stall")):
            p = float(z[key][ok].max())
            r[kind]["vm_MPa_old"] = r[kind].get("vm_MPa_old", r[kind]["vm_MPa"])
            r[kind]["vm_MPa"] = round(p, 2)
            r[kind]["safety_factor"] = round(allow / max(p, 1e-6), 2)
            b, over = bulk_stats(z[key].astype(np.float64), tv, ok, allow)
            r[kind]["vm_vol995_MPa_old"] = r[kind].get("vm_vol995_MPa_old", r[kind]["vm_vol995_MPa"])
            r[kind]["vm_vol995_MPa"] = round(b, 2)
            r[kind]["safety_factor_bulk"] = round(allow / max(b, 1e-6), 2)
            r[kind]["over_allow_cm3"] = round(over, 3)
        r["fatigue_ok"] = r["motion"]["vm_MPa"] < fatigue
        r["peak_rule"] = f"away from supports and the loaded face by {SUPPORT_ZONE_MM} mm, no slivers"
        old = r["verdict"]
        r["verdict"] = verdict(r["motion"], r["stall"])
        jf.write_text(json.dumps(r, indent=1) + "\n", encoding="utf-8")
        print(f"{r['slot']:<24} {r['role']:<6} {r['part'][:34]:<34} peak {r['motion']['vm_MPa_old']:>10.1f} -> "
              f"{r['motion']['vm_MPa']:6.1f} MPa  {old} -> {r['verdict']}")
    # keep summary.json in step with the re-scored per-part files (it went stale once: 6 right-side parts)
    rows = [json.loads(f.read_text(encoding="utf-8")) for f in sorted(OUT.glob("*__*.json"))]
    (OUT / "summary.json").write_text(json.dumps({"results": rows}, indent=1) + "\n", encoding="utf-8")
    return 0


def main() -> int:
    if "--repeak" in sys.argv:
        return repeak()
    want = set(sys.argv[1:])
    red = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    tq, wrench = recorded()
    frames = json.loads(FRAMES.read_text(encoding="utf-8"))["joints"]
    moved = {b: np.asarray(d) / 1000.0 for b, d in red.get("moved_bodies_mm", {}).items()}
    for s_ in red["slots"]:      # ankle motor B moved out with its crank (tools/ankle_b_offset.py): so did the crank's pin
        if s_.get("ankle_b_offset_mm"):
            moved[s_["output_body"]] = -np.asarray(s_["frame"]["R"])[:, 2] * s_["ankle_b_offset_mm"] / 1000.0
    results = []
    for slot in red["slots"]:
        if want and slot["joint"] not in want:
            continue
        if "frame" not in slot:
            continue
        wr = slot_loads(slot, tq, wrench, frames, moved)
        for role, key in (("mount", "mount_part"), ("output", "output_part")):
            p = slot.get(key)
            if not p or (p.get("class") != "printed" and p.get("material") not in METALS):
                continue
            body = p.get("body") or (slot["stator_body"] if role == "mount" else slot["output_body"])
            try:
                r = analyse(slot, role, body, p["part"], wr, p.get("material"))
            except Exception as exc:  # noqa: BLE001
                r = {"slot": slot["joint"], "role": role, "part": p["part"], "error": repr(exc)[:300]}
            results.append(r)
            if "error" in r:
                print(f"{slot['joint']:<24} {role:<6} {p['part'][:36]:<36} ERROR {r['error']}", flush=True)
            else:
                mo, st = r["motion"], r["stall"]
                print(f"{slot['joint']:<24} {role:<6} {p['part'][:34]:<34} motion peak {mo['vm_MPa']:>6.1f} bulk "
                      f"{mo['vm_vol995_MPa']:>5.1f} MPa (SF {mo['safety_factor_bulk']:>5.2f}, {mo['over_allow_cm3']:.2f} cm3 over) | "
                      f"stall peak {st['vm_MPa']:>6.1f} bulk {st['vm_vol995_MPa']:>5.1f} | {r['verdict']} ({r['solve_s']} s)", flush=True)
    # merge into the summary: a run on some joints keeps the other joints' results
    sp = OUT / "summary.json"
    old = json.loads(sp.read_text(encoding="utf-8"))["results"] if sp.exists() else []
    done = {(r["slot"], r["role"], r["part"]) for r in results}
    merged = [r for r in old if (r.get("slot"), r.get("role"), r.get("part")) not in done] + results
    sp.write_text(json.dumps({"results": merged}, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
