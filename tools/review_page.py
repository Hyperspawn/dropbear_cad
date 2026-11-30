r"""The picture review board as one page: every figure numbered, captioned with what it shows and what to check, and a
note box per figure that the designer fills (kept in the artifact's db: collection "notes", one doc per figure slug).

    python tools/review_page.py [out dir]     -> out/review/site/index.html + img/*.webp
"""
from __future__ import annotations

import html
import json
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
REV = ROOT / "out/review"
SITE = REV / "site"
FEA = [r for r in (json.loads(f.read_text(encoding="utf-8")) for f in sorted((ROOT / "out/cad/fea").glob("*__*.json")))
       if "error" not in r]          # per-part results; fea/summary.json predates the re-scoring and is stale


def m(r):
    return min(r["motion"]["safety_factor_bulk"], r["stall"]["safety_factor_bulk"])


# (section id, section title, intro, [(slug, source image, title, what, check)])
SECTIONS = []


def sec(sid, title, intro, figs):
    SECTIONS.append((sid, title, intro, figs))


sec("notes", "From your notes", "What you marked, and what changed because of it.", [
    ("pins_ankle_b", REV / "pins_ankle_b.jpg", "#24 'brackets overlapping into the motor cad': fixed",
     "You were right: the X6-60's two locating pins stood inside the ankle-B standoff on both legs (25 mm3 each). "
     "Making the 10 mm standoff swept the plate along the motor axis, which keeps through-holes but fills blind holes. "
     "Pin holes restored (5.15 mm, 3.5 mm deep).", "Look right now?"),
    ("pins_hip", REV / "pins_hip.jpg", "The same check on every motor found six more pin clashes",
     "An exact check of each motor against every part (tools/motor_clash.py), plus the parts that turn past each pin: "
     "four stationary printed parts got pin holes (both elbow power-mount arms, the hip-yaw hard limit and strap). On "
     "both hip-pitch motors one pin is left out: the hip-yaw motor's cap turns through it (left from q = -30 deg in a "
     "squat, right even at rest). Each keeps one pin in its ring, its spigot and 10 bolts. Only clash left: in the "
     "arms-straight-down CAD pose the right hand's fingers touch the right hip motor (the old X10-S2 more so).",
     "OK to leave those two pins out, or would you rather notch the caps?"),
])

sec("robot", "The robot now", "Your assembly with the final motors in it, panelled and bare.", [
    ("mk16_hero", ROOT / "out/renders/mk16/hero.jpg", "Mk.16 panelled: the default look",
     "Cycles render of the final hardware inside the Mk.16 panel set (APEX colourway), in the garage set.",
     "Does the silhouette still read right with the bigger knee and shoulder motors under the panels?"),
    ("mk16_back", ROOT / "out/renders/mk16/back.jpg", "Mk.16 panelled, from behind",
     "Same build from the back: the butt houses the two hip-roll X8-120s.",
     "Anything poking through the back panels?"),
    ("motors_new_front", REV / "motors_new_front.jpg", "Which motor is where: final build",
     "Bare robot, motors coloured by type. Labels on the left side: the final motor and what the robot has today. "
     "10 x X8-120, 4 x X10-200, 4 x X6-60; the two twist and two wrist X8 Pros stay.",
     "Is every joint the motor you expect? Any joint you want to swap?"),
    ("motors_new_back", REV / "motors_new_back.jpg", "Which motor is where, from behind",
     "The back view shows the hip-roll pair in the butt and the hip-pitch / knee stack.", ""),
    ("motors_old_front", REV / "motors_old_front.jpg", "What your original CAD had",
     "The same view of your assembly before the swap: X10-S2 1:35 at hip roll, hip pitch and knee (no longer sold, which "
     "is why the robot carries CEM-60s there today), X10 1:7 at hip yaw and shoulder pitch, X8 Pro everywhere else.", ""),
])

sec("motors", "The motors: which, and why", "Sizes, what each motor can give, and what the joints asked for in 17 recorded "
    "motions (walk, squat, lunge, kick, jump, dance and more, with 1 kg hands).", [
    ("motor_lineup", REV / "motor_lineup.jpg", "The motors to scale",
     "MyActuator's own STEP models of the three new motors next to the motor models in your assembly. The new ones keep "
     "every solid of the official model (300-525k triangles).",
     "The X8-120 is 24 mm longer than the X8 Pro it replaces at the elbow and shoulder roll: that length drove most "
     "bracket changes."),
    ("motor_envelopes", REV / "motor_envelopes.jpg", "What each motor can give",
     "Torque against speed at the output: flat at the peak torque, then a line through the rated point down to no-load "
     "speed (the same model the simulator uses).", ""),
    ("torque_speed_legs", REV / "torque_speed_legs.jpg", "Legs: demand vs supply",
     "Every simulator step of the 17 motions as a dot, against the final motor (solid) and today's motor (dashed). "
     "Today's CEM-60 knee would fall short in 4.8 % of samples and the X8 Pro ankle B in 4.6 %; the final motors "
     "cover every sample.",
     "These are simulated torques on a robot ~7 kg heavier than Build B: real numbers come from the rig."),
    ("torque_speed_arms", REV / "torque_speed_arms.jpg", "Arms: demand vs supply",
     "Same for the arm. The elbow demand passes through the 4.8x elbow linkage, which is why its motor sees far more "
     "torque than the forearm alone needs.",
     "A 1:1 elbow linkage would let an X6-60 do this job (docs/ACTUATORS.md): worth redesigning?"),
    ("torque_use", REV / "torque_use.jpg", "How hard each motor works, 138 clips",
     "Average torque over rated, typical and hardest clip, Build B (today's motors) against the final build with hands. "
     "The ankle drops from 1.43x to 0.77x; the knee and hip pitch rise because the robot got heavier.", ""),
])

FIT = [("fit_hip_roll", "Hip roll"), ("fit_hip_yaw", "Hip yaw"), ("fit_hip_pitch", "Hip pitch"), ("fit_knee", "Knee"),
       ("fit_ankle_a", "Ankles A + B"), ("fit_shoulder_pitch", "Shoulder pitch"), ("fit_shoulder_roll", "Shoulder roll"),
       ("fit_elbow", "Elbow")]
FIT_NOTES = {
    "fit_hip_roll": ("The X8-120 is 26 mm smaller across than the X10-S2, so the butt bracket gets a new ring on the "
                     "X8-120's bolt circle and the driven hub becomes machined 7075.",
                     "The hub is now aluminium: OK to machine it, or keep PLA and thicken?"),
    "fit_hip_yaw": ("The hip-yaw plates are already aluminium: they are re-machined for the X8-120 (bore and bolt "
                    "circle), no printed change.", "Re-machining the existing plates vs new plates?"),
    "fit_hip_pitch": ("New mount ring on the hip bracket, driven hub in 7075. The ring was restored on 2026-11-30 "
                      "where the generator had over-cleared it (section 'Strengthening'): 2.3x / 4.2x now.",
                      "Happy with the restored ring's shape?"),
    "fit_knee": ("The X10-200 is 2 mm wider and 10.5 mm shorter than the X10-S2: 16 x M4 into the housing face, "
                 "the knee base re-machined.", "Look at the hip-pitch / knee stack: enough room for cables?"),
    "fit_ankle_a": ("Both ankle X8 Pros become X6-60s: smaller across (80 vs 98 mm) but 16 mm longer. Cranks in 7075 "
                    "(they bend past PLA). Motor B sits 10 mm further out on a printed standoff (section 7).",
                    "The cranks were PLA in your design: OK to machine them?"),
    "fit_shoulder_pitch": ("The X10-200 is 13 mm longer than the X10 1:7: it bolts through its back face, and the "
                           "whole arm moves 15.7 mm outward to clear the neck steppers.",
                           "15.7 mm wider shoulders: acceptable, or should the neck steppers move instead?"),
    "fit_shoulder_roll": ("X8 Pro to X8-120 (24 mm longer): the sleeve bracket re-made on the new bolt circle, the "
                          "interface plate re-machined.", ""),
    "fit_elbow": ("X8 Pro to X8-120. An X10-200 ran 9.5 mm into the twist motor and a steel bearing, so the elbow is "
                  "an X8-120; the cuff fins were trimmed to clear it.",
                  "Elbow linkage ratio 3.5-5.3x: a 1:1 linkage would cut the motor load by that much. Redesign?"),
}
sec("fit", "Fitting each motor: before and after",
    "Left: your original CAD. Right: the final motor fitted, with the old motor as a white ghost. Amber = printed part "
    "re-made, gold = aluminium re-machined. Left side shown; the right mirrors it.",
    [(s, REV / f"{s}.jpg", f"{t}: before and after", FIT_NOTES[s][0], FIT_NOTES[s][1]) for s, t in FIT])

CL = ROOT / "out/renders/cad_closeups"
sec("renders", "Rendered close-ups", "Cycles renders of the review scene: new motors by type, re-made printed parts "
    "peach, re-machined aluminium gold.", [
    ("cl_shoulder", CL / "shoulder.jpg", "Shoulder", "Shoulder pitch X10-200 (orange) and roll X8-120 (blue).", ""),
    ("cl_elbow", CL / "elbow.jpg", "Elbow", "Elbow X8-120 in the re-made hanger; the twist X8 Pro (violet) above it.", ""),
    ("cl_hip", CL / "hip.jpg", "Hips, front", "Hip yaw, hip roll and hip pitch X8-120s.", ""),
    ("cl_hip_back", CL / "hip_back.jpg", "Hips, back", "The hip-roll pair in the butt bracket.", ""),
    ("cl_knee", CL / "knee.jpg", "Knee", "Knee X10-200 under the hip-pitch X8-120.", ""),
    ("cl_ankle", CL / "ankle.jpg", "Ankles", "The four X6-60s in the shanks with the 7075 cranks.", ""),
])

SEC_NAMES = {"LH_elbow_joint": "Elbow", "LH_pitch": "Shoulder roll", "LH_roll": "Upper-arm twist (kept X8 Pro)",
             "LH_wrist_roll": "Wrist roll (kept X8 Pro)", "LH_yaw": "Shoulder pitch", "LL_hip_joint": "Hip pitch",
             "LL_knee_actuator_joint": "Knee", "LL_Revolute67": "Ankle A", "LL_Revolute81": "Ankle B",
             "PG_left_leg_pitch": "Hip roll", "PG_left_leg_roll": "Hip yaw"}
sec("sections", "Cut through each motor axis", "A half-section through the motor axis (r from the axis against "
    "distance along it). Grey line = the CAD motor's outline, blue = the new motor's real profile from the official "
    "model, red = its mounting face; coloured dots = every neighbouring part cut by that plane. Anything inside the blue "
    "box was cut back or moved.", [
    (f"sec_{j}", ROOT / f"out/cad/sections/{j}.png", f"{n}: section", "", "") for j, n in SEC_NAMES.items()])

fea_figs = []
groups = {}
for r in FEA:
    k = (r["slot"].replace("RL_", "LL_").replace("RH_", "LH_").replace("right_leg", "left_leg"), r["role"])
    groups.setdefault(k, []).append(r)
for (slot, role), rs in sorted(groups.items(), key=lambda kv: min(m(r) for r in kv[1])):
    r0 = rs[0]
    worst = min(rs, key=m)
    mat = "machined 7075-T6" if "7075" in r0["material"] else "PLA (solid print)"
    pr = worst.get("print") or {}
    what = (f"{r0['slot_name'].capitalize()} {role}, {mat}. Worst margin {m(worst):.1f}x "
            f"({'left' if worst['slot'][:2] in ('LL', 'LH') or 'left' in worst['slot'] else 'right'}); "
            f"verdict {', '.join(sorted({x['verdict'] for x in rs}))}.")
    if pr and "PLA" in r0["material"]:
        what += f" Printed flat it has {pr['flat_margin_bulk']:.1f}x with the real stress directions."
    chk = ""
    if m(worst) < 2:
        chk = ("Under 2x (worst of the 17 motions and a full-torque motor stall; motions alone "
               f"{min(x['motion']['safety_factor_bulk'] for x in rs):.1f}x). Add material, print it another way, or accept?")
    elif "hot spot" in {x["verdict"] for x in rs}:
        chk = "A small region over the allowable (red): fillet or thicken there?"
    fea_figs.append((f"fea_{slot.lower()}_{role}", REV / f"fea_{slot.lower()}_{role}.jpg",
                     f"{r0['slot_name'].capitalize()} {role}: {r0['part']}", what, chk))
sec("strength", "Strength: will the printed parts hold?",
    "Finite elements on every part in a motor's load path, loaded with the worst forces from the 17 motions and the "
    "motor's stall torque. Colour = stress over allowable (PLA 25 MPa solid, 7075 335 MPa); red = over. Cyan dots = "
    "where it is held, pink = where the load comes in.", [
        ("verdict_front", REV / "verdict_front.jpg", "Where every part stands",
         "Each analysed part coloured by its worst margin. Green 3x or more, lime 2-3x, amber 1.5-2x, red under 1.5x.",
         "Any part you would rather make in a different material or print differently?"),
        ("verdict_back", REV / "verdict_back.jpg", "Where every part stands, from behind", "", ""),
        ("fea_margins", REV / "fea_margins.jpg", "Every margin in one chart",
         "Bar = worst of motion and stall, tick = motion case, violet dot = printed flat. Under 1 would break.",
         ""),
    ] + fea_figs)

BOOST = [
    ("why_ll_hip_joint_mount", REV / "why_ll_hip_joint_mount.jpg", "Why the hip-pitch mount reads weakest",
     "In the hottest sector the new ring is only a ~3 mm ledge off your plate, and the stress piles up at the step. The "
     "generator cut the ring back for the hip-yaw hub swinging +-80 deg about the CAD pose; the joint really moves "
     "-50..+30 deg.", "Agree the real joint range (+5 deg) is the right clearance?"),
    ("why_lh_elbow_joint_output", REV / "why_lh_elbow_joint_output.jpg", "Why the elbow output reads low, and why it is fine",
     "The hot rings are the 12 M4 flange-bolt holes bearing the motor's full 120 N m stall torque: compression, which "
     "printed layers take well. With the real stress directions it is 3.8x even printed the worst way. Kept as is.",
     "OK to leave this part unchanged?"),
    ("boost_ll_hip_joint", REV / "boost_ll_hip_joint.jpg", "Hip-pitch mount: the variants, and the pick",
     "Material added only where nothing else is (motor, every other part, the hub's sweep), same loads and finite "
     "elements on a finer 1.4 mm mesh. Picked and applied to both sides: lim (+7 g): 1.2x -> 2.3x (left), 1.4x -> 2.7x "
     "(right) on the conservative screen; 4.2x / 5.1x printed the worst way. The bigger ones buy ~10 % for 2-4x the "
     "material. The moving-parts check finds nothing touching either mount.",
     "Want a bigger variant anyway, or a different shape (a rib, a gusset)?"),
    ("fea_ll_hip_joint_mount_after", REV / "fea_ll_hip_joint_mount.jpg", "Hip-pitch mount after the fix, both sides",
     "The restored ring carries the load evenly; small warm spots remain at a few bolt holes on the back.", ""),
]
sec("boost", "Strengthening the weakest part", "The lowest margin on the robot, found, explained and fixed "
    "(2026-11-30).",
    [b for b in BOOST if Path(b[1]).exists()])

sec("motion", "Moving parts and linkages", "What happens when the robot moves: clearances, the ankle linkage after "
    "the motor-B move, and the elbow bug in the simulator's model.", [
    ("ankle_gap", REV / "ankle_gap.jpg", "Why ankle motor B moved 10 mm out",
     "The X6-60 is longer than the X8 Pro, so its back ran into the 290 mm tie rod while walking (2.9 mm left, 5.7 mm "
     "right). Each mm outboard adds 1 mm of gap; 10 mm leaves 6.8 / 4.3 mm.", "Prefer a different offset?"),
    ("ankle_pose_left", REV / "ankle_pose_left.jpg", "Ankle B at its worst moment, left leg",
     "The leg posed exactly as the simulator had it at the closest approach, before and after the move.", ""),
    ("ankle_pose_right", REV / "ankle_pose_right.jpg", "Ankle B at its worst moment, right leg", "", ""),
    ("ankle_linkage", REV / "ankle_linkage.jpg", "The moved ankle against the simulated one",
     "Moving motor B changes the linkage by at most 0.34 deg (left) / 0.58 deg (right) of motor angle, so the sim "
     "results still hold. The rod tops swing about 3 deg out of the pin plane; that was already true before.",
     "Rod-end bearings at all four rod tops (instead of plain pin eyes): OK?"),
    ("elbow_fork", REV / "elbow_fork.jpg", "Why the simulated right elbow binds",
     "Your CAD is right: both hanger plates and the forearm's bearings share one axis. The plant USD's closure joints "
     "125 / 127 sit 2.3-4.7 mm off it, so the two plates fight once the elbow moves (worse on the right).",
     "Fix is in the simulator's model only. Want me to test the fix in a patched copy?"),
])

sec("bearings", "Skateboard bearings", "The 608s in the leg, from the BOM, checked against the joint forces of the 17 "
    "motions.", [
    ("bearings_leg", REV / "bearings_leg.jpg", "Where the bearings are",
     "Bearing joints in the left leg, coloured by peak load per bearing.", ""),
    ("bearing_loads", REV / "bearing_loads.jpg", "Bearing loads",
     "The knee four-bar's two pivots (Revolute29 / 119) and the foot pivot (Revolute88) peak at 2.1-2.4 kN on the left "
     "leg in the lunge, against one 608's 1.37 kN static rating. Everything else stays under 0.15x.",
     "Two 608s per pivot (boss +7 mm), or a 6001 / 6201 in a bigger seat?"),
])


CSS = """
:root{--bg:#0c0d10;--panel:#14161b;--line:#262a31;--fg:#e8eaee;--muted:#9aa1ad;--faint:#6b7280;--accent:#5b9bff;
--ok:#36bd6b;--warn:#f2a33a;--bad:#e8483e;--display:"Hubot Sans","Inter",system-ui,sans-serif;--body:"Inter",system-ui,sans-serif;color-scheme:dark}
/* one dark look: the renders are lit for a dark ground */
body{background:var(--bg);color:var(--fg);font-family:var(--body);font-size:15px;line-height:1.55}
.wrap{max-width:1500px;margin:0 auto;padding-left:max(16px,env(safe-area-inset-left,0px));padding-right:max(16px,env(safe-area-inset-right,0px));padding-block:0 80px}
header.top{position:sticky;top:env(safe-area-inset-top,0px);z-index:5;background:color-mix(in srgb,var(--bg) 92%,transparent);backdrop-filter:blur(8px);border-bottom:1px solid var(--line)}
body::before{content:"";position:fixed;inset:0 0 auto;height:env(safe-area-inset-top,0px);z-index:10;background:var(--bg)}
.top .in{max-width:1500px;margin:0 auto;padding:10px max(16px,env(safe-area-inset-right,0px)) 10px max(16px,env(safe-area-inset-left,0px));display:flex;gap:18px;align-items:center;flex-wrap:wrap}
.brand{font-family:var(--display);font-weight:700;letter-spacing:.02em}
nav{display:flex;gap:4px;flex-wrap:wrap}
nav a{color:var(--muted);text-decoration:none;font-size:13px;padding:4px 9px;border-radius:6px}
nav a:hover,nav a:focus-visible{color:var(--fg);background:var(--panel);outline:none}
.count{margin-left:auto;font-size:13px;color:var(--muted);font-variant-numeric:tabular-nums}
.hero{padding:44px 0 18px;max-width:900px}
.hero h1{font-family:var(--display);font-size:clamp(28px,4vw,44px);line-height:1.1;margin:0 0 12px;text-wrap:balance}
.hero p{color:var(--muted);margin:0 0 10px;max-width:70ch}
.key{display:flex;gap:16px;flex-wrap:wrap;margin-top:14px;font-size:13px;color:var(--muted)}
.key span{display:inline-flex;align-items:center;gap:7px}
.sw{width:12px;height:12px;border-radius:3px;display:inline-block}
section{padding-top:36px}
section>h2{font-family:var(--display);font-size:24px;margin:0 0 4px;text-wrap:balance}
section>p.intro{color:var(--muted);margin:0 0 18px;max-width:90ch}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(min(100%,640px),1fr));gap:22px}
figure{margin:0;background:var(--panel);border:1px solid var(--line);border-radius:10px;overflow:hidden;display:flex;flex-direction:column;min-width:0}
figure.flag-ok{border-color:color-mix(in srgb,var(--ok) 60%,var(--line))}
figure.flag-change{border-color:var(--warn)}
figure.flag-question{border-color:var(--accent)}
.imgbtn{display:block;padding:0;border:0;background:#0d0e11;cursor:zoom-in;width:100%}
.imgbtn img{display:block;width:100%;height:auto}
figcaption{padding:12px 14px 14px;display:flex;flex-direction:column;gap:6px;min-width:0}
.fh{display:flex;gap:10px;align-items:baseline}
.num{font-family:var(--display);font-weight:700;color:var(--accent);font-variant-numeric:tabular-nums;min-width:2.4em}
.ft{font-weight:600}
.what{color:var(--muted);margin:0}
.check{margin:0;color:var(--fg);font-size:14px}
.check b{color:var(--warn);font-weight:600}
.note{display:flex;flex-direction:column;gap:8px;margin-top:6px;border-top:1px solid var(--line);padding-top:10px}
.chips{display:flex;gap:6px;flex-wrap:wrap;align-items:center}
.chip{font:inherit;font-size:13px;color:var(--muted);background:transparent;border:1px solid var(--line);border-radius:999px;padding:3px 11px;cursor:pointer}
.chip:hover,.chip:focus-visible{color:var(--fg);border-color:var(--muted);outline:none}
.chip[aria-pressed="true"].c-ok{color:#0c0d10;background:var(--ok);border-color:var(--ok)}
.chip[aria-pressed="true"].c-change{color:#0c0d10;background:var(--warn);border-color:var(--warn)}
.chip[aria-pressed="true"].c-question{color:#0c0d10;background:var(--accent);border-color:var(--accent)}
textarea{font:inherit;font-size:14px;color:var(--fg);background:var(--bg);border:1px solid var(--line);border-radius:8px;padding:8px 10px;min-height:44px;resize:vertical;width:100%;box-sizing:border-box}
textarea:focus-visible{outline:2px solid var(--accent);outline-offset:1px}
.row{display:flex;gap:10px;align-items:center}
.save{font:inherit;font-size:13px;font-weight:600;color:#0c0d10;background:var(--accent);border:0;border-radius:7px;padding:6px 14px;cursor:pointer}
.save:disabled{opacity:.4;cursor:default}
.st{font-size:12.5px;color:var(--faint)}
.off .note{display:none}
#lb{position:fixed;inset:0;z-index:20;background:rgba(5,6,8,.96);display:flex;flex-direction:column}
#lb[hidden]{display:none}
#lb .bar{display:flex;gap:12px;align-items:center;padding:calc(10px + env(safe-area-inset-top,0px)) max(16px,env(safe-area-inset-right,0px)) 10px max(16px,env(safe-area-inset-left,0px));color:var(--muted);font-size:14px}
#lb .bar b{color:var(--fg)}
#lb .bar button{font:inherit;color:var(--fg);background:var(--panel);border:1px solid var(--line);border-radius:7px;padding:5px 12px;cursor:pointer}
#lb .bar .sp{margin-left:auto;display:flex;gap:8px}
#lb .view{flex:1;overflow:auto;display:flex;align-items:center;justify-content:center}
#lb img{max-width:100%;max-height:100%;cursor:zoom-in}
#lb.full .view{align-items:flex-start;justify-content:flex-start}
#lb.full img{max-width:none;max-height:none;cursor:zoom-out}
@media (prefers-reduced-motion:no-preference){figure{transition:border-color .2s}}
"""

JS = r"""
const figs=[...document.querySelectorAll('figure[data-slug]')];
const order=figs.map(f=>f.dataset.slug);
let db=null, notes={};
function paint(slug){
  const f=document.querySelector(`figure[data-slug="${slug}"]`); if(!f) return;
  const n=notes[slug]||{};
  f.classList.remove('flag-ok','flag-change','flag-question');
  if(n.verdict) f.classList.add('flag-'+n.verdict);
  f.querySelectorAll('.chip').forEach(c=>c.setAttribute('aria-pressed', String(c.dataset.v===n.verdict)));
  const ta=f.querySelector('textarea'); if(ta && document.activeElement!==ta && !ta.dataset.dirty) ta.value=n.text||'';
  const st=f.querySelector('.st'); if(st && n.updated) st.textContent='saved '+new Date(n.updated).toLocaleString();
}
function count(){
  const v=Object.values(notes).filter(n=>n.verdict||n.text);
  const ch=v.filter(n=>n.verdict==='change').length, q=v.filter(n=>n.verdict==='question').length;
  document.getElementById('count').textContent = v.length? `${v.length} noted · ${ch} to change · ${q} questions` : 'No notes yet';
}
function localStore(){ const K='dropbear-review-notes'; let cb=null;
  const all=()=>JSON.parse(localStorage.getItem(K)||'{}');
  const snap=()=>({metadata:{fromCache:false}, docs:Object.entries(all()).map(([id,v])=>({id, data:()=>v}))});
  return {collection:()=>({onSnapshot(f){cb=f; f(snap());},
    doc:(id)=>({set:async(v)=>{const a=all(); a[id]=v; localStorage.setItem(K, JSON.stringify(a)); if(cb) cb(snap());}})})};
}
async function write(slug, patch){
  if(!db) return;
  const f=document.querySelector(`figure[data-slug="${slug}"]`);
  const st=f.querySelector('.st'); st.textContent='saving…';
  const body={...(notes[slug]||{}), ...patch, fig:f.dataset.num, title:f.dataset.title, updated:new Date().toISOString()};
  try{ await db.collection('notes').doc(slug).set(body); notes[slug]=body; const ta=f.querySelector('textarea'); delete ta.dataset.dirty; paint(slug); count(); }
  catch(e){ st.textContent = e && e.code==='invalid_argument' ? 'You can view but not save notes here.' : 'Not saved: '+(e&&e.message||'try again'); }
}
figs.forEach(f=>{
  const slug=f.dataset.slug;
  f.querySelectorAll('.chip').forEach(c=>c.addEventListener('click',()=>{
    const cur=(notes[slug]||{}).verdict; write(slug,{verdict: cur===c.dataset.v ? '' : c.dataset.v});
  }));
  const ta=f.querySelector('textarea'), sv=f.querySelector('.save');
  ta.addEventListener('input',()=>{ta.dataset.dirty='1'; sv.disabled=false;});
  sv.addEventListener('click',()=>{sv.disabled=true; write(slug,{text:ta.value.trim()});});
  ta.addEventListener('keydown',e=>{ if((e.ctrlKey||e.metaKey)&&e.key==='Enter'){ sv.click(); }});
});
(async()=>{
  // notes live in this browser (localStorage); a hosted page can provide a shared store as window.reviewStore
  db = window.reviewStore || localStore();
  const t=setTimeout(()=>{document.getElementById('count').textContent='Notes not reachable yet';},10000);
  db.collection('notes').onSnapshot(s=>{
    if(!s.metadata.fromCache) clearTimeout(t);
    notes={}; s.docs.forEach(d=>{notes[d.id]=d.data()||{};});
    order.forEach(paint); count();
  }, e=>{clearTimeout(t); document.getElementById('count').textContent='Notes unavailable';});
})();
// lightbox
const lb=document.getElementById('lb'), lbi=lb.querySelector('img'), lbt=lb.querySelector('.t');
let cur=-1;
function show(i){ cur=(i+figs.length)%figs.length; const f=figs[cur]; lbi.src=f.querySelector('img').dataset.full; lbi.alt=f.dataset.title;
  lbt.innerHTML=''; const b=document.createElement('b'); b.textContent='#'+f.dataset.num+' '; lbt.append(b, document.createTextNode(f.dataset.title));
  lb.hidden=false; lb.classList.remove('full'); }
figs.forEach((f,i)=>f.querySelector('.imgbtn').addEventListener('click',()=>show(i)));
lb.querySelector('.prev').addEventListener('click',()=>show(cur-1));
lb.querySelector('.next').addEventListener('click',()=>show(cur+1));
lb.querySelector('.close').addEventListener('click',()=>{lb.hidden=true; figs[cur].scrollIntoView({block:'center'});});
lbi.addEventListener('click',()=>lb.classList.toggle('full'));
document.addEventListener('keydown',e=>{ if(lb.hidden) return;
  if(e.key==='Escape') lb.querySelector('.close').click(); if(e.key==='ArrowRight') show(cur+1); if(e.key==='ArrowLeft') show(cur-1); });
"""


def main() -> int:
    import sys
    global SITE
    if len(sys.argv) > 1:
        SITE = Path(sys.argv[1])
    img = SITE / "img"
    img.mkdir(parents=True, exist_ok=True)
    n = 0
    body = []
    nav = []
    for sid, title, intro, figs in SECTIONS:
        nav.append(f'<a href="#{sid}">{html.escape(title.split(":")[0])}</a>')
        cards = []
        for slug, src, ftitle, what, check in figs:
            if not Path(src).exists():
                print("MISSING", slug, src)
                continue
            n += 1
            im = Image.open(src).convert("RGB")
            full = img / f"{n:02d}_{slug}.webp"
            thumb = img / f"{n:02d}_{slug}_t.webp"
            w = min(im.width, 2400)
            im.resize((w, round(im.height * w / im.width)), Image.LANCZOS).save(full, quality=84, method=5)
            tw = min(im.width, 1100)
            im.resize((tw, round(im.height * tw / im.width)), Image.LANCZOS).save(thumb, quality=80, method=5)
            th = round(im.height * tw / im.width)
            cap = [f'<div class="fh"><span class="num">#{n}</span><span class="ft">{html.escape(ftitle)}</span></div>']
            if what:
                cap.append(f'<p class="what">{html.escape(what)}</p>')
            if check:
                cap.append(f'<p class="check"><b>Check:</b> {html.escape(check)}</p>')
            cap.append(
                f'<div class="note"><div class="chips" role="group" aria-label="Your verdict on #{n}">'
                f'<button class="chip c-ok" data-v="ok" aria-pressed="false" type="button">Looks right</button>'
                f'<button class="chip c-change" data-v="change" aria-pressed="false" type="button">Change this</button>'
                f'<button class="chip c-question" data-v="question" aria-pressed="false" type="button">Question</button></div>'
                f'<textarea id="note-{slug}" rows="2" placeholder="What should change? (Ctrl+Enter saves)" aria-label="Note on #{n}"></textarea>'
                f'<div class="row"><button class="save" type="button" disabled>Save note</button><span class="st"></span></div></div>')
            cards.append(
                f'<figure data-slug="{slug}" data-num="{n}" data-title="{html.escape(ftitle)}" id="f{n}">'
                f'<button class="imgbtn" type="button" aria-label="Open #{n} full size"><img src="img/{thumb.name}" '
                f'data-full="img/{full.name}" width="{tw}" height="{th}" loading="lazy" alt="{html.escape(ftitle)}"></button>'
                f'<figcaption>{"".join(cap)}</figcaption></figure>')
        body.append(f'<section id="{sid}"><h2>{html.escape(title)}</h2><p class="intro">{html.escape(intro)}</p>'
                    f'<div class="grid">{"".join(cards)}</div></section>')
    page = f"""<title>Dropbear Final Hardware Review</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&display=swap">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Hubot+Sans:wght@500;700&display=swap">
<style>{CSS}</style>
<header class="top"><div class="in"><span class="brand">Dropbear · final hardware</span><nav>{''.join(nav)}</nav>
<span class="count" id="count">Loading notes…</span></div></header>
<div class="wrap">
<div class="hero"><h1>Every step of the motor swap, for you to check</h1>
<p>Your CAD assembly with MyActuator's final motors fitted, every bracket they touch re-made, the printed parts put
through finite elements, and the moving parts run through 17 recorded motions. {n} pictures, numbered.</p>
<p>Mark each one <b>Looks right</b>, <b>Change this</b> or <b>Question</b>, add a note, and tell me "check my notes":
I read them straight from this page.</p>
<div class="key"><span><i class="sw" style="background:#3878f5"></i>X8-120</span><span><i class="sw" style="background:#f05c33"></i>X10-200</span>
<span><i class="sw" style="background:#24b875"></i>X6-60</span><span><i class="sw" style="background:#8f75f5"></i>X8 Pro (kept)</span>
<span><i class="sw" style="background:#f59e38"></i>re-made printed part</span><span><i class="sw" style="background:#dbb54d"></i>re-machined aluminium</span></div>
</div>
{''.join(body)}
<p class="st" style="margin-top:40px">Sources: dropbear_panels out/cad (REPORT.md, fea/, bearings.json, ankle_*.json, elbow_fork.json),
dropbear-wbc logs/web_motions (hw_final, 1 kg hands) and docs/ACTUATORS.md. All simulation and analysis: the rig decides.</p>
</div>
<div id="lb" hidden><div class="bar"><span class="t"></span><span class="sp"><button class="prev" type="button">← Prev</button>
<button class="next" type="button">Next →</button><button class="close" type="button">Close (Esc)</button></span></div>
<div class="view"><img alt=""></div></div>
<script>{JS}</script>
"""
    (SITE / "index.html").write_text(page, encoding="utf-8")
    tot = sum(f.stat().st_size for f in img.glob("*.webp"))
    print("figures", n, "images MB", round(tot / 1e6, 1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
