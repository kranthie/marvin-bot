"""Fasteners between made parts: bolt holes, bolt and thread checks, tool access, the bolt list.

The part generators declare their part-to-part joints as `Bolt`s (a socket-head screw through a
clearance hole in one part into a tapped hole in the other); `apply` cuts the holes into the two
parts and records the bolts on the head part. The motor-to-part screws are the actuators' own
patterns (cad/mounts.py) and stay counted by cad/export.py's actuator bolt sheet.

`python -m cad.fasteners` checks every joint group:

- load: each group alone carrying the load that passes it (the hand catch, the sideways fall
  onto the elbow, the joint torques it transmits; cad/fea.py's cases), split over its bolts as a
  rigid bolt group: tension from the force along the bolts and the moment about the group's
  centroid, shear from the force across them and the moment about their axis. Tension against
  the screw's proof load (12.9) needs SF 2.2, as the parts do; shear against the friction the
  preload (70% of proof) gives, SF 1.5, so the joint doesn't slip;
- thread: engagement at least 1.5 x the diameter (tapped aluminium), and the tapped hole with a
  1 mm wall all round inside its part (no breakout at an edge);
- access: a hex key's swept cylinder from the head 40 mm back along the screw's axis clear of the
  link's other parts and its motors, with the link assembled.

Usage:
  python -m cad.fasteners           # every group: worst bolt, thread and access
  python -m cad.fasteners --check   # exit 1 on any failure
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

THREADS = {  # mm; As: tensile stress area mm²; key: the hex key's clearance for access
    "M3": dict(d=3.0, clear=3.4, tap=2.5, head_d=5.5, head_h=3.0, As=5.03, key=6.0),
    "M4": dict(d=4.0, clear=4.5, tap=3.3, head_d=7.0, head_h=4.0, As=8.78, key=7.5),
    # a hardened dowel pin, 4 mm (reamed both sides; pressed in, no tool access needed)
    "D4": dict(d=4.0, clear=4.0, tap=4.0, head_d=4.0, head_h=0.0, As=12.6, key=0.0),
}
PROOF_MPA = 970.0  # class 12.9
PRELOAD = 0.7  # of proof
MU = 0.2  # aluminium faces, dry
SF_TENSION, SF_SLIP = 2.2, 1.5
LENGTHS = (6, 8, 10, 12, 14, 16, 20, 25, 30)  # stocked socket-head lengths


@dataclass
class Bolt:
    """One screw: its head seat `at` (link frame, mm), `axis` from the head to the tip, through
    `grip` mm of the head part into `engage` mm of thread in the nut part."""

    group: str
    thread: str
    at: tuple
    axis: tuple
    grip: float
    engage: float
    head_part: str
    nut_part: str
    carries: list = field(default_factory=list)  # load cases: "hand", "side", ("torque", joint)
    # where the link has two supports in parallel (a motor's output and a yoke's idler), the
    # share of each case that reaches this group: the reaction at the link's "cyl" (idler) or
    # "face" (output) supports in cad/fea.py's solve of the link
    via: str | None = None
    before: tuple = ()  # obstacles fitted after this screw (assembly order)
    dowels: int = 0  # hardened dowel pins in the joint (Ø`dowel_d`) taking its shear
    dowel_d: float = 4.0

    @property
    def length(self) -> int:
        need = self.grip + self.engage
        return next(x for x in LENGTHS if x >= need - 0.5)


def _cyl(at, axis, d: float, h: float, start: float = 0.0):
    """A build123d cylinder of diameter d from `start` to `start + h` along `axis` from `at`."""
    import build123d as bd  # noqa: PLC0415

    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    o = np.asarray(at, float) + a * start
    return bd.Solid.make_cylinder(d / 2, h, bd.Plane(origin=tuple(o), z_dir=tuple(a)))


def apply(parts: list, bolts: list[Bolt]) -> list:
    """The parts with every bolt's clearance hole (through the head part) and tapped hole (the
    tap drill, 1 mm deeper than the thread, in the nut part) cut, the bolts recorded on the head
    parts (`extra["bolts"]`)."""
    from .b3d import to_manifold  # noqa: PLC0415

    by = {p.name: p for p in parts}
    cuts: dict[str, list] = {}
    for b in bolts:
        t = THREADS[b.thread]
        cuts.setdefault(b.head_part, []).append(_cyl(b.at, b.axis, t["clear"], b.grip + 0.2, -0.1))
        cuts.setdefault(b.nut_part, []).append(_cyl(b.at, b.axis, t["tap"], b.engage + 1, b.grip))
        by[b.head_part].extra.setdefault("bolts", []).append(b)
    for name, cs in cuts.items():
        p = by[name]
        brep = p.brep
        for c in cs:
            brep = brep - c
        p.brep = brep
        p.solid = to_manifold(brep)
        if "fea_solid" in p.extra:
            fs = p.extra["fea_solid"]
            for c in cs:
                fs = fs - to_manifold(c)
            p.extra["fea_solid"] = fs
    return parts


def all_bolts(parts) -> list[Bolt]:
    return [b for p in parts for b in p.extra.get("bolts", [])]


def _shares(link: str, via: str, setup, cases: list) -> dict:
    """{case: share} of the load reaching the link's `via` supports, from its FEA solve."""
    from . import fea  # noqa: PLC0415

    mass, peak, joints, origin, parts = setup
    group = fea.groups(parts)[link]
    o = origin[link]
    parent = {v["child"]: k for k, v in joints.items()}
    child = {v["parent"]: k for k, v in joints.items() if not k.startswith("right_")}
    patches: dict[str, list] = {}
    for p in group:
        for i in p.extra.get("ifaces", []):
            kw = {k: i[k] for k in ("r0", "r1", "span", "rigid") if k in i}
            patches.setdefault(i["joint"], []).append(
                fea.Patch(i["kind"], i["centre"], i["axis"], **kw)
            )
    held, loaded = patches[parent[link]], patches[child[link]]
    model = fea.Model(group, size=4.0)
    out = {}
    for name, f, m in _loads_raw(cases, link, setup, np.zeros(3) + o * 0):
        about = np.zeros(3)
        model.solve(held, loaded, f, m, about)
        r = model.reactions
        tot = np.linalg.norm(sum(r)) or 1.0
        sel = [x for x, h in zip(r, held, strict=True) if h.kind == via]
        out[name] = min(np.linalg.norm(sum(sel)) / tot, 1.0) if sel else 1.0
    return out


def _loads_raw(cases, link: str, setup, c):
    mass, peak, joints, origin, _ = setup
    w = mass * 9.81
    o = origin[link]
    palm = origin["left_palm_link"] + np.array([0, 0, -60.0]) - o
    elbow = origin["left_forearm_link"] - o
    out = []
    for case in cases:
        if case == "hand":
            f = np.array([0.25, 0.15, 0.5]) * w
            out.append(("hand", f, np.cross(palm - c, f)))
        elif case == "side":
            f = np.array([0, -0.5, 0]) * w
            out.append(("side fall", f, np.cross(elbow - c, f)))
        else:
            _, j = case
            m = np.array(joints[j]["axis"], float) * peak[j] * 1000
            out.append((f"torque {j.removeprefix('left_')}", np.zeros(3), m))
    return out


def _loads(b_list: list[Bolt], link: str, setup):
    """(name, force N, moment N·mm about the group's centroid) for the group's load cases."""
    c = np.mean([b.at for b in b_list], axis=0)
    raw = _loads_raw(b_list[0].carries, link, setup, c)
    via = b_list[0].via
    if not via:
        return raw
    key = (link, via)
    if key not in _SHARE_CACHE:
        _SHARE_CACHE[key] = _shares(link, via, setup, b_list[0].carries)
    s = _SHARE_CACHE[key]
    return [(n, f * s.get(n, 1.0), m * s.get(n, 1.0)) for n, f, m in raw]


_SHARE_CACHE: dict = {}


def group_check(b_list: list[Bolt], link: str, setup) -> dict:
    """The worst bolt's tension SF and slip SF over the group's load cases."""
    t = THREADS[b_list[0].thread]
    proof = PROOF_MPA * t["As"]
    pre = PRELOAD * proof
    pts = np.array([b.at for b in b_list], float)
    a = np.array(b_list[0].axis, float)
    a = a / np.linalg.norm(a)
    c = pts.mean(axis=0)
    r = pts - c
    r_ax = r - np.outer(r @ a, a)  # in the joint's plane
    n = len(b_list)
    worst = dict(tension=np.inf, slip=np.inf, case="")
    for name, f, m in _loads(b_list, link, setup):
        f_ax, f_sh = f @ a, f - (f @ a) * a
        m_ax, m_be = m @ a, m - (m @ a) * a
        # tension: the force along the bolts shared, plus the bending moment over the pattern
        # (about the centroid; a lone row or a lone bolt takes it on its own lever, if any)
        tens = []
        for k in range(n):
            lever = np.cross(m_be, r_ax[k]) @ a if n > 1 else 0.0
            j2 = np.sum(np.linalg.norm(r_ax, axis=1) ** 2) or 1.0
            tens.append(max(f_ax / n + lever / j2, 0.0))
        if n == 1 and np.linalg.norm(m_be) > 0:
            tens[0] += np.linalg.norm(m_be) / (2 * t["d"])  # prying on the head's edge
        shear = []
        j2 = np.sum(np.linalg.norm(r_ax, axis=1) ** 2) or np.inf
        for k in range(n):
            s_t = abs(m_ax) * np.linalg.norm(r_ax[k]) / j2 if np.isfinite(j2) else 0.0
            shear.append(np.linalg.norm(f_sh) / n + s_t)
        sf_t = proof / max(max(tens), 1e-9)
        if b_list[0].dowels:  # the dowels take the shear: hardened steel, 600 MPa in shear
            cap = b_list[0].dowels * 600.0 * np.pi * (b_list[0].dowel_d / 2) ** 2
            sf_s = cap / max(sum(shear), 1e-9) * SF_SLIP / SF_TENSION
            if min(sf_t / SF_TENSION, sf_s / SF_SLIP) < min(
                worst["tension"] / SF_TENSION, worst["slip"] / SF_SLIP
            ):
                worst = dict(tension=sf_t, slip=sf_s, case=name)
            continue
        # slip: the friction of the clamp left after the tension, against the shear
        sf_s = min(
            MU * max(pre - tk, 0.0) / max(sk, 1e-9) for tk, sk in zip(tens, shear, strict=True)
        )
        if min(sf_t / SF_TENSION, sf_s / SF_SLIP) < min(
            worst["tension"] / SF_TENSION, worst["slip"] / SF_SLIP
        ):
            worst = dict(tension=sf_t, slip=sf_s, case=name)
    return worst


def thread_check(b: Bolt, parts_by: dict) -> str | None:
    """None if the thread is long enough and inside its part with a 1 mm wall, else why not."""
    from .b3d import to_manifold  # noqa: PLC0415

    t = THREADS[b.thread]
    if b.engage < 1.5 * t["d"] - 1e-6:
        return f"engagement {b.engage:.1f} mm < 1.5 d"
    p = parts_by[b.nut_part]
    wall = to_manifold(_cyl(b.at, b.axis, t["tap"] + 2.0, b.engage, b.grip))
    full = wall.volume()
    # the part's material in the wall's cylinder, plus the tap drill's own bore (cut from it)
    got = (wall ^ p.solid).volume() + np.pi * (t["tap"] / 2) ** 2 * b.engage
    if got < 0.97 * full:
        return f"thread breaks out of {b.nut_part} ({got / full:.0%} inside)"
    return None


def access_check(b: Bolt, obstacles: list) -> str | None:
    """None if a hex key reaches the head straight along the screw, else what is in the way."""
    from .b3d import to_manifold  # noqa: PLC0415

    t = THREADS[b.thread]
    sweep = to_manifold(_cyl(b.at, b.axis, t["key"], 40.0, -40.0 - t["head_h"] - 0.5))
    hits = []
    for name, solid in obstacles:
        if name in (b.head_part, *b.before):
            continue
        v = (sweep ^ solid).volume()
        if v > 20.0:  # mm³
            hits.append(name)
    return f"blocked by {', '.join(hits)}" if hits else None


def check(parts) -> list[str]:
    """Every group's report lines, and the failures."""
    from . import fea  # noqa: PLC0415

    setup = fea._setup()
    by = {p.name: p for p in parts}
    groups: dict[str, list[Bolt]] = {}
    for b in all_bolts(parts):
        groups.setdefault(b.group, []).append(b)
    motors = _motor_obstacles()
    lines, fails = [], []
    for g, bl in groups.items():
        link = by[bl[0].head_part].link
        res = group_check(bl, link, setup) if bl[0].carries else None
        obst = [(p.name, p.solid) for p in parts if p.link == link and p.material != "bought"]
        obst += motors.get(link, [])
        probs = [
            x
            for b in bl
            if not b.thread.startswith("D")
            for x in (thread_check(b, by), access_check(b, obst))
            if x
        ]
        sf = (
            f"tension SF {min(res['tension'], 99):5.1f}, "
            + ("dowel" if bl[0].dowels else "slip")
            + f" SF {min(res['slip'], 99):5.1f} ({res['case']})"
            if res
            else "locating only"
        )
        ok = not probs and (not res or (res["tension"] >= SF_TENSION and res["slip"] >= SF_SLIP))
        lines.append(
            f"{g:34} {len(bl)} x {bl[0].thread}x{bl[0].length:<3} {sf}  "
            + ("ok" if ok else "FAIL: " + "; ".join(sorted(set(probs)) or ["load"]))
        )
        if not ok:
            fails.append(g)
    return lines, fails


def _motor_obstacles() -> dict:
    """Each link's motors as cylinders (their STEP envelopes), as obstacles for access."""
    import yaml  # noqa: PLC0415

    from .lib import cyl  # noqa: PLC0415

    ROOT = Path(__file__).resolve().parent.parent

    skel = yaml.safe_load((ROOT / "description" / "skeleton.yaml").read_text())
    robot = yaml.safe_load((ROOT / "description" / "robot.yaml").read_text())
    acts = yaml.safe_load((ROOT / "description" / "actuators.yaml").read_text())
    out: dict[str, list] = {}
    for m in robot["motors"]:
        name = m["name"].replace("{side}", "left")
        if not name.startswith("left_") and "{side}" not in m["name"]:
            continue
        mount = skel["motor_mounts"].get(name)
        j = skel["joints"].get(name)
        if not mount and not j:
            continue
        link = mount["link"] if mount else j["parent"]
        xyz = np.array((mount or j)["xyz"]) * 1000
        env = acts[m["model"]].get("envelope_mm")
        if not env:
            continue
        axis = "xyz"[int(np.argmax(np.abs(m["output"])))]
        c = cyl(env[0], env[2], axis, tuple(xyz))
        out.setdefault(link, []).append((name, c))
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    from . import arm  # noqa: PLC0415

    parts = arm.parts()
    lines, fails = check(parts)
    print("\n".join(lines) or "no part-to-part bolts declared")
    n = sum(1 for _ in all_bolts(parts))
    print(f"{n} bolts in {len(lines)} groups (left arm); {len(fails)} failing")
    return 1 if (args.check and fails) else 0


if __name__ == "__main__":
    sys.exit(main())
