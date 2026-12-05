"""Magnet-held body shells: an optional add-on over the bare structure.

The robot is designed to look finished without them (graphite printed shells, aluminium
plates, the actuators' own housings). The shells give it a finished body: a smooth light
torso tapering to the waist, a white pelvis front with dark hip caps and discs, faceted thigh,
shin and upper arm shells in the torso's language (flat faces, cut corners, rounded edges, split
by grooves), dark knee and elbow caps, forearm sleeves, faceted shoes and a light neck
sleeve under the head, with the joints left visible between them. They add some fall protection.

Each shell is a 1.0 mm printed skin following its link's parts and motors at a 4 mm gap: the
hull of everything on the link, grown outward (rounded), or for the faceted limb shells a set
of planes each pushed out just clear of the parts; kept only where it cannot reach the next
link, and split where it must come off for service. It is slotted where it hugs a motor
housing (`vents`, for the motor's cooling), cut back round each joint's harness service
loop (`loop_rooms`), and given room wherever a cable of the harness has no way past it
(cad/wiring.py routes the harness inside the shells where it can). Each is held by magnets
(`magnet_spots`, `magnet_mount`): N52 disc magnets in printed posts on its inside, each
landing on a steel disc bonded into a shallow pocket in a part on its link (`seated` cuts the
pockets, so each disc's place is marked), placed where the post reaches the shell squarely, clear
of the harness, and kept far enough from every motor's
encoder that its field there stays under ENCODER_FIELD. Every shell pulls off by hand, and none
carries load. `python -m cad.covers --check` moves every joint through its range and
fails if a shell touches a part of another link.

They stay out of the physics model by default: tools/build_urdf.py writes them, with their
mass, only into description/urdf/marvin_bot_covers.urdf.
"""

from __future__ import annotations

import sys
from dataclasses import replace
from pathlib import Path

import manifold3d as mf
import numpy as np
import yaml

from . import arm, head, leg, shoulder_shell, torso, torso_shell
from .lib import Part, box, cyl, hull, union

ROOT = Path(__file__).resolve().parent.parent
GAP, SKIN = 4.0, 1.0


def _sphere_dirs() -> list[np.ndarray]:
    """42 directions spread over the sphere (an icosahedron, subdivided once): offsetting a
    hull along them rounds its edges."""
    t = (1 + 5**0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t)]
    v += [(0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    pts = [np.array(p, float) / np.linalg.norm(p) for p in v]
    edge = min(np.linalg.norm(pts[0] - q) for q in pts[1:])
    mids = []
    for i, a in enumerate(pts):
        for b in pts[i + 1 :]:
            if np.linalg.norm(a - b) < edge * 1.01:
                m = (a + b) / 2
                mids.append(m / np.linalg.norm(m))
    return pts + mids


_DIRS = _sphere_dirs()
BIG = 1000.0


def motors_on(link: str):
    """The motor housings carried by `link`, as solids (mm, link frame)."""
    sys.path.insert(0, str(ROOT / "tools"))
    import build_urdf

    return [motor_solid(m) for m in build_urdf.motor_placements() if m["link"] == link]


def motor_solid(m: dict):
    """A placed motor's housing (tools/build_urdf.py motor_primitives) as one solid, mm."""
    sys.path.insert(0, str(ROOT / "tools"))
    import build_urdf

    solids = []
    for p in build_urdf.motor_primitives(m):
        c = [x * 1000 for x in p["centre"]]
        if p["kind"] == "box":
            solids.append(box([x * 1000 for x in p["size"]], c))
        else:
            ax = "xyz"[int(np.argmax(np.abs(p["axis"])))]
            solids.append(cyl(p["d"] * 1000, p["length"] * 1000, ax, c))
    return union(*solids)


def offset_hull(solids, r: float):
    """Hull of `solids` grown by about r in every direction."""
    h = hull(*solids)
    return hull(*[h.translate(list(r * d)) for d in _DIRS])


def wrap(solids, keep, cut=(), extra: float = 0.0):
    """A cover skin around `solids`, kept inside the `keep` region, minus the `cut` regions;
    `extra` mm more gap gives a fuller, rounder shape over boxy parts."""
    g = GAP + extra
    skin = offset_hull(solids, g + SKIN) - offset_hull(solids, g)
    skin = skin ^ keep
    for c in cut:
        skin = skin - c
    return skin


# the elbow caps: (name, side along the elbow axis, radius, dome rise, rim depth), the outer
# one over the forearm's frame plate, the inner one over its yoke's bearing
ELBOW_CAPS = (("outer", 1, 50.0, 4.0, 5.0), ("inner", -1, 32.0, 3.0, 4.0))
CAP_CLEAR = 0.7  # the rim's gap to the plate under it
HIP_DISC = (54.0, 4.0, 5.0)  # the hip caps and discs: radius, dome rise, rim depth
KNEE_CAP = HIP_DISC  # the knee caps: radius, dome rise, rim depth
THIGH_CUTS = (18.0, 10.0, 10.0, 18.0)  # lower thigh's corner cuts at the knee, from front-outer
BAND_CUT, SHIN_CUT = 26.0, 18.0  # the upper thigh band's corner cuts at the top; the shin's
SLEEVE_CUT, UPPER_ARM_CUTS = 14.0, (12.0, 8.0, 8.0, 12.0)  # the upper arm's, at the cap and elbow
SHOE_TOP, SHOE_CUTS = -6.0, (40.0, 15.0)  # the shoe's top (foot frame), toe and heel corner cuts
BRIEF = (64.0, 28.0, 66.0)  # the pelvis front: band half-width, strip half-width, chamfer foot z

# magnet mounts (`magnet_spots`): N52 disc magnets in printed posts on a shell's inside, each onto
# a steel disc bonded to a part on the shell's link. Kind: magnet d, t; post d; disc d
MAGNETS = {"10x3": (10.0, 3.0, 15.0, 12.0), "6x2": (6.0, 2.0, 10.0, 8.0)}
DISC_T, MAG_GAP = 1.0, 0.6  # the disc's thickness; the magnet face's gap to it
DISC_POCKET = (0.6, 0.2, 1.0)  # a disc's pocket in its part: depth, oversize, least wall behind
SKIN_BEHIND = 0.6  # the least skin left behind a magnet where its pocket runs into the skin
POST_WALL, POST_FLOOR = 1.6, 1.0  # a post's wall, and its floor under the magnet
POST_SAG = (0.3, 2.5)  # the shell over a post: most it may dip in (a valley), curve away (mm)
B_REM, ENCODER_FIELD = 1.45, 0.8  # N52 remanence (T); most stray field at a motor's encoder (mT)
POST_REACH, POST_LEAN = 45.0, (25.0, 40.0)  # longest post; its lean to the shell (and fallback)
MAGNET_G = 15.0  # a magnet per this many grams of shell, 2 to 6
NOT_SEATS = ("ankle_rod", "ankle_crank", "clip", "bearing")  # parts a disc never goes on


def elbow_cap(face: float, sy: int, r: float, rise: float, rim: float):
    """A domed cap on the y axis (the elbow axis, forearm frame): a disc of radius r at y = face,
    domed `rise` further out (towards sy), with a rim `rim` deep back towards the arm; SKIN thick,
    open on the arm's side."""
    rs = (r**2 + rise**2) / (2 * rise)  # the dome's sphere

    def solid(i):
        disc = cyl(2 * (r - i), rim + rise + 1, "y", (0, face - sy * (rim - rise) / 2, 0))
        dome = mf.Manifold.sphere(rs - i, 128).translate([0, face + sy * (rise - rs), 0])
        return disc ^ dome ^ half("y", sy, face - sy * rim)

    return solid(0.0) - solid(SKIN).translate([0, -sy * SKIN, 0])


def half(axis: str, sign: int, at: float = 0.0, lo=None, hi=None):
    """The half-space beyond `at` along `axis` (sign +1: coordinate > at; -1: coordinate < at),
    optionally cut to lo < z < hi."""
    i = "xyz".index(axis)
    centre = [0.0, 0.0, 0.0]
    centre[i] = at + sign * BIG / 2
    region = box((BIG, BIG, BIG), centre)
    if lo is not None or hi is not None:
        lo = -BIG if lo is None else lo
        hi = BIG if hi is None else hi
        region = region ^ box((BIG, BIG, hi - lo), (0, 0, (lo + hi) / 2))
    return region


# the faceted limb shells (thigh, shin, upper arm), in the torso's language: flat faces and cut
# corners, their edges rounded, a limb's sections split by grooves
LEG_ROUND, ARM_ROUND = 8.0, 6.0  # edge rounding
GROOVE = 3.0
OCT = [np.array([np.cos(a), np.sin(a), 0.0]) for a in np.radians(np.arange(0, 360, 45))]


def points_in(solids, region) -> np.ndarray:
    """The vertices of `solids` inside `region` (mm)."""
    pts = [np.asarray((s ^ region).to_mesh().vert_properties)[:, :3] for s in solids]
    return np.vstack([p for p in pts if len(p)])


def halfspace(n, h: float):
    """The half-space n.p <= h (n a unit vector)."""
    n = np.asarray(n, float)
    u = np.cross(n, [0.0, 0.0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0.0, 0.0])
    u /= np.linalg.norm(u)
    return box((BIG, BIG, BIG), (-BIG / 2, 0, 0)).transform(
        np.c_[n, u, np.cross(n, u), h * n].tolist()
    )


def facet_shell(planes, z0: float, z1: float, r: float):
    """A SKIN-thick shell whose inner face is bounded by `planes` ((n, h): n.p <= h), its edges
    rounded by r, open at z0 and z1."""

    def body(off):
        # just past the rounding: further out, steep faces close to a near-degenerate apex
        core = half("z", 1, z0 - r - 1) ^ half("z", -1, z1 + r + 1)
        for n, h in planes:
            core = core ^ halfspace(n, h + off - r)
        return offset_hull([core], r)

    return (body(SKIN) - body(0.0)) ^ half("z", 1, z0) ^ half("z", -1, z1)


def _offset_at(plane, z: float) -> float:
    n, h = plane
    return (h - n[2] * z) / np.linalg.norm(n[:2])


def hinged(d0, pts, zj: float, z_end: float, cuts):
    """Planes hinged off the edges of an octagon round the z axis (offsets d0 along OCT) at zj,
    leaning in towards z_end as far as `pts` allow (by GAP): the faces as far as they can, the
    corners so their cuts' legs come to `cuts` at z_end (less where the points need)."""
    sgn = 1.0 if z_end > zj else -1.0
    s = sgn * (pts[:, 2] - zj)
    near = s > 1

    def lean(i, want=None):
        t = float(((d0[i] - pts[near] @ OCT[i] - GAP) / s[near]).min()) if near.any() else 0.7
        if want is not None:
            t = min(t, (d0[i] - want) / abs(z_end - zj))
        t = float(np.clip(t, -0.2, 0.7))
        n = np.array([OCT[i][0], OCT[i][1], sgn * t])
        return n / np.linalg.norm(n), (d0[i] + sgn * t * zj) / np.linalg.norm(n)

    planes = [lean(i) if i % 2 == 0 else None for i in range(8)]
    for i, c in zip((1, 3, 5, 7), cuts, strict=True):
        da, db = _offset_at(planes[i - 1], z_end), _offset_at(planes[(i + 1) % 8], z_end)
        planes[i] = lean(i, (da + db - c) / np.sqrt(2))
    return planes


def corner_cut(pts, fa, fb, cut: float, zs):
    """A 45-degree cut of leg `cut` along the corner of face planes fa and fb, through the
    heights zs, moved out where `pts` need it (by GAP)."""
    (na, ha), (nb, hb) = fa, fb
    ua, ub = (v * [1, 1, 0] / np.linalg.norm(v[:2]) for v in (na, nb))
    da = np.cross(ua, [0, 0, 1.0]) * (-1 if np.cross(ua, [0, 0, 1.0]) @ ub > 0 else 1)
    db = np.cross(ub, [0, 0, 1.0]) * (-1 if np.cross(ub, [0, 0, 1.0]) @ ua > 0 else 1)
    q = []
    for z in zs:
        p = np.linalg.solve(np.array([na, nb, [0, 0, 1.0]]), [ha, hb, z])
        q += [p + cut * da, p + cut * db]
    q = np.array(q)
    n = np.linalg.svd(q - q.mean(0))[2][2]
    n = n if n @ (ua + ub) > 0 else -n
    return n, max(float((pts @ n).max()) + GAP, float(n @ q.mean(0)))


def parts(harness: bool = True) -> list[Part]:
    """The shells (left side and centre), their magnets and discs. harness=False: the shells
    before the harness's rooms and the magnets, as cad/wiring.py routes the harness inside."""
    by_link: dict[str, list] = {}
    for p in leg.parts() + torso.parts() + arm.parts() + head.parts():
        by_link.setdefault(p.link, []).append(p.solid)

    skel = yaml.safe_load((ROOT / "description" / "skeleton.yaml").read_text())
    # equipment still drawn as estimate boxes (computer, battery, electronics) also gets covered
    for b in skel["bodies"]:
        if b["budget"] in ("compute", "battery", "keep_alive", "electronics"):
            by_link.setdefault(b["link"], []).append(
                box([x * 1000 for x in b["size"]], [x * 1000 for x in b["xyz"]])
            )

    def on(link):
        return by_link.get(link, []) + motors_on(link)

    out: list[Part] = []
    keep_out: dict[str, list] = {}  # what a shell's magnet posts must clear besides its link

    def add(name, link, solid):
        out.append(Part(name, link, "petg", solid, "cover"))  # white PETG

    j = {k: [x * 1000 for x in v["xyz"]] for k, v in skel["joints"].items()}
    acts = yaml.safe_load((ROOT / "description" / "actuators.yaml").read_text())

    def env(model):
        d, _, t = acts[model]["envelope_mm"]
        return d, t

    d04, t04 = env("RS04")
    robot = yaml.safe_load((ROOT / "description" / "robot.yaml").read_text())
    robot_joints = robot["joints"]
    models = {m["name"].replace("{side}", "left"): m["model"] for m in robot["motors"]}
    _, t_yaw = env(models["left_shoulder_yaw"])
    d_elbow, _ = env(models["left_elbow"])
    d00, t00 = env("RS00")

    # --- torso: a white chest over four dark bands (cad/torso_shell.py), each in a front half
    # and a back half (the back half comes off for the battery). The chest halves split down the
    # middle too, to fit the printer; the bands' halves are one piece each.
    sh = j["left_shoulder_pitch"]
    chest, bands = torso_shell.shell(
        union(*on("torso_link")), GAP, SKIN, (sh[1], sh[2]), j["neck_yaw"][2]
    )
    for name, s_ in (("front", 1), ("back", -1)):
        for side, sy in (("l", 1), ("r", -1)):
            q = chest ^ half("x", s_, -20) ^ half("y", sy, 0)
            add(f"torso_cover_{name}_{side}", "torso_link", q)
        add(f"torso_band_{name}", "torso_link", bands ^ half("x", s_, -20))

    # --- neck sleeve (light, flexible print): from inside the torso shell's neck opening up
    # into the head, turning with neck yaw; the head pitches over it
    nz = j["neck_pitch"][2]
    bot = -22.0  # just above the torso bridge; flaring towards the collar

    # oval at the top: wide side to side for the head frame's plates, narrow front to back so
    # the chin clears it looking down
    def oval(w, d, z):
        return cyl(w, 2, "z").scale([d / w, 1.0, 1.0]).translate([0, 0, z])

    # its top 5 mm up through the hole in the helmet's floor (cad/head.py), so no gap shows
    # between them
    top = nz + head.HELMET_BOTTOM + 5.0
    sleeve = hull(cyl(92, 2, "z", (0, 0, bot)), oval(84, 60, top)) - hull(
        cyl(88, 2, "z", (0, 0, bot - 2)), oval(80, 56, top + 2)
    )
    add("neck_cover", "neck_link", sleeve)

    # --- pelvis front (white): round the pelvis frame and the waist motor in front, a band
    # +-BRIEF[0] wide under the torso shell (above the hip roll brackets' swing), chamfered in
    # to a strip +-BRIEF[1] wide between the hips; not under the front of the gussets, where the
    # thighs swing to the centre line. The back is left bare but for the hip discs.
    pel = [m_ for m_ in on("pelvis") if abs((m_.bounding_box()[1] + m_.bounding_box()[4]) / 2) < 50]
    waist_top = j["waist_yaw"][2] + 18.0  # below the torso shell's bottom edge
    bw, sw, cz = BRIEF
    outline = [(bw, waist_top), (bw, cz + bw - sw), (sw, cz), (sw, -75.0)]
    ring = outline + [(-y, z) for y, z in reversed(outline)]
    brief = (
        mf.CrossSection([ring[::-1]])
        .extrude(BIG)
        .transform([[0, 0, 1, -BIG / 2], [1, 0, 0, 0], [0, 1, 0, 0]])
    )
    front = wrap(
        pel,
        (brief ^ half("z", -1, waist_top) ^ half("z", 1, -75) ^ half("x", 1, -60))
        - (half("x", 1, -62) ^ half("z", -1, -10)),
    )
    add("pelvis_front_cover", "pelvis", front)

    # --- hip discs (dark), behind the pelvis: a shallow dome over each hip roll motor's back
    # end, its rim just off the pelvis's back plate
    plate = next(p_.solid for p_ in torso.parts() if p_.name == "pelvis_back")
    face = -plate.bounding_box()[0] + CAP_CLEAR + HIP_DISC[2]
    disc = elbow_cap(face, 1, *HIP_DISC).rotate([0, 0, 90])  # facing back (-x)
    add("left_hip_disc", "pelvis", disc.translate([0, j["left_hip_roll"][1], 0]))

    # --- hip caps (dark), on the hip pitch links: a dome over the outer end of the pitch axis,
    # like the elbow caps
    near = [m_ for m_ in on("left_hip_pitch_link") if m_.bounding_box()[2] > -60]  # round the axis
    face = max(m_.bounding_box()[4] for m_ in near) + CAP_CLEAR + HIP_DISC[2]
    add("left_hip_cap", "left_hip_pitch_link", elbow_cap(face, 1, *HIP_DISC))

    # --- thigh: three sections on one octagon round the hip yaw axis, split by grooves, so each
    # facet runs on from one to the next: the upper band (on the hip pitch link, round the pitch
    # yoke under the motor), the top band (round the thigh's yaw ring and floor, which turn with
    # yaw under the upper band) and the lower thigh (to the knee; over the knee motor only in
    # front). The octagon clears the floor and ring all round and the lower thigh's parts at its
    # corners; each face and corner of the upper band and lower thigh hinges off its edges, in
    # as far as the parts allow, the lower thigh's corner cuts narrowing to THIGH_CUTS at the
    # knee. The back of the inner side stays open (harness)
    knee_z = j["left_knee"][2]
    yaw = np.array(j["left_hip_yaw"])
    named_leg = {p.name: p.solid for p in leg.parts()}
    top = leg.YAW_RING_FRONT - 1
    floor = named_leg["left_thigh_floor"].bounding_box()[2]
    back_lo, cap_lo = knee_z + d04 / 2 + 10, knee_z - 10
    band_lo, band_hi = leg.YAW_RING_FRONT + 1, -d04 / 2 - 8 - yaw[2]  # thigh frame
    thigh = on("left_thigh_link")
    ring_pts = points_in(thigh, half("z", 1, floor - 1) ^ half("z", -1, top + 1))
    low_pts = points_in(
        thigh,
        (half("z", 1, back_lo) ^ half("z", -1, floor + 1))
        + (half("z", 1, cap_lo) ^ half("z", -1, back_lo + 1) ^ half("x", 1, 39)),
    )
    band_pts = (
        points_in(
            on("left_hip_pitch_link"),
            half("z", 1, yaw[2] + band_lo - 1)
            ^ half("z", -1, yaw[2] + band_hi + 1)
            ^ half("x", 1, -39)
            ^ half("y", 1, -31),
        )
        - yaw
    )
    r0 = float(np.hypot(*ring_pts[:, :2].T).max()) + GAP
    d0 = [
        max(r0, float((ring_pts @ u).max()) + GAP, float((low_pts @ u).max()) + GAP if i % 2 else 0)
        for i, u in enumerate(OCT)
    ]
    strip = half("x", -1, -25) ^ half("y", -1, -10)
    lower = facet_shell(
        hinged(d0, low_pts, floor, cap_lo, THIGH_CUTS), cap_lo, floor - GROOVE / 2, LEG_ROUND
    )
    add(
        "left_thigh_cover",
        "left_thigh_link",
        lower ^ ((half("z", 1, back_lo) + half("x", 1, 40)) - strip),
    )
    ring = facet_shell(list(zip(OCT, d0, strict=True)), floor + GROOVE / 2, top, LEG_ROUND)
    add("left_thigh_top_cover", "left_thigh_link", ring - strip)
    band = facet_shell(
        hinged(d0, band_pts, band_lo, band_hi, (BAND_CUT,) * 4), band_lo, band_hi, LEG_ROUND
    )
    band = band ^ half("x", 1, -38 - yaw[0])  # the hip roll motor and carrier pass behind it
    band = band ^ half("y", 1, -30 - yaw[1])  # and the pelvis inboard of it as the hip flexes
    add("left_upper_thigh_cover", "left_hip_pitch_link", band.translate(list(yaw)))

    # --- shin: front and sides from below the knee to above the ankle, in the thigh's faces:
    # the front leaning back 6 degrees, the sides closing in 5 degrees towards the ankle, the
    # front corners cut SHIN_CUT and its top edge chamfered; open behind x 12, where the ankle
    # cranks and push rods move
    ankle_z = j["left_ankle_pitch"][2]
    lo, hi, back = ankle_z + 55, -d04 / 2 - 12, 12.0
    pts = points_in(
        on("left_shin_link"), half("z", 1, lo - 2) ^ half("z", -1, hi + 2) ^ half("x", 1, back - 1)
    )

    def face(n):
        n = np.asarray(n, float) / np.linalg.norm(n)
        return n, float((pts @ n).max()) + GAP

    lean, close = np.radians(6), np.radians(5)
    front = face([np.cos(lean), 0, -np.sin(lean)])
    sides = [face([0, s * np.cos(close), -np.sin(close)]) for s in (1, -1)]
    edge = face([1, 0, 1])
    planes = [front, *sides, (edge[0], max(edge[1], (_offset_at(front, hi) + hi - 8) / np.sqrt(2)))]
    planes += [face([1, 0, -1])] + [corner_cut(pts, front, s, SHIN_CUT, (hi, lo)) for s in sides]
    add(
        "left_shin_cover",
        "left_shin_link",
        facet_shell(planes, lo, hi, LEG_ROUND) ^ half("x", 1, back),
    )

    # --- knee caps (dark), on the shin: a dome over each end of the knee axis, like the elbow
    # caps, its rim just off the shin's outer knee plate (outside) and its inner plate (inside)
    near = [
        p.solid
        for p in leg.parts()
        if p.link == "left_shin_link" and p.solid.bounding_box()[5] > -70
    ]
    ys = [y for m in near for y in (m.bounding_box()[1], m.bounding_box()[4])]
    for name, sy in (("outer", 1), ("inner", -1)):
        face_y = (max(ys) if sy > 0 else min(ys)) + sy * (CAP_CLEAR + KNEE_CAP[2])
        add(f"left_knee_cap_{name}", "left_shin_link", elbow_cap(face_y, sy, *KNEE_CAP))

    # --- upper arm: the sleeve on the shoulder roll link (round the yaw motor and the roll
    # plate's legs, from under the shoulder cap to the yaw ring) and the cover on the upper arm
    # (which turns with yaw under it, down to the elbow motor and down its back), on one octagon
    # round the yaw axis as the thigh's: it clears the upper arm's ring, which turns inside the
    # sleeve's bottom, round, and the parts either side of the groove; each face and corner
    # hinges off it, the sleeve's up to the cap, the cover's down to the elbow
    named = {p.name: p.solid for p in arm.parts()}
    dz = j["left_shoulder_yaw"][2]  # the upper arm's frame in the roll link's, on the yaw axis
    s_top = named["left_shoulder_roll_top"].bounding_box()[2] - GAP - dz  # upper arm frame
    s_bot = named["left_shoulder_yaw_ring"].bounding_box()[2] - dz
    # the yaw motor's centre in the upper arm's frame (skeleton.yaml motor_mounts)
    yaw_mount = skel.get("motor_mounts", {}).get("left_shoulder_yaw", {}).get("xyz")
    um_z = (yaw_mount[2] * 1000 - dz) if yaw_mount else 0.0
    c_top, el_z = um_z - t_yaw / 2 - 8, j["left_elbow"][2]
    c_band = el_z + d_elbow / 2 + 6  # all round down to here, then down the elbow motor's back
    roll_link = on("left_shoulder_roll_link")
    turning = []
    for m in on("left_upper_arm_link"):
        b = m.bounding_box()
        lo_, hi_ = max(b[2], s_bot), min(b[5], s_top)
        if hi_ > lo_:
            r = max(abs(v) for v in (b[0], b[1], b[3], b[4]))
            turning.append(cyl(2 * r, hi_ - lo_, "z", (0, 0, (lo_ + hi_) / 2)))
    s_pts = points_in(
        [m.translate([0, 0, -dz]) for m in roll_link] + turning,
        half("z", 1, s_bot - 1) ^ half("z", -1, s_top + 1),
    )
    c_pts = points_in(
        on("left_upper_arm_link"),
        (half("z", 1, c_band) ^ half("z", -1, c_top + 1))
        + (half("z", 1, el_z - 1) ^ half("z", -1, c_band + 1) ^ half("x", -1, -23)),
    )
    r_turn = max(
        float(np.hypot(*points_in([t], half("z", 1, -BIG))[:, :2].T).max()) for t in turning
    )
    near_s, near_c = s_pts[s_pts[:, 2] < s_bot + 25], c_pts[c_pts[:, 2] > c_top - 25]
    d0 = [
        max(r_turn + GAP, float((near_s @ u).max()) + GAP, float((near_c @ u).max()) + GAP)
        for u in OCT
    ]
    zj = (s_bot + c_top) / 2
    upper_sleeve = facet_shell(
        hinged(d0, s_pts, zj, s_top, (SLEEVE_CUT,) * 4), s_bot, s_top, ARM_ROUND
    )
    upper_sleeve = upper_sleeve.translate([0, 0, dz])
    add("left_upper_arm_sleeve", "left_shoulder_roll_link", upper_sleeve)
    upper_arm = facet_shell(hinged(d0, c_pts, zj, el_z, UPPER_ARM_CUTS), el_z, c_top, ARM_ROUND)
    # the forearm swings forward of the elbow motor, never back
    upper_arm = upper_arm ^ (half("z", 1, c_band) + half("x", -1, -24))
    add("left_upper_arm_cover", "left_upper_arm_link", upper_arm)

    # --- shoulder cap (cad/shoulder_shell.py): over the shoulder roll motor, clear of the roll
    # link, its sleeve and the upper arm as the arm rolls through its range
    ro = np.array(j["left_shoulder_roll"])
    yo = ro + np.array(j["left_shoulder_yaw"])
    moving = [m.translate(list(ro)) for m in roll_link + [upper_sleeve]]
    moving += [m.translate(list(yo)) for m in on("left_upper_arm_link")]
    lo, hi = next(r["range"] for r in robot_joints if r["name"] == "{side}_shoulder_roll")
    # its magnet posts keep clear of the roll link and the arm as they roll under it
    keep_out["left_shoulder_cover"] = [
        m.translate([0, -ro[1], -ro[2]]).rotate([a, 0, 0]).translate([0, ro[1], ro[2]])
        for m in moving
        for a in range(int(lo), int(hi) + 1, 5)
    ]
    add(
        "left_shoulder_cover",
        "left_shoulder_pitch_link",
        shoulder_shell.cap(
            on("left_shoulder_pitch_link"),
            moving,
            (ro[1], ro[2]),
            range(int(lo), int(hi) + 1, 3),
            GAP,
            SKIN,
        ),
    )

    el = j["left_elbow"]

    # --- elbow caps (dark), on the forearm: a shallow dome over each end of the elbow axis, its
    # rim just off the forearm's outer plates, where it clips on
    fore = on("left_forearm_link")
    ys = [y for m in fore for y in (m.bounding_box()[1], m.bounding_box()[4])]
    for name, sy, r, rise, rim in ELBOW_CAPS:
        face = (max(ys) if sy > 0 else min(ys)) + sy * (CAP_CLEAR + rim)
        add(f"left_elbow_cap_{name}", "left_forearm_link", elbow_cap(face, sy, r, rise, rim))

    # --- forearm sleeve: from the elbow caps' rim (GAP outside the larger cap) to the wrist
    # output, clear of the upper arm, its motor and its cover as the elbow flexes
    wr = j["left_wrist_yaw"]
    r_top = max(c[2] for c in ELBOW_CAPS) + GAP
    forearm = wrap(fore, half("z", 1, wr[2] - t00 / 2 + 2) - cyl(2 * r_top, BIG, "y"))
    el_lo, el_hi = next(r["range"] for r in robot_joints if r["name"] == "{side}_elbow")
    upper_g = union(
        *[
            m.translate([-v for v in el]).hull().minkowski_sum(mf.Manifold.sphere(GAP, 16))
            for m in on("left_upper_arm_link") + [upper_arm]
        ]
    )
    forearm = forearm - union(
        *[upper_g.rotate([0, a, 0]) for a in range(int(el_lo), int(el_hi) + 1, 3)]
    )
    add(
        "left_forearm_cover",
        "left_forearm_link",
        max(forearm.decompose(), key=lambda m: m.volume()),
    )

    # --- shoe: faceted walls rising from the sole's top, the front leaning back, the heel and
    # sides leaning in, the toe corners cut SHOE_CUTS[0] and the heel's SHOE_CUTS[1], a top face
    # closing over the toes and rising back to the instep, its front edge chamfered; open round
    # the ankle, where the shin, the ankle cross and the push rods move
    foot = on("left_foot_link")
    sole = next(p.solid for p in leg.parts() if p.name == "left_foot_sole")
    z0, z1 = sole.bounding_box()[5] + 0.5, SHOE_TOP
    pts = points_in(foot, half("z", 1, z0) ^ half("z", -1, z1))
    toe_pts = pts[pts[:, 0] > 45]

    def face(n, p=pts):
        n = np.asarray(n, float) / np.linalg.norm(n)
        return n, float((p @ n).max()) + GAP

    fr, back_lean, side_lean = np.radians(8), np.radians(6), np.radians(3)
    front = face([np.cos(fr), 0, np.sin(fr)])
    back = face([-np.cos(back_lean), 0, np.sin(back_lean)])
    sides = [face([0, s * np.cos(side_lean), np.sin(side_lean)]) for s in (1, -1)]
    edge = face([1, 0, 1], toe_pts)
    xf = (front[1] - front[0][2] * z1) / front[0][0]  # the front face's x at the top
    planes = [front, back, *sides, face([0.26, 0, 1], toe_pts)]
    planes += [(edge[0], max(edge[1], (xf + z1 - 30) / np.sqrt(2)))]
    planes += [corner_cut(pts, front, s, SHOE_CUTS[0], (z0, z1)) for s in sides]
    planes += [corner_cut(pts, back, s, SHOE_CUTS[1], (z0, z1)) for s in sides]
    add("left_shoe_cover", "left_foot_link", facet_shell(planes, z0, z1, LEG_ROUND))

    # vents where a shell hugs a motor housing, and room for the harness's service loops
    made_parts = leg.parts() + torso.parts() + arm.parts() + head.parts()
    rooms = loop_rooms(skel, {p.name: p for p in made_parts})
    for k, p in enumerate(out):
        solid = p.solid - vents(p.link)
        for link, room in rooms:
            if link == p.link:
                solid = solid - room
        out[k] = Part(p.name, p.link, p.material, solid, p.process)
    if not harness:
        return out

    # room for the harness wherever a cable (description/harness_routes.yaml) meets a shell
    from . import wiring  # noqa: PLC0415

    cables = wiring.rooms()
    made_parts = wiring.drilled(made_parts)  # the discs keep off the harness's tie holes
    for k, p in enumerate(out):
        if p.link in cables:
            out[k] = Part(p.name, p.link, p.material, p.solid - cables[p.link], p.process)

    # magnets: posts on each shell's inside onto steel discs on its link's parts
    enc = encoders(skel)
    seats = {}
    for p in made_parts:
        if not any(w in p.name for w in NOT_SEATS):
            seats.setdefault(p.link, []).append((p.name, p.solid, DISC_POCKET[0]))
    hardware = []
    for k, p in enumerate(out):
        spots = magnet_spots(
            p.solid,
            p.mass() * 1000,
            seats.get(p.link, []),
            on(p.link) + keep_out.get(p.name, []),
            [r for link, r in rooms if link == p.link]
            + ([cables[p.link]] if p.link in cables else []),
            enc[p.link],
        )
        if not spots:  # where no part is in reach: discs on a motor housing's side
            housings = [(f"{p.link}_motor_{i}", m, 0.0) for i, m in enumerate(motors_on(p.link))]
            spots = magnet_spots(
                p.solid,
                p.mass() * 1000,
                seats.get(p.link, []) + housings,
                on(p.link) + keep_out.get(p.name, []),
                [r for link, r in rooms if link == p.link]
                + ([cables[p.link]] if p.link in cables else []),
                enc[p.link],
            )
        if not spots:
            raise ValueError(f"no room for a magnet in {p.name}")
        solid, mags, discs = magnet_mount(p.solid, spots)
        out[k] = Part(p.name, p.link, p.material, solid, p.process)
        count = ", ".join(
            f"{n} x {kind} mm" for kind in MAGNETS if (n := sum(s[4] == kind for s in spots))
        )
        pockets = [
            (owner, at.tolist(), m.tolist(), MAGNETS[kind][3] + DISC_POCKET[1], depth)
            for at, m, _, _, kind, _, owner, depth in spots
            if depth
        ]
        for what, material, s in (("magnets", "ndfeb", mags), ("discs", "steel", discs)):
            note = (
                f"{count} N52 disc magnets"
                if what == "magnets"
                else f"steel discs, {count} magnets"
            )
            extra = {"covers": True} | ({"pockets": pockets} if what == "discs" else {})
            hardware.append(
                Part(f"{p.name}_{what}", p.link, material, s, "bought", notes=note, extra=extra)
            )
    return out + hardware


# a grille over a motor: slot width and spacing, its half-angle and how far out it cuts
VENT_W, VENT_PITCH, VENT_ARC, VENT_REACH = 4.0, 9.0, 30.0, 16.0


def vents(link: str):
    """A grille in a limb shell over each of `link`'s RobStride housings, on its front (a
    RobStride's rated torque assumes its housing can shed heat): parallel slots along the
    housing, VENT_PITCH apart over +-VENT_ARC degrees about the forward direction, each cut
    right through the shell wherever it passes within VENT_REACH of the housing, so every slot
    is a whole, straight line. Housings along x (pointing forward), the legs' shells (the thigh
    and shin keep clean faces) and the torso, pelvis and head get none."""
    sys.path.insert(0, str(ROOT / "tools"))
    import build_urdf

    cuts = []
    if not link.startswith(("left_", "right_")) or "thigh" in link or "shin" in link:
        return box((0.01, 0.01, 0.01), (BIG, BIG, BIG))
    for m in build_urdf.motor_placements():
        if m["link"] != link or not (m.get("shape") or {}).get("cap_d"):
            continue
        ax = np.asarray(m["axis"], float)
        if abs(ax[0]) > 0.5:
            continue
        d, t = m["envelope"][0] * 1000, m["envelope"][2] * 1000
        r0, r1 = d / 2 + 1, d / 2 + VENT_REACH
        step = np.degrees(VENT_PITCH / ((r0 + r1) / 2))
        slot = box((r1 - r0, VENT_W, 0.6 * t), ((r0 + r1) / 2, 0, 0))
        angles = np.arange(-VENT_ARC, VENT_ARC + 0.1, step)
        grille = union(*[slot.rotate([0, 0, float(a)]) for a in angles - angles.mean()])
        if abs(ax[1]) > 0.5:
            grille = grille.rotate([90, 0, 0])  # about x: local x stays forward
        cuts.append(grille.translate([x * 1000 for x in m["xyz"]]))
    return union(*cuts) if cuts else box((0.01, 0.01, 0.01), (BIG, BIG, BIG))


LOOP_ARC = 20.0  # degrees of swing room past each clip
LOOP_R = 9.0  # the half-width of a service loop's room: a 12 mm bundle and its swing


def loop_rooms(skel: dict, parts: dict) -> list[tuple[str, object]]:
    """Room for each joint's harness service loop, cut from the shells of the joint's two links:
    a band round the joint's axis, LOOP_R either side of the loop radially and along the axis,
    over the arc the loop runs between the clips it is tied to (tools/build_harness.py's CLIPS;
    a plate's clip hole where cad/ records it, else the clip part's centre), plus LOOP_ARC either
    side for its swing. Of the two arcs it takes the shorter, or the rear one when they are near
    equal (as at the knee, clipped above and below the axis), so it never notches a front face.
    [(link, solid in that link's frame)]; left side and centre (the right side is mirrored)."""
    sys.path.insert(0, str(ROOT / "tools"))
    import build_harness

    joints = skel["joints"]
    origin = {"pelvis": np.zeros(3)}
    pending = dict(joints)
    while pending:
        for k, v in list(pending.items()):
            if v["parent"] in origin:
                origin[v["child"]] = origin[v["parent"]] + np.array(v["xyz"]) * 1000
                del pending[k]
    out = []
    for jn, pair in build_harness.CLIPS.items():
        j = joints[jn]
        ax = np.asarray(j["axis"], float)
        ax = ax / np.linalg.norm(ax)
        jo = origin[j["child"]]
        # the ring's local frame (axis z) in world terms, as the rotations below place it
        if abs(ax[0]) > 0.5:
            rot, to_local = [0, 90, 0], lambda w: np.array([-w[2], w[1], w[0]])
        elif abs(ax[1]) > 0.5:
            rot, to_local = [90, 0, 0], lambda w: np.array([w[0], w[2], -w[1]])
        else:
            rot, to_local = [0, 0, 0], lambda w: np.asarray(w, float)
        alongs, radii, angles = [], [], []
        for name in pair:
            p = parts[name]
            if "clip" in p.extra:
                c = np.asarray(p.extra["clip"], float)
            else:
                b = np.array(p.solid.bounding_box())
                c = (b[:3] + b[3:]) / 2
            v = origin[p.link] + c - jo
            a = float(v @ ax)
            q = to_local(v - a * ax)
            alongs.append(a)
            radii.append(float(np.hypot(q[0], q[1])))
            angles.append(np.degrees(np.arctan2(q[1], q[0])))
        along, r = float(np.mean(alongs)), float(np.mean(radii))
        a0, a1 = angles
        span = (a1 - a0) % 360.0
        back = to_local(np.array([-1.0, 0.0, 0.0]) - (-ax[0]) * ax)
        if abs(span - 180.0) < 20.0 and np.hypot(back[0], back[1]) > 0.5:
            mid_a = a0 + span / 2
            rear = np.degrees(np.arctan2(back[1], back[0]))
            if np.cos(np.radians(mid_a - rear)) < 0:
                a0, span = a1, 360.0 - span
        elif span > 180.0:
            a0, span = a1, 360.0 - span
        ts = np.radians(np.linspace(a0 - LOOP_ARC, a0 + span + LOOP_ARC, 48))
        big = 4 * (r + LOOP_R)
        wedge = (
            mf.CrossSection([[(0.0, 0.0)] + [(big * np.cos(t), big * np.sin(t)) for t in ts]])
            .extrude(4 * LOOP_R)
            .translate([0, 0, -2 * LOOP_R])
        )
        ring = cyl(2 * (r + LOOP_R), 2 * LOOP_R, "z") - cyl(
            2 * max(r - LOOP_R, 1.0), 4 * LOOP_R, "z"
        )
        world = (ring ^ wedge).rotate(rot).translate(list(jo + along * ax))
        for link in (j["parent"], j["child"]):
            out.append((link, world.translate(list(-origin[link]))))
    return out


# ------------------------------------------------------------------------- magnet mounts


def _tris(m) -> np.ndarray:
    g = m.to_mesh()
    return np.asarray(g.vert_properties)[:, :3][np.asarray(g.tri_verts)]


def _ray_hits(o, d, tris, reach: float):
    """The first hit along each ray o + t d (0 < t < reach) on triangles `tris` (n, 3, 3):
    (t, inf where none; the hit triangle's normal)."""
    o, d = np.atleast_2d(o), np.atleast_2d(d)
    t_hit, n_hit = np.full(len(o), np.inf), np.zeros((len(o), 3))
    if not len(tris):
        return t_hit, n_hit
    lo, hi = tris.min(1), tris.max(1)
    e1, e2 = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    nrm = np.cross(e1, e2)
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    order = np.lexsort((o[:, 2], o[:, 1], o[:, 0]))
    for s in range(0, len(o), 128):  # nearby rays together, against the triangles near them
        idx = order[s : s + 128]
        oo, dd = o[idx], d[idx]
        ends = np.vstack([oo, oo + dd * reach])
        near = np.all((hi >= ends.min(0) - 1) & (lo <= ends.max(0) + 1), axis=1)
        if not near.any():
            continue
        a, f1, f2, nn = tris[near, 0], e1[near], e2[near], nrm[near]
        p = np.cross(dd[:, None], f2[None])
        det = np.einsum("ijk,jk->ij", p, f1)
        ok = np.abs(det) > 1e-9
        inv = np.where(ok, 1 / np.where(ok, det, 1), 0)
        tv = oo[:, None] - a[None]
        u = np.einsum("ijk,ijk->ij", tv, p) * inv
        q = np.cross(tv, f1[None])
        v = np.einsum("ik,ijk->ij", dd, q) * inv
        t = np.einsum("ijk,jk->ij", q, f2) * inv
        t = np.where(ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6) & (t < reach), t, np.inf)
        k = t.argmin(1)
        t_hit[idx], n_hit[idx] = t[np.arange(len(idx)), k], nn[k]
    return t_hit, n_hit


def magnet_field(kind: str, z) -> np.ndarray:
    """A magnet's field on its axis at z mm from its face (mT): the most it puts on an
    encoder that far away."""
    r, t = MAGNETS[kind][0] / 2, MAGNETS[kind][1]
    z = np.asarray(z, float)
    return B_REM / 2 * ((z + t) / np.hypot(r, z + t) - z / np.hypot(r, z)) * 1000


def encoders(skel: dict) -> dict[str, np.ndarray]:
    """Where each motor's encoder may be, in every link's frame (mm, zero pose): both end faces
    of a RobStride (which end holds it is not published), a servo's case centre."""
    sys.path.insert(0, str(ROOT / "tools"))
    import build_urdf

    origin = {"pelvis": np.zeros(3)}
    pending = dict(skel["joints"])
    while pending:
        for k, v in list(pending.items()):
            if v["parent"] in origin:
                origin[v["child"]] = origin[v["parent"]] + np.array(v["xyz"]) * 1000
                del pending[k]
    world = []
    for m in build_urdf.motor_placements():
        if m["link"] not in origin:
            continue  # the right side's links: the shells are drawn on the left
        c = np.array(m["xyz"], float) * 1000 + origin[m["link"]]
        o, t = np.array(m["output"], float), m["envelope"][2] * 1000
        world += [c] if (m.get("shape") or {}).get("box") else [c + o * t / 2, c - o * t / 2]
    world = np.array(world)
    return {link: world - o for link, o in origin.items()}


def magnet_spots(shell, mass_g: float, seats: list, blockers: list, rooms: list, enc):
    """Where a shell's magnets go: points on the outward faces of its link's parts (`seats`,
    [(name, solid, pocket depth)], depth 0 for a disc bonded flat) from which a post along the
    face normal reaches the shell's inner face within POST_REACH and POST_LEAN of square, clear
    of everything on the link and anything else it must keep clear of (`blockers`), and of the
    harness loop rooms; with the disc's whole seat on the face, the part thick enough under it
    for the disc's pocket, the post's rim reaching the shell as well, and the magnet's field at
    the nearest encoder (`enc`) under ENCODER_FIELD (the smaller magnet where the larger is too
    strong). A magnet per MAGNET_G of shell, 2 to 6, spread out (furthest first).
    [(point, normal, reach, shell normal, kind, sag, seat's name, pocket depth)]"""
    want = int(np.clip(round(mass_g / MAGNET_G), 2, 6))
    tris_s = _tris(shell)
    sb = np.array(shell.bounding_box())
    tris_b = np.vstack([_tris(b) for b in blockers]) if blockers else np.zeros((0, 3, 3))
    tris_r = np.vstack([_tris(r) for r in rooms]) if rooms else np.zeros((0, 3, 3))
    seat_tris, depth, pts, nrms, owner = {}, {}, [], [], []
    rng = np.random.default_rng(0)
    for name, solid, d in seats:
        depth[name] = d
        b = np.array(solid.bounding_box())
        if np.any(b[:3] > sb[3:] + 6) or np.any(b[3:] < sb[:3] - 6):
            continue
        tri = seat_tris[name] = _tris(solid)
        e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        cr = np.cross(e1, e2)
        area = np.linalg.norm(cr, axis=1) / 2
        for i in np.nonzero(area > 10)[0]:  # about one point per 12 mm2
            k = int(area[i] / 12) + 1
            r1, r2 = rng.random(k), rng.random(k)
            f = r1 + r2 > 1
            r1[f], r2[f] = 1 - r1[f], 1 - r2[f]
            p = tri[i, 0] + r1[:, None] * e1[i] + r2[:, None] * e2[i]
            p = p[np.all((p > sb[:3] - 6) & (p < sb[3:] + 6), axis=1)]
            pts.append(p)
            nrms.append(np.repeat(cr[i : i + 1] / (2 * area[i]), len(p), 0))
            owner += [name] * len(p)
    if not owner:
        return []
    pts, nrms = np.vstack(pts), np.vstack(nrms)
    t_s, n_s = _ray_hits(pts + nrms * 0.05, nrms, tris_s, POST_REACH)
    t_b, _ = _ray_hits(pts + nrms * 0.05, nrms, tris_b, POST_REACH)
    lean = -np.einsum("ij,ij->i", n_s, nrms)
    d_enc = np.min(np.linalg.norm(pts[:, None] - enc[None], axis=2), axis=1)
    for max_lean in POST_LEAN:
        ok = np.isfinite(t_s) & (t_b > t_s) & (lean > np.cos(np.radians(max_lean)))
        good = []
        for i in rng.permutation(np.nonzero(ok)[0]):  # in a fixed random order
            if len(good) >= 60:  # enough to spread the magnets over
                break
            p, m, reach = pts[i], nrms[i], t_s[i]
            u = np.cross(m, [0, 0, 1.0] if abs(m[2]) < 0.9 else [1.0, 0, 0])
            u /= np.linalg.norm(u)
            v = np.cross(m, u)
            rims = [np.cos(a) * u + np.sin(a) * v for a in np.radians(np.arange(0, 360, 45))]
            for kind, (_, mt, post_d, disc_d) in MAGNETS.items():
                if (
                    reach + SKIN - SKIN_BEHIND < DISC_T - depth[owner[i]] + MAG_GAP + mt
                    or magnet_field(kind, d_enc[i]) > ENCODER_FIELD
                ):
                    continue
                seat = p + 0.5 * m + (disc_d / 2 + 0.5) * np.array(rims)
                if not np.isfinite(
                    _ray_hits(seat, np.tile(-m, (8, 1)), seat_tris[owner[i]], 1.2)[0]
                ).all():
                    continue
                dp = depth[owner[i]]
                if dp:  # the pocket's floor: DISC_POCKET[2] of the part left behind it
                    under = p - 0.05 * m + np.vstack([[0, 0, 0], disc_d / 2 * np.array(rims)])
                    t_u = _ray_hits(under, np.tile(-m, (9, 1)), seat_tris[owner[i]], 3 * dp)[0]
                    if (t_u < dp + DISC_POCKET[2]).any():
                        continue
                # the shell over the post: whole (no groove or edge), no valley (the post is a
                # hull up to it) and not too curved, from 32 rays round its rim and 8 half way
                ring = np.array(
                    [np.cos(a) * u + np.sin(a) * v for a in np.radians(range(0, 360, 12))]
                )
                rim = p + 0.05 * m + np.vstack([(post_d / 2 + 0.5) * ring, post_d / 4 * ring[::4]])
                ms = np.tile(m, (len(rim), 1))
                ts_rim, ns_rim = _ray_hits(rim, ms, tris_s, POST_REACH + 10)
                tb_rim = _ray_hits(rim, ms, tris_b, POST_REACH + 10)[0]
                tr = _ray_hits(np.vstack([rim, p + 0.05 * m]), np.vstack([ms, m]), tris_r, reach)[0]
                plane = ((p + reach * m - rim) @ n_s[i]) / (m @ n_s[i])
                sag = plane - ts_rim
                if (
                    np.isfinite(ts_rim).all()
                    and (ns_rim @ m < 0).all()  # each meets the inner face, not the wall's edge
                    and (tb_rim > ts_rim).all()
                    and sag.min() >= -POST_SAG[0]
                    and sag.max() <= POST_SAG[1]
                    and not np.isfinite(tr).any()
                ):
                    good.append(
                        (
                            np.round(p, 1),
                            m,
                            round(float(reach), 1),
                            n_s[i],
                            kind,
                            float(sag.max()),
                            owner[i],
                            depth[owner[i]],
                        )
                    )
                    break
        if len(good) >= min(2, want):
            break
    if not good:
        return []
    at = np.array([g[0] for g in good])
    big = np.array([g[4] == "10x3" for g in good], float)  # the larger magnet where it fits
    centre = (sb[:3] + sb[3:]) / 2
    pick = [int(np.argmax(np.round(np.linalg.norm(at - centre, axis=1) + 20 * big, 1)))]
    while len(pick) < min(want, len(good)):
        d = np.min(np.linalg.norm(at[:, None] - at[pick][None], axis=2), axis=1)
        if d.max() < 18:
            break
        pick.append(int(np.argmax(np.round(d + 10 * big, 1))))
    return [good[k] for k in pick]


def _along(d: float, z0: float, z1: float, p, m):
    """A cylinder of diameter d on the axis through p along unit m, from z0 to z1 along it."""
    m = np.asarray(m, float)
    u = np.cross(m, [0, 0, 1.0] if abs(m[2]) < 0.9 else [1.0, 0, 0])
    u /= np.linalg.norm(u)
    c = cyl(d, z1 - z0, "z", (0, 0, (z0 + z1) / 2))
    return c.transform(np.c_[u, np.cross(m, u), m, np.asarray(p, float)].tolist())


def magnet_mount(shell, spots):
    """The shell with a post at each spot: the hull of the magnet's face (MAG_GAP off the disc)
    and the patch of skin over it, so it fuses with the skin and stands no prouder than it;
    the magnet's pocket in its tip (into the skin where the gap is tight, SKIN_BEHIND left); the
    post a POST_WALL tube behind a POST_FLOOR under the magnet, its bore stopping short of the
    skin where the skin curves in most. The magnets; the discs, sunk into their pockets."""
    posts, pockets, mags, discs = [], [], [], []
    for p, m, reach, n_s, kind, sag, _, depth in spots:
        md, mt, post_d, disc_d = MAGNETS[kind]
        z0 = DISC_T - depth + MAG_GAP
        top = p + reach * m
        patch = shell ^ _along(post_d, z0, reach + SKIN + POST_SAG[0] + 1, p, m)
        posts.append(hull(_along(post_d, z0, z0 + 0.1, p, m), patch))
        pockets.append(_along(md + 0.2, z0 - 1, z0 + mt, p, m))
        bore = _along(post_d - 2 * POST_WALL, z0 + mt + POST_FLOOR, reach + post_d, p, m)
        pockets.append(bore ^ halfspace(-n_s, float(-n_s @ top) - sag - 0.4))
        mags.append(_along(md, z0, z0 + mt, p, m))
        discs.append(_along(disc_d, -depth, DISC_T - depth, p, m))
    return union(shell, *posts) - union(*pockets), union(*mags), union(*discs)


def seated(made: list[Part], shells: list[Part]) -> list[Part]:
    """The made parts with a pocket for each steel disc the shells' magnets land on (from the
    shells' disc parts, the right side's mirrored from the left's), so each disc's place is
    marked and its glue held; cut in the mesh and in the B-rep."""
    cuts: dict[str, list] = {}
    flip = np.array([1.0, -1.0, 1.0])
    for s in shells:
        for owner, at, m, d, depth in s.extra.get("pockets", []):
            cuts.setdefault(owner, []).append((np.array(at), np.array(m), d, depth))
            if s.name.startswith("left_"):
                twin = owner.replace("left_", "right_")
                cuts.setdefault(twin, []).append(
                    (np.array(at) * flip, np.array(m) * flip, d, depth)
                )
    out = []
    for p in made:
        if p.name not in cuts:
            out.append(p)
            continue
        solid = p.solid - union(
            *[_along(d, -depth, 1.0, at, m) for at, m, d, depth in cuts[p.name]]
        )
        brep = p.brep
        if brep is not None:
            import build123d as bd  # noqa: PLC0415

            for at, m, d, depth in cuts[p.name]:
                plane = bd.Plane(origin=tuple(at), z_dir=tuple(m)).offset(-depth)
                brep = brep - bd.Solid.make_cylinder(d / 2, depth + 1.0, plane)
        n = len(cuts[p.name])
        across = " and ".join(f"{d:g}" for d in sorted({c[2] for c in cuts[p.name]}, reverse=True))
        pockets = f"{n} disc pocket{'s' * (n > 1)} {across} mm across, {DISC_POCKET[0]} mm deep"
        pockets += ", milled after cutting" if p.process == "service" else ""
        out.append(replace(p, solid=solid, brep=brep, notes=f"{p.notes}; {pockets}".lstrip("; ")))
    return out


def all_parts() -> list[Part]:
    ps = parts()
    return ps + [p.mirrored() for p in ps if p.name.startswith("left_")]


# ------------------------------------------------------------------------- clearance check

SIDE_GROUPS = ("leg", "arm")  # shells on one limb are not checked against the other limbs


def _group(link: str) -> str:
    if link.startswith(("left_", "right_")):
        side, rest = link.split("_", 1)
        limb = (
            "arm"
            if rest.startswith(("shoulder", "upper_arm", "forearm", "wrist", "palm"))
            else "leg"
        )
        return f"{side}_{limb}"
    return "pelvis" if link == "pelvis" else "upper"


def _checked(a: str, b: str) -> bool:
    """Pairs that must never touch: within a limb, a limb and the body it hangs from (legs from
    the pelvis, arms from the upper body), the pelvis and the upper body. A hand against a hip
    or a leg against the other leg is the controller's business, as in check_packaging.py."""
    ga, gb = _group(a), _group(b)
    if ga == gb or {ga, gb} == {"pelvis", "upper"}:
        return True
    hangs = {"leg": "pelvis", "arm": "upper"}
    return any(
        x.endswith(("leg", "arm")) and hangs[x.split("_")[1]] == y for x, y in ((ga, gb), (gb, ga))
    )


def poses(joints: dict, ranges: dict, coupled: list | None = None) -> list[tuple[str, dict]]:
    """Each joint at both ends and half of each end of its range (the others at zero), each
    point of a coupled limit and the midpoints between them, and some combined poses."""
    coupled = coupled or []
    out = [("zero", {})]
    for name in joints:
        lo, hi = ranges[name]
        for q in (lo, lo / 2, hi / 2, hi):
            if q and not any(c["joint"] == name and q < 0 for c in coupled):
                out.append((f"{name} {q:+.0f}", {name: q}))
    for c in coupled:
        pts = c["min"]
        mids = [[(a[0] + b[0]) / 2, (a[1] + b[1]) / 2] for a, b in zip(pts, pts[1:], strict=False)]
        for by, q in pts + mids:
            if q:
                out.append(
                    (f"{c['joint']} {q:+.0f} at {c['by']} {by:+.0f}", {c["by"]: by, c["joint"]: q})
                )
    for side in ("left", "right"):
        out += [
            (
                f"{side} deep squat",
                {f"{side}_hip_pitch": 70, f"{side}_knee": 125, f"{side}_ankle_pitch": 40},
            ),
            (f"{side} knee up", {f"{side}_hip_pitch": 110, f"{side}_knee": 110}),
            (
                f"{side} step back",
                {f"{side}_hip_pitch": -30, f"{side}_knee": 60, f"{side}_ankle_pitch": -30},
            ),
            (
                f"{side} arm forward, elbow bent",
                {f"{side}_shoulder_pitch": 90, f"{side}_elbow": 135},
            ),
            (f"{side} arm up", {f"{side}_shoulder_pitch": 180, f"{side}_shoulder_roll": 10}),
            (
                f"{side} arm out, yawed",
                {f"{side}_shoulder_roll": 90, f"{side}_shoulder_yaw": 90, f"{side}_elbow": 90},
            ),
            (
                f"{side} hand to chest",
                {f"{side}_shoulder_pitch": 60, f"{side}_shoulder_yaw": -90, f"{side}_elbow": 120},
            ),
        ]
        for ap in (-40, 40):  # the ankle's corners, where the linkage is most stretched
            for ar in (-20, 20):
                out.append(
                    (
                        f"{side} ankle {ap:+d}/{ar:+d}",
                        {f"{side}_ankle_pitch": ap, f"{side}_ankle_roll": ar},
                    )
                )
    out += [
        ("look down, turned", {"neck_pitch": 40, "neck_yaw": 60}),
        ("look up, turned", {"neck_pitch": -20, "neck_yaw": -60}),
        ("waist turned, arms down", {"waist_yaw": 90}),
    ]
    return out


def _rot(axis, q: float) -> np.ndarray:
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * k + (1 - np.cos(q)) * k @ k


def check(min_cm3: float = 0.5, parts_too: bool = True) -> list[str]:
    """Shell-to-part contacts (overlap above min_cm3) over the poses, worst per pair; with
    `parts_too`, also part-to-part contacts between links beyond the overlap they already
    have at rest (where parts bolt to the next link's motor)."""
    sys.path.insert(0, str(ROOT / "tools"))
    import build_urdf as bu

    robot = yaml.safe_load((ROOT / "description" / "robot.yaml").read_text())
    skel = yaml.safe_load((ROOT / "description" / "skeleton.yaml").read_text())
    joints = bu.mirrored(skel["joints"], key_is_name=True)
    ranges = {j["name"]: j["range"] for j in bu.expand(robot["joints"])}
    coupled = bu.expand(robot.get("coupled_limits", []))
    body: dict[str, list] = {}
    for p in leg.all_parts() + torso.parts() + arm.all_parts() + head.parts():
        if "ankle_rod" in p.name or "ankle_crank" in p.name:
            continue  # drawn at the neutral pose only; they move with the ankle
        body.setdefault(p.link, []).append(p.solid)
    for m in bu.motor_placements():
        body.setdefault(m["link"], []).append(motor_solid(m))
    for b in bu.mirrored(skel["bodies"], key_is_name=False):
        if b["budget"] in ("compute", "battery", "keep_alive", "electronics"):
            body[b["link"]].append(box([x * 1000 for x in b["size"]], [x * 1000 for x in b["xyz"]]))
    shells: dict[str, list] = {}
    for p in all_parts():
        shells.setdefault(p.link, []).append(p.solid)
    body_u = {k: hull_free_union(v) for k, v in body.items()}
    shell_u = {k: hull_free_union(v) for k, v in shells.items()}
    worst: dict[tuple, tuple] = {}
    rest: dict[tuple, float] = {}
    for label, q in poses(joints, ranges, coupled):
        world = {"pelvis": (np.eye(3), np.zeros(3))}
        pending = dict(joints)
        while pending:
            for name, jt in list(pending.items()):
                if jt["parent"] in world:
                    r, t = world[jt["parent"]]
                    rj = r @ _rot(jt["axis"], np.radians(q.get(name, 0.0)))
                    world[jt["child"]] = (rj, t + r @ (np.array(jt["xyz"]) * 1000))
                    del pending[name]

        def placed(m, link, world=world):
            r, t = world[link]
            return m.transform(np.hstack([r, t[:, None]]).tolist())

        cache = {}
        for side in ("left", "right"):
            pq = np.radians(q.get(f"{side}_ankle_pitch", 0.0))
            rq = np.radians(q.get(f"{side}_ankle_roll", 0.0))
            for name, solid in ankle_linkage_solids(side, pq, rq):
                lw = placed(solid, f"{side}_shin_link")
                lb = np.array(lw.bounding_box())
                for b in (
                    f"{side}_shin_link",
                    f"{side}_foot_link",
                    f"{side}_thigh_link",
                    f"{side}_ankle_link",
                ):
                    if b not in body_u:
                        continue
                    other = placed(body_u[b], b)
                    ob = np.array(other.bounding_box())
                    if np.any(lb[3:] < ob[:3]) or np.any(ob[3:] < lb[:3]):
                        continue
                    v = (lw ^ other).volume() / 1000
                    key = (f"{side}_{name}", b, "part")
                    if label == "zero":
                        rest[key] = v
                    v -= rest.get(key, 0.0)
                    if v > min_cm3 and v > worst.get(key, (0, ""))[0]:
                        worst[key] = (v, label)
        if parts_too:
            placed_b = {k: placed(v, k) for k, v in body_u.items()}
            for a in body_u:
                ba = np.array(placed_b[a].bounding_box())
                for b in body_u:
                    if b <= a or not _checked(a, b):
                        continue
                    ob = np.array(placed_b[b].bounding_box())
                    if np.any(ba[3:] < ob[:3]) or np.any(ob[3:] < ba[:3]):
                        continue
                    v = (placed_b[a] ^ placed_b[b]).volume() / 1000
                    if label == "zero":
                        rest[(a, b)] = v
                    v -= rest.get((a, b), 0.0)
                    if v > min_cm3 and v > worst.get((a, b, "part"), (0, ""))[0]:
                        worst[(a, b, "part")] = (v, label)
        for a, sh in shell_u.items():
            sa = placed(sh, a)
            ba = np.array(sa.bounding_box())
            for b in world:
                if b == a:
                    continue
                if not _checked(a, b):
                    continue
                others = [x for x in (body_u.get(b), shell_u.get(b)) if x is not None]
                for kind, other in zip(("part", "shell"), others, strict=False):
                    key = (b, kind)
                    if key not in cache:
                        cache[key] = placed(other, b)
                    ob = np.array(cache[key].bounding_box())
                    if np.any(ba[3:] < ob[:3]) or np.any(ob[3:] < ba[:3]):
                        continue
                    v = (sa ^ cache[key]).volume() / 1000
                    if v > min_cm3 and v > worst.get((a, b), (0, ""))[0]:
                        worst[(a, b)] = (v, label)
    return [
        f"{'part' if len(k) == 3 else 'shell'} on {k[0]:24} x {k[1]:24} {v:6.1f} cm³ at {lbl}"
        for k, (v, lbl) in worst.items()
    ]


def ankle_linkage_solids(side: str, pitch: float, roll: float):
    """The two cranks and push rods of one ankle at a joint pose (radians), solved by
    tools/ankle_linkage.py, as solids in the shin frame (mm): [(name, solid)]."""
    sys.path.insert(0, str(ROOT / "tools"))
    import ankle_linkage as al

    skel = yaml.safe_load((ROOT / "description" / "skeleton.yaml").read_text())
    lk = al.Linkage(skel["ankle_linkage"]["geometry"])
    az = skel["joints"]["left_ankle_pitch"]["xyz"][2] * 1000  # ankle axis in the shin frame
    sgn = 1 if side == "left" else -1
    out = []
    for i, name in enumerate(("a", "b")):
        th = lk.crank(i, pitch, roll, lk.theta0)
        if th is None:
            continue
        m = lk.motor[i] * 1000
        tip = lk.tip(i, th) * 1000
        foot = lk.foot_point(i, pitch, roll) * 1000
        pts = [np.array([p_[0], sgn * p_[1], p_[2] + az]) for p_ in (m, tip, foot)]
        crank = hull(cyl(36, 6, "y", pts[0]), cyl(18, 6, "y", pts[1]))
        d = pts[2] - pts[1]
        rod = hull(*[box((8, 8, 8), pts[1] + d * f) for f in (0.08, 0.92)])  # clear of the ends
        out += [(f"crank_{name}", crank), (f"rod_{name}", rod)]
    return out


def hull_free_union(solids):
    from .lib import union

    return union(*solids)


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="clearance check of the clip-on shells")
    ap.add_argument("--check", action="store_true")
    ap.parse_args()
    hits = check()
    for h in hits:
        print(h)
    print(f"{len(hits)} shell contacts")
    sys.exit(1 if hits else 0)
