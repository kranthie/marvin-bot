"""The harness routed in 3-D: each cable of electrical/harness.yaml drawn through the robot at the
zero pose, from connector to connector, tied down either side of every joint it crosses.

tools/build_harness.py decides the topology (hubs, daisy chains, which joints each cable crosses
and the plate it is tied to either side of each one); this places it. Each cable runs:

- from its start (a power board, the limb's bulkhead, or the last motor's driver cap) to the clip
  on the near side of the first joint it crosses: the push-in mount's hole in a plate (found in
  the plate's B-rep), or a printed edge clip;
- round the joint as a service loop to the clip on the far side: of a family of arcs about the
  joint's axis, bowed out and along it (`loop_shape`), each routed through the free air near it,
  the one that stays clear of both links' parts as the joint winds it through its whole range
  (`Twist`), within the joint's service-loop length; the shells give it room wherever it swings;
- and so on to its end (the next motor's driver cap).

Each stretch on one link is routed on a voxel grid (GRID) of the robot at zero: through the air
at least the bundle's radius (BUNDLE) plus CLEAR from every part, motor and box, keeping within
NEAR of its own link's parts so the cable lies on the frame rather than across a gap (a stretch
with no way so close is let out to 2 and then 4 times NEAR), then pulled straight wherever a
straight line keeps to the free voxels.

Next to each connector a cable is held by a hook-and-loop strap (`place_ties`), its eyelet
screwed into a tapped M3 hole, so a motor or a limb comes free without cutting a tie; between
those and its clips each stretch is tied down at most TIE_PITCH apart by zip ties: on a push-in
cable-tie mount in a hole drilled in a plate of its link (a flat, solid TIE_PAD pad in a plate
TIE_THICK thick, facing the cable within TIE_REACH), or a screw-on mount in a tapped M3 hole in
metal at least SCREW_MIN thick (`drilled` cuts the holes), or where neither fits, a
self-adhesive mount on the nearest face (a motor's housing, a thin or narrow part). Every tie
keeps TIE_GAP from the other links' parts, and the shells give it room.

The routes and ties are written to description/harness_routes.yaml (in their links' frames, mm)
by `python -m cad.wiring`, which takes about 20 minutes (`--ties` places the ties again on the
routes as they are); `parts()` draws them from that file. `--check` checks the routes against
the parts and the shells at zero, `--sweep` the loops through their joints' ranges.
"""

from __future__ import annotations

import argparse
import heapq
import re
import sys
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh
import yaml
from scipy import ndimage
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import build_harness as bh  # noqa: E402
import build_urdf as bu  # noqa: E402

OUT = ROOT / "description" / "harness_routes.yaml"
HARNESS = ROOT / "electrical" / "harness.yaml"
GRID = 4.0  # mm
CLEAR = 2.0  # mm past the bundle's radius from every solid, at the voxels' centres
NEAR = 12.0  # mm from the bundle's surface to its own link's parts
BUNDLE = {"leg": 12.0, "arm": 10.0, "trunk": 14.0, "waist": 8.0, "head": 8.0}  # mm across
LOOP_STEP = 6.0  # degrees between a service loop's points
ROOM_GAP = 1.5  # mm round a cable where a shell is cut for it
SHELL_COST = 40.0  # a step's cost where it would cut into a shell, against 1 inside them
OUTSIDE_COST = 6.0  # a step's cost out in the open (outside every shell's hull), against 1
SMOOTH_STEP, SMOOTH_PASSES = 3.0, 60  # mm between points while smoothing; how many passes
SWEEP_STEPS = 13  # angles a service loop is checked at, end to end of its joint's range
LOOP_BULGES = (0.0, 16.0, 32.0, 48.0)  # mm a loop may bow out from its arc, at its middle
LOOP_SHIFTS = (-32.0, -16.0, 0.0, 16.0, 32.0)  # mm it may bow along the joint's axis
LOOP_ROOM, LOOP_PULL = 40.0, 6.0  # mm a loop may stray from its arc; its cost's scale
LOOP_SLACK = 2.0  # mm smoothing may move a loop's point (it keeps the shape chosen for it)
LOOP_LIE = 40.0  # mm from a clip within which a loop may lie on the link that clip is on
# loops no shape keeps clear through the joint's whole range, {joint: where}: an abrasion sleeve
# there (none today: the hip yaw and shoulder roll loops' clips were moved instead)
SLEEVED: dict[str, str] = {}
TIE_SLACK = 8.0  # mm a cable may ease off its clip's point (the tie's loop round it)
PLUG = 15.0  # mm at each end of a cable where it meets its connector, not checked
CLIP_HOLE_R = 3.25  # a push-in cable-tie mount's hole (cad/mounts.py CLIP_HOLE / 2)
TIE_PITCH = 100.0  # mm: the most a stretch runs between ties (its ends are held by clips/plugs)
TIE_MERGE = 30.0  # mm: one tie holds a harness's cables where their ties would fall this close
TIE_CLIP = 25.0  # mm: no tie this close to a joint's clip
TIE_REACH = 12.0  # mm from the bundle's surface to the face a tie's mount sits on
TIE_REACH_FAR = 25.0  # mm, where nothing is that close: the tie draws the cable over to the face
# mm along the cable a tie may move to find a face
TIE_SHIFTS = (0.0, 12.0, -12.0, 24.0, -24.0, 36.0, -36.0, 48.0, -48.0)
TIE_THICK = (1.5, 6.0)  # mm: the plates a push-in mount fits (the BOM's mounts: 1-6 mm panels)
TIE_PAD = 14.0  # mm: the solid, flat pad round a push-in mount's hole (cad/mounts.py CLIP_PAD)
MOUNTED = ("cnc", "service", "print")  # parts a push-in mount's hole may be drilled in
SCREW = (2.5, 6.0, 12.0)  # an M3 tapped hole (a screw-on mount, a strap): tap drill, depth, pad
SCREW_MIN = 3.0  # mm of metal a tapped hole needs (through a plate thinner than SCREW's depth)
TIE_GAP = 3.0  # mm a tie keeps from every other link's parts (they move past it)
TAPPED = ("cnc", "service")  # parts a screw-on mount's hole may be tapped in (metal)
SERVICE_AT = 40.0  # mm from a connector along its cable: a hook-and-loop strap, not a zip tie
EQUIPMENT = ("compute", "battery", "keep_alive", "electronics")  # skeleton boxes in the way


# ------------------------------------------------------------------ the robot at zero


def frames() -> tuple[dict, dict]:
    """Each link's origin at zero (mm, pelvis frame; every frame is aligned at zero) and the
    joints (both sides)."""
    skel = yaml.safe_load((ROOT / "description" / "skeleton.yaml").read_text())
    joints = bu.mirrored(skel["joints"], key_is_name=True)
    origin = {"pelvis": np.zeros(3)}
    pending = dict(joints)
    while pending:
        for k, j in list(pending.items()):
            if j["parent"] in origin:
                origin[j["child"]] = origin[j["parent"]] + np.array(j["xyz"]) * 1000
                del pending[k]
    return origin, joints


def solids() -> dict[str, list]:
    """Every link's solids at zero (world mm, as trimesh meshes): the built parts but the shells
    (description/meshes, cad_model.yaml), the motors and the skeleton's equipment boxes."""
    from .covers import motor_solid  # noqa: PLC0415

    origin, _ = frames()
    cad = yaml.safe_load((ROOT / "description" / "cad_model.yaml").read_text())
    out: dict[str, list] = {}
    for name, p in cad.items():
        if p["budget"] == "covers":
            continue
        m = trimesh.load(ROOT / "description" / "meshes" / f"{name}.stl", force="mesh")
        m.apply_scale(1000.0)
        m.apply_translation(origin[p["link"]])
        out.setdefault(p["link"], []).append(m)
    for mp in bu.motor_placements():
        g = motor_solid(mp).to_mesh()
        m = trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts))
        m.apply_translation(origin[mp["link"]])
        out.setdefault(mp["link"], []).append(m)
    skel = yaml.safe_load((ROOT / "description" / "skeleton.yaml").read_text())
    for b in bu.mirrored(skel["bodies"], key_is_name=False):
        if b["budget"] in EQUIPMENT:
            m = trimesh.creation.box(np.array(b["size"]) * 1000)
            m.apply_translation(origin[b["link"]] + np.array(b["xyz"]) * 1000)
            out.setdefault(b["link"], []).append(m)
    return out


def clip_points() -> dict[str, list]:
    """Each clip part's tie points (world mm at zero): the push-in mounts' holes in a plate's
    B-rep, or a printed clip's or P-clip's middle."""
    import build123d as bd  # noqa: PLC0415

    from . import arm, head, leg, torso  # noqa: PLC0415

    origin, _ = frames()
    names = set()
    data = yaml.safe_load(HARNESS.read_text())
    for seg in segments(data):
        for pair in seg["clips"]:
            names |= set(pair)
    out = {}
    for p in leg.all_parts() + torso.parts() + arm.all_parts() + head.parts():
        if p.name not in names:
            continue
        pts = []
        if p.brep is not None:
            for f in p.brep.faces():
                if f.geom_type == bd.GeomType.CYLINDER and abs(f.radius - CLIP_HOLE_R) < 0.02:
                    c = f.center(bd.CenterOf.BOUNDING_BOX)
                    pts.append((round(c.X, 1), round(c.Y, 1), round(c.Z, 1)))
        if not pts:
            b = np.array(p.solid.bounding_box())
            pts = [tuple((b[:3] + b[3:]) / 2)]
        out[p.name] = [np.array(q, float) + origin[p.link] for q in sorted(set(pts))]
    missing = names - set(out)
    if missing:
        raise SystemExit(f"clip parts not built: {sorted(missing)}")
    return out


def segments(data: dict) -> list[dict]:
    """Every cable in harness.yaml, each with its harness's name and kind (a BUNDLE key)."""
    out = [
        dict(data["trunk"], harness="trunk", kind="trunk"),
        dict(data["waist_motor"], harness="waist_motor", kind="waist"),
        dict(data["head"], harness="head", kind="head"),
    ]
    for name, h in data["limbs"].items():
        for i, s in enumerate(h["segments"]):
            out.append(
                dict(
                    s,
                    harness=name,
                    kind=name.split("_")[1],
                    bulkhead=h["root_connectors"]["bulkhead"] if i == 0 else None,
                )
            )
    return out


def bare_shells() -> dict[str, list]:
    """Each link's body shells at zero (world mm) as cad/covers.py draws them before the
    harness's rooms and the magnets: what the routes keep inside of."""
    from . import covers  # noqa: PLC0415

    origin, _ = frames()
    out: dict[str, list] = {}
    for p in covers.parts(harness=False):
        for q in (p, p.mirrored()) if p.name.startswith("left_") else (p,):
            g = q.solid.to_mesh()
            m = trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts))
            m.apply_translation(origin[q.link])
            out.setdefault(q.link, []).append(m)
    return out


def shell_meshes() -> dict[str, list]:
    """Each link's body shells at zero (world mm), as built."""
    origin, _ = frames()
    cad = yaml.safe_load((ROOT / "description" / "cad_model.yaml").read_text())
    out: dict[str, list] = {}
    for name, p in cad.items():
        if p["process"] == "cover":
            m = trimesh.load(ROOT / "description" / "meshes" / f"{name}.stl", force="mesh")
            m.apply_scale(1000.0)
            m.apply_translation(origin[p["link"]])
            out.setdefault(p["link"], []).append(m)
    return out


class Grid:
    """The robot at zero on a voxel grid: each link's solids, each voxel's distance to the
    nearest part (`parts`) and the nearest shell (`shells`), and the voxels under a shell
    (`inside`: within one's convex hull)."""

    def __init__(self, bodies: dict[str, list], shells: dict[str, list]):
        allv = np.vstack([m.bounds for ms in bodies.values() for m in ms])
        self.o = allv.min(0) - 40.0
        self.shape = tuple(int(x) for x in np.ceil((allv.max(0) + 40.0 - self.o) / GRID))
        self.occ = {link: self.raster(ms) for link, ms in bodies.items()}
        every = np.zeros(self.shape, bool)
        for o in self.occ.values():
            every |= o
        self.parts = (ndimage.distance_transform_edt(~every) * GRID).astype(np.float32)
        every = [m for ms in shells.values() for m in ms]
        self.shells = (ndimage.distance_transform_edt(~self.raster(every)) * GRID).astype(
            np.float32
        )
        # under the shells: inside any shell's convex hull
        self.inside = self.raster([m.convex_hull for m in every]) if every else None
        self.shell_meshes = shells
        self._shell: dict[str, np.ndarray] = {}
        self._near: dict[str, np.ndarray] = {}

    def idx(self, p) -> tuple[int, int, int]:
        i = np.floor((np.asarray(p, float) - self.o) / GRID).astype(int)
        return tuple(int(x) for x in np.clip(i, 0, np.array(self.shape) - 1))

    def pt(self, ijk) -> np.ndarray:
        return self.o + (np.asarray(ijk, float) + 0.5) * GRID

    def raster(self, meshes: list) -> np.ndarray:
        """The voxels a link's meshes touch or fill: each surface subdivided finer than a voxel
        and marked, then each part's enclosed voxels filled."""
        out = np.zeros(self.shape, bool)
        for m in meshes:
            v, _ = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge=GRID / 2)
            i = np.floor((v - self.o) / GRID).astype(int)
            lo, hi = i.min(0), i.max(0) + 1
            sub = np.zeros(hi - lo, bool)
            sub[tuple((i - lo).T)] = True
            out[lo[0] : hi[0], lo[1] : hi[1], lo[2] : hi[2]] |= ndimage.binary_fill_holes(sub)
        return out

    def shell(self, link: str) -> np.ndarray:
        """Each voxel's distance to `link`'s shells (mm)."""
        if link not in self._shell:
            occ = self.raster(self.shell_meshes.get(link, []))
            self._shell[link] = (ndimage.distance_transform_edt(~occ) * GRID).astype(np.float32)
        return self._shell[link]

    def near(self, link: str) -> np.ndarray:
        """Each voxel's distance to `link`'s solids (mm)."""
        if link not in self._near:
            occ = self.occ.get(link, np.zeros(self.shape, bool))
            self._near[link] = (ndimage.distance_transform_edt(~occ) * GRID).astype(np.float32)
        return self._near[link]


# ------------------------------------------------------------------ routing

STEPS = [
    (np.array([i, j, k]), float(np.sqrt(i * i + j * j + k * k)))
    for i in (-1, 0, 1)
    for j in (-1, 0, 1)
    for k in (-1, 0, 1)
    if (i, j, k) != (0, 0, 0)
]


def snap(free: np.ndarray, g: Grid, p) -> tuple[int, int, int]:
    """The free voxel nearest p."""
    i = g.idx(p)
    if free[i]:
        return i
    r = 2
    while True:
        lo = np.maximum(np.array(i) - r, 0)
        hi = np.minimum(np.array(i) + r + 1, g.shape)
        sub = free[lo[0] : hi[0], lo[1] : hi[1], lo[2] : hi[2]]
        if sub.any():
            cand = np.argwhere(sub) + lo
            d = np.linalg.norm(g.pt(cand) - np.asarray(p, float), axis=1)
            return tuple(int(x) for x in cand[int(np.argmin(d))])
        r *= 2
        if r > max(g.shape):
            raise RuntimeError(f"nothing free near {np.round(p, 1)}")


def astar(free: np.ndarray, cost: np.ndarray, a, b) -> list:
    """The cheapest 26-connected path from voxel a to b through `free`, a step's cost its length
    times `cost` at the voxel it enters."""
    shape = np.array(free.shape)
    bv = np.array(b)
    best = {a: 0.0}
    prev = {}
    heap = [(0.0, 0.0, a)]
    while heap:
        _, c, v = heapq.heappop(heap)
        if v == b:
            out = [v]
            while out[-1] in prev:
                out.append(prev[out[-1]])
            return out[::-1]
        if c > best.get(v, np.inf):
            continue
        for step, length in STEPS:
            w = (v[0] + step[0], v[1] + step[1], v[2] + step[2])
            if min(w) < 0 or w[0] >= shape[0] or w[1] >= shape[1] or w[2] >= shape[2]:
                continue
            if not free[w]:
                continue
            nc = c + length * cost[w]
            if nc < best.get(w, np.inf):
                best[w] = nc
                prev[w] = v
                h = float(np.linalg.norm(np.array(w) - bv))
                heapq.heappush(heap, (nc + h, nc, w))
    raise RuntimeError("no way")


def pull(g: Grid, vox: list, free: np.ndarray, zone: np.ndarray) -> list:
    """The path pulled straight: from each kept voxel on to the furthest one a straight line
    reaches through free voxels, passing no more voxels of the shells' `zone` than the path
    did between them."""
    cut = np.cumsum([0] + [int(zone[v]) for v in vox])

    def clear(i, k) -> bool:
        p, q = g.pt(vox[i]), g.pt(vox[k])
        n = max(2, int(np.ceil(np.linalg.norm(q - p) / (GRID / 3))))
        cells = {g.idx(p + (q - p) * t) for t in np.linspace(0.0, 1.0, n + 1)}
        if not all(free[c] for c in cells):
            return False
        return sum(int(zone[c]) for c in cells) <= cut[k + 1] - cut[i]

    out, i = [vox[0]], 0
    while i < len(vox) - 1:
        j = next(k for k in range(len(vox) - 1, i, -1) if k == i + 1 or clear(i, k))
        out.append(vox[j])
        i = j
    return out


def stretch(g: Grid, link: str, p, q, radius: float) -> list[np.ndarray]:
    """A cable's stretch on `link` from p to q (world mm): its points."""
    room = g.parts >= radius + CLEAR
    near = g.near(link)
    zone = g.shells < radius + CLEAR
    # hug the link: a step costs more the further it is from the link's parts, and SHELL_COST
    # times as much where it would cut into a shell
    cost = (1.0 + np.minimum(near, 3 * NEAR) / NEAR) * np.where(zone, SHELL_COST, 1.0)
    cost *= np.where(g.inside, 1.0, OUTSIDE_COST)  # and more out in the open than under one
    for reach in (NEAR, 2 * NEAR, 4 * NEAR, np.inf):
        free = room & (near <= radius + reach)
        a, b = snap(free & ~zone, g, p), snap(free & ~zone, g, q)
        try:
            vox = astar(free, cost, a, b)
        except RuntimeError:
            continue
        return [g.pt(v) for v in pull(g, vox, free, zone)]
    raise RuntimeError(f"no way on {link} from {np.round(p, 1)} to {np.round(q, 1)}")


def loop(
    joint: dict, centre, p, q, bulge: float = 0.0, shift: float = 0.0, longer: bool = False
) -> list[np.ndarray]:
    """A service loop round `joint`'s axis (through `centre`) from p to q (world mm): an arc,
    its radius and its place along the axis eased from p's to q's, bowed out from the axis by
    `bulge` and along it by `shift` at its middle; the shorter way round, or behind the axis when
    the two ways are near equal (cad/covers.py loop_rooms), or the other way (`longer`)."""
    ax = np.asarray(joint["axis"], float)
    ax /= np.linalg.norm(ax)
    u = np.cross(ax, [0.0, 0.0, 1.0] if abs(ax[2]) < 0.9 else [1.0, 0.0, 0.0])
    u /= np.linalg.norm(u)
    v = np.cross(ax, u)

    def polar(x):
        d = np.asarray(x, float) - centre
        a = float(d @ ax)
        r = d - a * ax
        return a, float(np.linalg.norm(r)), float(np.arctan2(r @ v, r @ u))

    (a0, r0, t0), (a1, r1, t1) = polar(p), polar(q)
    span = (t1 - t0) % (2 * np.pi)
    if span > np.pi:
        span -= 2 * np.pi
    back = np.array([-1.0, 0.0, 0.0]) - (-ax[0]) * ax
    if abs(abs(span) - np.pi) < np.radians(20) and np.linalg.norm(back) > 0.5:
        rear = np.arctan2(back @ v, back @ u)
        mid = t0 + span / 2
        if np.cos(mid - rear) < 0:
            span = span - np.sign(span) * 2 * np.pi
    if longer:
        span = span - np.sign(span) * 2 * np.pi
    n = max(2, int(np.ceil(abs(np.degrees(span)) / LOOP_STEP)))
    out = []
    for s in np.linspace(0.0, 1.0, n + 1):
        bow = np.sin(np.pi * s)
        t, r, a = t0 + span * s, r0 + (r1 - r0) * s + bulge * bow, a0 + (a1 - a0) * s + shift * bow
        out.append(centre + a * ax + r * (np.cos(t) * u + np.sin(t) * v))
    return out


class Twist:
    """Service loops wound through their joints' ranges against the robot at zero (`g`, with
    each link's shells): at each of SWEEP_STEPS angles, and at zero, the loop's point at the
    child link's clip turns with the joint, the points between by their share of the way along
    it, the parent's clip's not at all."""

    def __init__(self, g: Grid):
        self.g = g
        self.origin, self.joints = frames()
        robot = yaml.safe_load((ROOT / "description" / "robot.yaml").read_text())
        self.ranges = {j["name"]: j["range"] for j in bu.expand(robot["joints"])}
        self._below: dict[str, set] = {}

    def subtree(self, link: str) -> set:
        """`link` and every link it carries."""
        if link not in self._below:
            self._below[link] = {link}
            for j in self.joints.values():
                if j["parent"] == link:
                    self._below[link] |= self.subtree(j["child"])
        return self._below[link]

    def allowance(self, jn: str) -> float:
        """The joint's service-loop length in electrical/harness.yaml (mm)."""
        lo, hi = self.ranges[jn]
        return float(np.radians(hi - lo) * bh.loop_radius(jn) * 1000)

    def wind(self, jn: str, pts, r: float) -> tuple:
        """(closest a point away from the clips (TIE_CLIP) comes to a part of either link, mm,
        but for the link a clip is on within LOOP_LIE of that clip, where the loop lies on it;
        that link; at what angle, degrees; the most length the loop needs beyond its own, mm)
        for loop `pts` (world mm) from the parent's clip to the child's. The shells give the
        loop room wherever it swings (`swept`), so only the parts count."""
        j, g = self.joints[jn], self.g
        ax = np.asarray(j["axis"], float) / np.linalg.norm(j["axis"])
        c = self.origin[j["child"]]
        pts = np.asarray(pts, float)
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        share = np.concatenate([[0.0], np.cumsum(seg)]) / max(seg.sum(), 1e-9)
        to_parent = np.linalg.norm(pts - pts[0], axis=1)
        to_child = np.linalg.norm(pts - pts[-1], axis=1)
        idx = np.nonzero(np.minimum(to_parent, to_child) >= TIE_CLIP)[0]
        # near its clip a loop lies on the link the clip is on
        lies = {j["parent"]: to_parent[idx] < LOOP_LIE, j["child"]: to_child[idx] < LOOP_LIE}
        moving = self.subtree(j["child"])
        lo, hi = self.ranges[jn]
        worst, need = (np.inf, None, 0), 0.0
        for q in sorted({*np.radians(np.linspace(lo, hi, SWEEP_STEPS)), 0.0}):
            x = _turn(pts, ax, c, share * q)
            back = _turn(x, ax, c, np.full(len(x), -q))  # in the child link's zero pose
            need = max(need, float(np.linalg.norm(np.diff(x, axis=0), axis=1).sum() - seg.sum()))
            for lk in (j["parent"], j["child"]):
                y = back[idx] if lk in moving else x[idx]
                k = tuple(
                    np.clip(np.floor((y - g.o) / GRID).astype(int), 0, np.array(g.shape) - 1).T
                )
                d = np.where(lies[lk], np.inf, g.near(lk)[k]) if len(idx) else np.array([np.inf])
                if d.size and float(d.min()) < worst[0]:
                    worst = (float(d.min()), lk, round(float(np.degrees(q))))
        return worst[0], worst[1], worst[2], need


def swept(jn: str, pts, origin: dict, joints: dict, ranges: dict) -> dict[str, list]:
    """The positions a loop (`pts`, world mm, from the parent's clip to the child's) takes as its
    joint winds it through its range (`Twist`), each in the frame of the parent link and of the
    child link: {link: [points (world mm at zero), ...]}."""
    j = joints[jn]
    ax = np.asarray(j["axis"], float) / np.linalg.norm(j["axis"])
    c = origin[j["child"]]
    pts = np.asarray(pts, float)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    share = np.concatenate([[0.0], np.cumsum(seg)]) / max(seg.sum(), 1e-9)
    lo, hi = ranges[jn]
    out: dict[str, list] = {j["parent"]: [], j["child"]: []}
    for q in np.radians(np.linspace(lo, hi, SWEEP_STEPS)):
        x = _turn(pts, ax, c, share * q)
        out[j["parent"]].append(x)
        out[j["child"]].append(_turn(x, ax, c, np.full(len(x), -q)))
    return out


def _turn(x, ax, c, a):
    """Points x turned by angle a (radians, one per point) about axis ax through c."""
    v = x - c
    cos, sin = np.cos(a)[:, None], np.sin(a)[:, None]
    return c + v * cos + np.cross(ax, v) * sin + ((1 - cos[:, 0]) * (v @ ax))[:, None] * ax


def guided(g: Grid, arc, p, q, radius: float):
    """A loop from p to q through the free air near `arc` (each voxel's cost growing with its
    distance from it, and more under a shell or out in the open, as the stretches are routed),
    straying at most LOOP_ROOM from it: its points, or None where nothing is free."""
    arc = np.asarray(arc)
    dense = []
    for a, b in zip(arc, arc[1:], strict=False):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / 2.0)))
        dense += [a + (b - a) * t for t in np.linspace(0, 1, n, endpoint=False)]
    lo = np.maximum(np.array(g.idx(arc.min(0) - LOOP_ROOM)), 0)
    hi = np.minimum(np.array(g.idx(arc.max(0) + LOOP_ROOM)) + 1, g.shape)
    box = tuple(slice(a, b) for a, b in zip(lo, hi, strict=True))
    free = np.zeros(g.shape, bool)
    free[box] = g.parts[box] >= radius + CLEAR
    d, _ = cKDTree(np.array(dense + [arc[-1]])).query(
        g.pt(np.indices(hi - lo).reshape(3, -1).T + lo)
    )
    cost = np.full(g.shape, np.inf, np.float32)
    cost[box] = (
        (1.0 + d / LOOP_PULL).reshape(hi - lo)
        * np.where(g.shells[box] < radius + CLEAR, SHELL_COST, 1.0)
        * np.where(g.inside[box], 1.0, OUTSIDE_COST)
    )
    try:
        vox = astar(free, cost, snap(free, g, p), snap(free, g, q))
    except RuntimeError:
        return None
    return [np.asarray(p, float)] + [g.pt(v) for v in vox[1:-1]] + [np.asarray(q, float)]


def loop_shape(tw: Twist, jn: str, centre, p, q, r: float, child_last: bool) -> list[np.ndarray]:
    """The service loop from p to q (world mm): for each arc `loop` draws, bowed by each of
    LOOP_BULGES and LOOP_SHIFTS either way round, a loop routed through the free air near it
    (`guided`); of those, the one that stays clear (to the grid's accuracy) of both links' parts
    and shells as the joint winds it through its range (`Twist`), within its length allowance
    where one can be, and costs least (its length, more under a shell or out in the open); where
    none stays clear, the one that comes least close."""
    g, j = tw.g, tw.joints[jn]
    allow = tw.allowance(jn)
    best = None
    for longer in (False, True):
        for bulge in LOOP_BULGES:
            for shift in LOOP_SHIFTS:
                way = guided(g, loop(j, centre, p, q, bulge, shift, longer), p, q, r)
                if way is None:
                    continue
                arc = np.array(way)
                worst, _, _, need = tw.wind(jn, arc if child_last else arc[::-1], r)
                seg = np.linalg.norm(np.diff(arc, axis=0), axis=1)
                mid = (arc[1:] + arc[:-1]) / 2
                weight = [
                    (SHELL_COST if g.shells[g.idx(x)] < r + CLEAR else 1.0)
                    * (1.0 if g.inside[g.idx(x)] else OUTSIDE_COST)
                    for x in mid
                ]
                rubs = worst < r - GRID / 2
                key = (rubs, need > allow, -worst if rubs else float(seg @ weight))
                if best is None or key < best[0]:
                    best = (key, arc, worst, need)
    if best is None:
        print(f"    {jn}: no loop clear of the parts at zero: drawn as its arc", flush=True)
        return loop(j, centre, p, q)
    _, arc, worst, need = best
    print(
        f"    {jn}: loop {'clear' if worst >= r - GRID / 2 else 'RUBS'} ({worst:.0f} mm),"
        f" needs {need:.0f} of {allow:.0f} mm",
        flush=True,
    )
    return list(arc)


def route(only: str | None = None) -> dict:
    """Every cable routed: {harness: [{frm, to, kind, d, runs: [{link, points}], loops}]}."""
    origin, joints = frames()
    data = yaml.safe_load(HARNESS.read_text())
    segs = [
        s
        for s in segments(data)
        if not s["harness"].startswith("right_") and (only is None or s["harness"] == only)
    ]
    print("building the grid", flush=True)
    bodies = solids()
    g = Grid(bodies, bare_shells())
    tw = Twist(g)
    clips = clip_points()
    motors = {m["name"]: m for m in bu.motor_placements()}
    cad = yaml.safe_load((ROOT / "description" / "cad_model.yaml").read_text())

    def place(name: str, toward=None) -> tuple[str, np.ndarray]:
        """Where a cable plugs in: a power board, or a motor's driver cap (on the cap's rim, on
        the side facing `toward`, where its connectors are)."""
        if name in bh.HUBS:
            link, xyz = bh.HUBS[name]
            return link, origin[link] + np.array(xyz) * 1000
        m = motors[name]
        link, p = m["link"], origin[m["link"]] + np.array(bh.exit_xyz(m)) * 1000
        shape = m.get("shape") or {}
        if toward is not None and shape.get("cap_d"):
            o = np.array(m["output"], float)
            d = np.asarray(toward, float) - p
            d -= (d @ o) * o
            if np.linalg.norm(d) > 1e-6:
                p = p + o * shape["cap_len"] / 2 + d / np.linalg.norm(d) * shape["cap_d"] / 2
        return link, p

    def tie(name: str, centre) -> np.ndarray:
        pts = clips[name]  # the hole nearest the joint, where a plate has one per joint
        return min(pts, key=lambda c: float(np.linalg.norm(c - centre)))

    out: dict[str, list] = {}
    for s in segs:
        radius = BUNDLE[s["kind"]] / 2
        link, here = place(s["frm"])
        _, end = place(s["to"])
        todo = []
        if s.get("bulkhead"):
            b = cad[s["bulkhead"]]
            todo.append(("via", link, origin[b["link"]] + np.array(b["com"]) * 1000))
        # the joints in the order the cable meets them, each from its near side's clip
        crossing, at = dict(zip(s["crosses"], s["clips"], strict=True)), link
        while crossing:
            jn = next(k for k in crossing if at in (joints[k]["parent"], joints[k]["child"]))
            pair, j = crossing.pop(jn), joints[jn]
            centre = origin[j["child"]]
            near, far, at = (
                (pair[0], pair[1], j["child"])
                if at == j["parent"]
                else (pair[1], pair[0], j["parent"])
            )
            todo.append(("joint", jn, (tie(near, centre), tie(far, centre), centre, at)))
        print(f"  {s['harness']}: {s['frm']} -> {s['to']}", flush=True)
        first = todo[0][2] if todo and todo[0][0] == "via" else todo[0][2][0] if todo else end
        link, here = place(s["frm"], first)
        pieces = []  # (link the points are drawn on, joint or None, points)
        starts = {}  # each loop's piece: the clip it starts from, the parent's or the child's
        for what, key, val in todo:
            if what == "via":
                pts = stretch(g, link, here, val, radius)
                pieces.append((link, None, pts))
                here = pts[-1]
                continue
            j = joints[key]
            a, b, centre, nxt = val
            pts = stretch(g, link, here, a, radius)
            pieces.append((link, None, pts))
            far = (g.parts >= radius + CLEAR) & (g.shells >= radius + CLEAR)
            far &= g.near(nxt) <= radius + NEAR
            arc = loop_shape(
                tw, key, centre, pts[-1], g.pt(snap(far, g, b)), radius, nxt == j["child"]
            )
            pieces.append((j["parent"], key, arc))
            starts[len(pieces) - 1] = "parent" if nxt == j["child"] else "child"
            link, here = nxt, arc[-1]
        end_link, end = place(s["to"], here)
        assert link == end_link, (s, link, end_link)
        pieces.append((link, None, stretch(g, link, here, end, radius)))
        pieces = smooth(g, pieces, radius)
        n_cut = sum(
            int(g.shells[g.idx(q)] < radius) for _, _, ps in pieces for q in ps
        )  # points inside a shell's skin: where it will need a room
        if n_cut:
            print(f"    through a shell at {n_cut} points", flush=True)
        out.setdefault(s["harness"], []).append(
            {
                "frm": s["frm"],
                "to": s["to"],
                "kind": s["kind"],
                "d": BUNDLE[s["kind"]],
                "runs": [
                    {"link": lk, "points": [_r(q - origin[lk]) for q in pts]}
                    for lk, jn, pts in pieces
                    if jn is None
                ],
                "loops": [
                    {
                        "joint": jn,
                        "link": lk,
                        "from": starts[k],
                        "points": [_r(q - origin[lk]) for q in pts],
                    }
                    for k, (lk, jn, pts) in enumerate(pieces)
                    if jn is not None
                ],
            }
        )
    for h in [k for k in out if k.startswith("left_")]:
        out[h.replace("left_", "right_")] = [mirror(c) for c in out[h]]
    return out


def load() -> tuple[dict, list]:
    """The routed cables and their ties, from description/harness_routes.yaml."""
    if not OUT.exists():
        return {}, []
    data = yaml.safe_load(OUT.read_text())
    return data["cables"], data.get("ties", [])


def part_meshes() -> dict[str, list]:
    """Each link's built parts but the shells (name, process, world mesh at zero), and its motors
    (process "motor")."""
    from .covers import motor_solid  # noqa: PLC0415

    origin, _ = frames()
    cad = yaml.safe_load((ROOT / "description" / "cad_model.yaml").read_text())
    out: dict[str, list] = {}
    for name, p in cad.items():
        if p["budget"] == "covers":
            continue
        m = trimesh.load(ROOT / "description" / "meshes" / f"{name}.stl", force="mesh")
        m.apply_scale(1000.0)
        m.apply_translation(origin[p["link"]])
        out.setdefault(p["link"], []).append((name, p["process"], m))
    for mp in bu.motor_placements():
        g = motor_solid(mp).to_mesh()
        m = trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts))
        m.apply_translation(origin[mp["link"]])
        out.setdefault(mp["link"], []).append((mp["name"], "motor", m))
    return out


def place_ties(cables: dict) -> list[dict]:
    """The ties along every stretch (left side and centre; the right side's mirrored): each run
    held SERVICE_AT from each connector by a hook-and-loop strap (undone to free a motor or a
    limb), and between those and the joints' clips split into equal parts at most TIE_PITCH
    long, a zip tie at each split (one tie for a harness where two fall within TIE_MERGE, none
    within TIE_CLIP of a joint's clip); each moved up to TIE_SHIFTS along the cable to find a
    mount (`mount`). [{harness, link, part, kind, strap, at, normal, cable, d}] (link frame)."""
    from .covers import _ray_hits  # noqa: PLC0415

    origin, _ = frames()
    meshes = part_meshes()
    procs = {name: proc for ms in meshes.values() for name, proc, _ in ms}
    g = Grid(solids(), {})

    def clear(t, link) -> bool:
        """The tie as drawn keeps TIE_GAP from every other link's parts."""
        m = tie_solid(t).to_mesh()
        pts = np.asarray(m.vert_properties)[:, :3] + origin[link]
        return all(g.near(lk)[g.idx(p)] >= TIE_GAP for p in pts[::3] for lk in g.occ if lk != link)

    clips = [c for pts in clip_points().values() for c in pts]
    tris = {}

    def faces(name, m):
        if name not in tris:
            tris[name] = np.asarray(m.triangles)
        return tris[name]

    def fits(name, m, q, n, kind) -> bool:
        """A mount's hole fits at q (normal n) on part m: a flat, solid pad, and for a push-in
        mount a plate TIE_THICK thick, for a tapped screw (a screw-on mount, or a strap's eyelet
        screw) SCREW_MIN of metal under it."""
        u = np.cross(n, [0.0, 0.0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0.0, 0.0])
        u /= np.linalg.norm(u)
        v = np.cross(n, u)
        pad = TIE_PAD if kind == "push-in" else SCREW[2]  # a screw's head and washer
        ring = [q] + [
            q + pad / 2 * (np.cos(a) * u + np.sin(a) * v) for a in np.radians(range(0, 360, 30))
        ]
        tri = faces(name, m)
        top, _ = _ray_hits(np.array(ring) + n * 0.6, np.tile(-n, (len(ring), 1)), tri, 1.2)
        if not np.isfinite(top).all():
            return False  # a window, an edge or a step under the pad
        back, _ = _ray_hits(np.array(ring) - n * 0.05, np.tile(-n, (len(ring), 1)), tri, 30.0)
        if kind == "push-in":
            return bool((back >= TIE_THICK[0]).all() and (back <= TIE_THICK[1]).all())
        return bool((back >= SCREW_MIN).all())

    samples = {}

    def surface(name, m):
        """Points every ~2 mm over a part's faces, with their normals."""
        if name not in samples:
            n = max(200, int(m.area / 4.0))
            pts, fi = trimesh.sample.sample_surface(m, n, seed=0)
            samples[name] = (np.asarray(pts), m.face_normals[fi])
        return samples[name]

    def mount(link, p, r, strap="zip", reach=TIE_REACH):
        """The best mount for a tie on `link` at cable point p (world): the nearest face point
        facing the cable within `reach` where a push-in mount fits (not for a hook-and-loop
        strap, which is screwed down through its eyelet), else a tapped M3 hole in metal (a
        screw-on mount, or the strap's screw), else the nearest facing point of a made part or a
        motor's housing (an adhesive mount and a zip tie)."""
        push, glue = [], []
        for name, proc, m in meshes.get(link, []):
            lo, hi = m.bounds
            if np.any(p < lo - r - reach - 5) or np.any(p > hi + r + reach + 5):
                continue
            pts, nrm = surface(name, m)
            d = p - pts
            dist = np.linalg.norm(d, axis=1)
            ok = (dist <= r + reach) & (np.einsum("ij,ij->i", d, nrm) > 0.7 * dist)
            if proc not in (*MOUNTED, "motor"):
                continue  # not on the electronics or bought parts
            for i in np.nonzero(ok)[0]:
                (push if proc in MOUNTED else glue).append(
                    (float(dist[i]), name, m, pts[i], nrm[i])
                )
        push.sort(key=lambda x: x[0])
        for _, name, m, q, n in push[:40] if strap == "zip" else []:
            if fits(name, m, q, n, "push-in"):
                return "push-in", name, q, n
        for _, name, m, q, n in push[:40]:
            if procs[name] in TAPPED and fits(name, m, q, n, "screw"):
                return "screw", name, q, n
        glue += push
        if glue:
            dist, name, m, q, n = min(glue, key=lambda x: x[0])
            return "adhesive", name, q, n
        return None

    out = []
    for h, cs in cables.items():
        if h.startswith("right_"):
            continue
        taken: list = []
        for c in cs:
            r = c["d"] / 2
            for run in c["runs"]:
                pts = np.array(run["points"]) + origin[run["link"]]
                seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
                length = float(seg.sum())
                cum = np.concatenate([[0.0], np.cumsum(seg)])
                # a connector at an end (not a joint's clip): a strap SERVICE_AT along from it
                plug = [
                    min(np.linalg.norm(e - c0) for c0 in clips) > TIE_SLACK + 6
                    for e in pts[[0, -1]]
                ]
                want, lo, hi = [], 0.0, length
                if plug[0] and length > SERVICE_AT + 20:
                    want.append((SERVICE_AT, 1.0, "hook-and-loop"))
                    lo = SERVICE_AT
                if plug[1] and length > SERVICE_AT + 20 and hi - SERVICE_AT > lo + TIE_MERGE:
                    want.append((length - SERVICE_AT, -1.0, "hook-and-loop"))
                    hi = length - SERVICE_AT
                n = int(np.ceil((hi - lo) / TIE_PITCH)) - 1
                want += [(lo + (hi - lo) * k / (n + 1), 0.0, "zip") for k in range(1, n + 1)]
                for s0, inward, strap in want:
                    # a strap moves only away from its connector; a zip tie either way
                    shifts = [x * inward for x in TIE_SHIFTS if x >= 0] if inward else TIE_SHIFTS
                    for shift in shifts:
                        s_at = s0 + shift
                        if not 0 < s_at < length:
                            continue
                        i = min(int(np.searchsorted(cum, s_at)) - 1, len(seg) - 1)
                        t = (s_at - cum[i]) / max(seg[i], 1e-9)
                        p = pts[i] + (pts[i + 1] - pts[i]) * t
                        if any(np.linalg.norm(p - c0) < TIE_CLIP for c0 in clips):
                            continue
                        if any(
                            lk == run["link"] and np.linalg.norm(p - q0) < TIE_MERGE
                            for lk, q0 in taken
                        ):
                            break  # a tie already holds the harness here
                        m = mount(run["link"], p, r, strap)
                        last = shift == shifts[-1]
                        if m is None and last:  # nothing near: draw the cable over to a face
                            m = mount(run["link"], p, r, strap, TIE_REACH_FAR)
                        if m is None or (m[0] == "adhesive" and not last):
                            if m is None and last:
                                print(f"  no mount for a tie on {run['link']} at {np.round(p)}")
                            if m is None or not last:
                                continue
                        kind, name, q, nrm = m
                        o = origin[run["link"]]
                        tie = {
                            "harness": h,
                            "link": run["link"],
                            "part": name,
                            "kind": kind,
                            "strap": "zip" if kind == "adhesive" else strap,
                            "at": _r(q - o),
                            "normal": [round(float(x), 4) for x in nrm],
                            "cable": _r(p - o),
                            "d": c["d"],
                        }
                        if not clear(tie, run["link"]):
                            continue  # in the way of the next link
                        out.append(tie)
                        taken.append((run["link"], p))
                        break
    cad = yaml.safe_load((ROOT / "description" / "cad_model.yaml").read_text())
    for t in [t for t in out if t["harness"].startswith("left_")]:
        out.append(
            dict(
                t,
                harness=t["harness"].replace("left_", "right_"),
                link=t["link"].replace("left_", "right_"),
                part=_twin(t["part"], cad),
                at=[t["at"][0], -t["at"][1], t["at"][2]],
                normal=[t["normal"][0], -t["normal"][1], t["normal"][2]],
                cable=[t["cable"][0], -t["cable"][1], t["cable"][2]],
            )
        )
    return out


def _twin(name: str, cad: dict) -> str:
    """The right side's part for a left or centre part (torso_upright_l -> torso_upright_r; a
    centre part with no twin is its own)."""
    if name.startswith("left_"):
        return name.replace("left_", "right_")
    twin = re.sub(r"_l(\d*)$", r"_r\1", name)
    return twin if twin in cad else name


def drilled(made: list) -> list:
    """The made parts with a hole for each push-in tie mount on them (description/
    harness_routes.yaml), in the mesh and the B-rep."""
    from dataclasses import replace  # noqa: PLC0415

    from .covers import _along  # noqa: PLC0415
    from .lib import union  # noqa: PLC0415
    from .mounts import CLIP_HOLE  # noqa: PLC0415

    holes: dict[str, list] = {}
    for t in load()[1]:
        if t["kind"] in ("push-in", "screw"):
            holes.setdefault(t["part"], []).append(
                (np.array(t["at"]), np.array(t["normal"]), t["kind"])
            )
    out = []
    for p in made:
        if p.name not in holes:
            out.append(p)
            continue
        hs = holes[p.name]
        # a push-in mount's hole right through; a screw's tapped M3 (through a thin plate)
        cut = [(CLIP_HOLE, TIE_THICK[1] + 2) if k == "push-in" else SCREW[:2] for _, _, k in hs]
        solid = p.solid - union(
            *[_along(d, -depth, 1.0, q, n) for (q, n, _), (d, depth) in zip(hs, cut, strict=True)]
        )
        brep = p.brep
        if brep is not None:
            import build123d as bd  # noqa: PLC0415

            for (q, n, _), (d, depth) in zip(hs, cut, strict=True):
                plane = bd.Plane(origin=tuple(q), z_dir=tuple(n)).offset(-depth)
                brep = brep - bd.Solid.make_cylinder(d / 2, depth + 1.0, plane)
        kinds = [k for _, _, k in hs]
        words = {
            "push-in": f"harness tie hole {CLIP_HOLE:g} mm",
            "screw": "M3 tapped harness tie hole",
        }
        note = ", ".join(
            f"{kinds.count(k)} {w}{'s' * (kinds.count(k) > 1)}"
            for k, w in words.items()
            if k in kinds
        )
        out.append(replace(p, solid=solid, brep=brep, notes=f"{p.notes}; {note}".lstrip("; ")))
    return out


def mirror(c: dict) -> dict:
    """A left cable as the right side's: names swapped, y negated."""

    def name(n: str) -> str:
        return n.replace("left_", "right_")

    def pts(ps):
        return [[x, -y, z] for x, y, z in ps]

    return dict(
        c,
        frm=name(c["frm"]),
        to=name(c["to"]),
        runs=[{"link": name(r["link"]), "points": pts(r["points"])} for r in c["runs"]],
        loops=[
            dict(r, joint=name(r["joint"]), link=name(r["link"]), points=pts(r["points"]))
            for r in c["loops"]
        ],
    )


def smooth(g: Grid, pieces: list, radius: float) -> list:
    """The cable's pieces smoothed as one line: resampled every SMOOTH_STEP, then each point but
    the cable's ends eased towards its neighbours' middle, a move kept only where the point stays
    clear of every solid (and a clip's point within TIE_SLACK of the clip); the pieces split
    again where they met."""
    pts, owner, fixed = [], [], []
    for k, (_, _, ps) in enumerate(pieces):
        ps = [np.asarray(p, float) for p in ps]
        line = [ps[0]]
        for p, q in zip(ps, ps[1:], strict=False):
            n = max(1, int(np.ceil(np.linalg.norm(q - p) / SMOOTH_STEP)))
            line += [p + (q - p) * t for t in np.linspace(0, 1, n + 1)[1:]]
        if k:
            line = line[1:]  # the piece before ended here
        pts += line
        owner += [k] * len(line)
        fixed += [False] * len(line)
        fixed[-1] = True  # a piece's end: a clip, a via, or the cable's end
    pts = np.array(pts)
    home = {i: pts[i].copy() for i, f in enumerate(fixed) if f}
    loops = {i for i, k in enumerate(owner) if pieces[k][1] is not None and i not in home}
    home |= {i: pts[i].copy() for i in loops}
    ok = g.parts >= radius + CLEAR - GRID / 2
    zone = g.shells < radius + CLEAR
    for _ in range(SMOOTH_PASSES):
        for i in range(1, len(pts) - 1):
            q = pts[i] + 0.5 * ((pts[i - 1] + pts[i + 1]) / 2 - pts[i])
            j = g.idx(q)
            slack = LOOP_SLACK if i in loops else TIE_SLACK
            if (
                ok[j]
                and (not zone[j] or zone[g.idx(pts[i])])
                and (i not in home or np.linalg.norm(q - home[i]) <= slack)
            ):
                pts[i] = q
    out = []
    for k, (lk, jn, _) in enumerate(pieces):
        idx = [i for i, o in enumerate(owner) if o == k]
        start = idx[0] - 1 if k else idx[0]  # each piece starts where the last ended
        out.append((lk, jn, simplify(list(pts[start : idx[-1] + 1]))))
    return out


def simplify(pts: list, tol: float = 0.5) -> list:
    """Ramer-Douglas-Peucker on a polyline."""
    if len(pts) < 3:
        return pts
    a, b = pts[0], pts[-1]
    ab = b - a
    n = np.linalg.norm(ab)
    d = [
        np.linalg.norm(np.cross(ab, p - a)) / n if n > 1e-9 else np.linalg.norm(p - a) for p in pts
    ]
    k = int(np.argmax(d))
    if d[k] <= tol:
        return [a, b]
    return simplify(pts[: k + 1], tol)[:-1] + simplify(pts[k:], tol)


def _r(p) -> list[float]:
    return [round(float(x), 1) for x in p]


# ------------------------------------------------------------------ drawing


def rooms() -> dict[str, mf.Manifold]:
    """The room each link's shells give the harness (its frame, mm): every cable's stretches and
    loops on the link (a loop on both its joint's links, wherever it swings through the joint's
    range) and every tie, grown ROOM_GAP all round."""
    origin, joints = frames()
    robot = yaml.safe_load((ROOT / "description" / "robot.yaml").read_text())
    ranges = {j["name"]: j["range"] for j in bu.expand(robot["joints"])}
    by_link: dict[str, list] = {}
    cables_all, ties = load()
    for t in ties:
        by_link.setdefault(t["link"], []).append(tie_solid(t, ROOM_GAP))
    for cables in cables_all.values():
        for c in cables:
            d = c["d"] + 2 * ROOM_GAP
            for run in c["runs"]:
                by_link.setdefault(run["link"], []).append(tube(run["points"], d))
            for lp in c["loops"]:  # wherever the loop swings, in both its links' frames
                world = np.array(lp["points"]) + origin[lp["link"]]
                if lp.get("from") == "child":
                    world = world[::-1]
                for lk, ways in swept(lp["joint"], world, origin, joints, ranges).items():
                    by_link.setdefault(lk, []).extend(tube(w - origin[lk], d) for w in ways)
    return {k: mf.Manifold.batch_boolean(v, mf.OpType.Add) for k, v in by_link.items()}


def tube(points, d: float) -> mf.Manifold:
    """A bundle of diameter d along a polyline: a hull of two balls per stretch."""
    balls = [mf.Manifold.sphere(d / 2, 16).translate(list(map(float, p))) for p in points]
    if len(balls) == 1:
        return balls[0]
    return mf.Manifold.batch_boolean(
        [mf.Manifold.batch_hull([a, b]) for a, b in zip(balls, balls[1:], strict=False)],
        mf.OpType.Add,
    )


def drawn(routes: dict, ties: list = ()) -> dict[str, mf.Manifold]:
    """Each link's cables and ties as one solid in its frame (mm)."""
    by_link: dict[str, list] = {}
    for cables in routes.values():
        for c in cables:
            for run in c["runs"] + c["loops"]:
                by_link.setdefault(run["link"], []).append(tube(run["points"], c["d"]))
    for t in ties:
        by_link.setdefault(t["link"], []).append(tie_solid(t))
    return {k: mf.Manifold.batch_boolean(v, mf.OpType.Add) for k, v in by_link.items()}


def check(routes: dict) -> list[str]:
    """Where a cable, away from its plugs (PLUG mm at each end), cuts into a part or a shell by
    more than a voxel (it may lie on its own link's parts, which it is tied to), or comes within
    its radius of another link's parts (which move past it), to the grid's accuracy: each
    cable's points every GRID/2, against the parts and the shells as built."""
    origin, joints = frames()
    g = Grid(solids(), shell_meshes())
    near: dict[str, np.ndarray] = {}
    bad = []
    for h, cables in routes.items():
        for c in cables:
            r = c["d"] / 2
            first, last = c["runs"][0], c["runs"][-1]
            ends = [
                np.array(first["points"][0]) + origin[first["link"]],
                np.array(last["points"][-1]) + origin[last["link"]],
            ]
            worst: dict[str, tuple] = {}
            for run in c["runs"] + c["loops"]:
                own = {run["link"]}
                if "joint" in run:
                    own |= {joints[run["joint"]]["parent"], joints[run["joint"]]["child"]}
                ps = np.array(run["points"]) + origin[run["link"]]
                for p, q in zip(ps, ps[1:], strict=False):
                    n = max(1, int(np.ceil(np.linalg.norm(q - p) / (GRID / 2))))
                    for t in np.linspace(0, 1, n + 1):
                        y = p + (q - p) * t
                        if min(np.linalg.norm(y - e) for e in ends) < PLUG:
                            continue
                        i = g.idx(y)
                        others = np.inf
                        if g.parts[i] < r:
                            others = min(
                                (
                                    near.setdefault(lk, g.near(lk))[i]
                                    for lk in g.occ
                                    if lk not in own
                                ),
                                default=np.inf,
                            )
                        for what, v, limit in (
                            ("cuts into a part", g.parts[i], r - GRID),
                            ("cuts into a shell", g.shells[i], r - GRID),
                            ("touches another link", others, r - GRID / 2),
                        ):
                            if v < limit and v < worst.get(what, (np.inf,))[0]:
                                worst[what] = (float(v), y)
            for what, (v, y) in worst.items():
                bad.append(
                    f"{h} {c['frm']} -> {c['to']}: {what} ({v:.0f} mm at {np.round(y).tolist()})"
                )
    return bad


def tie_solid(t: dict, grow: float = 0.0) -> mf.Manifold:
    """A tie as drawn: its mount on the face (a push-in or screw-on mount's head, an adhesive
    mount's base, or a strap's screw head) and the band round the bundle (a zip tie, or a 12 mm
    hook-and-loop strap); `grow` mm larger all round (the room a shell gives it)."""
    from .covers import _along  # noqa: PLC0415

    at, n, p = (np.array(t[k], float) for k in ("at", "normal", "cable"))
    d = p - at
    sizes = {
        "push-in": (12.0, 2.5),
        "screw": (13.0, 5.0),
        "strap": (7.0, 3.0),
        "adhesive": (19.0, 4.0),
    }
    size = sizes["strap" if t.get("strap") == "hook-and-loop" else t["kind"]]
    head = _along(size[0] + 2 * grow, 0.0, size[1] + grow, at, n)
    # the band: a ring round the bundle, square to the face and through the mount
    side = np.cross(n, d) if np.linalg.norm(np.cross(n, d)) > 1e-6 else np.array([1.0, 0, 0])
    side /= np.linalg.norm(side)
    up = np.cross(side, n)
    r = t["d"] / 2 + 1.0
    ring = [p + r * (np.cos(a) * n + np.sin(a) * up) for a in np.radians(range(0, 361, 20))]
    if t.get("strap") == "hook-and-loop":  # a 12 mm wide strap
        w = 4.5 + grow
        bands = [
            tube([q + side * x for q in ring + [at]], 3.0 + 2 * grow) for x in (-w, -1.5, 1.5, w)
        ]
        return head + mf.Manifold.batch_boolean(bands, mf.OpType.Add)
    return head + tube(ring + [at], 2.4 + 2 * grow)


def parts() -> list:
    """The harness as drawn: each harness's cables on each link as one part, in the link's frame,
    with the shells' add-on (cad/build.py: outside the mass budget and the default URDF). They
    are massless: the harness's mass is in mass_budget.yaml's limb_harness and the electronics'
    allowances."""
    from .lib import Part  # noqa: PLC0415

    cables, ties = load()
    out = []
    for h, cs in cables.items():
        by_link: dict[str, list] = {}
        for c in cs:
            for run in c["runs"] + c["loops"]:
                by_link.setdefault(run["link"], []).append(tube(run["points"], c["d"]))
        for t in ties:
            if t["harness"] == h:
                by_link.setdefault(t["link"], []).append(tie_solid(t))
        for link, ts in sorted(by_link.items()):
            out.append(
                Part(
                    f"{h}_cable_{link}",
                    link,
                    "bought",
                    mf.Manifold.batch_boolean(ts, mf.OpType.Add),
                    "bought",
                    mass_g=0.0,
                    notes="harness as routed (description/harness_routes.yaml)",
                    extra={"covers": True},
                )
            )
    return out


def sweep() -> list[str]:
    """Each service loop (left side and centre) wound through its joint's range (`Twist`)
    against the parts and the shells as built. Where a point away from the clips (TIE_CLIP)
    comes within its radius (to the grid's accuracy) of a part or a shell of either link, or the
    loop needs more length than its joint's service-loop allowance in electrical/harness.yaml,
    it fails, unless SLEEVED lists the loop as rubbing ("SLV"). Lines of the report; the
    failures start with "FAIL"."""
    origin, joints = frames()
    tw = Twist(Grid(solids(), shell_meshes()))
    out = []
    for h, cables in load()[0].items():
        if h.startswith("right_"):
            continue
        for c in cables:
            r = c["d"] / 2
            for lp in c["loops"]:
                pts = np.array(lp["points"]) + origin[lp["link"]]
                if lp["from"] == "child":
                    pts = pts[::-1]
                worst, lk, deg, need = tw.wind(lp["joint"], pts, r)
                allow = tw.allowance(lp["joint"])
                rubs = worst < r - GRID / 2
                short = lp["joint"].replace("left_", "").replace("right_", "")
                tag = "FAIL" if need > allow or (rubs and short not in SLEEVED) else "ok  "
                if rubs and short in SLEEVED:
                    tag = "SLV "  # rubs where SLEEVED says: sleeved there
                near = (
                    f"closest {worst:4.0f} mm (radius {r:.0f}) to {lk} at {deg:+d} deg"
                    if lk
                    else "all within the clips' reach"
                )
                out.append(
                    f"{tag} {h:10s} {lp['joint']:20s} {near}; needs {need:4.0f} of {allow:4.0f} mm"
                )
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--only", help="one harness, e.g. left_leg (not written to the file)")
    ap.add_argument("--stl", help="also write each link's cables as STL (m) into this folder")
    ap.add_argument("--check", action="store_true", help="check the routes in the file")
    ap.add_argument("--ties", action="store_true", help="place the ties again on the file's routes")
    ap.add_argument(
        "--sweep", action="store_true", help="wind the service loops through their range"
    )
    args = ap.parse_args()
    if args.sweep:
        report = sweep()
        print("\n".join(report))
        return 1 if any(x.startswith("FAIL") for x in report) else 0
    if args.check:
        cables, ties = load()
        bad = check(cables)
        print("\n".join(bad) or "every cable clear of the parts and the shells")
        zips = [t["kind"] for t in ties if t.get("strap") != "hook-and-loop"]
        print(
            f"ties: {len(zips)} zip ties ({zips.count('push-in')} push-in, "
            f"{zips.count('screw')} screw-on, {zips.count('adhesive')} adhesive mounts), "
            f"{len(ties) - len(zips)} hook-and-loop straps"
        )
        return 1 if bad else 0
    routes = load()[0] if args.ties else route(args.only)
    ties = place_ties(routes)
    text = (
        "# Generated by python -m cad.wiring (electrical/harness.yaml, the CAD); do not edit.\n"
        "# Each cable's stretches and service loops, and the ties holding them, in their links'\n"
        "# frames (mm).\n"
        + yaml.safe_dump(
            {"cables": routes, "ties": ties}, sort_keys=False, width=100, default_flow_style=None
        )
    )
    if args.only is None:
        OUT.write_text(text)
    if args.stl:
        d = Path(args.stl)
        d.mkdir(parents=True, exist_ok=True)
        for link, m in drawn(routes, ties).items():
            g = m.to_mesh()
            t = trimesh.Trimesh(
                np.asarray(g.vert_properties)[:, :3] / 1000, np.asarray(g.tri_verts)
            )
            t.export(d / f"{link}.stl")
    for h, cables in routes.items():
        for c in cables:
            run = sum(
                float(np.linalg.norm(np.diff(np.array(r["points"]), axis=0), axis=1).sum())
                for r in c["runs"] + c["loops"]
            )
            print(f"{h:12s} {c['frm']:>22s} -> {c['to']:22s} {run / 1000:.2f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
