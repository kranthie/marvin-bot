"""The shoulder cap (left shoulder pitch link frame, mm): a rounded box over the shoulder roll
motor, its outer top edge cut by a 45 deg facet like the chest's.

The cap is on the shoulder pitch link, so the roll link and the upper arm swing past it as the
arm rolls out (to 120 deg) and in (to -20 deg). Its front and back walls stand outside the roll
link's plate and idler yoke, so they stay whole; between them the outer side is open where the
arm swings out (the hull of the arm's sweep there, so the opening has clean edges), and the
facet sits on the edge of that sweep, so the cap's outline has no notch where the opening meets
it. Its lower edge rises towards the outside, like the chest's, and it is open towards the chest
(the shoulder pitch flange is there).
"""

from __future__ import annotations

import manifold3d as mf
import numpy as np

from .lib import box

BOX = (-54.0, 54.0, 6.0, 102.0, -76.0, 47.0)  # x0, x1, y0, y1, z0, z1
EDGE_R = 16.0  # its edges rounded
FACET = 64.0  # the outer top facet: 45 deg, this far from the roll axis
LOW, RISE, RISE_FROM = -72.0, 0.012, 44.0  # its lower edge: z = LOW + RISE (y - RISE_FROM)^2
BAND = 50.0  # the arm's opening, between the walls: |x| < BAND
BIG = 2000.0


def _rbox(size, centre, r: float) -> mf.Manifold:
    """A box with every edge rounded r (the hull of eight spheres)."""
    half = [v / 2 - r for v in size]
    return mf.Manifold.batch_hull(
        [
            mf.Manifold.sphere(r, 48).translate(
                [centre[0] + a * half[0], centre[1] + b * half[1], centre[2] + c * half[2]]
            )
            for a in (-1, 1)
            for b in (-1, 1)
            for c in (-1, 1)
        ]
    )


def _beyond(axis_yz, d: float) -> mf.Manifold:
    """The half-space more than d from the roll axis along the outward-up 45 deg direction."""
    slab = box((BIG, BIG, BIG), (0, 0, d + BIG / 2)).rotate([-45, 0, 0])
    return slab.translate([0, axis_yz[0], axis_yz[1]])


def cap(still, moving, roll_axis, rolls, gap: float, skin: float) -> mf.Manifold:
    """The cap round `still` (the pitch link's parts and the roll motor), clear by `gap` of
    `moving` (the roll link's and upper arm's parts and motors, in this frame at zero roll) as
    they turn about `roll_axis` (y, z; along x) through the angles `rolls` (deg)."""
    x0, x1, y0, y1, z0, z1 = BOX
    size = (x1 - x0, y1 - y0, z1 - z0)
    centre = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    outer = _rbox(size, centre, EDGE_R) - _beyond(roll_axis, FACET)
    inner = _rbox([v - 2 * skin for v in size], centre, EDGE_R - skin)
    inner = inner - _beyond(roll_axis, FACET - skin)
    outer = outer ^ box((BIG, BIG, BIG), (0, y0 + BIG / 2, 0))  # open towards the chest
    sh = outer - inner
    pts = []
    for y in np.linspace(-60.0, 200.0, 40):
        z = LOW + RISE * max(0.0, y - RISE_FROM) ** 2
        pts += [[x, y, zz] for x in (-BIG, BIG) for zz in (z, BIG)]
    sh = sh ^ mf.Manifold.hull_points(np.array(pts))

    ay, az = roll_axis

    def turned(m, a):
        return m.translate([0, -ay, -az]).rotate([a, 0, 0]).translate([0, ay, az])

    grown = [m.hull().minkowski_sum(mf.Manifold.sphere(gap, 16)) for m in moving]
    sweep = mf.Manifold.batch_boolean([turned(g, a) for g in grown for a in rolls], mf.OpType.Add)
    band = box((2 * BAND, BIG, BIG), (0, 0, 0))
    sh = (sh - ((sweep ^ band).hull() ^ band)) - sweep
    sh = sh - mf.Manifold.batch_boolean(
        [s.hull().minkowski_sum(mf.Manifold.sphere(gap, 16)) for s in still], mf.OpType.Add
    )
    return max(sh.decompose(), key=lambda m: m.volume())
