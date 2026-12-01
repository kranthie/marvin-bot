"""The torso shell (torso_link frame, mm): a white chest over a dark banded abdomen.

One continuous rounded, faceted core runs from the waist to the neck, so the abdomen flows into
the chest with no step. It is built from rectangular sections with the front corners cut where
the chest bulges, hulled, and rounded by a Minkowski sum (the same language as the mini's
torso). Grooves split it into a white chest and four dark bands. The chest bulges 40 mm over
the pecs (not the collarbones) and rounds in at the shoulders. A raised panel stands 7 mm proud
above a flat-bottomed chevron, with a 20 mm chamfer down to the chest. The front corner facets
run down the bands, and the back corners are cut where the frame's square corners run low.
The top back edge is chamfered, and the back stands out a little over the shoulder blades.
The shoulder pitch motors pass through countersunk openings in the side walls.

The chest is 266 mm across at the shoulders. That leaves room for the arms only because the
shoulder joints sit 159 mm off the centre line (docs/decisions.md, 2026-12-01). The raised
panel stops below the shoulders, and the collar sits low, so the chin clears both when the
head looks down and turns.
"""

from __future__ import annotations

import manifold3d as mf
import numpy as np

from .lib import box, cyl

R = 20.0  # rounding
W_TOP, W_LOW, W_WAIST = 133.0, 98.0, 95.0  # half widths: shoulders, chest's lower edge, waist
LOW, WIDE, PEAK = 210.0, 312.0, 290.0  # chest's lower edge, where it reaches W_TOP, its bulge peak
POP, CF, CF_BELLY = 40.0, 48.0, 14.0  # front bulge; front corner cut at the chest, on the bands
CB = (10.0, 24.0)  # back corner cut at LOW and at WIDE
TOP, SHOULDER_IN, COLLAR = 413.0, 18.0, -2.0  # shoulders' top, how far they round in, collar
BACK_CH, BULGE = 30.0, 10.0  # top back edge chamfer; the back over the shoulder blades
PROUD, BEVEL = 7.0, 20.0  # the raised panel
PANEL_Z, PANEL_FLAT, PANEL_TOP = (271.0, 316.0), 80.0, 388.0  # chevron (middle, side z), flat half
WAIST, BANDS, GROOVE, DEPTH = 44.0, 4, 3.0, 3.0  # bands' bottom, count, groove width and depth
OPENING, COUNTERSINK = 116.0, 10.0  # shoulder motor openings: diameter, countersink width
NECK = 100.0  # neck opening, round the neck yaw axis (the neck sleeve turns inside it)
BIG = 2000.0


def zslab(z0: float, z1: float) -> mf.Manifold:
    return box((BIG, BIG, z1 - z0), (0, 0, (z0 + z1) / 2))


def _half_x(sign: int, at: float) -> mf.Manifold:
    return box((BIG, BIG, BIG), (at + sign * BIG / 2, 0, 0))


def _chevron(z_mid: float, z_side: float) -> mf.Manifold:
    """The region above a flat-bottomed chevron: z_mid across |y| < PANEL_FLAT, rising to z_side
    at |y| = W_TOP and on at that slope."""
    slope = (z_side - z_mid) / (W_TOP - PANEL_FLAT)
    pts = []
    for y, z in ((0.0, z_mid), (PANEL_FLAT, z_mid), (250.0, z_mid + slope * (250.0 - PANEL_FLAT))):
        for s in (1, -1):
            for x in (-BIG, BIG):
                pts += [[x, s * y, z], [x, s * y, BIG]]
    return mf.Manifold.hull_points(np.array(pts))


def shell(contents: mf.Manifold, gap: float, skin: float, shoulder: tuple, neck_z: float):
    """(white chest, dark bands) round `contents` at `gap`. `shoulder` is the left shoulder pitch
    joint (y, z)."""
    sh_y, sh_z = shoulder

    def bounds(z0, z1):
        return (contents ^ zslab(z0, z1)).bounding_box()

    bx0 = bounds(40, 300)[0] - gap - skin - 1.0  # one flat back
    bx1 = bounds(40, LOW)[3] + gap + skin + 2.0
    prof = ((LOW, 0.0), (250.0, 0.75), (PEAK, 1.0), (330.0, 0.8), (370.0, 0.35), (392.0, 0.2))

    def core(o):
        """The core with every face moved out by o, before rounding by R."""
        d = R - o
        secs = [(WAIST - 6.0, W_WAIST, 0.0)]
        secs += [(z, float(np.interp(z, (LOW, WIDE), (W_LOW, W_TOP))), f * POP) for z, f in prof]
        secs.append((TOP - d, W_TOP - SHOULDER_IN, 0.1 * POP))
        pts = []
        for z, w, p in secs:
            b = bounds(max(40.0, z - 50.0), min(TOP, z + 50.0))
            x0 = bx0 + d + float(np.interp(z, (360.0, TOP - R), (0.0, BACK_CH)))
            x0 -= float(np.interp(z, (LOW, 300.0, 360.0, TOP - R), (0.0, BULGE, 0.6 * BULGE, 0.0)))
            x1 = max(b[3] + gap + skin, bx1) - d + p
            c = min(max(CF * p / POP, CF_BELLY), w - R - 1.0)  # the same at every offset
            cb = float(np.interp(z, (LOW, WIDE), CB))
            pts += [[x0, s * (w - d - cb), z] for s in (1, -1)]
            pts += [[x0 + cb, s * (w - d), z] for s in (1, -1)]
            pts += [[x1, s * (w - d - c), z] for s in (1, -1)]
            pts += [[x1 - c, s * (w - d), z] for s in (1, -1)]
        b = bounds(TOP - 30.0, TOP)
        xc, a = (b[0] + b[3]) / 2, (b[3] - b[0]) / 2 * 0.55
        for x in (xc - a + d, xc + a - d):  # the collar round the neck
            pts += [[x, s * (60.0 + gap + skin - d), TOP + COLLAR - d] for s in (1, -1)]
        return mf.Manifold.hull_points(np.array(pts)).minkowski_sum(mf.Manifold.sphere(R, 40))

    outer, inner = core(0.0), core(-skin)
    # the bands are one piece: each groove is a channel DEPTH deep with walls and a floor, and the
    # top groove's floor runs on 3 mm under the chest's lower edge
    zs = np.linspace(WAIST, LOW, BANDS + 1)
    g = GROOVE / 2
    sunk = core(1.0) - core(-DEPTH)  # past the outer face, so no film is left over a groove
    channels = [zslab(a - g, a + g) for a in zs[1:-1]] + [zslab(LOW - g, BIG)]
    walls = [zslab(a - g - skin, a + g + skin) for a in zs[1:]]
    add = mf.OpType.Add
    dark = outer ^ zslab(WAIST, LOW + g + 3.0)
    dark -= mf.Manifold.batch_boolean(channels, add) ^ sunk
    dark -= (inner - mf.Manifold.batch_boolean(walls, add)) + core(-DEPTH - skin)

    # the raised panel: on the front only, fading into the chest along the sides by x = -60
    front, side = _half_x(1, -30.0), box((2.0, BIG, BIG), (-61.0, 0, 0))
    zm, zsd = PANEL_Z

    def panel(t):  # the panel's outer surface moved in by t
        up = core(PROUD - t) ^ _chevron(zm + BEVEL + t, zsd + BEVEL + t)
        up ^= zslab(-BIG, PANEL_TOP - t)
        rim = _chevron(zm + t, zsd + t)
        foot = core(-t - 0.2) ^ (rim - _chevron(zm + t + 1, zsd + t + 1)) ^ _half_x(1, -60.0)
        top = core(-t - 0.2) ^ front ^ zslab(PANEL_TOP + BEVEL - t, PANEL_TOP + BEVEL - t + 1.0)
        return mf.Manifold.batch_hull([up ^ front, foot, core(-t - 0.2) ^ rim ^ side, top])

    chest = (outer + panel(0.0)) ^ zslab(LOW + g, BIG)
    white = chest - (inner + panel(skin))
    white -= cyl(NECK, 80, "z", (0, 0, neck_z))
    y_in = outer.bounding_box()[4] - COUNTERSINK - 2.0
    r0 = OPENING / 2
    for sy in (1, -1):  # the shoulder pitch motors pass through the side walls, countersunk
        white -= cyl(OPENING, 80, "y", (0, sy * (sh_y - 19.0), sh_z))
        cone = mf.Manifold.cylinder(40.0, r0, r0 + 40.0, 96).rotate([-90 * sy, 0, 0])
        white -= cone.translate([0, sy * y_in, sh_z])
    fx = outer.bounding_box()[3] + PROUD
    white -= mf.Manifold.batch_hull([cyl(10, 40, "x", (fx - 14, sy * 30, 384)) for sy in (1, -1)])
    for z in np.arange(305.0, 355.0, 10.0):  # vents across the back, over the computer
        white -= box((30, 70, 4.5), (bx0, 0, z))
    return white, dark
