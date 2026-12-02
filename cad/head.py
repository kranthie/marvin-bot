"""Head and neck parts, first pass.

Built in the neck and head link frames (mm) of description/skeleton.yaml around the two neck
servos (STS3250, 45.3 x 35.8 x 24.8 mm) and the depth camera (Orbbec Gemini 335L, 124 x 29 x
27 mm, 133 g):

- neck bracket: a plate on the neck yaw servo's horn (the servo sits in the torso bridge) and
  two cheeks cradling the neck pitch servo;
- head frame: two plates on the pitch servo's horn and idler, joined by a bridge with an arm
  forward under the camera, and a top bar that carries the shell;
- head shell: a helmet, a box 160 x 174 x 128 mm (deep, wide, tall) with every edge rounded
  38 mm, 1.8 mm wall, in two light pieces split front and back (the mini's head at this
  robot's size). The back piece stands on the head frame's top bar by two pillars from its
  roof, and a tongue round its edge runs inside the seam for the face piece to slide over.
  A rounded opening in its front holds a dark face panel set back 6 mm; a domed dark lens
  pod sits in a ring on each side; the neck comes up through a hole in its floor;
- face panel: dark, with a sleeve round the camera standing out of it and a slot above the
  camera for a light bar: a clear printed diffuser in the slot, and behind it a light box
  closed by a cap that carries a 75 mm length of 12 V LED strip (fed from the neck servos'
  12 V, so the bar is lit whenever the servo rail is live);
- the camera, as a bought part, with the outline of Orbbec's model of it (OrbbecSDK_ROS2,
  Apache-2.0, fetched by tools/fetch_vendor_cad.py): a 124 x 29 mm stadium (fully rounded
  ends), 27 mm deep, its lenses 4 mm behind the front. It slides into the sleeve from the
  front and screws to an arm from the head frame by its tripod thread underneath. Its front
  stands 1 mm ahead of the helmet's flat front, so nothing is ahead of its lenses: the
  opening's edge is 24 mm from the nearest lens and 3 mm ahead of it, far outside the
  90 x 65 deg view.

The pitch servo sits 11.1 mm along its shaft from the joint's origin (skeleton.yaml
motor_mounts), which puts the neck cheeks and the head frame's side plates the same distance
either side of the centre line.

The head sits on a light neck sleeve (cad/covers.py) that runs up through the hole in its floor.
No fasteners yet: the pillars are bored for screws into the top bar, and the face piece's
catches on the tongue come with the fastener pass.
"""

from __future__ import annotations

from pathlib import Path

import manifold3d as mf
import numpy as np
import yaml

from .b3d import clip_spot, cut, disc, made, plate, prism, rect
from .lib import Part, box, cyl, hull
from .mounts import face as contact

ROOT = Path(__file__).resolve().parent.parent
DESC = ROOT / "description"
_acts = yaml.safe_load((DESC / "actuators.yaml").read_text())
_skel = yaml.safe_load((DESC / "skeleton.yaml").read_text())
WALL = 1.8
# The helmet (head frame, mm): its size (deep, wide, tall), centre and edge radius
HELMET, HELMET_AT, HELMET_R = (160.0, 174.0, 128.0), (4.0, 0.0, 97.0), 38.0
HELMET_BOTTOM = HELMET_AT[2] - HELMET[2] / 2  # its floor, above the pitch axis
SPLIT_X = 39.0  # the seam between its face and back pieces
NECK_HOLE, NECK_HOLE_R = (80.0, 96.0), 24.0  # the neck's hole in its floor (x, y), corner radius
CAMERA = (124.0, 29.0, 27.0, 133.0)  # width, height, depth (mm), mass (g)
CAMERA_Z = 92.0  # at eye height
CAMERA_PROUD = 1.0  # its front ahead of the helmet's flat front
CAMERA_FRONT = HELMET_AT[0] + HELMET[0] / 2 + CAMERA_PROUD
CAMERA_AT = (CAMERA_FRONT - CAMERA[2] / 2, 0.0, CAMERA_Z)  # its centre
# the face's opening: its size (y, z), corner radius and centre height; the dark panel in it is
# set FACE_REC back from the helmet's surface. The camera sits in its lower half, the light bar
# (LIGHT: its slot's size and height) above the camera
FACE, FACE_R, FACE_Z, FACE_REC = (144.0, 78.0), 23.0, CAMERA_Z + 15.0, 6.0
LIGHT, LIGHT_Z = (84.0, 6.0), CAMERA_Z + 35.0
POD_D, POD_H, POD_X = 54.0, 7.0, HELMET_AT[0] - 8.0  # the side pods: diameter, dome height, x
# the light box behind the light bar: its depth, wall, and the fit round the diffuser's flange
LIGHT_DEPTH, LIGHT_WALL, LIGHT_FIT = 12.0, 1.2, 0.3
PILLAR_D, PILLAR_BORE, PILLAR_Y = 10.0, 4.0, 12.0  # the helmet's pillars onto the top bar
LIP_T, LIP_BACK, LIP_AHEAD = 1.2, 4.0, 5.0  # the seam's tongue: thickness, grip, reach ahead
FRAME_RIM = 3.0  # the camera frame's wall
FRAME_GAP = 0.3  # round the camera, and round the frame where it passes through the shell
TRIPOD_BACK = 15.8  # its tripod thread behind its front (Orbbec's URDF: 11.7 behind the lenses)
HEAD_FRAME_FRONT = 7.5  # the head frame's bridge (front face); the camera arm runs forward from it


def parts() -> list[Part]:
    sv = _acts["STS3250"]["shape"]  # case length x width, axial extent about the shaft
    s_len, s_wid = sv["box"]
    s_lo, s_hi = sv["axial"]  # case bottom and spline top, along the shaft from its datum
    s_off = sv["shaft_offset"]  # case centre from the shaft, along its length
    horn_t = 3.0  # the servo horn, on the spline
    neck_mount = [x * 1000 for x in _skel["motor_mounts"]["neck_yaw"]["xyz"]]
    neck = [x * 1000 for x in _skel["joints"]["neck_yaw"]["xyz"]]
    pitch = [x * 1000 for x in _skel["joints"]["neck_pitch"]["xyz"]]
    # the pitch servo along its shaft from the joint's origin: centres the plates round it
    dy = _skel["motor_mounts"]["neck_pitch"]["xyz"][1] * 1000 - pitch[1]
    out: list[Part] = []

    # --- neck link: the yaw servo hangs under the torso bridge, its horn just above the bridge;
    # a hub on the horn carries the base plate clear of the bridge, and two cheeks hold the
    # pitch servo, which stands case-down below its shaft, by its mounting ears
    horn_top = neck_mount[2] + s_hi + horn_t - neck[2]  # neck frame
    bridge_top = neck_mount[2] + s_hi + 8.0 - neck[2]  # cad/torso.py: an 8 mm bridge
    base_z = bridge_top + 2.0 + 2.0  # 4 mm base, 2 mm over the bridge
    case_bot = pitch[2] - s_off - s_len / 2  # the pitch servo's case, along -z below the shaft
    ymid = (s_hi + s_lo) / 2 + dy
    sy = s_hi - s_lo  # the case's extent along the shaft
    cw = s_wid + 6  # the cradle, 3 mm round the case
    # flat 7075 plates: a hub on the horn, a base plate, and two cheeks down the pitch servo's
    # sides that hold it by its mounting ears
    hub = prism(disc(20), "z", horn_top, base_z - 2.0)
    # the plate runs back past the cheeks for the neck yaw loop's harness clip
    base_sk = rect(-32, 20, -25, 25)
    cheek_fp = [
        rect(g * (s_wid / 2) - 1, g * (s_wid / 2 + 3.5), ymid - sy / 2 - 4, ymid + sy / 2 + 4)
        for g in (1, -1)
    ]
    nc = clip_spot(base_sk, (0.0, 0.0), [disc(20), *cheek_fp], min_r=18, d=12.0)  # neck yaw loop
    base = prism(cut(base_sk, disc(6.5, nc)), "z", base_z - 2.0, base_z + 0.5)
    cheeks = [
        prism(
            rect(g * (s_wid / 2), g * (s_wid / 2 + 2.5), ymid - sy / 2 - 3, ymid + sy / 2 + 3),
            "z",
            base_z + 0.5,
            case_bot + 25,
        )
        for g in (1, -1)
    ]
    nb_if = [contact("neck_yaw", (0, 0, horn_top), "z", 0, 8)]
    nb_if += [
        contact("neck_pitch", (g * s_wid / 2, ymid, case_bot + 12.5), "x", 0, 20) for g in (1, -1)
    ]
    out.append(made("neck_hub", "neck_link", "al7075", hub, ifaces=nb_if[:1]))
    out.append(made("neck_bracket", "neck_link", "al7075", base))
    for name, ch_ in zip(("l", "r"), cheeks, strict=True):
        out.append(made(f"neck_cheek_{name}", "neck_link", "al7075", ch_, ifaces=nb_if[1:]))

    # --- head frame: side plates on the pitch servo's horn (+y) and idler (-y), a bridge with an
    # arm forward to the camera's tripod thread, and a top bar joining them
    cx, cy, cz = CAMERA_AT
    cw, ch, cd, cmass = CAMERA
    back = HEAD_FRAME_FRONT
    y_horn = s_hi + dy + horn_t + 1.5
    y_idler = s_lo + dy - 2.5
    # flat 7075 plates: side plates (3 mm), the bridge and top bar (4 mm), the camera arm (6 mm,
    # for the tripod thread)
    hf = [
        made(
            f"head_frame_side_{n}",
            "head_link",
            "al7075",
            plate(rect(-10, back, -5, 105), "y", y, 3.0),
            # for cad/fea.py: held on the pitch servo's horn and its idler pin
            ifaces=[contact("neck_pitch", (0, y - g * 1.5, 0), "y", 0, r)],
        )
        for n, y, g, r in (("horn", y_horn, 1, 10.0), ("idler", y_idler, -1, 4.0))
    ]
    arm_top = cz - ch / 2 - FRAME_GAP  # under the camera, to just past its tripod thread
    # the bridge reaches down past the camera arm's underside, so the arm bolts to its face
    hf.append(
        made(
            "head_frame_bridge",
            "head_link",
            "al7075",
            plate(
                rect(y_idler + 1.5, y_horn - 1.5, arm_top - 6, min(cz + 11, 101.0)),
                "x",
                back - 2,
                4.0,
            ),
        )
    )
    arm_end = CAMERA_FRONT - TRIPOD_BACK + 8
    hf.append(
        made(
            "head_frame",
            "head_link",
            "al7075",
            plate(rect(back - 4, arm_end, -8, 8), "z", arm_top - 3, 6.0),
            # the camera's tripod screw (cad/fea.py loads the head's mass here and on the top bar)
            ifaces=[contact("head_camera", (CAMERA_FRONT - TRIPOD_BACK, 0, arm_top), "z", 0, 6)],
        )
    )
    hf.append(
        made(
            "head_frame_top",
            "head_link",
            "al7075",
            plate(rect(-10, back, y_idler + 1.5, y_horn - 1.5), "z", 103, 4.0),
            ifaces=[contact("head_shell", (-1.25, (y_idler + y_horn) / 2, 105), "z", 0, 8)],
        )
    )
    out.extend(hf)

    # --- shell: the helmet, less the same 1.8 mm smaller; the neck's hole through its floor
    hx, hy, hz = HELMET_AT
    front, floor = hx + HELMET[0] / 2, HELMET_BOTTOM
    big = 400.0
    outer = rbox(HELMET, HELMET_AT, HELMET_R)
    inner = rbox([v - 2 * WALL for v in HELMET], HELMET_AT, HELMET_R - WALL)
    neck_hole = rounded(NECK_HOLE, (0.0, 0.0), NECK_HOLE_R, "z", floor - 20, floor + 14)
    skin = (outer - inner) - neck_hole
    # the face: an opening through the front, with a return wall in to the dark panel, which is
    # the helmet's surface moved in FACE_REC
    hole = rounded(FACE, (0.0, FACE_Z), FACE_R, "x", front - 30, big)
    rim = rounded([v + 2 * WALL for v in FACE], (0.0, FACE_Z), FACE_R + WALL, "x", front - 30, big)
    set_back = [v - 2 * FACE_REC for v in HELMET]
    pan_o = rbox(set_back, HELMET_AT, HELMET_R - FACE_REC)
    pan_i = rbox([v - 2 * WALL for v in set_back], HELMET_AT, HELMET_R - FACE_REC - WALL)
    panel = (pan_o - pan_i) ^ hole
    skin = ((skin - hole) + (((rim - hole) ^ outer) - pan_i)) - inner
    # the camera's sleeve stands out of the panel to the camera's front; the camera slides in
    x0 = front - FACE_REC - WALL
    wall = FRAME_GAP + FRAME_RIM
    sleeve = stadium(cw + 2 * wall, ch + 2 * wall, CAMERA_FRONT - x0, (x0 + CAMERA_FRONT) / 2, cz)
    socket = stadium(cw + 2 * FRAME_GAP, ch + 2 * FRAME_GAP, 60.0, CAMERA_FRONT - 20.0, cz)
    slot = rounded(LIGHT, (0.0, LIGHT_Z), LIGHT[1] / 2 - 0.1, "x", x0 - 10, big)
    panel = ((panel + sleeve) - socket) - slot
    panel = panel - box((30.0, 17.0, 6.6), (CAMERA_FRONT - TRIPOD_BACK - 7.0, 0, arm_top - 3))
    # the light bar: a diffuser filling the slot, flush with the panel, with a flange behind
    # that follows the panel's back (the panel starts to curve back at this height)
    flange = rounded([v + 6.0 for v in LIGHT], (0.0, LIGHT_Z), 3.0, "x", x0 - 10, big)
    light = ((slot ^ pan_o) + (flange ^ pan_i)) - pan_i.translate([-1.2, 0, 0])
    # the light box: a tube back from the panel round the diffuser's flange, closed by a cap
    # that carries the LED strip 10 mm behind the diffuser, so the bar lights evenly and none
    # of it leaks into the helmet
    lb = [v + 6.0 + 2 * LIGHT_FIT for v in LIGHT]
    xb = x0 - LIGHT_DEPTH
    tube = rounded([v + 2 * LIGHT_WALL for v in lb], (0.0, LIGHT_Z), 4.5, "x", xb, x0 + 0.5)
    panel = panel + ((tube - rounded(lb, (0.0, LIGHT_Z), 3.3, "x", xb - 1.0, x0 + 1.0)) ^ pan_o)
    cap = rounded([v + 2 * LIGHT_WALL for v in lb], (0.0, LIGHT_Z), 4.5, "x", xb - 1.5, xb)
    cap = cap + rounded([v - 0.4 for v in lb], (0.0, LIGHT_Z), 3.1, "x", xb, xb + 1.5)
    cap = cap - box((6.0, 4.0, 3.0), (xb, lb[0] / 2 - 4.0, LIGHT_Z))  # the strip's lead
    # the side pods: a domed lens (a short cylinder capped by a large sphere) in a light ring
    pods = []
    dome_r = (POD_D / 2) ** 2 / (2 * POD_H) + POD_H / 2
    for sy in (1, -1):
        y = sy * HELMET[1] / 2
        keep = box((big, big, big), (0, y - sy * 5.0 + sy * big / 2, 0))
        lens = cyl(POD_D, 2 * POD_H + 10.0, "y", (POD_X, y, hz))
        ring = cyl(POD_D + 10.0, 2 * POD_H - 2.0, "y", (POD_X, y, hz)) ^ keep
        skin = (skin + (ring - inner)) - lens
        dome = mf.Manifold.sphere(dome_r, 128)
        dome = dome.translate([POD_X, y + sy * (POD_H + 2.0 - dome_r), hz])
        hollow = cyl(POD_D - 2 * WALL, 2 * POD_H + 10.0, "y", (POD_X, y, hz)) ^ dome.translate(
            [0, -sy * WALL, 0]
        )
        pods.append(((lens ^ dome ^ keep) - inner) - hollow)
    # the helmet stands on the head frame's top bar by two pillars down from its roof
    bar_top = 105.0
    for sy in (1, -1):
        at = (-1.25, sy * PILLAR_Y, (bar_top + hz + HELMET[2] / 2) / 2)
        pillar = cyl(PILLAR_D, hz + HELMET[2] / 2 - bar_top, "z", at) ^ outer
        skin = skin + (pillar - cyl(PILLAR_BORE, big, "z", at))
    ahead = box((big, big, big), (SPLIT_X + big / 2, 0, 0))
    # a tongue round the back piece's edge, inside the seam: the face piece slides over it
    grip = box((LIP_BACK, big, big), (SPLIT_X - LIP_BACK / 2, 0, 0))
    reach = box((LIP_AHEAD, big, big), (SPLIT_X + LIP_AHEAD / 2, 0, 0))
    lip_in = rbox([v - 2 * (WALL + LIP_T) for v in HELMET], HELMET_AT, HELMET_R - WALL - LIP_T)
    slide = rbox([v - 2 * (WALL + 0.2) for v in HELMET], HELMET_AT, HELMET_R - WALL - 0.2)
    lip = (((outer - lip_in) ^ grip) + ((slide - lip_in) ^ reach)) - neck_hole
    out.append(Part("head_shell_face", "head_link", "petg", skin ^ ahead, "print"))
    out.append(Part("head_shell_back", "head_link", "petg", (skin - ahead) + lip, "print"))
    out.append(
        Part("head_face_panel", "head_link", "petg", panel, "print", notes="glued into the face")
    )
    out.append(
        Part(
            "head_light_bar", "head_link", "petg", light, "print", notes="clear; glued in its slot"
        )
    )
    out.append(
        Part(
            "head_light_back",
            "head_link",
            "petg",
            cap,
            "print",
            notes="the LED strip sticks to its inside face; pushes into the light box",
        )
    )
    for side, pod in zip(("l", "r"), pods, strict=True):
        out.append(
            Part(
                f"head_ear_pod_{side}", "head_link", "petg", pod, "print", notes="glued in its ring"
            )
        )
    cam = stadium(cw, ch, cd, cx, cz)
    out.append(Part("head_camera", "head_link", "bought", cam, "bought", mass_g=cmass))
    return out


def rbox(size, centre, r: float) -> mf.Manifold:
    """A box with every edge rounded r (the hull of eight spheres)."""
    half = [v / 2 - r for v in size]
    return mf.Manifold.batch_hull(
        [
            mf.Manifold.sphere(r, 64).translate(
                [centre[0] + a * half[0], centre[1] + b * half[1], centre[2] + c * half[2]]
            )
            for a in (-1, 1)
            for b in (-1, 1)
            for c in (-1, 1)
        ]
    )


def rounded(size, at, r: float, axis: str, lo: float, hi: float) -> mf.Manifold:
    """A prism from lo to hi along x or z: a rectangle with its corners rounded r, `size` and
    centre `at` given in (y, z) for x and (x, y) for z."""
    sec = mf.CrossSection.square([size[0] - 2 * r, size[1] - 2 * r], center=True).offset(
        r, mf.JoinType.Round, circular_segments=96
    )
    m = mf.Manifold.extrude(sec, hi - lo)
    if axis == "z":
        return m.translate([at[0], at[1], lo])
    # (u, v, t) -> (x, y, z) = (t, u, v)
    return m.transform(np.array([[0, 0, 1, lo], [1, 0, 0, at[0]], [0, 1, 0, at[1]]], float))


def stadium(length: float, height: float, depth: float, x_mid: float, z: float):
    """A stadium (a slot with fully rounded ends) facing +x: length along y, centred on y = 0."""
    r = height / 2
    return hull(*[cyl(height, depth, "x", (x_mid, s * (length / 2 - r), z)) for s in (1, -1)])
