"""Export each variant as one STEP assembly, for viewing and reuse in other CAD tools.

Builds the robot exactly as its URDF shows it (description/urdf/, with covers), at the zero pose
and standing on z = 0 (mm):
every visual placed in its link's world frame, named after its part and coloured as the URDF
colours it, grouped by link. Machined parts go in as their exact build123d solids (cad/b3d.py);
parts only modelled as meshes (printed parts, covers, bought-part stand-ins, the hands) go in as
faceted solids, and the URDF's box and cylinder visuals as exact boxes and cylinders.

Writes (git-ignored; CI attaches them to each GitHub release, see .github/workflows/release.yml):
  outputs/step/marvin_bot_max.step.zip
  outputs/step/marvin_bot_lite.step.zip
each holding the one STEP file (zipped: STEP is text and shrinks several times).

The code CAD stays the source: these files are an export for viewing, not for editing back.
The hands come from the AmazingHand (CC-BY-4.0, Pollen Robotics; see ACKNOWLEDGMENTS.md).

Faceted parts are decimated to MAX_FACES triangles each (screws and springs look coarser than in
the renders); the exact solids are untouched.

Usage (needs the cad and step extras, and the meshes from python -m cad.build):
  python -m cad.build > /dev/null
  python tools/export_step.py              # both variants
  python tools/export_step.py --variant lite
"""

from __future__ import annotations

import argparse
import sys
import time
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import build123d as bd
import numpy as np
import trimesh
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeSolid,
    BRepBuilderAPI_Sewing,
)
from OCP.gp import gp_Pnt, gp_Trsf
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from cad import lite_base, lite_column  # noqa: E402
from cad.export import all_parts  # noqa: E402

URDF = ROOT / "description" / "urdf"
OUT = ROOT / "outputs" / "step"
VARIANTS = {"max": "marvin_bot_covers.urdf", "lite": "marvin_bot_lite_covers.urdf"}
MAX_FACES = 1000  # triangles per faceted part: each is a STEP face, so this sets the file's size


def rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def origin(el) -> np.ndarray:
    """4x4 transform of an <origin> (translation in mm), identity if absent."""
    t = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        t[:3, :3] = rpy_matrix(*map(float, o.get("rpy", "0 0 0").split()))
        t[:3, 3] = np.array(list(map(float, o.get("xyz", "0 0 0").split()))) * 1000
    return t


def link_poses(robot) -> dict[str, np.ndarray]:
    """World transform of each link at the zero pose."""
    joints = {j.find("child").get("link"): j for j in robot.iter("joint")}
    poses: dict[str, np.ndarray] = {}

    def pose(link: str) -> np.ndarray:
        if link not in poses:
            j = joints.get(link)
            poses[link] = np.eye(4) if j is None else pose(j.find("parent").get("link")) @ origin(j)
        return poses[link]

    for link in robot.iter("link"):
        pose(link.get("name"))
    return poses


def location(t: np.ndarray) -> bd.Location:
    trsf = gp_Trsf()
    trsf.SetValues(*t[0], *t[1], *t[2])
    return bd.Location(trsf)


def faceted(path: Path) -> bd.Shape:
    """A closed STL (metres) as a faceted solid in mm, decimated to MAX_FACES triangles and sewn
    into one shell."""
    mesh = trimesh.load_mesh(path)
    if len(mesh.faces) > MAX_FACES:
        mesh = mesh.simplify_quadric_decimation(face_count=MAX_FACES)
    v = np.asarray(mesh.vertices) * 1000
    sew = BRepBuilderAPI_Sewing(1e-4)
    for a, b, c in mesh.faces[mesh.area_faces > 1e-12]:  # degenerate triangles make no face
        poly = BRepBuilderAPI_MakePolygon(gp_Pnt(*v[a]), gp_Pnt(*v[b]), gp_Pnt(*v[c]), True).Wire()
        sew.Add(BRepBuilderAPI_MakeFace(poly, True).Face())
    sew.Perform()
    sewn = sew.SewedShape()
    ex = TopExp_Explorer(sewn, TopAbs_SHELL)
    if ex.More():
        solid = BRepBuilderAPI_MakeSolid(TopoDS.Shell(ex.Current()))
        if solid.IsDone():
            return bd.Solid(solid.Solid())
    return bd.Shape.cast(sewn)


def primitive(geom) -> bd.Shape | None:
    box = geom.find("box")
    if box is not None:
        x, y, z = (float(s) * 1000 for s in box.get("size").split())
        return bd.Box(x, y, z)
    cyl = geom.find("cylinder")
    if cyl is not None:
        return bd.Cylinder(float(cyl.get("radius")) * 1000, float(cyl.get("length")) * 1000)
    return None


def build(variant: str, breps: dict[str, bd.Shape]) -> tuple[bd.Compound, dict[str, int]]:
    robot = ET.parse(URDF / VARIANTS[variant]).getroot()
    poses = link_poses(robot)
    cache: dict[str, bd.Shape] = {}
    count = {"exact": 0, "faceted": 0, "primitive": 0}
    links = []
    for link in robot.iter("link"):
        name = link.get("name")
        children = []
        for i, vis in enumerate(link.findall("visual")):
            geom = vis.find("geometry")
            mesh = geom.find("mesh")
            if mesh is not None:
                part = Path(mesh.get("filename")).stem
                if part in breps:
                    shape, kind = breps[part], "exact"
                else:
                    path = (URDF / mesh.get("filename")).resolve()
                    if part not in cache:
                        cache[part] = faceted(path)
                    shape, kind = cache[part], "faceted"
            else:
                shape, kind = primitive(geom), "primitive"
                part = f"{name}_{geom[0].tag}_{i}"
                if shape is None:
                    continue
            count[kind] += 1
            placed = shape.moved(location(poses[name] @ origin(vis)))
            placed.label = part
            rgba = vis.find("material/color")
            if rgba is not None:
                placed.color = bd.Color(*map(float, rgba.get("rgba").split()))
            children.append(placed)
        if children:
            links.append(bd.Compound(label=name, children=children))
    robot_shape = bd.Compound(label=f"marvin_bot_{variant}", children=links)
    lift = -robot_shape.bounding_box().min.Z  # stand it on z = 0
    for c in links:
        c.move(bd.Location((0, 0, lift)))
    return bd.Compound(label=f"marvin_bot_{variant}", children=links), count


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--variant", choices=sorted(VARIANTS), action="append")
    args = ap.parse_args()
    meshes = ROOT / "description" / "meshes"
    if not meshes.is_dir():
        print("no meshes: run python -m cad.build first")
        return 1
    parts = all_parts() + lite_base.link_parts() + lite_column.parts()
    breps = {p.name: p.brep for p in parts if p.brep is not None}
    OUT.mkdir(parents=True, exist_ok=True)
    for variant in args.variant or sorted(VARIANTS, reverse=True):
        t0 = time.time()
        assembly, count = build(variant, breps)
        step = OUT / f"marvin_bot_{variant}.step"
        bd.export_step(assembly, step, timestamp="2000-01-01T00:00:00")
        path = step.with_suffix(".step.zip")
        with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
            z.write(step, step.name)
        mb = step.stat().st_size / 1e6
        step.unlink()
        print(
            f"{path.relative_to(ROOT)}: {count['exact']} exact, {count['faceted']} faceted, "
            f"{count['primitive']} primitive; {mb:.0f} MB, zipped {path.stat().st_size / 1e6:.0f} "
            f"MB, {time.time() - t0:.0f} s"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
