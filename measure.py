"""Volume and surface area of a B-rep shape, checked against its mesh.

CadQuery's Volume() and Area() integrate each face with a fixed number of points.
Walls that follow a long, many-piece spline get far too few: an oil cooler spacer
came out at 112 cm³ instead of 266 cm³, so its roughing time was priced on metal
that isn't there. OCCT's own cures are not safe either: its tolerance argument was
60% out on a wavy outline, and cutting faces at their knots doubled the volume of a
part that was right. A mesh is a little coarse but never far out, so it decides.
"""

from typing import Optional, Sequence, Tuple

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomAbs import GeomAbs_BSplineCurve
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

# A mesh this fine is within about 0.3% of the solid; a bigger gap than
# MAX_GAP means the integration went wrong, not the mesh
MESH_TOLERANCE = 0.0005  # share of the part's diagonal
MESH_ANGLE = 0.5  # rad
MAX_GAP = 0.02


def _each(shape, kind):
    it = TopExp_Explorer(shape, kind)
    while it.More():
        yield it.Current()
        it.Next()


def _has_long_spline(shape) -> bool:
    """Whether an edge is a spline of several pieces, the only outlines measured wrongly"""
    for edge in _each(shape, TopAbs_EDGE):
        edge = TopoDS.Edge_s(edge)
        if BRep_Tool.Degenerated_s(edge):
            continue
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() == GeomAbs_BSplineCurve and curve.NbKnots() > 2:
            return True
    return False


def _from_mesh(shape) -> Optional[Tuple[float, float]]:
    """Volume and area of the shape's mesh, or None when a face could not be meshed"""
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box)
    if box.IsVoid():
        return None
    # A copy: callers count the triangles the shape itself already carries
    copy = BRepBuilderAPI_Copy(shape, True, False).Shape()
    size = box.CornerMin().Distance(box.CornerMax())
    BRepMesh_IncrementalMesh(copy, size * MESH_TOLERANCE, False, MESH_ANGLE, True)
    for face in _each(copy, TopAbs_FACE):
        if BRep_Tool.Triangulation_s(TopoDS.Face_s(face), TopLoc_Location()) is None:
            return None
    solid, surface = GProp_GProps(), GProp_GProps()
    BRepGProp.VolumeProperties_s(copy, solid, False, False, True)
    BRepGProp.SurfaceProperties_s(copy, surface, False, True)
    return solid.Mass(), surface.Mass()


def volume_and_area(shape) -> Tuple[float, float]:
    """mm³ and mm² of a CadQuery shape"""
    volume, area = shape.Volume(), shape.Area()
    if not _has_long_spline(shape.wrapped):
        return volume, area
    mesh = _from_mesh(shape.wrapped)
    if mesh is None:
        return volume, area
    out = any(abs(a - b) > MAX_GAP * abs(b) for a, b in zip((volume, area), mesh))
    return mesh if out else (volume, area)


def volume(shape) -> float:
    return volume_and_area(shape)[0]


def biggest(solids: Sequence):
    """The solid with the most volume; a single one needs no measuring"""
    return solids[0] if len(solids) == 1 else max(solids, key=volume)
