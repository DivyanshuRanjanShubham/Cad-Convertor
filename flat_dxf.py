"""
MechHub flat cutting profile — /internal/flat-dxf (docs/vendor-materials-and-dxf-plan.md).

A sheet part from a STEP file as a DXF a laser can cut: the outline and cut-outs of
one skin, as real lines, arcs and circles in millimetres, on layer CUT. A bent part
is unfolded first, with a line down the middle of each bend on layer BEND_UP or
BEND_DOWN (up is towards whoever looks at the drawing).

How far a bend unrolls depends on the K-factor: the share of the thickness, from the
inside of the bend, where the metal neither stretches nor shrinks. The shop sets it.

A wrong profile wastes metal, so nothing is returned unless it proves itself. At
K = 0.5 a blank has exactly the solid's volume: that unfolding is read back and its
area and cut length, times the thickness, must give the solid's own volume and edge
area. The blank at the shop's K must then match the skin's area, and no wall may lie
over another.

(main._generate_flat_pattern_svg is a top-down shadow of the part, not a blank. It
must never be used for cutting.)
"""

import io
import math
import os
import tempfile
import time
from collections import defaultdict
from typing import Any, Callable, Dict, List, Tuple

import cadquery as cq
import ezdxf
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GCPnts import GCPnts_QuasiUniformDeflection

import measure

VERSION = "flat-dxf-2"
CUT_LAYER = "CUT"
UP_LAYER, DOWN_LAYER = "BEND_UP", "BEND_DOWN"
# A usual middle value for air bending; the shop can change it
DEFAULT_K = 0.44
# Splines and ellipses become short straight lines, never further than this from the curve
CHORD_MM = 0.01
# Corners closer than this are the same corner
SAME_MM = 1e-3
AREA_TOLERANCE = 0.001
LENGTH_TOLERANCE = 0.005
# The read-back rounds to 0.1, which matters on very small parts
ROUNDING = 0.1

NOT_SHEET = "This part isn't flat sheet, so it has no cutting DXF. Use the STEP file."
SEVERAL_BODIES = "This file holds more than one body, so it has no single cutting DXF. Use the STEP file."
UNRELIABLE = "We couldn't make a reliable flat outline for this part. Make it from the STEP file."
NOT_UNFOLDED = "We couldn't unfold this part reliably. Unfold it from the STEP file."
OVERLAPS = (
    "Laid flat, some walls of this part lie over each other, so it can't be cut in one piece. "
    "Check it in the STEP file."
)

Point = Tuple[float, float]


def _skins(solid: cq.Solid) -> Tuple[int, int, float]:
    """The largest flat face, the face on the other side of the sheet, and the thickness.
    Faces are given by their place in solid.Faces()."""
    planes = [(i, f) for i, f in enumerate(solid.Faces()) if f.geomType() == "PLANE"]
    if not planes:
        raise ValueError(NOT_SHEET)
    skin, face = max(planes, key=lambda p: p[1].Area())
    normal, origin = face.normalAt(), face.Center()
    opposite = [
        ((origin - f.Center()).dot(normal), i)
        for i, f in planes
        # As large as the skin, give or take holes and steps: a rim or a lip isn't its other side
        if f.normalAt().dot(normal) < -0.9999 and f.Area() > face.Area() / 2
    ]
    opposite = [(gap, i) for gap, i in opposite if gap > 1e-3]
    if not opposite:
        raise ValueError(NOT_SHEET)
    thickness, back = min(opposite)
    return skin, back, thickness


def _curve_points(edge: cq.Edge) -> List[cq.Vector]:
    sampler = GCPnts_QuasiUniformDeflection(BRepAdaptor_Curve(edge.wrapped), CHORD_MM)
    if not sampler.IsDone() or sampler.NbPoints() < 2:
        raise ValueError(UNRELIABLE)
    return [cq.Vector(sampler.Value(i)) for i in range(1, sampler.NbPoints() + 1)]


def _angle(center: Point, p: Point) -> float:
    return math.degrees(math.atan2(p[1] - center[1], p[0] - center[0]))


def _normal(face: cq.Face, p: cq.Vector) -> cq.Vector:
    """CadQuery's normal on a cylinder is as long as its radius"""
    return face.normalAt(p).normalized()


class _Plane:
    """A flat wall laid on the drawing: a point, a direction along it and its normal in
    3D, and where that point and direction are on the drawing"""

    def __init__(self, origin, along, normal, at: Point, along2: Point):
        self.origin, self.along, self.across = origin, along, normal.cross(along)
        self.at, self.along2 = at, along2

    def flat(self, p: cq.Vector) -> Point:
        d = p - self.origin
        return self._place(d.dot(self.along), d.dot(self.across))

    def _place(self, a: float, b: float) -> Point:
        # Normals always face the reader, so "across" is a quarter turn from "along"
        (x, y), (dx, dy) = self.at, self.along2
        return x + a * dx - b * dy, y + a * dy + b * dx


class _Bend(_Plane):
    """A bend rolled out from the straight edge where it starts"""

    def __init__(self, face, middle, origin, along, normal, at, along2, thickness, k):
        super().__init__(origin, along, normal, at, along2)
        cylinder = face._geomAdaptor().Cylinder()
        location = cylinder.Axis().Location()
        center = cq.Vector(location.X(), location.Y(), location.Z())
        self.center = center + along.multiply((middle - center).dot(along))
        self.start = middle - self.center
        # The side of the sheet we look at is outside the bend: the wall goes away from us
        self.down = normal.dot(self.start) > 0
        inside = cylinder.Radius() - (thickness if self.down else 0)
        if inside < -1e-3:
            raise ValueError(NOT_UNFOLDED)
        self.turn = self.start.cross(self.across).normalized()
        self.radius, self.neutral = cylinder.Radius(), inside + k * thickness
        self.side = 1 if self._turned(face.Center()) > 0 else -1

    def _turned(self, p: cq.Vector) -> float:
        d = p - self.center
        d = d - self.along.multiply(d.dot(self.along))
        return math.atan2(self.start.cross(d).dot(self.turn), self.start.dot(d))

    def roll(self, p: cq.Vector) -> Tuple[float, float]:
        """How far along the bend a point is, and how far round it"""
        angle = self.side * self._turned(p)
        if angle < -1e-3:
            angle += 2 * math.pi
        return (p - self.origin).dot(self.along), self.side * angle * self.neutral

    def flat(self, p: cq.Vector) -> Point:
        return self._place(*self.roll(p))


class _Blank:
    """One skin of the part laid flat, walking from its largest face through every bend"""

    def __init__(self, solid: cq.Solid, base: int, thickness: float, k: float):
        self.faces = faces = solid.Faces()
        kinds = [f.geomType() for f in faces]
        owners = defaultdict(list)
        for i, f in enumerate(faces):
            for e in f.Edges():
                owners[e.hashCode()].append((i, e))
        self.walls: Dict[int, _Plane] = {base: self._base(faces[base])}
        self.cuts: List[Tuple[int, cq.Edge]] = []
        queue = [base]
        for i in queue:
            for e in faces[i].Edges():
                j = next((j for j, x in owners[e.hashCode()] if j != i and x.isSame(e)), None)
                if j is None or {kinds[i], kinds[j]} != {"PLANE", "CYLINDER"} or e.geomType() != "LINE":
                    self.cuts.append((i, e))
                    continue
                p, q = e.startPoint(), e.endPoint()
                middle = (p + q).multiply(0.5)
                normal = _normal(faces[j], middle)
                if _normal(faces[i], middle).dot(normal) < 0.999:
                    self.cuts.append((i, e))
                    continue
                at, to = self.walls[i].flat(p), self.walls[i].flat(q)
                if j in self.walls:
                    # Reached another way round: a closed tube can't be laid flat without a cut
                    if max(math.dist(at, self.walls[j].flat(p)), math.dist(to, self.walls[j].flat(q))) > 0.01:
                        raise ValueError(NOT_UNFOLDED)
                    continue
                length = math.dist(at, to)
                frame = (p, (q - p).normalized(), normal, at, ((to[0] - at[0]) / length, (to[1] - at[1]) / length))
                self.walls[j] = (
                    _Plane(*frame) if kinds[j] == "PLANE" else _Bend(faces[j], middle, *frame, thickness, k)
                )
                queue.append(j)

    @staticmethod
    def _base(face: cq.Face) -> _Plane:
        """The largest face, with its longest straight edge along X"""
        normal = face.normalAt()
        lines = [e for e in face.Edges() if e.geomType() == "LINE"]
        if lines:
            longest = max(lines, key=lambda e: e.Length())
            along = (longest.endPoint() - longest.startPoint()).normalized()
        else:
            guide = cq.Vector(1, 0, 0) if abs(normal.x) < 0.9 else cq.Vector(0, 1, 0)
            along = guide.cross(normal).normalized()
        return _Plane(face.Center(), along, normal, (0.0, 0.0), (1.0, 0.0))

    @property
    def bends(self) -> List[Tuple[int, _Bend]]:
        return [(i, w) for i, w in self.walls.items() if isinstance(w, _Bend)]

    def area(self) -> float:
        """From the skin's own faces, to check the drawing against"""
        return sum(
            self.faces[i].Area() * (w.neutral / w.radius if isinstance(w, _Bend) else 1)
            for i, w in self.walls.items()
        )

    def loops(self) -> int:
        """Closed contours the cut edges form"""
        group: Dict[int, int] = {}

        def root(v):
            while group.setdefault(v, v) != v:
                v = group[v]
            return v

        for _, e in self.cuts:
            ends = [root(v.hashCode()) for v in e.Vertices()]
            group[ends[0]] = ends[-1]
        return len({root(v) for v in list(group)})

    def outline(self, i: int, e: cq.Edge, exact: bool = True) -> List[Point]:
        """An edge on the drawing; `exact` curves are for cutting, rough ones for checks"""
        kind = e.geomType()
        straight = kind == "LINE"
        if kind == "CIRCLE" and isinstance(self.walls[i], _Bend):
            # The end of a bend runs round it at one place along it: a straight line once flat
            along = [self.walls[i].roll(e.positionAt(t))[0] for t in (0, 0.25, 0.5, 1)]
            straight = max(along) - min(along) < SAME_MM
        if straight:
            points = [e.startPoint(), e.endPoint()]
        else:
            points = _curve_points(e) if exact else [e.positionAt(n / 24) for n in range(25)]
        return [self.walls[i].flat(p) for p in points]

    def overlaps(self) -> bool:
        """Whether walls lie over each other. The area can't tell: it counts both."""
        if len(self.walls) == 1:
            return False
        starts, ends, tests, owner = [], [], [], []
        for n, i in enumerate(self.walls):
            face = self.faces[i]
            rims = {e.hashCode() for e in face.outerWire().Edges()}
            for e in face.Edges():
                points = self.outline(i, e, exact=False)
                if e.hashCode() in rims:
                    # Just either side of this edge
                    m = len(points) // 2
                    (ax, ay), (bx, by) = points[m - 1], points[m]
                    size = math.hypot(bx - ax, by - ay)
                    if size > 0:
                        ox, oy = -(by - ay) / size * 0.005, (bx - ax) / size * 0.005
                        cx, cy = (ax + bx) / 2, (ay + by) / 2
                        tests += [(cx + ox, cy + oy), (cx - ox, cy - oy)]
                starts += points[:-1]
                ends += points[1:]
                owner += [n] * (len(points) - 1)
        a, b, own = np.array(starts), np.array(ends), np.array(owner)

        # A place on the blank belongs to one wall at most (odd crossings of its outline: inside)
        first = np.searchsorted(own, np.arange(len(self.walls)))
        dy = b[:, 1] - a[:, 1]
        slope = (b[:, 0] - a[:, 0]) / np.where(dy == 0, 1, dy)
        for x, y in tests:
            hit = ((a[:, 1] > y) != (b[:, 1] > y)) & (x < a[:, 0] + (y - a[:, 1]) * slope)
            if (np.add.reduceat(hit.astype(int), first) % 2).sum() > 1:
                return True

        # Outlines of two walls that cross
        low, high = np.minimum(a, b), np.maximum(a, b)
        order = np.argsort(low[:, 0])
        a, b, own, low, high = a[order], b[order], own[order], low[order], high[order]
        until = np.searchsorted(low[:, 0], high[:, 0])

        def off(p, q, r):
            """Signed distance of r from the line p–q"""
            d = q - p
            size = np.maximum(np.hypot(d[..., 0], d[..., 1]), 1e-12)
            return (d[..., 0] * (r[..., 1] - p[..., 1]) - d[..., 1] * (r[..., 0] - p[..., 0])) / size

        def splits(u, v):
            return (np.minimum(u, v) < -SAME_MM) & (np.maximum(u, v) > SAME_MM)

        for n in range(len(a)):
            s = slice(n + 1, until[n])
            near = (own[s] != own[n]) & (low[s, 1] <= high[n, 1]) & (high[s, 1] >= low[n, 1])
            if near.any():
                p, q = a[s][near], b[s][near]
                if (splits(off(a[n], b[n], p), off(a[n], b[n], q)) & splits(off(p, q, a[n]), off(p, q, b[n]))).any():
                    return True
        return False

    def draw(self) -> str:
        doc = ezdxf.new("R2000")
        doc.header["$INSUNITS"] = 4  # millimetres
        doc.header["$MEASUREMENT"] = 1
        doc.layers.new(CUT_LAYER, dxfattribs={"color": 7})
        if self.bends:
            doc.layers.new(UP_LAYER, dxfattribs={"color": 5})
            doc.layers.new(DOWN_LAYER, dxfattribs={"color": 1})
        msp = doc.modelspace()
        attribs = {"layer": CUT_LAYER}

        drawn = [(i, e, self.outline(i, e)) for i, e in self.cuts]
        # The drawing starts at (0, 0), whatever the part's place in its model
        left = min(p[0] for _, _, points in drawn for p in points)
        bottom = min(p[1] for _, _, points in drawn for p in points)
        corners: Dict[Tuple[int, int], Point] = {}

        def place(p: Point) -> Point:
            return p[0] - left, p[1] - bottom

        def corner(p: Point) -> Point:
            """The same corner reached through two walls gets one position"""
            p = place(p)
            cx, cy = round(p[0] / SAME_MM), round(p[1] / SAME_MM)
            for near in ((cx + dx, cy + dy) for dx in (0, -1, 1) for dy in (0, -1, 1)):
                if near in corners:
                    return corners[near]
            corners[cx, cy] = p
            return p

        for i, e, points in drawn:
            if len(points) == 2:
                msp.add_line(corner(points[0]), corner(points[1]), dxfattribs=attribs)
            elif e.geomType() == "CIRCLE" and not isinstance(self.walls[i], _Bend):
                flat = self.walls[i].flat
                center, radius = place(flat(e.arcCenter())), e.radius()
                if e.IsClosed():
                    msp.add_circle(center, radius, dxfattribs=attribs)
                    continue
                start, middle, end = (_angle(center, place(flat(e.positionAt(t)))) for t in (0, 0.5, 1))
                # DXF arcs run anticlockwise
                if (middle - start) % 360 > (end - start) % 360:
                    start, end = end, start
                msp.add_arc(center, radius, start, end, dxfattribs=attribs)
            else:
                closed = e.IsClosed()
                curve = [corner(points[0]), *(place(p) for p in points[1:-1])]
                if not closed:
                    curve.append(corner(points[-1]))
                msp.add_lwpolyline(curve, close=closed, dxfattribs=attribs)

        for i, bend in self.bends:
            rolled = [bend.roll(p) for e in self.faces[i].Edges() for p in (e.startPoint(), e.endPoint())]
            along, round_ = [r[0] for r in rolled], [r[1] for r in rolled]
            middle = (min(round_) + max(round_)) / 2
            msp.add_line(
                place(bend._place(min(along), middle)),
                place(bend._place(max(along), middle)),
                dxfattribs={"layer": DOWN_LAYER if bend.down else UP_LAYER},
            )

        out = io.StringIO()
        doc.write(out)
        return out.getvalue()


def flat_dxf_from_workplane(
    workplane: cq.Workplane,
    read_profile: Callable[[bytes], Dict[str, Any]],
    k_factor: float = DEFAULT_K,
) -> Dict[str, Any]:
    """`read_profile` is main's DXF reader, the one uploaded DXFs are priced with."""
    t0 = time.perf_counter()
    solids = workplane.solids().vals()
    if not solids:
        raise ValueError(NOT_SHEET)
    if len(solids) > 1:
        raise ValueError(SEVERAL_BODIES)
    solid = solids[0]
    volume, surface_area = measure.volume_and_area(solid)
    base, back, t = _skins(solid)
    # Thicker than it is wide: a block or a bar, not sheet
    if t >= solid.Faces()[base].outerWire().BoundingBox().DiagonalLength / 2:
        raise ValueError(NOT_SHEET)

    true = _Blank(solid, base, t, 0.5)
    bent = bool(true.bends)
    if sum(1 if b.down else -1 for _, b in true.bends) > 0:
        # Seen from inside the part, so most walls come up
        base = back
        true = _Blank(solid, base, t, 0.5)
    refused = NOT_UNFOLDED if bent else UNRELIABLE

    def read_back(blank: _Blank, area: float) -> Tuple[str, Dict[str, Any]]:
        dxf = blank.draw()
        try:
            read = read_profile(dxf.encode("utf-8"))
        except ValueError as exc:
            raise ValueError(refused) from exc
        if (
            abs(read["flatAreaMm2"] - area) > max(AREA_TOLERANCE * area, ROUNDING)
            or read["pierces"] != blank.loops()
        ):
            raise ValueError(refused)
        return dxf, read

    # Anything but sheet of one thickness fails here: a countersink, a chamfer, a pocket
    area = volume / t
    cut_length = (surface_area - 2 * area) / t
    if volume <= 0 or abs(true.area() - area) > AREA_TOLERANCE * area:
        raise ValueError(refused)
    blank = _Blank(solid, base, t, k_factor) if bent else true
    if blank.overlaps():
        raise ValueError(OVERLAPS)
    dxf, read = read_back(true, area)
    if abs(read["cutLengthMm"] - cut_length) > max(LENGTH_TOLERANCE * cut_length, ROUNDING):
        raise ValueError(refused)
    if bent:
        dxf, read = read_back(blank, blank.area())

    return {
        "version": VERSION,
        "dxf": dxf,
        "thicknessMm": round(t, 3),
        "sizeMm": {"x": read["boundingBox"]["x"], "y": read["boundingBox"]["y"]},
        "flatAreaMm2": read["flatAreaMm2"],
        "cutLengthMm": read["cutLengthMm"],
        "pierces": read["pierces"],
        "kFactor": k_factor if bent else None,
        "analysisMs": int((time.perf_counter() - t0) * 1000),
    }


def flat_dxf(
    step_bytes: bytes,
    read_profile: Callable[[bytes], Dict[str, Any]],
    k_factor: float = DEFAULT_K,
) -> Dict[str, Any]:
    """STEP bytes → /internal/flat-dxf response body. ValueError says why there is no DXF."""
    with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as f:
        f.write(step_bytes)
        step_path = f.name
    try:
        shape = cq.importers.importStep(step_path)
        if shape is None or shape.val() is None:
            raise ValueError("STEP file could not be parsed. Ensure it is a valid AP214/AP242 file.")
        return flat_dxf_from_workplane(shape, read_profile, k_factor)
    finally:
        try:
            os.unlink(step_path)
        except OSError:
            pass
