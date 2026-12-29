"""The flat cutting DXF for /internal/flat-dxf. Needs CadQuery plus main.py's web
dependencies — run inside the service image (see test_dxf_sheet.py):

    python -m unittest discover -s tests -v
"""

import io
import math
import os
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import cadquery as cq
    import flat_dxf
    import main
except Exception:  # pragma: no cover - local dev without OCCT / web deps
    cq = None


def _make(part, k=0.44):
    return flat_dxf.flat_dxf_from_workplane(part, main.analyze_dxf_sheet, k)


def _plate(t=2.0):
    """120 x 80, rounded corners, four holes and a slot"""
    return (
        cq.Workplane("XY").rect(120, 80).extrude(t).edges("|Z").fillet(6)
        .faces(">Z").workplane().rect(90, 50, forConstruction=True).vertices().hole(6)
        .faces(">Z").workplane().slot2D(40, 10).cutThruAll()
    )


def _bracket():
    s = math.sin(math.pi / 4)
    return (
        cq.Workplane("XZ").moveTo(60, 0).lineTo(60, 2).lineTo(5, 2)
        .threePointArc((5 - 3 * s, 5 - 3 * s), (2, 5)).lineTo(2, 40).lineTo(0, 40).lineTo(0, 5)
        .threePointArc((5 * (1 - s), 5 * (1 - s)), (5, 0)).close().extrude(50)
    )


def _wall(x, y, z, dx, dy, dz):
    return cq.Workplane("XY").box(dx, dy, dz, centered=False).translate((x, y, z))


def _flanged(length, height, t=2.0, r=3.0, width=50):
    """Base from x = 0 to `length`, a wall going up at its end; both measured outside"""
    o, s = r + t, math.sin(math.pi / 4)
    return (
        cq.Workplane("XZ").moveTo(0, 0).lineTo(length - o, 0)
        .threePointArc((length - o + o * s, o - o * s), (length, o)).lineTo(length, height)
        .lineTo(length - t, height).lineTo(length - t, o)
        .threePointArc((length - o + r * s, o - r * s), (length - o, t)).lineTo(0, t).close()
        .extrude(-width)
    )


def _tray(x=120, y=80, height=30, t=1.5, r=1.5):
    """An open box with a wall on each side and square cut-outs at its corners"""
    o = r + t
    ends = _flanged(x / 2.0, height, t, r, y - 2 * o).translate((0, o, 0))
    ends = ends.union(ends.mirror("YZ"))
    sides = (
        _flanged(y / 2.0, height, t, r, x - 2 * o).translate((0, -(x - 2 * o) / 2.0, 0))
        .rotate((0, 0, 0), (0, 0, 1), 90).translate((0, y / 2.0, 0))
    )
    sides = sides.union(sides.mirror("XZ", (0, y / 2.0, 0)))
    return ends.union(sides).clean()


def _bend_lines(r):
    doc = main.ezdxf.read(io.StringIO(r["dxf"]))
    return sorted(e.dxf.layer for e in doc.modelspace() if e.dxf.layer != "CUT")


def _allowance(t, r, k, angle=90):
    return math.radians(angle) * (r + k * t)


def _step(part):
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "customer secret name.step")
        cq.exporters.export(part, path)
        with open(path, "rb") as f:
            return f.read()


@unittest.skipIf(cq is None, "CadQuery / OCP or main.py dependencies not installed")
class FlatDxfTest(unittest.TestCase):
    def assertRefused(self, part, message):
        with self.assertRaises(ValueError) as caught:
            _make(part)
        self.assertEqual(str(caught.exception), message)

    def test_plate_becomes_lines_arcs_and_circles_at_the_origin(self):
        r = _make(_plate())
        doc = main.ezdxf.read(io.StringIO(r["dxf"]))
        kinds = sorted(e.dxftype() for e in doc.modelspace())
        self.assertEqual(kinds.count("CIRCLE"), 4)
        self.assertEqual(kinds.count("LINE"), 6)
        self.assertEqual(kinds.count("ARC"), 6)
        self.assertEqual({e.dxf.layer for e in doc.modelspace()}, {"CUT"})
        self.assertEqual(doc.header["$INSUNITS"], 4)
        xs = [c for e in doc.modelspace() if e.dxftype() == "LINE" for c in (e.dxf.start.x, e.dxf.end.x)]
        self.assertAlmostEqual(min(xs), 0, places=6)
        self.assertAlmostEqual(max(xs), 120, places=6)
        area = 120 * 80 - (4 - math.pi) * 36 - 4 * math.pi * 9 - (30 * 10 + math.pi * 25)
        self.assertAlmostEqual(r["flatAreaMm2"], area, delta=0.2)
        self.assertEqual(r["pierces"], 6)
        self.assertEqual(r["sizeMm"], {"x": 120.0, "y": 80.0})
        self.assertEqual(r["thicknessMm"], 2.0)

    def test_the_parts_place_and_tilt_in_the_model_do_not_matter(self):
        moved = (
            _plate().rotate((0, 0, 0), (1, 0, 0), 30).rotate((0, 0, 0), (0, 1, 0), 40)
            .translate((500, -20, 7))
        )
        a, b = _make(_plate()), _make(moved)
        for key in ("flatAreaMm2", "cutLengthMm", "pierces", "thicknessMm"):
            self.assertAlmostEqual(a[key], b[key], delta=0.1)
        self.assertAlmostEqual(b["sizeMm"]["x"], 120, places=2)

    def test_thickness_that_is_not_a_round_number(self):
        for t in (0.5, 1.588, 3.175, 0.9144):
            self.assertAlmostEqual(_make(_plate(t))["thicknessMm"], t, places=3)

    def test_curves_and_a_disc(self):
        curved = (
            cq.Workplane("XY").moveTo(0, 0).lineTo(80, 0)
            .spline([(90, 30), (60, 55), (0, 40)], includeCurrent=True).close().extrude(1.5)
        )
        r = _make(curved)
        self.assertEqual(r["pierces"], 1)
        disc = _make(cq.Workplane("XY").circle(40).circle(10).extrude(3))
        self.assertAlmostEqual(disc["flatAreaMm2"], math.pi * 1500, delta=0.5)
        self.assertEqual(disc["pierces"], 2)
        oval = _make(cq.Workplane("XY").ellipse(40, 20).extrude(2))
        self.assertAlmostEqual(oval["flatAreaMm2"], math.pi * 800, delta=3)

    def test_parts_without_a_trustworthy_flat_profile_are_refused(self):
        self.assertRefused(cq.Workplane("XY").box(50, 50, 40), flat_dxf.NOT_SHEET)
        self.assertRefused(cq.Workplane("XY").sphere(20), flat_dxf.NOT_SHEET)
        countersunk = cq.Workplane("XY").box(100, 60, 3).faces(">Z").workplane().cskHole(5, 10, 90)
        self.assertRefused(countersunk, flat_dxf.UNRELIABLE)
        self.assertRefused(cq.Workplane("XY").box(100, 60, 3).edges(">Z").chamfer(1), flat_dxf.UNRELIABLE)
        pocket = cq.Workplane("XY").box(100, 60, 3).faces(">Z").workplane().rect(20, 20).cutBlind(-1)
        self.assertRefused(pocket, flat_dxf.UNRELIABLE)
        two = cq.Workplane("XY").pushPoints([(0, 0), (100, 0)]).rect(40, 40).extrude(2)
        self.assertRefused(two, flat_dxf.SEVERAL_BODIES)

    def test_a_file_that_reads_back_differently_is_never_returned(self):
        for wrong in ({"flatAreaMm2": 50.0}, {"cutLengthMm": 25.0}, {"pierces": 1}):
            reader = lambda b, wrong=wrong: {**main.analyze_dxf_sheet(b), **wrong}
            with self.assertRaisesRegex(ValueError, "reliable"):
                flat_dxf.flat_dxf_from_workplane(_plate(), reader)

    def test_the_file_carries_nothing_of_the_customers(self):
        r = flat_dxf.flat_dxf(_step(_plate()), main.analyze_dxf_sheet)
        self.assertNotIn("customer", r["dxf"].lower())
        self.assertNotIn("secret", r["dxf"].lower())

    def test_a_bracket_unrolls_by_the_bend_allowance(self):
        for k in (0.2, 0.33, 0.44, 0.5):
            r = _make(_bracket(), k)
            self.assertAlmostEqual(r["sizeMm"]["x"], 55 + 35 + _allowance(2, 3, k), delta=0.01)
            self.assertAlmostEqual(r["sizeMm"]["y"], 50, delta=0.01)
            self.assertEqual(r["kFactor"], k)
            self.assertEqual(_bend_lines(r), ["BEND_UP"])
        self.assertIsNone(_make(_plate())["kFactor"])

    def test_thin_sheet_with_sharp_bends(self):
        for t, r_in in ((0.8, 0.5), (0.5, 0.2), (3, 0.9)):
            r = _make(_flanged(60, 40, t, r_in))
            straight = (60 - t - r_in) + (40 - t - r_in)
            self.assertAlmostEqual(r["sizeMm"]["x"], straight + _allowance(t, r_in, 0.44), delta=0.01)

    def test_a_sharp_corner_onto_a_curved_wall_is_not_a_bend(self):
        # The curved wall meets the base at 45 degrees, with no bend between them
        ring = cq.Workplane("XZ").circle(42).circle(40).extrude(50).intersect(_wall(-28.3, -50, -28.3, 60, 50, 60))
        part = ring.translate((28.3, 0, 28.3)).union(_wall(-80, -50, 0, 82, 50, 2)).clean()
        with self.assertRaises(ValueError):
            _make(part)

    def test_the_bend_line_is_where_the_bend_is(self):
        r = _make(_bracket())
        doc = main.ezdxf.read(io.StringIO(r["dxf"]))
        line = next(e for e in doc.modelspace() if e.dxf.layer == "BEND_UP")
        xs = {round(line.dxf.start.x, 3), round(line.dxf.end.x, 3)}
        middle, long_way = _allowance(2, 3, 0.44) / 2, r["sizeMm"]["x"]
        self.assertEqual(len(xs), 1)
        self.assertAlmostEqual(min(xs.pop(), long_way - line.dxf.start.x), 35 + middle, delta=0.01)
        self.assertAlmostEqual(abs(line.dxf.start.y - line.dxf.end.y), 50, delta=0.01)

    def test_a_tray_with_four_walls_however_it_is_turned(self):
        t, r_in, k = 1.5, 1.5, 0.44
        grow = 2 * ((30 - 3) + _allowance(t, r_in, k) - 3)
        turned = _tray().rotate((0, 0, 0), (1, 2, 0), 57).translate((5, 900, -3))
        for part in (_tray(), turned):
            r = _make(part, k)
            self.assertAlmostEqual(r["sizeMm"]["x"], 120 + grow, delta=0.02)
            self.assertAlmostEqual(r["sizeMm"]["y"], 80 + grow, delta=0.02)
            self.assertEqual(_bend_lines(r), ["BEND_UP"] * 4)
            self.assertEqual(r["pierces"], 1)

    def test_holes_in_a_wall_and_through_a_bend(self):
        part = _flanged(60, 40).cut(_wall(50, 10, 20, 20, 8, 8)).cut(_wall(50, 25, -1, 20, 10, 10))
        r = _make(part)
        self.assertEqual(r["pierces"], 3)
        self.assertAlmostEqual(r["sizeMm"]["x"], 55 + 35 + _allowance(2, 3, 0.44), delta=0.01)

    def test_bends_both_ways_are_told_apart(self):
        up = _flanged(60, 40)
        down = _flanged(60, 40).mirror("XY", (0, 0, 1)).mirror("YZ")
        self.assertEqual(_bend_lines(_make(up.union(down).clean())), ["BEND_DOWN", "BEND_UP"])

    def test_a_wall_in_the_notch_of_an_l_shaped_base(self):
        # The middle of the base lies past the bend: walls must not be laid the wrong way
        part = (
            _flanged(40, 25, width=30).translate((0, 5, 0)).union(_wall(0, -60, 0, 160, 60, 2))
            .union(_wall(0, 0, 0, 10, 100, 2)).clean()
        )
        r = _make(part)
        self.assertEqual(_bend_lines(r), ["BEND_UP"])
        self.assertEqual(r["sizeMm"], {"x": 160.0, "y": 160.0})

    def test_walls_that_overlap_when_flat_are_refused(self):
        # One wall goes up and its neighbour down, both reaching past the shared corner
        up = _flanged(100, 45, width=90).union(_wall(98, 80, 20, 2, 60, 25))
        down = (
            _flanged(100, 45, width=90).union(_wall(98, 80, 20, 2, 60, 25))
            .mirror("XY", (0, 0, 1)).mirror("XZ").rotate((0, 0, 0), (0, 0, 1), 90)
        )
        self.assertEqual(_make(up.clean())["pierces"], 1)
        base = _wall(0, 0, 0, 90, 90, 2)
        self.assertRefused(base.union(up).union(down).clean(), flat_dxf.OVERLAPS)

    def test_bent_parts_that_cannot_be_trusted_are_refused(self):
        tube = cq.Workplane("XZ").rect(60, 40).extrude(100).edges("|Y").fillet(5)
        tube = tube.cut(cq.Workplane("XZ").rect(56, 36).extrude(100).edges("|Y").fillet(3))
        self.assertRefused(tube, flat_dxf.NOT_UNFOLDED)
        sunk = _bracket().cut(cq.Workplane("XY").circle(6).workplane(offset=1.5).circle(3).loft().translate((30, -25, 0)))
        self.assertRefused(sunk, flat_dxf.NOT_UNFOLDED)

    def test_endpoint_needs_the_token_and_gives_the_reason(self):
        from fastapi.testclient import TestClient

        client = TestClient(main.app)
        body = {"fileUrl": "https://bucket.s3.amazonaws.com/part.step", "fileName": "part.step"}

        def post(body, token="test-token"):
            headers = {"Authorization": "Bearer " + token} if token else {}
            return client.post("/internal/flat-dxf", json=body, headers=headers)

        with mock.patch.dict(os.environ, {"CONVERTER_SERVICE_TOKEN": "test-token"}):
            self.assertEqual(post(body, token=None).status_code, 401)
            self.assertEqual(post(body, token="another").status_code, 401)
            with mock.patch.object(main, "validate_file_url"):
                with mock.patch.object(main, "fetch_file", return_value=_step(_plate())):
                    ok = post(body)
                with mock.patch.object(main, "fetch_file", return_value=_step(_bracket())):
                    bent = post({**body, "kFactor": 0.3})
                    self.assertEqual(post({**body, "kFactor": 0.9}).status_code, 422)
                with mock.patch.object(main, "fetch_file", return_value=_step(cq.Workplane("XY").sphere(9))):
                    ball = post(body)
            wrong = post({**body, "fileName": "part.stl"})
        self.assertEqual(ok.status_code, 200, ok.text)
        self.assertIn("CIRCLE", ok.json()["dxf"])
        self.assertEqual((bent.status_code, bent.json()["kFactor"]), (200, 0.3))
        self.assertEqual((ball.status_code, ball.json()["detail"]), (422, flat_dxf.NOT_SHEET))
        self.assertEqual(wrong.status_code, 400)


if __name__ == "__main__":
    unittest.main()
