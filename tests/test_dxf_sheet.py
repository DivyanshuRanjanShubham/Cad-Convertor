"""DXF profiles for /internal/analyze-sheet. Needs CadQuery plus the web dependencies
main.py imports — run inside the service image or any environment with them:

    python -m unittest discover -s tests -v
"""

import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import cadquery as cq
    import main
except Exception:  # pragma: no cover - local dev without OCCT / web deps
    cq = None


def _dxf_bytes(shape) -> bytes:
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "part.dxf")
        cq.exporters.export(shape, path)
        with open(path, "rb") as f:
            return f.read()


@unittest.skipIf(cq is None, "CadQuery / OCP or main.py dependencies not installed")
class DxfSheetTest(unittest.TestCase):
    def test_plate_profile_measures_area_cut_length_and_pierces(self):
        plate = (
            cq.Workplane("XY").box(200, 100, 2)
            .faces(">Z").workplane().rect(160, 60, forConstruction=True).vertices().hole(4.2)
            .faces(">Z").workplane().rect(20, 10).cutThruAll()
        )
        r = main.analyze_dxf_sheet(_dxf_bytes(plate.section()))

        self.assertTrue(r["profileOnly"])
        self.assertTrue(r["isFlat"])
        self.assertEqual(r["bends"], [])
        hole_area = 4 * math.pi * 2.1 ** 2
        self.assertAlmostEqual(r["flatAreaMm2"], 200 * 100 - hole_area - 20 * 10, delta=1.0)
        self.assertAlmostEqual(r["cutLengthMm"], 600 + 4 * math.pi * 4.2 + 60, delta=1.0)
        self.assertEqual(r["pierces"], 6)
        self.assertEqual(r["holes"], [{"diameterMm": 4.2, "count": 4}])
        self.assertEqual((r["boundingBox"]["x"], r["boundingBox"]["y"]), (200.0, 100.0))

    def test_open_lines_are_rejected_with_a_fix(self):
        lines = cq.Workplane("XY").polyline([(0, 0), (50, 0), (50, 30)])
        with self.assertRaisesRegex(ValueError, "closed"):
            main.analyze_dxf_sheet(_dxf_bytes(lines))

    def test_flat_pattern_layers_join_and_open_bend_lines_are_ignored(self):
        # CAD flat-pattern export: outline and holes on separate layers, open bend lines
        doc = main.ezdxf.new()
        msp = doc.modelspace()
        msp.add_lwpolyline([(0, 0), (200, 0), (200, 100), (0, 100)], close=True,
                           dxfattribs={"layer": "OUTER_PROFILES"})
        msp.add_circle((20, 50), 2.1, dxfattribs={"layer": "INTERIOR_PROFILES"})
        # SolidWorks style: drawn with extrusion (0, 0, -1), so the OCS X is mirrored
        msp.add_circle((-180, 50), 2.1, dxfattribs={"layer": "INTERIOR_PROFILES", "extrusion": (0, 0, -1)})
        msp.add_line((0, 30), (200, 30), dxfattribs={"layer": "BEND"})
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "flat.dxf")
            doc.saveas(path)
            with open(path, "rb") as f:
                r = main.analyze_dxf_sheet(f.read())

        self.assertAlmostEqual(r["flatAreaMm2"], 200 * 100 - 2 * math.pi * 2.1 ** 2, delta=1.0)
        self.assertEqual(r["pierces"], 3)  # outline + 2 holes
        self.assertEqual(r["holes"], [{"diameterMm": 4.2, "count": 2}])
        self.assertEqual((r["boundingBox"]["x"], r["boundingBox"]["y"]), (200.0, 100.0))

    def _bracket_blank(self, bend_layer):
        """96 x 50 blank with a hole each side of two bend lines that end on the outline"""
        doc = main.ezdxf.new()
        msp = doc.modelspace()
        xs = [0, 35, 41, 96]
        for y in (0, 50):
            for a, b in zip(xs, xs[1:]):
                msp.add_line((a, y), (b, y), dxfattribs={"layer": "OUTER"})
        for x in (0, 96):
            msp.add_line((x, 0), (x, 50), dxfattribs={"layer": "OUTER"})
        for x in (35, 41):
            msp.add_line((x, 0), (x, 50), dxfattribs={"layer": bend_layer})
        for x in (15, 70):
            msp.add_circle((x, 25), 4, dxfattribs={"layer": "OUTER"})
        out = main.io.StringIO()
        doc.write(out)
        return out.getvalue().encode()

    def test_bend_lines_that_end_on_the_outline_do_not_change_the_profile(self):
        for layer in ("BEND", "bendlines", "IV_BEND_DOWN"):
            r = main.analyze_dxf_sheet(self._bracket_blank(layer))
            self.assertAlmostEqual(r["flatAreaMm2"], 96 * 50 - 2 * math.pi * 16, delta=1.0)
            self.assertEqual(r["pierces"], 3)
            self.assertEqual(r["boundingBox"]["x"], 96.0)

    def test_unnamed_bend_lines_never_give_a_piece_of_the_part(self):
        # On an ordinary layer they can't be told from the outline: right, or refused
        try:
            r = main.analyze_dxf_sheet(self._bracket_blank("0"))
        except ValueError as exc:
            self.assertIn("layer named BEND", str(exc))
        else:
            self.assertAlmostEqual(r["flatAreaMm2"], 96 * 50 - 2 * math.pi * 16, delta=1.0)

    def test_a_file_drawn_only_on_a_bend_layer_is_still_read(self):
        doc = main.ezdxf.new()
        doc.modelspace().add_circle((0, 0), 10, dxfattribs={"layer": "BENDPART"})
        out = main.io.StringIO()
        doc.write(out)
        r = main.analyze_dxf_sheet(out.getvalue().encode())
        self.assertAlmostEqual(r["flatAreaMm2"], math.pi * 100, delta=0.5)

    def test_garbage_is_rejected(self):
        with self.assertRaises(ValueError):
            main.analyze_dxf_sheet(b"not a dxf")

    def test_sheet_endpoint_routes_dxf_to_the_profile_analysis(self):
        self.assertEqual(main._analyze_sheet_file.__name__, "_analyze_sheet_file")
        self.assertIn(".dxf", main.SHEET_EXTENSIONS)
        plate = cq.Workplane("XY").rect(80, 40).extrude(1)
        r = main._analyze_sheet_file("Bracket.DXF", _dxf_bytes(plate.section()))
        self.assertTrue(r["profileOnly"])
        self.assertAlmostEqual(r["flatAreaMm2"], 3200.0, delta=0.5)


if __name__ == "__main__":
    unittest.main()
