"""Volume and area stay right on outlines made of long splines."""
import math
import os
import sys
import unittest

import cadquery as cq

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import cnc_analysis  # noqa: E402
import measure  # noqa: E402

RADIUS, THICKNESS = 50.0, 20.0


def wavy_plate(points: int, waves: int, depth: float) -> cq.Workplane:
    """A disc whose edge waves in and out, drawn as one closed spline"""

    def at(i: int):
        t = 2 * math.pi * i / points
        r = RADIUS * (1 + depth * math.cos(waves * t))
        return (r * math.cos(t), r * math.sin(t))

    return cq.Workplane("XY").spline([at(i) for i in range(points)], periodic=True).close().extrude(THICKNESS)


def wavy_volume(depth: float) -> float:
    return math.pi * RADIUS**2 * (1 + depth**2 / 2) * THICKNESS


class MeasureTest(unittest.TestCase):
    def test_long_spline_outline(self):
        part = wavy_plate(200, 12, 0.1).val()
        exact = wavy_volume(0.1)
        # CadQuery alone is 6% out here; the day it isn't, this module can go
        self.assertGreater(abs(part.Volume() / exact - 1), 0.05)
        self.assertAlmostEqual(measure.volume(part) / exact, 1, delta=0.005)

    def test_plain_part_keeps_the_exact_figures(self):
        plate = cq.Workplane("XY").box(100, 60, 10).faces(">Z").workplane().hole(20).val()
        volume, area = measure.volume_and_area(plate)
        self.assertAlmostEqual(volume, 60_000 - math.pi * 1000, places=3)
        self.assertEqual(area, plate.Area())

    def test_measuring_leaves_no_mesh_on_the_part(self):
        from OCP.BRep import BRep_Tool
        from OCP.TopLoc import TopLoc_Location

        part = wavy_plate(60, 6, 0.15).val()
        measure.volume(part)
        for face in part.Faces():
            self.assertIsNone(BRep_Tool.Triangulation_s(face.wrapped, TopLoc_Location()))

    def test_biggest_goes_by_the_checked_volume(self):
        wavy, box = wavy_plate(400, 40, 0.1).val(), cq.Workplane("XY").box(50, 50, 40).val()
        # CadQuery puts the wavy plate at 42 cm³, below the 100 cm³ box; it holds 158 cm³
        self.assertIs(measure.biggest([box, wavy]), wavy)

    def test_cnc_analysis_prices_only_the_metal_that_is_removed(self):
        r = cnc_analysis.analyze_cnc_workplane(wavy_plate(200, 12, 0.1))
        self.assertAlmostEqual(r["part"]["volumeMm3"] / wavy_volume(0.1), 1, delta=0.005)
        self.assertAlmostEqual(
            r["stock"]["removedVolumeMm3"] / (r["stock"]["volumeMm3"] - wavy_volume(0.1)), 1, delta=0.02
        )


if __name__ == "__main__":
    unittest.main()
