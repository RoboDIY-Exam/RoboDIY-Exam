"""Release checks for the round cable. Run with unittest discovery in tests/."""

import math
from pathlib import Path
import runpy
import unittest

import numpy as np

V = runpy.run_path(str(Path(__file__).with_name("verify.py")))
DT = 1 / 30


def pose(tilt=0, spin=0, x=0):
    # Rotate about world Y, then about the tilted local X axis.
    c, s = math.cos(tilt / 2), math.sin(tilt / 2)
    a, b = math.cos(spin / 2), math.sin(spin / 2)
    return {"pos": [x, 0, 0], "quat_wxyz": [c * a, c * b, s * a, -s * b]}


def row(i):
    return {
        "t": i * DT,
        "parts": {
            "guide": pose(x=-0.034),
            "holder": pose(),
            "wire": pose(0.7, i * 0.3),
            "left": pose(-0.06),
            "right": pose(0.06),
        },
        "contacts": {},
    }


class WireRelease(unittest.TestCase):
    def test_tilt_with_arbitrary_spin(self):
        for angle in (0, 0.7, 2.9, math.pi):
            for rate in (0, 0.0999, 0.1001, 1):
                with self.subTest(angle=angle, rate=rate):
                    p, q = pose(0.6), pose(0.6 + rate * DT, angle)
                    self.assertEqual(V["stationary"](p, q, DT, wire=True), rate < 0.1)

    def test_directed_axis_and_strict_threshold(self):
        for angle in (0.1 * DT, math.pi):
            self.assertFalse(V["stationary"](pose(), pose(angle), DT, wire=True))

    def test_sign_scale_and_invalid_orientation(self):
        p, q = pose(0.4), pose(0.4, 1.3)
        q["quat_wxyz"] = -1.001 * np.array(q["quat_wxyz"])
        self.assertTrue(V["stationary"](p, q, DT, wire=True))
        q["quat_wxyz"] = [0] * 4
        self.assertFalse(V["stationary"](p, q, DT, wire=True))

    def test_wire_translation_still_matters(self):
        for speed in (0.0049, 0.005, 0.0051):
            p, q = row(0), row(1)
            q["parts"]["wire"]["pos"][0] = speed * DT
            self.assertEqual(V["released"](q, p), speed < 0.005)

    def test_other_parts_still_use_full_rotation(self):
        p = row(0)
        self.assertTrue(V["released"](row(1), p))
        for name in ("left", "right", "holder", "guide"):
            q = row(1)
            tilt = {"left": -0.06, "right": 0.06}.get(name, 0)
            q["parts"][name] = pose(tilt, 0.2, p["parts"][name]["pos"][0])
            self.assertFalse(V["released"](q, p), name)

    def test_contact_and_attachment_still_reset_timer(self):
        p, q = row(0), row(1)
        q["contacts"]["tool:finger|wire"] = {"F": 0.05}
        self.assertTrue(V["released"](q, p))
        q["contacts"]["tool:finger|wire"]["F"] = 0.0501
        self.assertFalse(V["released"](q, p))
        q["contacts"].clear()
        q["attached"] = "wire"
        self.assertFalse(V["released"](q, p))

    def test_only_final_continuous_interval_counts(self):
        rows = [row(i) for i in range(65)]

        def released():
            return V["evaluate"](rows, {})["predicates"]["released"]["ok"]

        self.assertTrue(released())
        rows[-4]["parts"]["wire"] = pose(0.9)
        self.assertFalse(released())
        rows[-4] = row(61)
        del rows[-3]
        self.assertFalse(released())
