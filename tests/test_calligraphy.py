"""Stage 4. Verify input conventions, stroke dynamics and recorded ink."""

import csv
import io
from pathlib import Path
import string
import sys
from tempfile import TemporaryDirectory
import unicodedata
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from calligraphy import (
    CalligraphyBrush,
    SAMPLES,
    _compose,
    load_strokes,
    make_text,
    make_word,
    normalize_word,
    stroke_profile,
)
from geometry_demo import execute
from trajectory import Drawing


class CalligraphyTest(unittest.TestCase):
    def test_vietnamese_alphabet_fits_a4(self):
        chars = set(string.ascii_letters + string.digits + "đĐ")
        for vowel in "aăâeêioôơuưyAĂÂEÊIOÔƠUƯY":
            for tone in ("", "\u0300", "\u0301", "\u0309", "\u0303", "\u0323"):
                chars.add(normalize_word(vowel + tone))
        self.assertEqual(len(chars), 196)
        for text in sorted(chars) + ["W" * 23 + "i", "Việt Nam", "O'Neil-2"]:
            with self.subTest(text=text):
                strokes, scale = _compose(normalize_word(text), [210, 297], 10)
                self.assertGreater(scale, 0)
                self.assertTrue(strokes)
                for xy in strokes:
                    self.assertTrue(np.all((xy >= 10) & (xy <= [200, 287])))
                    self.assertGreaterEqual(stroke_profile(xy)[0][-1], 1)

    def test_text_accents_and_input_validation(self):
        self.assertEqual(normalize_word("  Nguye\u0302\u0303n "), "Nguyễn")
        for text in ["", "   ", "--", "../An", "a/b", "A\nB", "A" * 25, "☀", "漢", "b\u0301"]:
            with self.subTest(text=text), self.assertRaises(ValueError):
                normalize_word(text)
        for text, count in [("i", 2), ("í", 2), ("ị", 3), ("ễ", 3), ("ự", 3), ("Đ", 3)]:
            strokes, _ = _compose(text, [210, 297], 10)
            self.assertEqual(len(strokes), count)
        for text in ["Tâm", "Đặng", "Phúc"]:
            brush = CalligraphyBrush()
            plan = make_text(brush, text)
            decomposed = make_text(brush, unicodedata.normalize("NFD", text))
            np.testing.assert_array_equal(plan.q, decomposed.q)

    def test_composed_text_in_mujoco(self):
        brush = CalligraphyBrush()
        plan = make_text(brush, "Đức")
        report = execute(brush, plan)
        self.assertTrue(report["passed"], report)
        self.assertEqual(report["strokes"], 7)
        self.assertEqual(report["contact_fraction"], 1)

    def test_svg_origin_order_and_relative_coordinates(self):
        svg = io.StringIO("""<svg viewBox="10 20 190 190">
            <g><path d="M10 20 l 10,0 h10 v20 z m30 0 10 20"/>
            <path d="M200,210 Q 120 20 10 210 c5 -10 15 -10 20 0"/></g></svg>""")
        strokes = load_strokes(svg, [210, 297])
        self.assertEqual(len(strokes), 3)
        for path, start, end in zip(
            strokes, [[10, 243.5], [40, 243.5], [200, 53.5]], [[10, 243.5], [50, 223.5], [30, 53.5]]
        ):
            np.testing.assert_allclose(path[[0, -1]], [start, end])

    def test_invalid_or_unsupported_svg(self):
        for data in (
            '<path d="M0 0 C0 0"/>',
            '<path d="M0 0 A1 1 1 0 0 1 1"/>',
            '<path d="M0 0 L1000 1"/>',
            '<path d="L4 1"/>',
            '<g transform="translate(2,0)"><path d="M2 3 L5 5"/></g>',
            "<text>Test</text>",
            '<path d="M0 0 L0 0"/>',
        ):
            with self.subTest(data=data), self.assertRaises(ValueError):
                load_strokes(io.StringIO(f'<svg viewBox="0 0 10 10">{data}</svg>'), [210, 297])
        with self.assertRaises(ValueError):
            load_strokes(SAMPLES / "tam.svg", [210, 297], 105)

    def test_direction_and_ramps(self):
        downward = np.column_stack((np.full(501, 90), np.linspace(200, 100, 501)))
        _, heavy, phase = stroke_profile(downward)
        _, light, _ = stroke_profile(downward[::-1])
        self.assertGreater(heavy[250], 2 * light[250])
        self.assertLess(heavy[0], heavy[250])
        self.assertLess(heavy[-1], heavy[250])
        self.assertEqual(phase[[0, 250, -1]].tolist(), ["khoi", "hanh", "thu"])
        self.assertTrue(np.all((heavy > 0) & (heavy <= 0.55)))

    def test_depth_and_contact_checks(self):
        b = CalligraphyBrush()
        pen = Drawing(b.arm, b.home, b.model.opt.timestep)
        for depths in ([0.2], [0.2, 0], [np.nan, 0.2], [0.2, 0.56]):
            with self.assertRaises(ValueError):
                pen.pressure_stroke([[40, 50], [50, 60]], depths)
        point = b.arm.paper_to_base([105, 148.5, 0])
        b.paint(point, 0)
        self.assertFalse(b.dirty)
        b.paint(point, 0.15)
        n = (b.image[:, :, 0] < 255).sum()
        self.assertGreater(n, 0)
        b.paint(point, 0.75)
        self.assertGreater((b.image[:, :, 0] < 255).sum(), n)

    def test_words_on_a4_in_mujoco(self):
        for word, expected in (("tam", 6), ("an", 4)):
            with self.subTest(word=word), TemporaryDirectory() as folder:
                b = CalligraphyBrush()
                plan = make_text(b, {"tam": "Tâm", "an": "An"}[word])
                np.testing.assert_array_equal(plan.q, make_word(b, SAMPLES / f"{word}.svg").q)
                draw = plan.phase == "draw"
                self.assertEqual(set(plan.brush_phase[draw]), {"khoi", "hanh", "chuyen", "thu"})
                self.assertTrue((plan.brush_phase[~draw] == "").all())
                phases = plan.phase[np.r_[True, plan.phase[1:] != plan.phase[:-1]]]
                self.assertEqual(
                    phases.tolist(), ["travel", "lower", "draw", "lift"] * expected + ["travel"]
                )
                output = Path(folder) / word
                report = execute(b, plan, output=output)
                self.assertTrue(report["passed"], report)
                self.assertEqual(report["strokes"], expected)
                self.assertEqual(len(report["per_stroke"]), expected)
                self.assertEqual(report["contact_fraction"], 1)
                self.assertLess(report["xy_max_mm"], 1)
                self.assertEqual(b.data.ncon, 0)
                ink = b.image[:, :, 0] < 255
                self.assertGreater(ink.sum(), 10000)
                self.assertFalse(ink[:, :12].any() or ink[:, -12:].any())
                self.assertFalse(ink[:12].any() or ink[-12:].any())
                # Ink is deposited at the measured point, including the detached accent.
                with output.with_suffix(".csv").open() as stream:
                    for index, row in enumerate(csv.DictReader(stream)):
                        self.assertEqual(row["brush_phase"], plan.brush_phase[index])
                        if row["phase"] == "travel":
                            self.assertEqual(int(row["stroke_id"]), 0)
                            self.assertEqual(float(row["contact_force_N"]), 0)
                        if row["phase"] == "draw" and index % 25 == 0:
                            x, y = [float(row[key]) for key in ("x_actual_m", "y_actual_m")]
                            u, v = b.arm.base_to_paper([x, y, 0])[:2] / b.arm.paper_size
                            self.assertTrue(ink[round((1 - v) * 890), round(u * 629)])


if __name__ == "__main__":
    unittest.main()
