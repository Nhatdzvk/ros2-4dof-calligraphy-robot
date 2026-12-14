"""Write Vietnamese text or an ordered centerline SVG with the MuJoCo A4 brush."""

import argparse
from functools import lru_cache
import json
from pathlib import Path
import re
import unicodedata
import xml.etree.ElementTree as ET

import numpy as np

if __package__:
    from .brush_demo import Brush, show_simulation
    from .geometry_demo import execute
    from .trajectory import Drawing, SAMPLE_MM, quintic
else:
    from brush_demo import Brush, show_simulation
    from geometry_demo import execute
    from trajectory import Drawing, SAMPLE_MM, quintic


SAMPLES = Path(__file__).resolve().parents[1] / "assets/calligraphy"
PRESETS = {"Tâm": "tam", "An": "an"}
MAX_CHARS = 24
TOKEN = re.compile(r"[a-zA-Z]|[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?")
ARITY = {"M": 2, "L": 2, "H": 1, "V": 1, "Q": 4, "C": 6, "Z": 0}


class CalligraphyBrush(Brush):
    """Soft ink edge for the calligraphy viewer. Dynamics are inherited unchanged."""

    def paint(self, point, normal):
        if normal <= 0:
            return
        h, w = self.image.shape[:2]
        u, v = self.arm.base_to_paper(point)[:2] / self.arm.paper_size
        if not (0 <= u <= 1 and 0 <= v <= 1):
            return
        x, y = u * (w - 1), (1 - v) * (h - 1)
        # Illustrative force-to-spread response on the 3 px/mm texture.
        pressure = min(normal, 1.0)
        radius = 1.05 + 13.0 * pressure**1.45
        pad = int(np.ceil(radius + 1))
        left, top = max(0, int(x) - pad), max(0, int(y) - pad)
        patch = self.image[top : int(y) + pad + 1, left : int(x) + pad + 1]
        dy, dx = np.ogrid[: patch.shape[0], : patch.shape[1]]
        coverage = np.clip(radius + 0.5 - np.hypot(dx + left - x, dy + top - y), 0, 1)
        ink = (255 - coverage * (208 + 36 * pressure)).astype(np.uint8)
        np.minimum(patch, ink[:, :, None], out=patch)
        self.dirty = True


def _paths(data):
    """Yield ordered subpaths as linear, quadratic and cubic control polygons."""
    if TOKEN.sub("", data).strip(" ,\t\n\r"):
        raise ValueError("Invalid SVG path data")
    tokens = TOKEN.findall(data)
    current = np.zeros(2)
    start = None
    segments = []
    command = None
    i = 0
    while i < len(tokens):
        if tokens[i].isalpha():
            command = tokens[i]
            i += 1
        if not command or command.upper() not in ARITY:
            raise ValueError(f"Unsupported SVG command {command!r}")
        op = command.upper()
        size = ARITY[op]
        values = np.array(tokens[i : i + size], dtype=float)
        if len(values) != size or not np.isfinite(values).all():
            raise ValueError("Invalid SVG coordinates")
        i += size
        if op != "M" and start is None:
            raise ValueError("A path must start with M")
        if op == "Z":
            segments.append(np.array([current, start]))
            current = start
            command = None
            continue
        if op in ("H", "V"):
            axis = int(op == "V")
            coords = current[None, :].copy()
            coords[0, axis] = values[0] + (current[axis] if command.islower() else 0)
        else:
            coords = values.reshape(-1, 2)
            if command.islower():
                coords += current
        if op == "M":
            if segments:
                yield segments
                segments = []
            start = coords[-1]
            command = "l" if command.islower() else "L"
        else:
            segments.append(np.vstack((current, coords)))
        current = coords[-1]
    if segments:
        yield segments


def _sample(control):
    """Sample one segment in paper mm, excluding its shared starting point."""
    degree = len(control) - 1
    bound = degree * np.linalg.norm(np.diff(control, axis=0), axis=1).max()
    if not np.isfinite(bound) or bound > 5000:
        raise ValueError("SVG control polygon too large for A4")
    u = np.linspace(0, 1, max(1, int(np.ceil(bound / SAMPLE_MM))) + 1)[1:, None]
    v = 1 - u
    if degree == 1:
        return v * control[0] + u * control[1]
    if degree == 2:
        return v * v * control[0] + 2 * v * u * control[1] + u * u * control[2]
    return np.hstack((v**3, 3 * v * v * u, 3 * v * u * u, u**3)) @ control


def _fit(paths, box, paper_size, margin):
    sheet = np.asarray(paper_size, dtype=float)
    if box.size != 4 or not np.isfinite(box).all() or np.any(box[2:] <= 0):
        raise ValueError("SVG needs a finite viewBox with positive dimensions")
    if not 5 <= margin < sheet.min() / 2:
        raise ValueError("Margin must leave space on the paper and at least 5 mm at edges")
    scale = np.min((sheet - 2 * margin) / box[2:])
    centre = box[:2] + box[2:] / 2
    strokes = []
    for segments in paths:
        parts = []
        for segment in segments:
            control = (segment - centre) * [scale, -scale] + sheet / 2
            if not parts:
                parts.append(control[:1])
            parts.append(_sample(control))
        xy = np.vstack(parts)
        xy = xy[np.r_[True, np.linalg.norm(np.diff(xy, axis=0), axis=1) > 1e-8]]
        if len(xy) < 2 or np.any(xy < 4) or np.any(xy > sheet - 4):
            raise ValueError("Empty stroke or insufficient space for ink on A4")
        strokes.append(xy)
    if not strokes:
        raise ValueError("No centerline strokes in SVG")
    return strokes, scale


def load_strokes(source, paper_size, margin=10.0):
    """Fit the viewBox to the sheet, preserving aspect ratio and stroke order."""
    root = ET.parse(source).getroot()
    if root.tag.split("}")[-1] != "svg":
        raise ValueError("Expected SVG")
    box = np.array(root.get("viewBox", "").replace(",", " ").split(), dtype=float)
    paths = []
    for item in root.iter():
        tag = item.tag.split("}")[-1]
        if tag not in {"svg", "g", "title", "desc", "path"} or "transform" in item.attrib:
            raise ValueError(f"Use plain, untransformed centerline paths (found {tag})")
        if tag != "path":
            continue
        paths.extend(_paths(item.get("d", "")))
    return _fit(paths, box, paper_size, margin)[0]


# Handwritten alphabet. Each entry stores the advance and ordered pen paths.
# Baseline y=10, lowercase top y=4, uppercase top y=0. Slant after adding marks.
@lru_cache(maxsize=1)
def _letters():
    return json.loads((SAMPLES / "letters.json").read_text(encoding="utf-8"))


_MARKS = {
    "\u0302": "M-1.6 -1 Q-0.5 -1.6 0 -2.6 Q0.7 -1.5 1.6 -1",
    "\u0306": "M-1.5 -2.4 Q0 0.5 1.5 -2.4",
    "\u031b": "M0 0 Q2.1 0.3 1.6 -1.8",
    "\u0301": "M1 -2.9 L-0.7 -1.1",
    "\u0300": "M-1 -2.9 L0.7 -1.1",
    "\u0309": "M-0.8 -2.7 C0.2 -3.8 1.9 -2.4 0 -1",
    "\u0303": "M-1.7 -1.4 C-0.7 -3.7 0.7 -0.1 1.7 -2.5",
    "\u0323": "M0.15 1.4 L-0.15 2.8",
}
_TONE_ABOVE = {"\u0301", "\u0300", "\u0309", "\u0303"}
_VOWELS = set("aàáảãạăằắẳẵặâầấẩẫậeèéẻẽẹêềếểễệiìíỉĩịoòóỏõọôồốổỗộơờớởỡợuùúủũụưừứửữựyỳýỷỹỵ")


def normalize_word(word):
    """Only accept single-line text. Never interpret a word as a filesystem path."""
    word = unicodedata.normalize("NFC", word.strip(" "))
    if not 1 <= len(word) <= MAX_CHARS or not any(c.isalnum() for c in word):
        raise ValueError(f"Enter 1–{MAX_CHARS} characters including a letter or digit")
    for c in word:
        if c not in _letters() and c not in " Đđ" and c.lower() not in _VOWELS:
            raise ValueError(
                f"Unsupported character {c!r}. Use Vietnamese or Latin A-Z, digits, spaces, - or '"
            )
    return word


def _accents(base, marks, advance):
    if base == "đ":
        yield "M2.8 2 L6.5 1.8", 0, 0
    if base == "Đ":
        yield "M-0.4 5 L4.3 4.8", 0, 0
    if base == "i" and not _TONE_ABOVE.intersection(marks):
        yield "M1.2 1 L1 2.4", 0, 0
    top = 0 if base.isupper() else 4
    x = {"i": 1.1, "e": 2.4, "A": 5.7}.get(base, (advance - 1.3) / 2)
    for mark in marks:
        mx, my = x, top
        if mark == "\u031b":
            mx, my = advance - 2.2, top + 0.5
        elif mark == "\u0323":
            my = 13.8 if base == "y" else 10
        elif mark in _TONE_ABOVE and ("\u0302" in marks or "\u0306" in marks):
            my -= 2.6
        yield _MARKS[mark], mx, my


def _compose(word, paper_size, margin):
    paths = []
    cursor = 0
    for c in word:
        if c == " ":
            cursor += 4
            continue
        base, *marks = unicodedata.normalize("NFD", c)
        advance, body = _letters()[{"đ": "d", "Đ": "D"}.get(base, base)]
        for data, dx, dy in [(body, 0, 0), *_accents(base, marks, advance)]:
            for segments in _paths(data):
                for segment in segments:
                    segment += [cursor + dx, dy]
                    segment[:, 0] += 0.22 * (10 - segment[:, 1])
                paths.append(segments)
        cursor += advance

    # Bound all Bézier controls, including detached marks and descenders.
    points = np.vstack([s for path in paths for s in path])
    centre = (points.min(axis=0) + points.max(axis=0)) / 2
    size = np.maximum(np.ptp(points, axis=0) + 1, [9, 13])
    strokes, scale = _fit(paths, np.r_[centre - size / 2, size], paper_size, margin)
    # At very small scales, keep detached dots above the planner's 1 mm minimum.
    for xy in strokes:
        length = np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()
        if length < 1:
            midpoint = (xy[0] + xy[-1]) / 2
            xy[:] = midpoint + (xy - midpoint) * (1.05 / length)
    return strokes, scale


def stroke_profile(xy):
    """Depth in mm from writing direction, local turn and distance to stroke ends."""
    distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    length = distance[-1]
    if length < 1:
        raise ValueError("Stroke shorter than 1 mm")
    # Measure heading over a physical distance, independent of SVG point density.
    window = min(2.5, length / 6)

    def at(s):
        return np.column_stack([np.interp(s, distance, axis) for axis in xy.T])

    before = xy - at(distance - window)
    after = at(distance + window) - xy

    def unit(vector):
        return vector / np.maximum(np.linalg.norm(vector, axis=1, keepdims=True), 1e-9)

    down = -unit(before + after)[:, 1]
    turn = np.linalg.norm(unit(after) - unit(before), axis=1)
    # Khởi and Thu use smooth ramps. Hành favours downstrokes. Chuyển
    # eases the pressure where the path bends and the planner slows down.
    opening = min(8.0, length * 0.18)
    ending = min(12.0, length * 0.24)
    ramp = quintic(np.minimum(distance / opening, 1)) * quintic(
        np.minimum((length - distance) / ending, 1)
    )
    weight = (0.47 + 0.53 * down).clip(0, 1)
    bend = np.clip(turn / 0.55, 0, 1)
    depth = 0.11 + ramp * (0.035 + 0.40 * weight) * (1 - 0.24 * bend)
    phase = np.where(turn > 0.18, "chuyen", "hanh")
    phase[distance < opening] = "khoi"
    phase[length - distance < ending] = "thu"
    return distance, depth, phase


def make_word(brush, source, margin=10.0):
    return _plan(brush, load_strokes(source, brush.arm.paper_size, margin))


def make_text(brush, word, margin=10.0):
    word = normalize_word(word)
    if word in PRESETS:
        return make_word(brush, SAMPLES / (PRESETS[word] + ".svg"), margin)
    strokes, scale = _compose(word, brush.arm.paper_size, margin)
    # Thin downstrokes on smaller letters to keep counters and marks legible.
    return _plan(brush, strokes, min(1.0, scale / 5))


def _plan(brush, strokes, pressure=1.0):
    pen = Drawing(brush.arm, brush.home, brush.model.opt.timestep)
    profiles = []
    for xy in strokes:
        distance, depth, phase = stroke_profile(xy)
        if pressure < 1:
            depth = 0.11 + (depth - 0.11) * pressure
        pen.pressure_stroke(xy, depth)
        profiles.append((distance, phase))
    plan = pen.finish()
    # Transfer labels by distance along each stroke, even at self-intersections.
    drawing = plan.phase == "draw"
    starts = np.flatnonzero(drawing & ~np.r_[False, drawing[:-1]])
    stops = np.flatnonzero(drawing & ~np.r_[drawing[1:], False]) + 1
    plan.brush_phase = np.full(len(drawing), "", dtype="U6")
    for (distance, phase), start, end in zip(profiles, starts, stops, strict=True):
        xy = plan.xyz[start : end + 1, :2]
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
        indices = np.searchsorted(distance, s[:-1] / s[-1] * distance[-1])
        plan.brush_phase[start:end] = phase[indices]
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--word", default="Tâm", help="Vietnamese text, e.g. Phúc or 'Việt Nam'")
    group.add_argument("--svg", type=Path, help="Ordered centerline SVG with viewBox")
    parser.add_argument("--margin", type=float, default=10.0, help="Fit margin in mm")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--output", type=Path, help="Directory for ink PNG, CSV and JSON")
    args = parser.parse_args()
    brush = CalligraphyBrush()
    try:
        if args.svg is not None:
            stem = args.svg.stem
            plan = make_word(brush, args.svg, args.margin)
        else:
            word = normalize_word(args.word)
            stem = PRESETS.get(word, "text-" + word.replace(" ", "_"))
            plan = make_text(brush, word, args.margin)
    except (ET.ParseError, OSError, ValueError) as exc:
        parser.error(str(exc))
    output = args.output / stem if args.output else None

    def run(viewer):
        result = execute(brush, plan, viewer, output)
        if result is not None and output is not None:
            output.with_suffix(".json").write_text(
                json.dumps(result, indent=2) + "\n", encoding="utf-8"
            )
        return result

    if args.headless:
        result = run(None)
        print(json.dumps(result, indent=2))
    else:
        result = show_simulation(brush, run)
    if result is not None and not result["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
