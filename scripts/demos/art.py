"""Supersampled drawing primitives and a shared palette for each GIF."""

from functools import lru_cache
from math import cos, pi, sin
from pathlib import Path

from PIL import Image, ImageColor, ImageDraw, ImageFont

MEDIA = Path("docs/media")
BG = "#0B1422"
PANEL = "#122336"
MUTED = "#95AEC3"
WHITE = "#EEF7FF"
MINT = "#47EDCB"
AMBER = "#FFB65A"
BLUE = "#70ACFF"
S = 2


@lru_cache
def font(size, style):
    names = {"mono": "DejaVuSansMono-Bold", "bold": "DejaVuSans-Bold", "regular": "DejaVuSans"}
    return ImageFont.truetype(names[style] + ".ttf", size * S)


class Canvas:
    def __init__(self, w=640, h=414):
        self.image = Image.new("RGB", (w * S, h * S), BG)
        self.draw = ImageDraw.Draw(self.image)
        self.w = w
        self.h = h

    def text(self, x, y, label, size, color=WHITE, style="mono", anchor="lm"):
        self.draw.text(
            (x * S, y * S), str(label), font=font(size, style), fill=color, anchor=anchor
        )

    def line(self, points, color, width=1):
        if len(points) < 2:
            return
        self.draw.line(
            [(round(x * S), round(y * S)) for x, y in points],
            fill=color,
            width=max(1, round(width * S)),
            joint="curve",
        )

    def poly(self, points, color):
        self.draw.polygon([(x * S, y * S) for x, y in points], fill=color)

    def box(self, x, y, w, h, color, r=0, outline=None):
        self.draw.rounded_rectangle(
            (x * S, y * S, (x + w) * S, (y + h) * S), r * S, color, outline, width=S
        )

    def dot(self, x, y, r, color, outline=None, width=1):
        self.draw.ellipse(
            ((x - r) * S, (y - r) * S, (x + r) * S, (y + r) * S), color, outline, round(width * S)
        )

    def ring(self, x, y, rx, ry, start, end, color, width=1):
        self.draw.arc(
            ((x - rx) * S, (y - ry) * S, (x + rx) * S, (y + ry) * S),
            start,
            end,
            color,
            round(width * S),
        )

    def arrow(self, x, y, yaw, length, color, width=3):
        c, s = cos(yaw), sin(yaw)
        a, b = x + c * length, y - s * length
        self.line([(x, y), (a, b)], color, width)
        self.poly(
            [
                (a + 2 * c, b - 2 * s),
                (a - 8 * c - 5 * s, b + 8 * s - 5 * c),
                (a - 8 * c + 5 * s, b + 8 * s + 5 * c),
            ],
            color,
        )

    def robot(self, x, y, yaw):
        self.dot(x, y, 15, BG, MINT, 2)
        self.poly(
            [
                (x + r * cos(yaw + a), y - r * sin(yaw + a))
                for r, a in [(11, 0), (10, 2.32), (4, pi), (10, -2.32)]
            ],
            WHITE,
        )

    def header(self, number, title, detail):
        self.text(26, 30, number, 17, MINT)
        self.text(66, 30, title, 21, WHITE, "bold")
        self.text(614, 30, detail, 16, MUTED, anchor="rm")

    def footer(self, left, right, progress):
        self.box(26, 367, 588, 2, "#263B51")
        self.box(26, 367, 588 * progress, 2, MINT)
        for x, (color, label) in [(26, left), (338, right)]:
            self.dot(x + 4, 390, 4, color)
            self.text(x + 17, 390, label, 15, WHITE, "regular")

    def finish(self):
        return self.image.resize((self.w, self.h), Image.Resampling.LANCZOS)


def save(name, frames, ms=100, hold=900):
    # A common palette keeps the stationary canvas stable across frames.
    w, h = frames[0].size
    sample = Image.new("RGB", (w * 3, h * 3))
    for i in range(9):
        sample.paste(frames[i * (len(frames) - 1) // 8], (i % 3 * w, i // 3 * h))
    palette = sample.quantize(192, method=Image.Quantize.MEDIANCUT)
    accents = [c for value in [MINT, AMBER, WHITE, BLUE] for c in ImageColor.getrgb(value)]
    palette.putpalette(palette.getpalette()[: 188 * 3] + accents)
    indexed = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    MEDIA.mkdir(exist_ok=True, parents=True)
    path = MEDIA / (name + ".gif")
    indexed[0].save(
        path,
        save_all=True,
        append_images=indexed[1:],
        loop=0,
        disposal=1,
        optimize=True,
        duration=[ms] * (len(frames) - 1) + [hold or ms],
    )
    print(f"{name}: {len(frames)} frames, {path.stat().st_size / 1024:.0f} KiB")
