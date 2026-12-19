"""Drawing kit of the video: shapes, easing and lettering on top of cairo. Flat colours, thin
lines, one accent.
"""

import math

import cairo
import gi

gi.require_version("Pango", "1.0")
gi.require_version("PangoCairo", "1.0")
from gi.repository import Pango, PangoCairo  # noqa: E402

W, H = 1920, 1080
# the accent is the orange of Jaladhi's deck
PAPER, INK, GREY, SOFT, ACC = "#f5f7f6", "#111517", "#66727a", "#b3bdc2", "#ea4f08"


def clamp(p, a=0.0, b=1.0):
    return a if p < a else b if p > b else p


def mix(a, b, p):
    return a + (b - a) * p


def seg(t, a, b):
    return clamp((t - a) / (b - a)) if b > a else float(t >= a)


def smooth(p):
    p = clamp(p)
    return p * p * (3 - 2 * p)


def inout(p):
    p = clamp(p)
    return 4 * p ** 3 if p < 0.5 else 1 - (-2 * p + 2) ** 3 / 2


def out(p):
    return 1 - (1 - clamp(p)) ** 3


def expo(p):
    p = clamp(p)
    return 1.0 if p >= 1 else 1 - 2 ** (-10 * p)


def move(t, a, b):
    return inout(seg(t, a, b))


def rgb(h):
    if not isinstance(h, str):
        return h[:3]
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255 for i in (0, 2, 4))


def blend(a, b, p):
    return tuple(mix(x, y, clamp(p)) for x, y in zip(rgb(a), rgb(b)))


def ink(c, col, a=1.0):
    c.set_source_rgba(*rgb(col), clamp(a))


def fill(c, col, a=1.0, keep=False):
    ink(c, col, a)
    if keep:
        c.fill_preserve()
    else:
        c.fill()


def stroke(c, col, w, a=1.0, dash=None, off=0.0, cap=cairo.LINE_CAP_BUTT, keep=False):
    ink(c, col, a)
    c.set_line_width(w)
    c.set_line_cap(cap)
    c.set_line_join(cairo.LINE_JOIN_ROUND)
    c.set_dash(dash or [], off)
    if keep:
        c.stroke_preserve()
    else:
        c.stroke()
    c.set_dash([])


def path(c, pts, close=False):
    c.new_path()
    c.move_to(*pts[0])
    for p in pts[1:]:
        c.line_to(*p)
    if close:
        c.close_path()


def line(c, x0, y0, x1, y1, col=INK, w=4, a=1.0, **k):
    path(c, [(x0, y0), (x1, y1)])
    stroke(c, col, w, a, **k)


def disc(c, x, y, r, col=INK, a=1.0):
    c.new_path()
    c.arc(x, y, max(r, 0.01), 0, 2 * math.pi)
    fill(c, col, a)


def ring(c, x, y, r, col=INK, w=4, a=1.0, **k):
    c.new_path()
    c.arc(x, y, max(r, 0.01), 0, 2 * math.pi)
    stroke(c, col, w, a, **k)


def bar(c, x, y, w, h, col=INK, a=1.0):
    c.rectangle(x, y, w, h)
    fill(c, col, a)


def paper(c):
    ink(c, PAPER)
    c.paint()


# Lettering
HEAD = ("Open Sans Condensed", cairo.FONT_WEIGHT_BOLD)
BODY = ("Open Sans Semibold", cairo.FONT_WEIGHT_NORMAL)
_context = PangoCairo.FontMap.get_default().create_context()
_spots, _faces = {}, {}


def _layout(s, font):
    """x of every letter and the whole width at size 100, kerned by Pango."""
    k = s, font
    if k not in _spots:
        d = Pango.FontDescription()
        d.set_family(font[0])
        d.set_weight(Pango.Weight.BOLD if font[1] else Pango.Weight.NORMAL)
        d.set_absolute_size(200 * Pango.SCALE)
        layout = Pango.Layout.new(_context)
        layout.set_font_description(d)
        layout.set_text(s, -1)
        q, xs = 0, []
        for ch in s:
            xs.append(layout.index_to_pos(q).x / Pango.SCALE / 2)
            q += len(ch.encode())
        _spots[k] = xs, layout.get_size()[0] / Pango.SCALE / 2
    return _spots[k]


def width(s, size, font=HEAD):
    return _layout(s, font)[1] * size / 100


def text(c, s, x, y, size, col=INK, a=1.0, font=HEAD, anchor=0.0, halo=0.0):
    """y is the baseline; anchor 0 left, 0.5 middle, 1 right; halo clears the paper around the
    letters.
    """
    if a <= 0:
        return 0
    xs, w = _layout(s, font)
    k = size / 100
    x -= anchor * w * k
    _faces.setdefault(font, cairo.ToyFontFace(font[0], cairo.FONT_SLANT_NORMAL, font[1]))
    c.set_font_face(_faces[font])
    c.set_font_size(size)
    c.new_path()
    for ch, q in zip(s, xs):
        c.move_to(x + q * k, y)
        c.text_path(ch)
    if halo:
        stroke(c, PAPER, halo, a, keep=True)
    fill(c, col, a)
    return w * k


def rich(c, s, x, y, size, a=1.0, col=INK, key=ACC, **k):
    """*this* gets the accent colour."""
    for i, q in enumerate(s.split("*")):
        if q:
            x += text(c, q, x, y, size, key if i % 2 else col, a, **k)


def tag(c, s, x, y, t, t0, size=54, col=INK, dur=0.35, **k):
    p = out(seg(t, t0, t0 + dur))
    if p > 0:
        text(c, s, x, y + (1 - p) * 14, size, col, p, **k)
