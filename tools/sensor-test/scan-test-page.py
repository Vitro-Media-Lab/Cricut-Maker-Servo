#!/usr/bin/env python3
"""
A Letter page for learning what the Cricut's carriage sensor (an ISL29125 under its own light,
switched by RF2) can see: candidate registration marks in the four corners (6 mm solid squares,
wholly inside a 1/8 in printer margin), and in the middle squares, bars and patches of known
sizes at known places, for measuring the sensor's spot, contrast and edges.

    python3 scan-test-page.py [out.pdf]

Print it at 100 % (Actual size), no fit to page. Every position below is in mm from the page's
top-left corner; FEATURES lists them all, and the scan reads them back from the same table.
"""
import json
import sys

from reportlab.lib.colors import CMYKColor, Color
from reportlab.pdfgen import canvas

MM = 72 / 25.4
W, H = 215.9, 279.4
EDGE = 3.175            # the printer's margin, 1/8 in
INSET = 0.15            # marks start this far inside it

FEATURES = []


def rect(c, x, y, w, h, kind, fill=(0, 0, 0, 1), label=None, **info):
    """A filled rectangle, x, y its top-left in page mm (y down)."""
    c.setFillColor(CMYKColor(*fill) if len(fill) == 4 else Color(*fill))
    c.rect(x * MM, (H - y - h) * MM, w * MM, h * MM, stroke=0, fill=1)
    FEATURES.append(dict(kind=kind, x=round(x, 3), y=round(y, 3), w=round(w, 3), h=round(h, 3), **info))
    if label:
        text(c, x + w / 2, y + h + 3.2, label)


def text(c, x, y, s, size=2.4, centre=True):
    c.setFillColor(Color(0.45, 0.45, 0.45))
    c.setFont("Helvetica", size * MM)
    (c.drawCentredString if centre else c.drawString)(x * MM, (H - y) * MM, s)


def main(out):
    c = canvas.Canvas(out, pagesize=(W * MM, H * MM))
    c.setTitle("Vitro sensor scan test page")
    # Corner marks: 6 mm solid squares, outer edges 0.15 mm inside the 1/8 in margin.
    s, m = 6.0, EDGE + INSET
    for name, x, y in (("TL", m, m), ("TR", W - m - s, m), ("BR", W - m - s, H - m - s), ("BL", m, H - m - s)):
        rect(c, x, y, s, s, "mark", name=name)

    # Squares of several sizes, their centres on one line.
    y0, x = 30.0, 25.0
    for side in (2, 3, 4, 5, 6, 8, 10):
        rect(c, x, y0 - side / 2, side, side, "square", label=f"{side} mm", side=side)
        x += side + 12

    # Vertical bars (an X scan crosses them), then horizontal ones (a Y scan crosses them).
    x = 25.0
    for wdt in (0.25, 0.5, 1, 2, 3):
        rect(c, x, 50, wdt, 12, "vbar", label=f"{wdt} mm", width=wdt)
        x += 14
    x = 110.0
    for wdt in (0.25, 0.5, 1, 2, 3):
        rect(c, x, 50 + 6 - wdt / 2, 10, wdt, "hbar", label=f"{wdt}", width=wdt)
        x += 16

    # Greys and colours, 8 mm patches.
    x = 25.0
    for name, fill in (("K100", (0, 0, 0, 1)), ("K75", (0, 0, 0, 0.75)), ("K50", (0, 0, 0, 0.5)), ("K25", (0, 0, 0, 0.25)),
                       ("C", (1, 0, 0, 0)), ("M", (0, 1, 0, 0)), ("Y", (0, 0, 1, 0)), ("R", (0, 1, 1, 0)), ("G", (1, 0, 1, 0)), ("B", (1, 1, 0, 0))):
        rect(c, x, 75, 8, 8, "patch", fill=fill, label=name, ink=name)
        x += 16

    # A big block for clean edges in X and Y.
    rect(c, 25, 100, 40, 20, "block")
    text(c, 45, 124.5, "40 x 20 mm block (edges)")

    # The mark the Stickers tab prints today (a 6 mm cross and a 3 mm ring, 0.25 mm lines), for comparison.
    cx, cy = 100.0, 110.0
    c.setStrokeColor(Color(0, 0, 0))
    c.setLineWidth(0.25 * MM)
    c.line((cx - 3) * MM, (H - cy) * MM, (cx + 3) * MM, (H - cy) * MM)
    c.line(cx * MM, (H - cy - 3) * MM, cx * MM, (H - cy + 3) * MM)
    c.circle(cx * MM, (H - cy) * MM, 1.5 * MM, stroke=1, fill=0)
    FEATURES.append(dict(kind="cross", x=cx - 3, y=cy - 3, w=6, h=6, cx=cx, cy=cy))
    text(c, cx, cy + 7, "today's cross")

    text(c, W / 2, 140, "Vitro sensor scan test page 1. Print at 100 % (Actual size), no fit to page. Corner squares 6 mm, 3.325 mm from each edge.", size=3)
    c.showPage()
    c.save()
    return FEATURES


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "sensor-scan-test-page.pdf"
    f = main(out)
    with open(out.rsplit(".", 1)[0] + ".json", "w") as fh:
        json.dump(dict(page=dict(width=W, height=H), features=f), fh, indent=1)
    print(out, len(f), "features")
