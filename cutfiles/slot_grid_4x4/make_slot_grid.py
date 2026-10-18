"""4x4 grid of slots for laser cutting 3 mm double-wall corrugated card.

Slot: 5.5 mm x 16 mm overall, fully rounded ends (r = width/2), long axis parallel to the 225 mm (shorter) side.
Outer slot CENTRES sit on a 225 x 260 mm rectangle.
Writes SVG (red hairline = cut, Trotec convention) and DXF (mm).
"""
import argparse, pathlib

p = argparse.ArgumentParser()
p.add_argument("--slot-w", type=float, default=5.5)
p.add_argument("--slot-l", type=float, default=16.0)
p.add_argument("--span-x", type=float, default=225.0)
p.add_argument("--span-y", type=float, default=260.0)
p.add_argument("--n", type=int, default=4)
p.add_argument("--margin", type=float, default=15.0, help="page margin beyond slot edges")
a = p.parse_args()

out = pathlib.Path(__file__).parent
ox = a.margin + a.slot_l / 2          # first slot centre from page edge
oy = a.margin + a.slot_w / 2
page_w = a.span_x + a.slot_l + 2 * a.margin
page_h = a.span_y + a.slot_w + 2 * a.margin

rects = []
for j in range(a.n):
    for i in range(a.n):
        cx = ox + i * a.span_x / (a.n - 1)
        cy = oy + j * a.span_y / (a.n - 1)
        rects.append((cx - a.slot_l / 2, cy - a.slot_w / 2, a.slot_l, a.slot_w))

# claims: count, pitch, no overlap
assert len(rects) == a.n * a.n
assert a.span_x / (a.n - 1) > a.slot_l and a.span_y / (a.n - 1) > a.slot_w, "slots overlap"

svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{page_w:g}mm" height="{page_h:g}mm" '
       f'viewBox="0 0 {page_w:g} {page_h:g}">']
for x, y, w, h in rects:
    svg.append(f'<rect x="{x:.3f}" y="{y:.3f}" width="{w:g}" height="{h:g}" '
               f'rx="{h/2:g}" ry="{h/2:g}" fill="none" stroke="#FF0000" stroke-width="0.01"/>')
svg.append('</svg>')
(out / "slot_grid_4x4.svg").write_text("\n".join(svg))

# DXF R12, LINE entities, Y flipped so it matches the SVG orientation
d = ["0", "SECTION", "2", "HEADER", "9", "$INSUNITS", "70", "4", "0", "ENDSEC",
     "0", "SECTION", "2", "ENTITIES"]
for x, y, w, h in rects:
    y = page_h - y - h
    r = h / 2
    for yy in (y, y + h):
        d += ["0", "LINE", "8", "CUT", "62", "1",
              "10", f"{x + r:.4f}", "20", f"{yy:.4f}", "11", f"{x + w - r:.4f}", "21", f"{yy:.4f}"]
    for cx, a0, a1 in ((x + w - r, -90, 90), (x + r, 90, 270)):
        d += ["0", "ARC", "8", "CUT", "62", "1", "10", f"{cx:.4f}", "20", f"{y + r:.4f}",
              "40", f"{r:.4f}", "50", f"{a0}", "51", f"{a1}"]
d += ["0", "ENDSEC", "0", "EOF"]
(out / "slot_grid_4x4.dxf").write_text("\n".join(d) + "\n")

print(f"page {page_w:g} x {page_h:g} mm, pitch {a.span_x/(a.n-1):.3f} x {a.span_y/(a.n-1):.3f} mm")
