"""Generate compact 1:1 mm-scale DXF + SVG templates with proper KFL08 center boss."""

from pathlib import Path

OUT_DIR = Path(r"e:\miners\rover_simulation\3d_print_models\steel_frame_body")
OUT_DIR.mkdir(parents=True, exist_ok=True)


def write_r12_dxf(path: Path, polylines: list[list[tuple[float, float]]], circles: list[tuple[float, float, float]]):
    lines = ["0", "SECTION", "2", "HEADER", "9", "$INSUNITS", "70", "4", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]
    for pts in polylines:
        n = len(pts)
        for i in range(n):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n]
            lines.extend(["0", "LINE", "8", "CUT_OUTER", "10", f"{x1:.4f}", "20", f"{y1:.4f}", "30", "0.0", "11", f"{x2:.4f}", "21", f"{y2:.4f}", "31", "0.0"])
    for cx, cy, r in circles:
        lines.extend(["0", "CIRCLE", "8", "CUT_HOLES", "10", f"{cx:.4f}", "20", f"{cy:.4f}", "30", "0.0", "40", f"{r:.4f}"])
    lines.extend(["0", "ENDSEC", "0", "EOF", ""])
    path.write_text("\n".join(lines), encoding="ascii")


def main():
    # 1. ROCKER APEX GUSSET: clean slim 15mm arms, KFL08 holes rotated -7.5 deg along arm!
    rocker_outline = [
        (-8.0, 56.0),
        ( 8.0, 56.0),
        (10.0, 12.0),
        (64.0,  0.0),
        (62.0, -15.0),
        ( 0.0, -12.0),
        (-60.0, -28.0),
        (-65.0, -13.0),
        (-10.0,  10.0),
    ]
    rocker_holes = [
        (0.0, 0.0, 7.0),
        (-18.0, 0.0, 2.65),    # KFL08 M5 horizontal (reverted)
        ( 18.0, 0.0, 2.65),    # KFL08 M5 horizontal (reverted)
        ( 32.0, -4.2, 2.65),
        ( 54.0, -7.1, 2.65),
        (-30.0, -10.3, 2.65),
        (-52.0, -17.8, 2.65),
        (  0.0, 32.0, 2.65),
        (  0.0, 48.0, 2.65),
    ]
    write_r12_dxf(OUT_DIR / "rocker_apex_gusset_plate.dxf", [rocker_outline], rocker_holes)

    # 2. BOGIE APEX GUSSET: clean slim 15mm arms, KFL08 holes rotated -12.8 deg along rear arm!
    bogie_outline = [
        (-62.0,  22.0),
        (-65.0,   7.0),
        (  0.0, -12.0),
        ( 46.0, -52.0),
        ( 56.0, -40.0),
        ( 10.0,   8.0),
    ]
    bogie_holes = [
        (0.0, 0.0, 7.0),
        (-15.98,  8.28, 2.65), # KFL08 M5 rotated -27.4 deg (bisector of both legs!)
        ( 15.98, -8.28, 2.65), # KFL08 M5 rotated -27.4 deg (bisector of both legs!)
        ( 28.0, -25.0, 2.65),
        ( 44.0, -40.0, 2.65),
        (-30.0,   6.8, 2.65),
        (-52.0,  11.8, 2.65),
    ]
    write_r12_dxf(OUT_DIR / "bogie_apex_gusset_plate.dxf", [bogie_outline], bogie_holes)

    # 3. Single Nested DXF + 1:1 SVG for all 8 parts inside 320x360mm
    def shift_part(pts, circs, ox, oy):
        mx = min(x for x, _ in pts); my = min(y for _, y in pts)
        return [(x - mx + ox, y - my + oy) for x, y in pts], [(cx - mx + ox, cy - my + oy, r) for cx, cy, r in circs]

    all_polys, all_circs = [], []
    for oy in [8, 100]:
        for ox in [12, 155]:
            p, c = shift_part(rocker_outline, rocker_holes, ox, oy)
            all_polys.append(p); all_circs.extend(c)
    for oy in [192, 275]:
        for ox in [16, 155]:
            p, c = shift_part(bogie_outline, bogie_holes, ox, oy)
            all_polys.append(p); all_circs.extend(c)

    # Write combined DXF
    write_r12_dxf(OUT_DIR / "all_8_gussets_nested_320x360mm.dxf", all_polys, all_circs)

    # Write 1:1 mm SVG preview
    svg = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="320mm" height="360mm" viewBox="0 0 320 360" style="background:#0b1120;">',
        '  <rect x="0" y="0" width="320" height="360" fill="#0f172a" stroke="#94a3b8" stroke-width="1"/>',
    ]
    for p in all_polys:
        pts_str = " ".join(f"{x:.2f},{360 - y:.2f}" for x, y in p)
        svg.append(f'  <polygon points="{pts_str}" fill="#1d4ed8" fill-opacity="0.45" stroke="#38bdf8" stroke-width="0.9"/>')
    for cx, cy, r in all_circs:
        col = "#fde047" if r > 5 else "#4ade80"
        svg.append(f'  <circle cx="{cx:.2f}" cy="{360 - cy:.2f}" r="{r:.2f}" fill="#0b1120" stroke="{col}" stroke-width="0.7"/>')
    svg.append('</svg>')
    (OUT_DIR / "all_8_gussets_nested_320x360mm.svg").write_text("\n".join(svg), encoding="utf-8")
    print("Updated DXFs and generated 1:1 SVG: all_8_gussets_nested_320x360mm.svg")


if __name__ == "__main__":
    main()
