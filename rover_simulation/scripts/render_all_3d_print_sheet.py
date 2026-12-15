"""Render a complete visual 3D-print sheet (PNG) + exact PETG-CF weight & support calculation for all printable STLs."""

from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = Path(r"e:\miners\rover_simulation\3d_print_models")
OUT_PNG = ROOT / "all_3d_print_parts_sheet.png"

PETG_CF_DENSITY = 1.29  # g/cm^3

# (rel_path, display_name, qty, infill_pct, walls, eff_fill, support_frac, color)
PARTS = [
    ("steel_frame_body/servo_saddle_front_7p5deg.stl", "Front Servo Saddle (7.5 deg)", 2, 60, 5, 0.75, 0.15, "#38bdf8"),
    ("steel_frame_body/servo_saddle_rear_12p8deg.stl", "Rear Servo Saddle (12.8 deg)", 2, 60, 5, 0.75, 0.15, "#0ea5e9"),
    ("steel_frame_body/c_steering_knuckle_reinforced.stl", "Reinforced C-Knuckle (4WS)", 4, 60, 6, 0.75, 0.18, "#2563eb"),
    ("steel_frame_body/motor_nut_mount_plate.stl", "Mid-Bogie Motor Plate (Fixed)", 2, 50, 5, 0.68, 0.08, "#60a5fa"),
    ("rocker_bogie_and_wheels/11_high_traction_wheel_treaded.stl", "Treaded Rover Wheel (150mm)", 6, 35, 4, 0.55, 0.05, "#fb923c"),
    ("telescopic_sensor_mast/01_stage_1_outer_base_housing.stl", "Mast Stage 1 Base Housing", 1, 30, 4, 0.50, 0.05, "#34d399"),
    ("telescopic_sensor_mast/02_stage_2_intermediate_slider.stl", "Mast Stage 2 Mid Slider", 1, 30, 4, 0.50, 0.05, "#10b981"),
    ("telescopic_sensor_mast/03_stage_3_top_extension_mast.stl", "Mast Stage 3 Top Tube", 1, 30, 4, 0.50, 0.05, "#059669"),
    ("telescopic_sensor_mast/04_aerated_sensor_pod_head.stl", "Aerated Gas Sensor Pod", 1, 25, 3, 0.45, 0.12, "#facc15"),
    ("telescopic_sensor_mast/05_chassis_deck_mount_bracket.stl", "Mast Deck Mount Bracket", 1, 40, 4, 0.60, 0.05, "#a78bfa"),
    ("telescopic_sensor_mast/06_leadscrew_actuator_coupler.stl", "Leadscrew Actuator Coupler", 1, 80, 5, 0.88, 0.00, "#f472b6"),
]


def render_mesh_ax(ax, mesh: trimesh.Trimesh, color: str):
    # Decimate lightly if huge so matplotlib renders fast and crisp
    m = mesh
    if len(m.faces) > 2500:
        m = m.simplify_quadric_decimation(face_count=2000) if hasattr(m, "simplify_quadric_decimation") else m
    verts = m.vertices - m.bounding_box.centroid
    tris = verts[m.faces]
    # Subsample faces if still very dense
    if len(tris) > 3500:
        step = max(1, len(tris) // 3000)
        tris = tris[::step]
    poly = Poly3DCollection(tris, facecolor=color, edgecolor="#0f172a", linewidths=0.18, alpha=0.92)
    ax.add_collection3d(poly)
    ext = np.max(np.abs(verts)) * 1.05
    ax.set_xlim(-ext, ext)
    ax.set_ylim(-ext, ext)
    ax.set_zlim(-ext, ext)
    ax.view_init(elev=24, azim=42)
    ax.set_axis_off()
    ax.set_facecolor("#0f172a")


def main():
    fig = plt.figure(figsize=(18, 13), facecolor="#0b1120")
    fig.suptitle(
        "M.I.N.E.R.S. Rover — All 3D-Printable Parts (PETG-CF 1.29 g/cm3 + Support Estimate)",
        color="#38bdf8", fontsize=17, fontweight="bold", y=0.975
    )

    total_part_g = 0.0
    total_supp_g = 0.0
    total_qty = 0

    print(f"{'Part':34s} | {'Qty':>3s} | {'Vol(cm3)':>8s} | {'Infill':>6s} | {'1x Part(g)':>10s} | {'1x Supp(g)':>10s} | {'Total(g)':>9s}")
    print("-" * 96)

    for idx, (rel, name, qty, infill, walls, eff, sup_f, col) in enumerate(PARTS):
        path = ROOT / rel
        mesh = trimesh.load(str(path), force="mesh")
        vol_cm3 = abs(float(mesh.volume)) / 1000.0
        part_g = vol_cm3 * eff * PETG_CF_DENSITY
        supp_g = part_g * sup_f
        sub_g = (part_g + supp_g) * qty

        total_part_g += part_g * qty
        total_supp_g += supp_g * qty
        total_qty += qty

        print(f"{name:34s} | {qty:3d} | {vol_cm3:8.2f} | {infill:5d}% | {part_g:10.1f} | {supp_g:10.1f} | {sub_g:9.1f}")

        ax = fig.add_subplot(3, 4, idx + 1, projection="3d")
        render_mesh_ax(ax, mesh, col)
        ax.set_title(
            f"{name} (x{qty})\n"
            f"Infill: {infill}% ({walls} walls) | Part: {part_g:.0f}g + Supp: {supp_g:.0f}g\n"
            f"Subtotal ({qty}x): {sub_g:.0f} g",
            color="#f8fafc", fontsize=9.5, pad=6
        )

    # 12th panel: Grand Total Summary Card
    ax_sum = fig.add_subplot(3, 4, 12)
    ax_sum.set_facecolor("#0f172a")
    ax_sum.set_xticks([]); ax_sum.set_yticks([])
    for sp in ax_sum.spines.values():
        sp.set_edgecolor("#38bdf8"); sp.set_linewidth(1.5)

    grand_g = total_part_g + total_supp_g
    summary_txt = (
        f"GRAND TOTAL (PETG-CF)\n"
        f"--------------------------\n"
        f"Total Printed Parts: {total_qty} pcs\n\n"
        f"Net Parts Weight:   {total_part_g:,.0f} g\n"
        f"Support Material:   {total_supp_g:,.0f} g\n"
        f"--------------------------\n"
        f"Total Filament:     {grand_g:,.0f} g\n"
        f"                    ({grand_g/1000:.2f} kg)\n\n"
        f"Recommended Spools:\n"
        f"2 x 1 kg PETG-CF spools\n"
        f"(with ~{2000-grand_g:.0f} g spare)"
    )
    ax_sum.text(0.08, 0.5, summary_txt, color="#fde047", fontsize=11,
                fontfamily="monospace", va="center", ha="left")

    print("-" * 96)
    print(f"NET PARTS: {total_part_g:.1f} g | SUPPORTS: {total_supp_g:.1f} g | GRAND TOTAL: {grand_g:.1f} g ({grand_g/1000:.2f} kg)")

    plt.tight_layout(rect=[0.01, 0.01, 0.99, 0.94])
    plt.savefig(OUT_PNG, dpi=160, facecolor=fig.get_facecolor())
    print(f"Saved visual sheet: {OUT_PNG}")


if __name__ == "__main__":
    main()
