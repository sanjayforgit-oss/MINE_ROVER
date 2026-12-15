"""Generate CalculiX (.inp) FEA jobs and solve them with PrePoMax's ccx_dynamic.exe (v2.22)."""

import subprocess
from pathlib import Path
import numpy as np
import trimesh
from scipy.spatial import Delaunay

OUT_DIR = Path(r"e:\miners\rover_simulation\fea_prepomax")
OUT_DIR.mkdir(parents=True, exist_ok=True)
CCX_EXE = Path(r"E:\prepromax\PrePoMax v3.0.1 dev\Solver\ccx_dynamic.exe")

KNUCKLE_STL = Path(r"e:\miners\rover_simulation\3d_print_models\steel_frame_body\c_steering_knuckle_reinforced.stl")
SADDLE_STL  = Path(r"e:\miners\rover_simulation\3d_print_models\steel_frame_body\servo_saddle_front_7p5deg.stl")


def mesh_stl_clean(stl_path: Path, h_mm: float = 5.0):
    mesh = trimesh.load(str(stl_path), force="mesh")
    surf_pts, _ = trimesh.sample.sample_surface_even(mesh, count=14000)
    bmin, bmax = mesh.bounds
    xs = np.arange(bmin[0] + h_mm * 0.5, bmax[0], h_mm)
    ys = np.arange(bmin[1] + h_mm * 0.5, bmax[1], h_mm)
    zs = np.arange(bmin[2] + h_mm * 0.5, bmax[2], h_mm)
    gx, gy, gz = np.meshgrid(xs, ys, zs, indexing="ij")
    grid_pts = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])
    pts = np.vstack([surf_pts, grid_pts[mesh.contains(grid_pts)]])

    tet = Delaunay(pts)
    simplices = tet.simplices
    centroids = pts[simplices].mean(axis=1)
    tets = simplices[mesh.contains(centroids)]

    # Ensure positive Jacobian orientation & filter degenerate slivers
    p0, p1, p2, p3 = pts[tets[:, 0]], pts[tets[:, 1]], pts[tets[:, 2]], pts[tets[:, 3]]
    det = np.einsum("ij,ij->i", np.cross(p1 - p0, p2 - p0), p3 - p0)
    flip = det < 0
    tets[flip, 1], tets[flip, 2] = tets[flip, 2].copy(), tets[flip, 1].copy()
    keep = np.abs(det) > 1e-2
    tets = tets[keep]

    used, inv = np.unique(tets, return_inverse=True)
    nodes = pts[used]
    tets = inv.reshape(-1, 4)
    return nodes, tets


def write_inp(inp_path: Path, nodes: np.ndarray, tets: np.ndarray, fix_nodes: np.ndarray, load_nodes: np.ndarray, force_xyz):
    fx, fy, fz = [v / len(load_nodes) for v in force_xyz]
    lines = [
        "*HEADING",
        f"M.I.N.E.R.S. Rover 10.7kg Rock/Step Impact FEA ({inp_path.stem})",
        "*NODE, NSET=NALL",
    ]
    for i, (x, y, z) in enumerate(nodes, 1):
        lines.append(f"{i}, {x:.4f}, {y:.4f}, {z:.4f}")

    lines.append("*ELEMENT, TYPE=C3D4, ELSET=EALL")
    for e, (n1, n2, n3, n4) in enumerate(tets, 1):
        lines.append(f"{e}, {n1+1}, {n2+1}, {n3+1}, {n4+1}")

    lines.extend([
        "*MATERIAL, NAME=PETG_PRINTED",
        "*ELASTIC",
        "2100.0, 0.38",
        "*DENSITY",
        "1.27e-9",
        "*SOLID SECTION, ELSET=EALL, MATERIAL=PETG_PRINTED",
        "*NSET, NSET=NFIX",
    ])
    for n in fix_nodes:
        lines.append(f"{n+1},")

    lines.extend([
        "*STEP, NLGEOM=NO",
        "*STATIC",
        "*BOUNDARY",
        "NFIX, 1, 3, 0.0",
        "*CLOAD",
    ])
    for n in load_nodes:
        lines.append(f"{n+1}, 1, {fx:.5f}")
        lines.append(f"{n+1}, 2, {fy:.5f}")
        lines.append(f"{n+1}, 3, {fz:.5f}")

    lines.extend([
        "*NODE FILE",
        "U",
        "*EL FILE",
        "S",
        "*NODE PRINT, NSET=NALL",
        "U",
        "*EL PRINT, ELSET=EALL",
        "S",
        "*END STEP",
    ])
    inp_path.write_text("\n".join(lines), encoding="ascii")


def parse_frd(frd_path: Path):
    max_u = 0.0
    vm_list = []
    mode = None
    with frd_path.open("r", errors="ignore") as f:
        for line in f:
            if line.startswith(" -4  DISP"):
                mode = "DISP"
            elif line.startswith(" -4  STRESS"):
                mode = "STRESS"
            elif line.startswith(" -3"):
                mode = None
            elif line.startswith(" -1") and mode == "DISP":
                try:
                    ux = float(line[13:25]); uy = float(line[25:37]); uz = float(line[37:49])
                    max_u = max(max_u, (ux*ux + uy*uy + uz*uz) ** 0.5)
                except ValueError:
                    pass
            elif line.startswith(" -1") and mode == "STRESS":
                try:
                    sx = float(line[13:25]); sy = float(line[25:37]); sz = float(line[37:49])
                    sxy = float(line[49:61]); syz = float(line[61:73]); szx = float(line[73:85])
                    vm = (0.5 * ((sx-sy)**2 + (sy-sz)**2 + (sz-sx)**2 + 6*(sxy**2 + syz**2 + szx**2))) ** 0.5
                    vm_list.append(vm)
                except ValueError:
                    pass
    vm_arr = np.array(vm_list) if vm_list else np.array([0.0])
    return max_u, float(np.percentile(vm_arr, 99)), float(vm_arr.max())


def run_case(name: str, stl_path: Path, fix_fn, load_fn, force_xyz):
    print(f"\n--- Building & Solving {name} via CalculiX (ccx_dynamic.exe) ---")
    nodes, tets = mesh_stl_clean(stl_path, h_mm=5.0)
    fix_nodes = np.where(fix_fn(nodes))[0]
    load_nodes = np.where(load_fn(nodes))[0]
    print(f"Mesh: {len(nodes)} nodes, {len(tets)} C3D4 tets | Fix={len(fix_nodes)} nodes | Load={len(load_nodes)} nodes")

    inp = OUT_DIR / f"{name}.inp"
    write_inp(inp, nodes, tets, fix_nodes, load_nodes, force_xyz)

    res = subprocess.run([str(CCX_EXE), name], cwd=str(OUT_DIR), capture_output=True, text=True)
    if res.returncode != 0:
        print("CCX ERROR:", res.stdout[-500:], res.stderr[-500:])
        return

    frd = OUT_DIR / f"{name}.frd"
    max_u, vm_p99, vm_max = parse_frd(frd)
    sf_petg_z = 24.0 / max(vm_p99, 1e-6)
    sf_pla_z  = 28.0 / max(vm_p99, 1e-6)
    verdict = "PASS (Safe)" if sf_petg_z >= 1.5 else "FAIL (Needs Reinforcement)"
    print(f"RESULTS ({name}): MaxDisp={max_u:.3f} mm | VM(p99)={vm_p99:.2f} MPa | VM(max)={vm_max:.2f} MPa")
    print(f"  PETG Z-Layer SF (24 MPa): {sf_petg_z:.2f}x | PLA+ Z-Layer SF (28 MPa): {sf_pla_z:.2f}x -> {verdict}")
    print(f"  PrePoMax 3D Result File: {frd}")


def main():
    # 1. Reinforced C-Knuckle under Hard Rock Drop (Fx=-55N, Fy=+20N, Fz=+65N)
    run_case(
        "knuckle_rock_impact",
        KNUCKLE_STL,
        fix_fn=lambda n: ((n[:, 2] > 37.5) & (np.hypot(n[:, 0], n[:, 1]) < 15.0)) |
                         ((n[:, 2] > -38.0) & (n[:, 2] < -21.0) & (np.hypot(n[:, 0], n[:, 1]) < 13.0)),
        load_fn=lambda n: (np.hypot(n[:, 0], n[:, 2] + 125.0) < 11.0) & (n[:, 1] > -26.0) & (n[:, 1] < -16.0),
        force_xyz=(-55.0, 20.0, 65.0),
    )

    # 2. Reinforced Front Servo Saddle under same Hard Rock Drop at 608ZZ bearing pocket
    run_case(
        "saddle_rock_impact",
        SADDLE_STL,
        fix_fn=lambda n: n[:, 0] < -45.0,
        load_fn=lambda n: (n[:, 2] < -14.0) & (np.hypot(n[:, 0], n[:, 1]) < 12.5),
        force_xyz=(-55.0, 20.0, 65.0),
    )


if __name__ == "__main__":
    main()
