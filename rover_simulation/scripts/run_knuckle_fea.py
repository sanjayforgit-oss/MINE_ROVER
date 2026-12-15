"""3D Linear-Static Tetrahedral FEA Stress Test on Reinforced C-Knuckle (10kg Rover, 50N Up + 15N Lateral)."""

from pathlib import Path
import numpy as np
import trimesh
from scipy.spatial import Delaunay
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

STL_PATH = Path(r"e:\miners\rover_simulation\3d_print_models\steel_frame_body\c_steering_knuckle_reinforced.stl")
OUT_PNG  = Path(r"e:\miners\rover_simulation\3d_print_models\steel_frame_body\c_knuckle_fea_stress.png")

# Material: Plain PETG (MPa, mm, N)
E_MPA = 2100.0
NU    = 0.38
SIGMA_Y_PETG = 45.0
SIGMA_Y_PLA  = 60.0

# Load: 10kg rover -> 16.4N static/wheel -> 3x safety rock-drop = 50N Up (+Z) + 15N Lateral (+Y)
FORCE_VEC = np.array([0.0, 15.0, 50.0])


def build_constitutive(E: float, nu: float) -> np.ndarray:
    lam = E * nu / ((1.0 + nu) * (1.0 - 2.0 * nu))
    mu  = E / (2.0 * (1.0 + nu))
    D = np.zeros((6, 6))
    D[:3, :3] = lam
    D[0, 0] = D[1, 1] = D[2, 2] = lam + 2.0 * mu
    D[3, 3] = D[4, 4] = D[5, 5] = mu
    return D


def mesh_stl_volume(mesh: trimesh.Trimesh, h_mm: float):
    # Surface + regular interior grid points
    surf_pts, _ = trimesh.sample.sample_surface_even(mesh, count=int(18000 / (h_mm / 4.0) ** 1.4))
    bmin, bmax = mesh.bounds
    xs = np.arange(bmin[0] + h_mm * 0.5, bmax[0], h_mm)
    ys = np.arange(bmin[1] + h_mm * 0.5, bmax[1], h_mm)
    zs = np.arange(bmin[2] + h_mm * 0.5, bmax[2], h_mm)
    gx, gy, gz = np.meshgrid(xs, ys, zs, indexing="ij")
    grid_pts = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])
    inside = mesh.contains(grid_pts)
    pts = np.vstack([surf_pts, grid_pts[inside]])

    tet = Delaunay(pts)
    simplices = tet.simplices
    centroids = pts[simplices].mean(axis=1)
    keep = mesh.contains(centroids)
    tets = simplices[keep]

    # Prune unused nodes
    used, inv = np.unique(tets, return_inverse=True)
    nodes = pts[used]
    tets = inv.reshape(-1, 4)
    return nodes, tets


def solve_fea(nodes: np.ndarray, tets: np.ndarray):
    n_nodes = len(nodes)
    n_tets = len(tets)
    D = build_constitutive(E_MPA, NU)

    p0 = nodes[tets[:, 0]]
    p1 = nodes[tets[:, 1]]
    p2 = nodes[tets[:, 2]]
    p3 = nodes[tets[:, 3]]

    # Jacobian of each tet
    J = np.stack([p1 - p0, p2 - p0, p3 - p0], axis=-1)  # (N, 3, 3)
    detJ = np.linalg.det(J)
    valid = np.abs(detJ) > 1e-4
    tets = tets[valid]
    J = J[valid]
    detJ = detJ[valid]
    vols = np.abs(detJ) / 6.0
    n_tets = len(tets)

    # Shape function gradients in reference coords: [-1,-1,-1], [1,0,0], [0,1,0], [0,0,1]
    dN_ref = np.array([[-1.0, 1.0, 0.0, 0.0],
                       [-1.0, 0.0, 1.0, 0.0],
                       [-1.0, 0.0, 0.0, 1.0]])  # (3, 4)
    invJT = np.linalg.inv(J).transpose(0, 2, 1)  # (N, 3, 3)
    dN = np.einsum("nij,jk->nik", invJT, dN_ref)  # (N, 3, 4)

    # Assemble B matrices (N, 6, 12)
    B = np.zeros((n_tets, 6, 12))
    for a in range(4):
        c = 3 * a
        B[:, 0, c]     = dN[:, 0, a]
        B[:, 1, c + 1] = dN[:, 1, a]
        B[:, 2, c + 2] = dN[:, 2, a]
        B[:, 3, c]     = dN[:, 1, a]; B[:, 3, c + 1] = dN[:, 0, a]
        B[:, 4, c + 1] = dN[:, 2, a]; B[:, 4, c + 2] = dN[:, 1, a]
        B[:, 5, c]     = dN[:, 2, a]; B[:, 5, c + 2] = dN[:, 0, a]

    # Element stiffness Ke = vol * B^T D B
    DB = np.einsum("ij,njk->nik", D, B)
    Ke = np.einsum("n,nji,njk->nik", vols, B, DB)  # (N, 12, 12)

    dof_ids = np.zeros((n_tets, 12), dtype=np.int32)
    for a in range(4):
        dof_ids[:, 3 * a]     = 3 * tets[:, a]
        dof_ids[:, 3 * a + 1] = 3 * tets[:, a] + 1
        dof_ids[:, 3 * a + 2] = 3 * tets[:, a] + 2

    rows = np.repeat(dof_ids, 12, axis=1).ravel()
    cols = np.tile(dof_ids, (1, 12)).ravel()
    K = coo_matrix((Ke.ravel(), (rows, cols)), shape=(3 * n_nodes, 3 * n_nodes)).tocsr()

    # Boundary Conditions:
    # 1. Fixed: Top 25T horn boss (Z > 30, r_xy < 14) + Bottom M8 kingpin boss (-38 < Z < -20, r_xy < 12)
    r_xy = np.hypot(nodes[:, 0], nodes[:, 1])
    fix_top = (nodes[:, 2] > 30.0) & (r_xy < 14.0)
    fix_bot = (nodes[:, 2] > -38.0) & (nodes[:, 2] < -20.0) & (r_xy < 12.0)
    fix_nodes = np.where(fix_top | fix_bot)[0]

    # 2. Load: Motor collar bore at (0, -21, -125) -> nodes within r_xz < 10 around (0, -125) on flange Y in [-26, -16]
    r_motor = np.hypot(nodes[:, 0], nodes[:, 2] + 125.0)
    load_nodes = np.where((r_motor < 10.5) & (nodes[:, 1] > -26.5) & (nodes[:, 1] < -16.0))[0]

    f = np.zeros(3 * n_nodes)
    for idx in load_nodes:
        f[3 * idx:3 * idx + 3] += FORCE_VEC / len(load_nodes)

    fix_dofs = np.concatenate([3 * fix_nodes, 3 * fix_nodes + 1, 3 * fix_nodes + 2])
    free_mask = np.ones(3 * n_nodes, dtype=bool)
    free_mask[fix_dofs] = False
    free_dofs = np.where(free_mask)[0]

    u = np.zeros(3 * n_nodes)
    u[free_dofs] = spsolve(K[free_dofs, :][:, free_dofs], f[free_dofs])

    # Reaction equilibrium check (sum X, Y, Z reactions separately!)
    R = K @ u - f
    R_fix_xyz = np.array([
        R[3 * fix_nodes].sum(),
        R[3 * fix_nodes + 1].sum(),
        R[3 * fix_nodes + 2].sum(),
    ])
    eq_err = 100.0 * np.linalg.norm(R_fix_xyz + FORCE_VEC) / np.linalg.norm(FORCE_VEC)

    # Element stress
    u_el = u[dof_ids]  # (N, 12)
    strain = np.einsum("nij,nj->ni", B, u_el)
    stress = np.einsum("ij,nj->ni", D, strain)  # sx, sy, sz, txy, tyz, txz
    sx, sy, sz, txy, tyz, txz = [stress[:, i] for i in range(6)]
    vm = np.sqrt(0.5 * ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2 + 6.0 * (txy ** 2 + tyz ** 2 + txz ** 2)))

    disp_mag = np.linalg.norm(u.reshape(-1, 3), axis=1)
    return disp_mag, vm, eq_err, nodes, tets


def main():
    mesh = trimesh.load(str(STL_PATH), force="mesh")
    print("Hand Calc Estimate (50N Up + 15N Lateral, PETG E=2100 MPa):")
    print("  Nominal Spine/Flange Stress ~ 2 - 10 MPa | Deflection ~ 0.10 - 0.35 mm")
    print("-" * 72)

    results = []
    for h in [5.5, 4.5]:
        nodes, tets = mesh_stl_volume(mesh, h)
        disp, vm, eq_err, nodes_u, tets_u = solve_fea(nodes, tets)
        d_max = disp.max()
        vm_p99 = np.percentile(vm, 99)
        vm_max = vm.max()
        sf_petg = SIGMA_Y_PETG / vm_p99
        sf_pla  = SIGMA_Y_PLA / vm_p99
        print(f"Mesh h={h:.1f}mm | Nodes={len(nodes_u):5d} Tets={len(tets_u):6d} | "
              f"MaxDisp={d_max:.3f}mm | VM(p99)={vm_p99:.2f} MPa | VM(max)={vm_max:.2f} MPa | "
              f"EqErr={eq_err:.3f}% | SF(PETG)={sf_petg:.2f}x | SF(PLA+)={sf_pla:.2f}x")
        results.append((h, d_max, vm_p99, vm_max, nodes_u, tets_u, disp, vm))

    _, d1, vm1, _, _, _, _, _ = results[0]
    _, d2, vm2, _, nodes_f, tets_f, disp_f, vm_f = results[1]
    print("-" * 72)
    print(f"Convergence (5.5mm -> 4.0mm): dDisp = {abs(d2-d1)/d2*100:.2f}%, dVM(p99) = {abs(vm2-vm1)/vm2*100:.2f}%")

    # Map element VM stress to nodes for plotting
    node_vm = np.zeros(len(nodes_f))
    node_cnt = np.zeros(len(nodes_f))
    for k in range(4):
        np.add.at(node_vm, tets_f[:, k], vm_f)
        np.add.at(node_cnt, tets_f[:, k], 1)
    node_vm /= np.maximum(1, node_cnt)

    fig = plt.figure(figsize=(13, 6.5), facecolor="#0b1120")
    fig.suptitle(f"Reinforced C-Knuckle FEA Stress Test (10kg Rover, 50N Up + 15N Side | PETG Yield = 45 MPa)",
                 color="#38bdf8", fontsize=13.5, fontweight="bold")

    ax1 = fig.add_subplot(1, 2, 1, projection="3d")
    ax1.set_facecolor("#0f172a")
    sc1 = ax1.scatter(nodes_f[:, 0], nodes_f[:, 1], nodes_f[:, 2], c=np.clip(node_vm, 0, vm2 * 1.15),
                      cmap="turbo", s=4, alpha=0.85)
    ax1.set_title(f"Von Mises Stress (MPa)\np99 = {vm2:.2f} MPa (PETG SF = {SIGMA_Y_PETG/vm2:.1f}x)", color="#f8fafc", fontsize=10.5)
    ax1.view_init(elev=18, azim=38); ax1.set_axis_off()
    cb1 = plt.colorbar(sc1, ax=ax1, shrink=0.7); cb1.ax.yaxis.set_tick_params(color="#cbd5e1")
    plt.setp(plt.getp(cb1.ax.axes, "yticklabels"), color="#cbd5e1")

    ax2 = fig.add_subplot(1, 2, 2, projection="3d")
    ax2.set_facecolor("#0f172a")
    sc2 = ax2.scatter(nodes_f[:, 0], nodes_f[:, 1], nodes_f[:, 2], c=disp_f, cmap="viridis", s=4, alpha=0.85)
    ax2.set_title(f"Total Deflection (mm)\nMax = {d2:.3f} mm at Motor Bore", color="#f8fafc", fontsize=10.5)
    ax2.view_init(elev=18, azim=38); ax2.set_axis_off()
    cb2 = plt.colorbar(sc2, ax=ax2, shrink=0.7); cb2.ax.yaxis.set_tick_params(color="#cbd5e1")
    plt.setp(plt.getp(cb2.ax.axes, "yticklabels"), color="#cbd5e1")

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    plt.savefig(OUT_PNG, dpi=160, facecolor=fig.get_facecolor())
    print(f"Saved FEA contour plot: {OUT_PNG}")


if __name__ == "__main__":
    main()
