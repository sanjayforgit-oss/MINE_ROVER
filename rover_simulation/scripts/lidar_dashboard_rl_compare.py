"""
M.I.N.E.R.S. Live 3-Tab RL Traction vs Wheel-Encoder Mapping Dashboard
Displays:
  Tab 1: Side-by-Side Comparison (Original Tunnel + RL-Rectified Map vs Wheel-Encoder-Only Map)
  Tab 2: Original Tunnel + RL-Rectified Map (Model 2 Slip Gating + LiDAR SLAM)
  Tab 3: Wheel-Encoder-Only Map (Unrectified Slip Drift Error)
"""

import argparse
import json
import math
import socket
import tkinter as tk
from tkinter import ttk
import numpy as np

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.patches import Polygon, Rectangle

import os
import sys

project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if project_root not in sys.path:
    sys.path.insert(0, project_root)

from raspberry_pi.miners_slam.occupancy_grid import OccupancyGrid2D


class RLMapComparisonDashboard:
    def __init__(self, port: int = 9876):
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", self.port))
        self.sock.setblocking(False)

        self.env_initialized = False
        self.env_type = "real_mesh"
        self.wall_segments = np.empty((0, 2, 2), dtype=np.float32)
        self.obstacles = []
        self.mud_zones = []
        self.miner_pos_c = [27.0, 0.0, 0.4]
        self.miner_pos_b = [12.0, -8.5, 0.4]

        self.x_limits = (-2.5, 39.0)
        self.y_limits = (-12.5, 4.5)

        # Two independent occupancy grids: RL-rectified vs raw wheel-encoder
        self.occ_rl = OccupancyGrid2D(min_x=-3.0, max_x=40.0, min_y=-12.5, max_y=5.0, resolution=0.08)
        self.occ_enc = OccupancyGrid2D(min_x=-3.0, max_x=40.0, min_y=-12.5, max_y=5.0, resolution=0.08)

        self.lidar_angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)

        # RL-Rectified SLAM state
        self.rl_x, self.rl_y, self.rl_yaw = 0.0, 0.0, 0.0
        self.rl_route_x, self.rl_route_y = [], []
        self.rl_pts_x, self.rl_pts_y = [], []
        self.rl_live_x, self.rl_live_y = [], []

        # Raw Wheel-Encoder-Only state (unrectified)
        self.enc_x, self.enc_y, self.enc_yaw = 0.0, 0.0, 0.0
        self.enc_route_x, self.enc_route_y = [], []
        self.enc_pts_x, self.enc_pts_y = [], []
        self.enc_live_x, self.enc_live_y = [], []

        # Ground-truth state (for error calculation & reference trail)
        self.gt_x, self.gt_y, self.gt_yaw = 0.0, 0.0, 0.0
        self.gt_route_x, self.gt_route_y = [], []

        # Telemetry & metrics
        self.sim_time = 0.0
        self.speed = 0.0
        self.p_slip = 0.0
        self.encoder_frozen = False
        self.nav_state = "INITIALIZING"
        self.sim_complete = False
        self.dirty = False

        # Build Tk window
        self.root = tk.Tk()
        self.root.title("M.I.N.E.R.S. — RL Slip Rectification vs Wheel-Encoder Mapping")
        self.root.geometry("1120x740+780+40")
        self.root.configure(bg="#0f131a")

        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("TNotebook", background="#0f131a", borderwidth=0)
        style.configure(
            "TNotebook.Tab",
            background="#1e2633",
            foreground="#cbd5e1",
            padding=[14, 7],
            font=("Segoe UI", 10, "bold"),
        )
        style.map(
            "TNotebook.Tab",
            background=[("selected", "#2563eb")],
            foreground=[("selected", "#ffffff")],
        )

        self.status_var = tk.StringVar(
            value=f"Listening on UDP 127.0.0.1:{self.port} — waiting for RL simulation telemetry..."
        )
        status_bar = tk.Label(
            self.root,
            textvariable=self.status_var,
            bg="#161b24",
            fg="#e2e8f0",
            font=("Consolas", 10, "bold"),
            anchor="w",
            padx=12,
            pady=6,
        )
        status_bar.pack(side=tk.BOTTOM, fill=tk.X)

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        self.tab_both = tk.Frame(self.notebook, bg="#11161f")
        self.notebook.add(self.tab_both, text="  1. Side-by-Side: RL vs Wheel-Encoder  ")

        self.tab_rl = tk.Frame(self.notebook, bg="#11161f")
        self.notebook.add(self.tab_rl, text="  2. Original Map + RL-Rectified Map  ")

        self.tab_enc = tk.Frame(self.notebook, bg="#11161f")
        self.notebook.add(self.tab_enc, text="  3. Wheel-Encoder-Only Map (Slip Error)  ")

        self.views = []
        self._init_dual_figure(self.tab_both)
        self._init_single_figure(self.tab_rl, mode="rl")
        self._init_single_figure(self.tab_enc, mode="enc")

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _style_axis(self, ax, title: str):
        ax.set_facecolor("#0b0f17")
        ax.set_title(title, color="#f1f5f9", fontsize=10.5, fontweight="bold", pad=8)
        ax.set_xlabel("Tunnel X (meters)", color="#94a3b8", fontsize=9)
        ax.set_ylabel("Lateral Y (meters)", color="#94a3b8", fontsize=9)
        ax.tick_params(colors="#94a3b8", labelsize=8)
        for spine in ax.spines.values():
            spine.set_color("#334155")
        ax.grid(True, color="#1e293b", linestyle="--", linewidth=0.6, alpha=0.7)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlim(*self.x_limits)
        ax.set_ylim(*self.y_limits)

    def _create_panel_artists(self, ax, mode: str):
        artists = {"ax": ax, "mode": mode, "static_drawn": False, "static_artists": []}

        occ_grid = self.occ_rl if mode == "rl" else self.occ_enc
        prob_init = np.full((occ_grid.height_cells, occ_grid.width_cells), 0.5, dtype=np.float32)
        artists["occ_img"] = ax.imshow(
            prob_init,
            origin="lower",
            extent=[occ_grid.min_x, occ_grid.max_x, occ_grid.min_y, occ_grid.max_y],
            cmap="Blues" if mode == "rl" else "Oranges",
            vmin=0.0,
            vmax=1.0,
            alpha=0.22,
            zorder=1,
            aspect="auto",
        )

        hit_color = "#22d3ee" if mode == "rl" else "#fb7185"
        hit_label = "RL-Rectified LiDAR Walls" if mode == "rl" else "Encoder-Drifted LiDAR Walls"
        artists["mapped_scatter"] = ax.scatter(
            [], [], s=4.5, c=hit_color, alpha=0.80, label=hit_label, zorder=4
        )

        artists["live_scatter"] = ax.scatter(
            [], [], s=10.0, c="#34d399" if mode == "rl" else "#facc15",
            alpha=0.95, label="Live 360° Scan", zorder=5
        )

        artists["gt_line"], = ax.plot(
            [], [], color="#a3e635", linewidth=1.6, linestyle="--", alpha=0.85,
            label="True Rover Path (GT)", zorder=5
        )

        route_color = "#38bdf8" if mode == "rl" else "#f97316"
        route_label = "RL-SLAM Estimated Path" if mode == "rl" else "Raw Wheel-Encoder Path"
        artists["route_line"], = ax.plot(
            [], [], color=route_color, linewidth=2.2, label=route_label, zorder=6
        )

        artists["rover_poly"] = Polygon(
            [[0, 0], [0, 0], [0, 0], [0, 0]],
            closed=True,
            facecolor="#38bdf8" if mode == "rl" else "#f97316",
            edgecolor="#ffffff",
            linewidth=1.2,
            alpha=0.92,
            zorder=7,
        )
        ax.add_patch(artists["rover_poly"])

        artists["heading_line"], = ax.plot([], [], color="#ffffff", linewidth=2.0, zorder=8)

        artists["err_text"] = ax.text(
            0.015, 0.94, "",
            transform=ax.transAxes,
            color="#f8fafc",
            fontsize=9,
            fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.35", facecolor="#0f172a", edgecolor="#334155", alpha=0.88),
            zorder=9,
        )

        ax.legend(
            loc="upper right",
            facecolor="#0f172a",
            edgecolor="#334155",
            labelcolor="#e2e8f0",
            fontsize=7.5,
            framealpha=0.88,
        )
        return artists

    def _init_dual_figure(self, parent):
        fig = Figure(figsize=(12, 6.8), dpi=100, facecolor="#11161f")
        ax_rl = fig.add_subplot(2, 1, 1)
        ax_enc = fig.add_subplot(2, 1, 2)
        self._style_axis(ax_rl, "Original 3D Tunnel + RL-Rectified Map (Model 2 Slip Gating)")
        self._style_axis(ax_enc, "Original 3D Tunnel + Raw Wheel-Encoder Map (Unrectified Slip Error)")
        fig.tight_layout(pad=2.0)

        canvas = FigureCanvasTkAgg(fig, master=parent)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self.views.append({
            "fig": fig,
            "canvas": canvas,
            "tab": parent,
            "panels": [
                self._create_panel_artists(ax_rl, "rl"),
                self._create_panel_artists(ax_enc, "enc"),
            ],
        })

    def _init_single_figure(self, parent, mode: str):
        fig = Figure(figsize=(12, 6.8), dpi=100, facecolor="#11161f")
        ax = fig.add_subplot(1, 1, 1)
        title = (
            "Original 3D Tunnel + RL-Rectified Map (Model 2 Slip Gating + LiDAR SLAM)"
            if mode == "rl"
            else "Wheel-Encoder-Only Map (Unrectified Wheel-Slip Drift Error)"
        )
        self._style_axis(ax, title)
        fig.tight_layout(pad=2.0)

        canvas = FigureCanvasTkAgg(fig, master=parent)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self.views.append({
            "fig": fig,
            "canvas": canvas,
            "tab": parent,
            "panels": [self._create_panel_artists(ax, mode)],
        })

    def _draw_static_ground_truth(self, panel):
        if panel["static_drawn"] or not self.env_initialized:
            return
        ax = panel["ax"]

        for art in panel["static_artists"]:
            art.remove()
        panel["static_artists"].clear()

        wall_alpha = 0.90 if panel["mode"] == "rl" else 0.45
        for i, seg in enumerate(self.wall_segments):
            lbl = "Original 3D Tunnel Walls" if i == 0 else None
            line, = ax.plot(
                [seg[0][0], seg[1][0]],
                [seg[0][1], seg[1][1]],
                color="#94a3b8",
                linewidth=2.0,
                alpha=wall_alpha,
                label=lbl,
                zorder=2,
            )
            panel["static_artists"].append(line)

        for i, mz in enumerate(self.mud_zones):
            rect = Rectangle(
                (mz["x0"], mz["y0"]),
                mz["x1"] - mz["x0"],
                mz["y1"] - mz["y0"],
                facecolor="#78350f",
                edgecolor="#f59e0b",
                linewidth=1.0,
                linestyle=":",
                alpha=0.35,
                label="Mud / Slip Zone (mu=0.18)" if i == 0 else None,
                zorder=1,
            )
            ax.add_patch(rect)
            panel["static_artists"].append(rect)

        for i, obs in enumerate(self.obstacles):
            pos = obs["pos"]
            hx, hy = obs["hx"], obs["hy"]
            rect = Rectangle(
                (pos[0] - hx, pos[1] - hy),
                2.0 * hx,
                2.0 * hy,
                facecolor="#f97316",
                edgecolor="#fdba74",
                linewidth=1.1,
                alpha=0.45,
                label="3D Obstacles" if i == 0 else None,
                zorder=3,
            )
            ax.add_patch(rect)
            panel["static_artists"].append(rect)

        mc = Rectangle(
            (self.miner_pos_c[0] - 0.25, self.miner_pos_c[1] - 0.25),
            0.50, 0.50,
            facecolor="#22c55e", edgecolor="#bbf7d0", linewidth=1.4, alpha=0.85,
            label="Trapped Miner Target", zorder=3,
        )
        ax.add_patch(mc)
        panel["static_artists"].append(mc)

        ax.legend(
            loc="upper right",
            facecolor="#0f172a",
            edgecolor="#334155",
            labelcolor="#e2e8f0",
            fontsize=7.5,
            framealpha=0.88,
        )
        panel["static_drawn"] = True

    def _poll_udp(self):
        latest_scan = None
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)
            except BlockingIOError:
                break
            except Exception:
                break

            try:
                msg = json.loads(data.decode("utf-8"))
            except Exception:
                continue

            mtype = msg.get("type")
            if mtype == "env" and not self.env_initialized:
                self.env_type = msg.get("env_type", "real_mesh")
                self.wall_segments = np.array(msg.get("wall_segments", []), dtype=np.float32)
                self.obstacles = msg.get("obstacles", [])
                self.mud_zones = msg.get("mud_zones", [])
                self.miner_pos_c = msg.get("miner_pos_c", [27.0, 0.0, 0.4])
                self.miner_pos_b = msg.get("miner_pos_b", [12.0, -8.5, 0.4])
                self.x_limits = (-2.5, 39.0)
                self.y_limits = (-12.5, 4.5)
                self.occ_rl = OccupancyGrid2D(min_x=-3.0, max_x=40.0, min_y=-12.5, max_y=5.0, resolution=0.08)
                self.occ_enc = OccupancyGrid2D(min_x=-3.0, max_x=40.0, min_y=-12.5, max_y=5.0, resolution=0.08)
                self.env_initialized = True
                for v in self.views:
                    for p in v["panels"]:
                        p["ax"].set_xlim(*self.x_limits)
                        p["ax"].set_ylim(*self.y_limits)
                        occ = self.occ_rl if p["mode"] == "rl" else self.occ_enc
                        p["occ_img"].set_extent([occ.min_x, occ.max_x, occ.min_y, occ.max_y])
                        self._draw_static_ground_truth(p)
                self.dirty = True

            elif mtype == "scan":
                latest_scan = msg
                self.rl_x = float(msg.get("x_rl", msg.get("x", 0.0)))
                self.rl_y = float(msg.get("y_rl", msg.get("y", 0.0)))
                self.rl_yaw = float(msg.get("yaw_rl", msg.get("yaw", 0.0)))

                self.enc_x = float(msg.get("x_enc", self.rl_x))
                self.enc_y = float(msg.get("y_enc", self.rl_y))
                self.enc_yaw = float(msg.get("yaw_enc", self.rl_yaw))

                self.gt_x = float(msg.get("x_gt", self.rl_x))
                self.gt_y = float(msg.get("y_gt", self.rl_y))
                self.gt_yaw = float(msg.get("yaw_gt", self.rl_yaw))

                if not self.rl_route_x or math.hypot(self.rl_x - self.rl_route_x[-1], self.rl_y - self.rl_route_y[-1]) >= 0.06:
                    self.rl_route_x.append(self.rl_x)
                    self.rl_route_y.append(self.rl_y)

                if not self.enc_route_x or math.hypot(self.enc_x - self.enc_route_x[-1], self.enc_y - self.enc_route_y[-1]) >= 0.06:
                    self.enc_route_x.append(self.enc_x)
                    self.enc_route_y.append(self.enc_y)

                if not self.gt_route_x or math.hypot(self.gt_x - self.gt_route_x[-1], self.gt_y - self.gt_route_y[-1]) >= 0.06:
                    self.gt_route_x.append(self.gt_x)
                    self.gt_route_y.append(self.gt_y)

                ranges = np.array(msg.get("ranges", []), dtype=np.float32)
                if len(ranges) == 360:
                    valid = (ranges > 0.14) & (ranges < 7.90)

                    # 1) RL-Rectified map update
                    self.occ_rl.update_scan(self.rl_x, self.rl_y, self.rl_yaw, ranges, self.lidar_angles, max_lidar_range=8.0)
                    w_rl = self.rl_yaw + self.lidar_angles[valid]
                    hx_rl = self.rl_x + ranges[valid] * np.cos(w_rl)
                    hy_rl = self.rl_y + ranges[valid] * np.sin(w_rl)
                    self.rl_live_x = hx_rl.tolist()
                    self.rl_live_y = hy_rl.tolist()
                    if len(self.rl_pts_x) < 25000:
                        self.rl_pts_x.extend(hx_rl[::3].tolist())
                        self.rl_pts_y.extend(hy_rl[::3].tolist())

                    # 2) Raw Wheel-Encoder map update
                    self.occ_enc.update_scan(self.enc_x, self.enc_y, self.enc_yaw, ranges, self.lidar_angles, max_lidar_range=8.0)
                    w_enc = self.enc_yaw + self.lidar_angles[valid]
                    hx_enc = self.enc_x + ranges[valid] * np.cos(w_enc)
                    hy_enc = self.enc_y + ranges[valid] * np.sin(w_enc)
                    self.enc_live_x = hx_enc.tolist()
                    self.enc_live_y = hy_enc.tolist()
                    if len(self.enc_pts_x) < 25000:
                        self.enc_pts_x.extend(hx_enc[::3].tolist())
                        self.enc_pts_y.extend(hy_enc[::3].tolist())

                self.sim_time = float(msg.get("sim_time", 0.0))
                self.speed = float(msg.get("speed", 0.0))
                self.p_slip = float(msg.get("p_slip", 0.0))
                self.encoder_frozen = bool(msg.get("encoder_frozen", False))
                self.nav_state = str(msg.get("state", "RUNNING"))
                self.dirty = True

            elif mtype == "complete":
                self.sim_complete = True
                self.dirty = True

        if latest_scan is not None:
            self.dirty = True

    def _rover_footprint_corners(self, x: float, y: float, yaw: float):
        hx, hy = 0.36, 0.29
        c, s = math.cos(yaw), math.sin(yaw)
        local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        return [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in local]

    def _render_active_view(self):
        if not self.dirty:
            return
        self.dirty = False

        rl_err = math.hypot(self.rl_x - self.gt_x, self.rl_y - self.gt_y)
        enc_err = math.hypot(self.enc_x - self.gt_x, self.enc_y - self.gt_y)
        freeze_lbl = "FROZEN (SLIP GATED)" if self.encoder_frozen else "ACTIVE"
        done_tag = " [COMPLETE]" if self.sim_complete else ""

        self.status_var.set(
            f"T={self.sim_time:5.1f}s | GT=({self.gt_x:5.2f},{self.gt_y:5.2f})m | "
            f"RL Err={rl_err:4.2f}m | Enc Drift={enc_err:4.2f}m | "
            f"p_slip={self.p_slip:4.2f} | Enc={freeze_lbl} | {self.nav_state}{done_tag}"
        )

        selected_tab = self.notebook.select()
        prob_rl = self.occ_rl.get_probability_grid().T
        prob_enc = self.occ_enc.get_probability_grid().T

        rl_mapped_xy = np.column_stack([self.rl_pts_x, self.rl_pts_y]) if self.rl_pts_x else np.empty((0, 2))
        rl_live_xy = np.column_stack([self.rl_live_x, self.rl_live_y]) if self.rl_live_x else np.empty((0, 2))

        enc_mapped_xy = np.column_stack([self.enc_pts_x, self.enc_pts_y]) if self.enc_pts_x else np.empty((0, 2))
        enc_live_xy = np.column_stack([self.enc_live_x, self.enc_live_y]) if self.enc_live_x else np.empty((0, 2))

        for v in self.views:
            if str(v["tab"]) != selected_tab:
                continue
            for p in v["panels"]:
                if p["mode"] == "rl":
                    p["occ_img"].set_data(prob_rl)
                    p["mapped_scatter"].set_offsets(rl_mapped_xy)
                    p["live_scatter"].set_offsets(rl_live_xy)
                    p["gt_line"].set_data(self.gt_route_x, self.gt_route_y)
                    p["route_line"].set_data(self.rl_route_x, self.rl_route_y)
                    p["rover_poly"].set_xy(self._rover_footprint_corners(self.rl_x, self.rl_y, self.rl_yaw))
                    p["heading_line"].set_data(
                        [self.rl_x, self.rl_x + 0.65 * math.cos(self.rl_yaw)],
                        [self.rl_y, self.rl_y + 0.65 * math.sin(self.rl_yaw)],
                    )
                    p["err_text"].set_text(
                        f"RL-Rectified Map Error: {rl_err:.2f} m  |  p_slip={self.p_slip:.2f}  |  Encoder: {freeze_lbl}"
                    )
                else:
                    p["occ_img"].set_data(prob_enc)
                    p["mapped_scatter"].set_offsets(enc_mapped_xy)
                    p["live_scatter"].set_offsets(enc_live_xy)
                    p["gt_line"].set_data(self.gt_route_x, self.gt_route_y)
                    p["route_line"].set_data(self.enc_route_x, self.enc_route_y)
                    p["rover_poly"].set_xy(self._rover_footprint_corners(self.enc_x, self.enc_y, self.enc_yaw))
                    p["heading_line"].set_data(
                        [self.enc_x, self.enc_x + 0.65 * math.cos(self.enc_yaw)],
                        [self.enc_y, self.enc_y + 0.65 * math.sin(self.enc_yaw)],
                    )
                    p["err_text"].set_text(
                        f"Raw Wheel-Encoder Drift Error: {enc_err:.2f} m  (Unrectified Slip Accumulation)"
                    )
            v["canvas"].draw_idle()

    def _tick(self):
        self._poll_udp()
        self._render_active_view()
        self.root.after(50, self._tick)

    def _on_close(self):
        try:
            self.sock.close()
        except Exception:
            pass
        self.root.destroy()

    def run(self):
        self.root.after(50, self._tick)
        self.root.mainloop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. RL vs Wheel-Encoder Mapping Dashboard")
    parser.add_argument("--port", type=int, default=9876, help="UDP port for telemetry")
    args = parser.parse_args()
    dash = RLMapComparisonDashboard(port=args.port)
    dash.run()
