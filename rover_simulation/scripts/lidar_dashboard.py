"""
M.I.N.E.R.S. Live 2D Top-View LiDAR Mapping & Ground-Truth Comparison Dashboard
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)

Displays two synchronized Top-View 2D maps:
  1. Raw LiDAR Map: Pure LiDAR point cloud, occupancy grid, live 360° scan rays, and mapped rover route.
  2. 3D Tunnel Map + LiDAR Overlay: Top-view projection of the actual 3D mine tunnel walls,
     obstacles, and trapped miner targets with the LiDAR map and rover route overlayed on top
     for direct visual accuracy comparison.
"""

import os
import sys
import json
import math
import time
import socket
import argparse
import numpy as np
import tkinter as tk
from tkinter import ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.patches import Rectangle, Polygon

project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if project_root not in sys.path:
    sys.path.insert(0, project_root)

from raspberry_pi.miners_slam.occupancy_grid import OccupancyGrid2D


class LidarMappingDashboard:
    def __init__(self, port: int = 9875):
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", self.port))
        self.sock.setblocking(False)

        # Static 3D environment top-view geometry
        self.env_initialized = False
        self.env_type = "real_mesh"
        self.wall_segments = np.zeros((0, 2, 2), dtype=np.float32)
        self.obstacles = []
        self.miner_pos_c = [27.0, 0.0, 0.4]
        self.miner_pos_b = [12.0, -8.5, 0.4]
        self.x_limits = (-2.5, 39.0)
        self.y_limits = (-4.2, 4.2)

        # Accumulated LiDAR mapping state
        self.occ_grid = OccupancyGrid2D(
            min_x=-3.0, max_x=40.0, min_y=-5.0, max_y=5.0, resolution=0.08
        )
        self.lidar_angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        self.mapped_points_x = []
        self.mapped_points_y = []
        self.route_x = []
        self.route_y = []
        self.gas_markers_x = []
        self.gas_markers_y = []
        self.gas_markers_info = []
        self.latest_scan_pts_x = []
        self.latest_scan_pts_y = []
        self.rover_x = 0.0
        self.rover_y = 0.0
        self.rover_yaw = 0.0
        self.sim_time = 0.0
        self.speed = 0.0
        self.nav_state = "WAITING_FOR_SIM"
        self.sim_complete = False
        self.dirty = False

        self._build_ui()

    def _build_ui(self):
        self.root = tk.Tk()
        self.root.title("M.I.N.E.R.S. — 2D Top-View LiDAR Mapping & 3D Tunnel Comparison Dashboard")
        self.root.geometry("1460x760")
        self.root.configure(bg="#11161f")

        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TNotebook", background="#11161f", borderwidth=0)
        style.configure("TNotebook.Tab", background="#1e2736", foreground="#cbd5e1", padding=[14, 6], font=("Segoe UI", 10, "bold"))
        style.map("TNotebook.Tab", background=[("selected", "#0ea5e9")], foreground=[("selected", "#ffffff")])

        # Top telemetry bar
        top_bar = tk.Frame(self.root, bg="#18202c", height=42, padx=12, pady=6)
        top_bar.pack(fill=tk.X, side=tk.TOP)

        self.status_var = tk.StringVar(value="Waiting for simulation telemetry on UDP 127.0.0.1:9875...")
        status_lbl = tk.Label(
            top_bar,
            textvariable=self.status_var,
            bg="#18202c",
            fg="#38bdf8",
            font=("Consolas", 10, "bold"),
            anchor="w",
        )
        status_lbl.pack(fill=tk.X)

        # Notebook tabs
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        # Tab 1: Dual Side-by-Side Comparison
        self.tab_both = tk.Frame(self.notebook, bg="#11161f")
        self.notebook.add(self.tab_both, text="  Side-by-Side Top View Comparison  ")

        # Tab 2: Raw LiDAR Map
        self.tab_raw = tk.Frame(self.notebook, bg="#11161f")
        self.notebook.add(self.tab_raw, text="  Dashboard 1: Raw LiDAR Map  ")

        # Tab 3: Overlayed 3D Tunnel + LiDAR Map
        self.tab_overlay = tk.Frame(self.notebook, bg="#11161f")
        self.notebook.add(self.tab_overlay, text="  Dashboard 2: 3D Tunnel + LiDAR Overlay  ")

        # Build Matplotlib figures
        self.views = []
        self._init_dual_figure(self.tab_both)
        self._init_single_figure(self.tab_raw, mode="raw")
        self._init_single_figure(self.tab_overlay, mode="overlay")

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _style_axis(self, ax, title: str):
        ax.set_facecolor("#0b0f17")
        ax.set_title(title, color="#f1f5f9", fontsize=11, fontweight="bold", pad=8)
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
        """Creates reusable matplotlib artists for either 'raw' or 'overlay' top-view map."""
        artists = {"ax": ax, "mode": mode, "static_drawn": False, "static_artists": []}

        # Occupancy grid heatmap (subtle background for explored free/occupied cells)
        prob_init = np.full((self.occ_grid.height_cells, self.occ_grid.width_cells), 0.5, dtype=np.float32)
        artists["occ_img"] = ax.imshow(
            prob_init,
            origin="lower",
            extent=[self.occ_grid.min_x, self.occ_grid.max_x, self.occ_grid.min_y, self.occ_grid.max_y],
            cmap="bone_r" if mode == "raw" else "Blues",
            vmin=0.0,
            vmax=1.0,
            alpha=0.35 if mode == "raw" else 0.18,
            zorder=1,
            aspect="auto",
        )

        # Accumulated LiDAR hit points
        hit_color = "#22d3ee" if mode == "raw" else "#f43f5e"
        artists["mapped_scatter"] = ax.scatter(
            [], [], s=4.0, c=hit_color, alpha=0.82 if mode == "raw" else 0.72,
            label="LiDAR Mapped Hits", zorder=4
        )

        # Live current scan points
        artists["live_scatter"] = ax.scatter(
            [], [], s=10.0, c="#34d399" if mode == "raw" else "#38bdf8",
            alpha=0.95, label="Live 360° Scan", zorder=5
        )

        # Mapped rover route
        artists["route_line"], = ax.plot(
            [], [], color="#facc15", linewidth=2.0, label="Rover Route", zorder=6
        )

        # Gas hazard markers (CH4 / O2 pockets marked by MARK_AND_CONTINUE)
        artists["gas_scatter"] = ax.scatter(
            [], [], s=75.0, marker="D", c="#ef4444", edgecolors="#fef08a", linewidths=1.2,
            label="Gas Hazard Marker", zorder=7
        )

        # Rover chassis footprint polygon (0.72m x 0.58m) + heading arrow
        artists["rover_poly"] = Polygon(
            [[0, 0], [0, 0], [0, 0], [0, 0]],
            closed=True, facecolor="#38bdf8", edgecolor="#ffffff", linewidth=1.2, alpha=0.9, zorder=7
        )
        ax.add_patch(artists["rover_poly"])

        artists["heading_line"], = ax.plot(
            [], [], color="#ffffff", linewidth=2.2, zorder=8
        )

        ax.legend(
            loc="upper right",
            facecolor="#0f172a",
            edgecolor="#334155",
            labelcolor="#e2e8f0",
            fontsize=8,
            framealpha=0.88,
        )
        return artists

    def _init_dual_figure(self, parent):
        fig = Figure(figsize=(14, 6.2), dpi=100, facecolor="#11161f")
        ax_raw = fig.add_subplot(2, 1, 1)
        ax_ovl = fig.add_subplot(2, 1, 2)
        self._style_axis(ax_raw, "Dashboard 1 — Raw LiDAR Map (Top View: Point Cloud + Occupancy + Route)")
        self._style_axis(ax_ovl, "Dashboard 2 — 3D Tunnel Map + LiDAR Overlay (Top View Comparison)")
        fig.tight_layout(pad=2.0)

        canvas = FigureCanvasTkAgg(fig, master=parent)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self.views.append({
            "fig": fig,
            "canvas": canvas,
            "tab": parent,
            "panels": [
                self._create_panel_artists(ax_raw, "raw"),
                self._create_panel_artists(ax_ovl, "overlay"),
            ],
        })

    def _init_single_figure(self, parent, mode: str):
        fig = Figure(figsize=(14, 6.2), dpi=100, facecolor="#11161f")
        ax = fig.add_subplot(1, 1, 1)
        title = (
            "Dashboard 1 — Raw LiDAR Map (Top View: Point Cloud + Occupancy + Route)"
            if mode == "raw"
            else "Dashboard 2 — 3D Tunnel Map + LiDAR Overlay (Top View Comparison)"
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
        """Draws the actual 3D tunnel top-view walls, obstacles, and miner beacons on overlay panels."""
        if panel["mode"] != "overlay" or panel["static_drawn"] or not self.env_initialized:
            return
        ax = panel["ax"]

        # Remove any old static artists
        for art in panel["static_artists"]:
            art.remove()
        panel["static_artists"].clear()

        # 1. Actual 3D tunnel wall cross-section segments
        for i, seg in enumerate(self.wall_segments):
            lbl = "Actual 3D Tunnel Walls" if i == 0 else None
            line, = ax.plot(
                [seg[0][0], seg[1][0]],
                [seg[0][1], seg[1][1]],
                color="#94a3b8",
                linewidth=2.2,
                alpha=0.9,
                label=lbl,
                zorder=2,
            )
            panel["static_artists"].append(line)

        # 2. Actual 3D obstacle footprints (crates & rockfall)
        for i, obs in enumerate(self.obstacles):
            pos = obs["pos"]
            hx = obs["hx"]
            hy = obs["hy"]
            rect = Rectangle(
                (pos[0] - hx, pos[1] - hy),
                2.0 * hx,
                2.0 * hy,
                facecolor="#f97316",
                edgecolor="#fdba74",
                linewidth=1.2,
                alpha=0.55,
                label="Actual 3D Obstacles" if i == 0 else None,
                zorder=3,
            )
            ax.add_patch(rect)
            panel["static_artists"].append(rect)

        # 3. Trapped miner targets
        mc = Rectangle(
            (self.miner_pos_c[0] - 0.25, self.miner_pos_c[1] - 0.25),
            0.50,
            0.50,
            facecolor="#22c55e",
            edgecolor="#bbf7d0",
            linewidth=1.5,
            alpha=0.85,
            label="Trapped Miner Target",
            zorder=3,
        )
        ax.add_patch(mc)
        panel["static_artists"].append(mc)

        if self.env_type != "real_mesh":
            mb = Rectangle(
                (self.miner_pos_b[0] - 0.25, self.miner_pos_b[1] - 0.25),
                0.50,
                0.50,
                facecolor="#22c55e",
                edgecolor="#bbf7d0",
                linewidth=1.5,
                alpha=0.85,
                zorder=3,
            )
            ax.add_patch(mb)
            panel["static_artists"].append(mb)

        ax.legend(
            loc="upper right",
            facecolor="#0f172a",
            edgecolor="#334155",
            labelcolor="#e2e8f0",
            fontsize=8,
            framealpha=0.88,
        )
        panel["static_drawn"] = True

    def _poll_udp(self):
        """Drains all queued UDP telemetry packets without blocking the UI thread."""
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
            if mtype == "env":
                if not self.env_initialized:
                    self.env_type = msg.get("env_type", "real_mesh")
                    self.wall_segments = np.array(msg.get("wall_segments", []), dtype=np.float32)
                    self.obstacles = msg.get("obstacles", [])
                    self.miner_pos_c = msg.get("miner_pos_c", [27.0, 0.0, 0.4])
                    self.miner_pos_b = msg.get("miner_pos_b", [12.0, -8.5, 0.4])
                    if self.env_type == "real_mesh":
                        self.x_limits = (-2.5, 39.0)
                        self.y_limits = (-12.5, 4.5)
                        self.occ_grid = OccupancyGrid2D(
                            min_x=-3.0, max_x=40.0, min_y=-12.5, max_y=5.0, resolution=0.08
                        )
                    else:
                        self.x_limits = (-2.5, 25.0)
                        self.y_limits = (-11.0, 3.0)
                        self.occ_grid = OccupancyGrid2D(
                            min_x=-3.0, max_x=26.0, min_y=-11.5, max_y=3.5, resolution=0.08
                        )
                    self.env_initialized = True
                    for v in self.views:
                        for p in v["panels"]:
                            p["ax"].set_xlim(*self.x_limits)
                            p["ax"].set_ylim(*self.y_limits)
                            p["occ_img"].set_extent([
                                self.occ_grid.min_x,
                                self.occ_grid.max_x,
                                self.occ_grid.min_y,
                                self.occ_grid.max_y,
                            ])
                            self._draw_static_ground_truth(p)
                    self.dirty = True

            elif mtype == "scan":
                latest_scan = msg
                # Record route point if moved >= 0.06m
                rx = float(msg["x"])
                ry = float(msg["y"])
                ryaw = float(msg["yaw"])
                if not self.route_x or math.hypot(rx - self.route_x[-1], ry - self.route_y[-1]) >= 0.06:
                    self.route_x.append(rx)
                    self.route_y.append(ry)

                ranges = np.array(msg.get("ranges", []), dtype=np.float32)
                if len(ranges) == 360:
                    self.occ_grid.update_scan(rx, ry, ryaw, ranges, self.lidar_angles, max_lidar_range=8.0)

                    # Extract hit points (subsample slightly if needed, keep crisp wall map)
                    valid = (ranges > 0.14) & (ranges < 7.90)
                    world_angles = ryaw + self.lidar_angles[valid]
                    hit_x = rx + ranges[valid] * np.cos(world_angles)
                    hit_y = ry + ranges[valid] * np.sin(world_angles)
                    self.latest_scan_pts_x = hit_x.tolist()
                    self.latest_scan_pts_y = hit_y.tolist()

                    # Append every 3rd hit point to persistent point cloud (keeps 60fps crisp up to 25k pts)
                    if len(self.mapped_points_x) < 25000:
                        self.mapped_points_x.extend(hit_x[::3].tolist())
                        self.mapped_points_y.extend(hit_y[::3].tolist())

                self.rover_x = rx
                self.rover_y = ry
                self.rover_yaw = ryaw
                self.sim_time = float(msg.get("sim_time", 0.0))
                self.speed = float(msg.get("speed", 0.0))
                self.nav_state = str(msg.get("state", "RUNNING"))
                if msg.get("gas_alert"):
                    if not self.gas_markers_x or math.hypot(rx - self.gas_markers_x[-1], ry - self.gas_markers_y[-1]) > 0.75:
                        self.gas_markers_x.append(rx)
                        self.gas_markers_y.append(ry)
                        self.gas_markers_info.append(str(msg.get("gas_alert")))
                self.dirty = True

            elif mtype == "complete":
                self.sim_complete = True
                self.dirty = True

        if latest_scan is not None:
            self.dirty = True

    def _rover_footprint_corners(self, x: float, y: float, yaw: float):
        hx, hy = 0.36, 0.29  # 0.72m length x 0.58m width
        c, s = math.cos(yaw), math.sin(yaw)
        local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        return [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in local]

    def _render_active_view(self):
        if not self.dirty:
            return
        self.dirty = False

        done_tag = " [SIMULATION COMPLETE]" if self.sim_complete else ""
        self.status_var.set(
            f"Sim T={self.sim_time:5.1f}s  |  Pos=({self.rover_x:5.2f}, {self.rover_y:5.2f})m  |  "
            f"Yaw={math.degrees(self.rover_yaw):+6.1f}°  |  Speed={self.speed:4.2f}m/s  |  "
            f"LiDAR Map Pts={len(self.mapped_points_x)}  |  {self.nav_state}{done_tag}"
        )

        selected_tab = self.notebook.select()
        prob_grid = self.occ_grid.get_probability_grid().T

        if len(self.mapped_points_x) > 0:
            mapped_xy = np.column_stack([self.mapped_points_x, self.mapped_points_y])
        else:
            mapped_xy = np.empty((0, 2))

        if len(self.latest_scan_pts_x) > 0:
            live_xy = np.column_stack([self.latest_scan_pts_x, self.latest_scan_pts_y])
        else:
            live_xy = np.empty((0, 2))

        if len(self.gas_markers_x) > 0:
            gas_xy = np.column_stack([self.gas_markers_x, self.gas_markers_y])
        else:
            gas_xy = np.empty((0, 2))

        corners = self._rover_footprint_corners(self.rover_x, self.rover_y, self.rover_yaw)
        hx_end = self.rover_x + 0.65 * math.cos(self.rover_yaw)
        hy_end = self.rover_y + 0.65 * math.sin(self.rover_yaw)

        for v in self.views:
            if str(v["tab"]) != selected_tab:
                continue
            for p in v["panels"]:
                p["occ_img"].set_data(prob_grid)
                p["mapped_scatter"].set_offsets(mapped_xy)
                p["live_scatter"].set_offsets(live_xy)
                p["gas_scatter"].set_offsets(gas_xy)
                p["route_line"].set_data(self.route_x, self.route_y)
                p["rover_poly"].set_xy(corners)
                p["heading_line"].set_data([self.rover_x, hx_end], [self.rover_y, hy_end])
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
    parser = argparse.ArgumentParser(description="M.I.N.E.R.S. Live 2D Top-View LiDAR Mapping Dashboard")
    parser.add_argument("--port", type=int, default=9875, help="UDP port for simulation telemetry")
    args = parser.parse_args()
    dash = LidarMappingDashboard(port=args.port)
    dash.run()
