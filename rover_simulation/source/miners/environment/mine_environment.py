"""
M.I.N.E.R.S. Subterranean Mine Environment (30m Multi-Chamber Branching Network)
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236

Defines a 30m subterranean coal mine network consisting of:
  - Chamber A (Main Entry Drift): x in [0.0, 12.0]m, width 3.2m (y in [-1.6, +1.6]m)
  - Junction 1 (90° Blind Crosscut): Opening on south wall at x in [10.5, 13.5]m
  - Chamber B (Unlit Crosscut Coal Seam): Branches 90° right along -Y (y in [-1.6, -10.0]m, width 3.0m)
  - Chamber C (Main Drift Extension / Collapsed Seam): x in [13.5, 24.0]m with rockfall debris
  - Authentic 3D Timber Support Arches (timber_arch.stl)
  - Fractured Bedrock Boulders (rock_boulder_large.stl)
  - Directional Refuge / Crosscut Sign Post (refuge_marker.stl)
  - Trapped miner survivors in Chamber C (primary) and Chamber B (secondary)
"""

import os
from typing import List, Dict, Any, Tuple
import numpy as np
import warp as wp
import newton
import trimesh

ASSET_DIR = r"e:\miners\rover_simulation\assets\environment"

# In-memory mesh cache for environment assets
_ENV_MESH_CACHE: Dict[str, newton.Mesh] = {}

def get_env_mesh(filename: str, is_solid: bool = True) -> newton.Mesh:
    cache_key = (filename, is_solid)
    if cache_key not in _ENV_MESH_CACHE:
        full_path = os.path.join(ASSET_DIR, filename)
        if not os.path.exists(full_path):
            raise FileNotFoundError(f"Environment asset not found: {full_path}")
        tm = trimesh.load(full_path)
        _ENV_MESH_CACHE[cache_key] = newton.Mesh(
            tm.vertices, tm.faces,
            normals=tm.vertex_normals,
            compute_inertia=False
        )
    return _ENV_MESH_CACHE[cache_key]

class SubterraneanMineEnvironment:
    def __init__(
        self,
        tunnel_length: float = 40.0,
        tunnel_width: float = 6.0,
        wall_height: float = 3.8,
        obstacles_enabled: bool = True,
        env_type: str = "real_mesh",
    ):
        self.length = tunnel_length
        self.width = tunnel_width
        self.wall_h = wall_height
        self.obstacles_enabled = obstacles_enabled
        self.env_type = env_type

        # Crosscut Junction 1 Parameters (Opening on south wall for synthetic fallback)
        self.crosscut_x_start = 10.5
        self.crosscut_x_end = 13.5
        self.crosscut_depth = 10.0 # Extends to y = -10.0m

        # 1. 2D Wall Segments for Exact Raycasting and Boundary Collision
        real_segments_path = os.path.join(ASSET_DIR, "real_mine_wall_segments.npy")
        singareni_segments_path = os.path.join(ASSET_DIR, "singareni_wall_segments.npy")
        if self.env_type == "singareni" and os.path.exists(singareni_segments_path):
            raw_segments = np.load(singareni_segments_path)
            self.wall_segments = raw_segments[::25].astype(np.float32)
        elif self.env_type == "real_mesh" and os.path.exists(real_segments_path):
            # Load exact cross-section outline sliced from the 3D arched rock gallery
            # Open a 3.4m 90-deg crosscut window in the south wall at x in [10.3, 13.7]m for Chamber B
            raw_segments = np.load(real_segments_path)[::8].astype(np.float32)
            kept = []
            for seg in raw_segments:
                mx = 0.5 * (seg[0][0] + seg[1][0])
                my = 0.5 * (seg[0][1] + seg[1][1])
                if my < -1.5 and 10.3 <= mx <= 13.7:
                    continue
                kept.append(seg)
            branch_segs = np.array([
                [[10.3, -3.05], [10.3, -11.5]],
                [[13.7, -3.05], [13.7, -11.5]],
                [[10.3, -11.5], [13.7, -11.5]],
            ], dtype=np.float32)
            self.wall_segments = np.vstack([np.array(kept, dtype=np.float32), branch_segs]) if kept else branch_segs
        elif self.env_type == "staircase":
            self.wall_segments = np.array([
                [[-2.0, 1.60], [14.0, 1.60]],
                [[-2.0, -1.60], [14.0, -1.60]],
                [[14.0, -1.60], [14.0, 1.60]],
                [[-2.0, -1.60], [-2.0, 1.60]],
            ], dtype=np.float32)
        else:
            # Fallback box wall layout
            self.wall_segments = np.array([
                [[-2.0, 1.60], [24.0, 1.60]],                       # North Wall (Chamber A & C Left Wall)
                [[-2.0, -1.60], [self.crosscut_x_start, -1.60]],    # South Wall West (Chamber A Right Wall)
                [[self.crosscut_x_end, -1.60], [24.0, -1.60]],     # South Wall East (Chamber C Right Wall)
                [[self.crosscut_x_start, -1.60], [self.crosscut_x_start, -self.crosscut_depth]], # Chamber B West Wall
                [[self.crosscut_x_end, -1.60], [self.crosscut_x_end, -self.crosscut_depth]],     # Chamber B East Wall
                [[self.crosscut_x_start, -self.crosscut_depth], [self.crosscut_x_end, -self.crosscut_depth]], # Chamber B End Face
                [[24.0, -1.60], [24.0, 1.60]],                      # Chamber C End Face (Main Drift Face)
                [[-2.0, -1.60], [-2.0, 1.60]],                      # Entry Portal Behind Spawn
            ], dtype=np.float32)

        # 2. Obstacles (Box crates & rock rubble)
        if self.obstacles_enabled:
            if self.env_type == "staircase":
                # No side obstacles: full-width 6-step staircase (6cm rise, 50cm tread) forces climbing
                self.boulders = []
            elif self.env_type in ("real_mesh", "singareni"):
                self.boulders = [
                    # Main drift slalom obstacles inside the 6m wide authentic gallery
                    {"pos": [5.5,   0.85, 0.35], "hx": 0.45, "hy": 0.45, "hz": 0.35, "type": "box", "color": [0.75, 0.45, 0.15], "label": "crate_drift_1"},
                    {"pos": [11.5, -0.85, 0.35], "hx": 0.45, "hy": 0.45, "hz": 0.35, "type": "box", "color": [0.75, 0.45, 0.15], "label": "crate_drift_2"},
                    {"pos": [18.0,  0.80, 0.35], "hx": 0.40, "hy": 0.40, "hz": 0.35, "type": "box", "color": [0.35, 0.35, 0.38], "label": "rockfall_c1"},
                    {"pos": [22.0, -0.80, 0.35], "hx": 0.40, "hy": 0.40, "hz": 0.35, "type": "box", "color": [0.35, 0.35, 0.38], "label": "rockfall_c2"},
                ]
            else:
                self.boulders = [
                    {"pos": [3.8,  0.55, 0.35], "hx": 0.45, "hy": 0.45, "hz": 0.35, "type": "box", "color": [0.75, 0.45, 0.15], "label": "crate_chamber_a1"},
                    {"pos": [8.2, -0.55, 0.35], "hx": 0.45, "hy": 0.45, "hz": 0.35, "type": "box", "color": [0.75, 0.45, 0.15], "label": "crate_chamber_a2"},
                    {"pos": [17.0,  0.45, 0.35], "hx": 0.40, "hy": 0.40, "hz": 0.35, "type": "box", "color": [0.35, 0.35, 0.38], "label": "rockfall_c1"},
                    {"pos": [19.5, -0.45, 0.35], "hx": 0.40, "hy": 0.40, "hz": 0.35, "type": "box", "color": [0.35, 0.35, 0.38], "label": "rockfall_c2"},
                    {"pos": [12.0, -5.5, 0.30], "hx": 0.35, "hy": 0.35, "hz": 0.30, "type": "box", "color": [0.20, 0.20, 0.22], "label": "coal_rubble_b1"},
                ]
        else:
            self.boulders = []

        # Sump / Water Hazard zone (floor pool)
        self.water_hazard_x = (7.5, 9.5)
        self.water_hazard_y = (-1.5, 1.5)

        # Gas Hazard zones (High roof methane accumulations)
        self.gas_hazard_c_x = 18.0
        self.gas_hazard_b_y = -7.0

        # Trapped miner rescue targets
        if self.env_type == "staircase":
            self.miner_pos_c = [10.5, 0.0, 0.45 + 0.40]
        else:
            self.miner_pos_c = [27.0, 0.0, 0.4] if self.env_type in ("real_mesh", "singareni") else [22.0, 0.0, 0.4]
        self.miner_pos_b = [12.0, -8.5, 0.4]
        self.miner_pos = self.miner_pos_c

    def get_wall_segments(self) -> np.ndarray:
        """Returns the 2D wall boundary segments for continuous LiDAR raycasting."""
        return self.wall_segments

    def build_in_newton(self, builder: newton.ModelBuilder) -> None:
        """
        Instantiates 3D multi-chamber static collision geometry, CAD meshes,
        timber arches, rock boulders, and rescue beacons into Newton ModelBuilder.
        """
        wall_thick = 0.40
        wall_h = self.wall_h
        wall_mu = 0.40  # Smooth vertical walls: wheels slide down on graze

        # Helper to add wall box
        def add_wall(x1, y1, x2, y2, label):
            mx = (x1 + x2) / 2.0
            my = (y1 + y2) / 2.0
            dx = x2 - x1
            dy = y2 - y1
            length = np.hypot(dx, dy)
            yaw = np.arctan2(dy, dx)
            
            # Normal vector to wall
            nx = -np.sin(yaw) * (wall_thick / 2.0)
            ny = np.cos(yaw) * (wall_thick / 2.0)
            
            xform = wp.transform(
                wp.vec3(float(mx + nx), float(my + ny), float(wall_h / 2.0)),
                wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), float(yaw))
            )
            sid = builder.add_shape_box(
                body=-1,
                xform=xform,
                hx=float(length / 2.0),
                hy=float(wall_thick / 2.0),
                hz=float(wall_h / 2.0),
                color=wp.vec3(0.18, 0.19, 0.22), # Dark subterranean coal rock
                label=label
            )
            builder.shape_material_mu[sid] = wall_mu
            return sid

        # 1. Build environment static geometry & visual mesh
        if self.env_type == "staircase":
            # Full-corridor staircase test: 3.2m wide corridor with NO alternative bypass path
            add_wall(-2.0, 1.60, 14.0, 1.60, "stair_north_wall")
            add_wall(-2.0, -1.60, 14.0, -1.60, "stair_south_wall")
            add_wall(-2.0, -1.60, -2.0, 1.60, "stair_entry_wall")
            add_wall(14.0, -1.60, 14.0, 1.60, "stair_end_wall")

            # 5 ascending steps: 9.0 cm rise per step (doubled), 75 cm tread, starting at x=2.2m -> 5.95m, then flat landing to x=13.8m
            step_rise = 0.090
            step_tread = 0.75
            start_x = 2.20
            num_steps = 5
            for i in range(num_steps):
                top_z = (i + 1) * step_rise
                cx = start_x + i * step_tread + step_tread / 2.0
                sid_s = builder.add_shape_box(
                    body=-1,
                    xform=wp.transform(wp.vec3(cx, 0.0, top_z / 2.0), wp.quat_identity()),
                    hx=step_tread / 2.0,
                    hy=1.58,
                    hz=top_z / 2.0,
                    color=wp.vec3(0.45 + 0.04 * i, 0.42 + 0.03 * i, 0.38),
                    label=f"stair_step_{i+1}_{int(round(top_z*100))}cm",
                )
                builder.shape_material_mu[sid_s] = 1.6
                # Beveled 45-deg step nosing ramp so middle/rear wheels engage smoothly without knife-edge wedging
                edge_x = start_x + i * step_tread
                sid_lip = builder.add_shape_box(
                    body=-1,
                    xform=wp.transform(
                        wp.vec3(edge_x - 0.025, 0.0, top_z - 0.025),
                        wp.quat_from_axis_angle(wp.vec3(0.0, 1.0, 0.0), -np.pi / 4.0),
                    ),
                    hx=0.035,
                    hy=1.58,
                    hz=0.015,
                    color=wp.vec3(0.55, 0.50, 0.42),
                    label=f"stair_nosing_{i+1}",
                )
                builder.shape_material_mu[sid_lip] = 1.6
            # Top landing platform (x = 5.95 to 13.80, height = 0.225m)
            top_h = num_steps * step_rise
            sid_land = builder.add_shape_box(
                body=-1,
                xform=wp.transform(wp.vec3(9.875, 0.0, top_h / 2.0), wp.quat_identity()),
                hx=3.925,
                hy=1.58,
                hz=top_h / 2.0,
                color=wp.vec3(0.50, 0.48, 0.45),
                label="stair_top_landing",
            )
            builder.shape_material_mu[sid_land] = 1.6
        elif self.env_type in ("real_mesh", "singareni"):
            mesh_file = "singareni_gallery.obj" if self.env_type == "singareni" else "real_subterranean_mine_40m.obj"
            mesh_tunnel = get_env_mesh(mesh_file, is_solid=False)
            sid_tunnel = builder.add_shape_mesh(
                body=-1,
                xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
                mesh=mesh_tunnel,
                color=wp.vec3(0.48, 0.45, 0.42), # Authentic subterranean rock / coal gallery
                label=f"subterranean_mine_gallery_{self.env_type}"
            )
            builder.shape_collision_group[sid_tunnel] = 0 # Visual only

            # Gallery lateral boundary collision walls (half-width ~3.15m, total length 40m)
            # With 90-deg Chamber B crosscut opening on south wall at x in [10.2, 13.8]m
            add_wall(-2.0, 3.15, 38.0, 3.15, "real_gallery_north_boundary")
            if self.env_type == "real_mesh":
                add_wall(-2.0, -3.15, 10.2, -3.15, "real_gallery_south_west")
                add_wall(13.8, -3.15, 38.0, -3.15, "real_gallery_south_east")
                add_wall(10.2, -3.15, 10.2, -11.5, "real_crosscut_b_west")
                add_wall(13.8, -3.15, 13.8, -11.5, "real_crosscut_b_east")
                add_wall(10.2, -11.5, 13.8, -11.5, "real_crosscut_b_end")

                # Splice authentic 3D T-intersection & 90-deg rough terrain branch meshes (visual)
                if os.path.exists(os.path.join(ASSET_DIR, "real_crosscut_t.obj")):
                    mesh_t = get_env_mesh("real_crosscut_t.obj", is_solid=False)
                    sid_t = builder.add_shape_mesh(
                        body=-1,
                        xform=wp.transform(wp.vec3(12.0, -2.20, 0.0), wp.quat_identity()),
                        mesh=mesh_t,
                        color=wp.vec3(0.45, 0.42, 0.39),
                        label="real_crosscut_t_intersection",
                    )
                    builder.shape_collision_group[sid_t] = 0
                if os.path.exists(os.path.join(ASSET_DIR, "real_crosscut_90.obj")):
                    mesh_90 = get_env_mesh("real_crosscut_90.obj", is_solid=False)
                    sid_90 = builder.add_shape_mesh(
                        body=-1,
                        xform=wp.transform(wp.vec3(12.0, -12.0, 0.0), wp.quat_identity()),
                        mesh=mesh_90,
                        color=wp.vec3(0.42, 0.40, 0.37),
                        label="real_crosscut_90_turn",
                    )
                    builder.shape_collision_group[sid_90] = 0
            else:
                add_wall(-2.0, -3.15, 38.0, -3.15, "real_gallery_south_boundary")
            add_wall(-2.2, -3.15, -2.2, 3.15, "real_gallery_entry_backstop")
            add_wall(38.0, -3.15, 38.0, 3.15, "real_gallery_end_face")
        else:
            # Multi-chamber synthetic wall segments
            add_wall(-2.0, 1.60, 24.0, 1.60, "wall_north_continuous")
            add_wall(-2.0, -1.60, self.crosscut_x_start, -1.60, "wall_south_chamber_a")
            add_wall(self.crosscut_x_end, -1.60, 24.0, -1.60, "wall_south_chamber_c")
            add_wall(self.crosscut_x_start, -1.60, self.crosscut_x_start, -self.crosscut_depth, "wall_chamber_b_west")
            add_wall(self.crosscut_x_end, -1.60, self.crosscut_x_end, -self.crosscut_depth, "wall_chamber_b_east")
            add_wall(self.crosscut_x_start, -self.crosscut_depth, self.crosscut_x_end, -self.crosscut_depth, "wall_chamber_b_end")
            add_wall(24.0, -1.60, 24.0, 1.60, "wall_chamber_c_end_face")
            add_wall(-2.0, 1.60, -2.0, -1.60, "wall_entry_portal")

            # 2. Add Authentic 3D Timber Support Arches (Visual + Non-colliding overhead sets)
            mesh_arch = get_env_mesh("timber_arch.stl")
            for arch_x in [4.0, 8.0, 15.0, 20.0]:
                xform_arch = wp.transform(wp.vec3(arch_x, 0.0, 0.0), wp.quat_identity())
                sid_a = builder.add_shape_mesh(
                    body=-1,
                    xform=xform_arch,
                    mesh=mesh_arch,
                    color=wp.vec3(0.42, 0.28, 0.16), # Rustic dark timber wood
                    label=f"timber_arch_{arch_x:.0f}m"
                )
                builder.shape_collision_group[sid_a] = 0 # Visual only overhead
                builder.shape_is_solid[sid_a] = True

            # Timber arch in Chamber B crosscut
            rot_b = wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), -np.pi / 2.0)
            xform_arch_b = wp.transform(wp.vec3(12.0, -5.0, 0.0), rot_b)
            sid_ab = builder.add_shape_mesh(
                body=-1,
                xform=xform_arch_b,
                mesh=mesh_arch,
                color=wp.vec3(0.42, 0.28, 0.16),
                label="timber_arch_crosscut_5m"
            )
            builder.shape_collision_group[sid_ab] = 0
            builder.shape_is_solid[sid_ab] = True

            # 3. Add Directional Refuge / Crosscut Sign Post at Corner
            mesh_sign = get_env_mesh("refuge_marker.stl")
            xform_sign = wp.transform(wp.vec3(10.4, -1.50, 0.0), wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), -0.4))
            sid_sign = builder.add_shape_mesh(
                body=-1,
                xform=xform_sign,
                mesh=mesh_sign,
                color=wp.vec3(0.10, 0.85, 0.35), # Vivid safety green refuge marker
                label="refuge_crosscut_marker_sign"
            )
            builder.shape_collision_group[sid_sign] = 0
            builder.shape_is_solid[sid_sign] = True

        # 4. Add Box Obstacles and Rubble
        mesh_rock = get_env_mesh("rock_boulder_large.stl")
        for b in self.boulders:
            pos = b["pos"]
            xform_b = wp.transform(wp.vec3(pos[0], pos[1], pos[2]), wp.quat_identity())
            col = b["color"]
            
            sid = builder.add_shape_box(
                body=-1,
                xform=xform_b,
                hx=b["hx"],
                hy=b["hy"],
                hz=b["hz"],
                color=wp.vec3(col[0], col[1], col[2]),
                label=b["label"]
            )
            builder.shape_material_mu[sid] = 1.0

            # For rockfall boulders in Chamber C, also register the natural fractured CAD rock mesh
            if "rockfall" in b["label"]:
                sid_r = builder.add_shape_mesh(
                    body=-1,
                    xform=wp.transform(wp.vec3(pos[0], pos[1], 0.0), wp.quat_identity()),
                    mesh=mesh_rock,
                    color=wp.vec3(0.32, 0.33, 0.36),
                    label=f"{b['label']}_cad"
                )
                builder.shape_collision_group[sid_r] = 0
                builder.shape_is_solid[sid_r] = True

        # 5. Add Trapped Miner Targets (Primary in Chamber C, Secondary in Chamber B)
        # Primary Miner in Chamber C
        builder.add_shape_box(
            body=-1,
            xform=wp.transform(wp.vec3(self.miner_pos_c[0], self.miner_pos_c[1], self.miner_pos_c[2]), wp.quat_identity()),
            hx=0.25, hy=0.25, hz=0.40,
            color=wp.vec3(1.0, 0.55, 0.0), # High-vis rescue orange
            label="trapped_miner_chamber_c"
        )

        # Secondary Miner in Chamber B
        builder.add_shape_box(
            body=-1,
            xform=wp.transform(wp.vec3(self.miner_pos_b[0], self.miner_pos_b[1], self.miner_pos_b[2]), wp.quat_identity()),
            hx=0.25, hy=0.25, hz=0.40,
            color=wp.vec3(1.0, 0.55, 0.0),
            label="trapped_miner_chamber_b"
        )

    def get_lidar_obstacles(self) -> List[Dict[str, Any]]:
        """
        Returns bounding boxes of obstacles and targets for 360° LiDAR raycasting.
        """
        obstacles = []
        for b in self.boulders:
            obstacles.append({
                "type": "box",
                "pos": b["pos"],
                "hx": b["hx"],
                "hy": b["hy"],
            })

        # Trapped miners
        obstacles.append({"type": "box", "pos": self.miner_pos_c, "hx": 0.25, "hy": 0.25})
        obstacles.append({"type": "box", "pos": self.miner_pos_b, "hx": 0.25, "hy": 0.25})

        return obstacles

    def get_stereo_obstacles(self) -> List[Dict[str, Any]]:
        """Returns 3D obstacles + staircase step geometry for IMX219-83 stereo depth raycasting."""
        obs = list(self.get_lidar_obstacles())
        if self.env_type == "staircase":
            step_rise = 0.090
            step_tread = 0.75
            start_x = 2.20
            num_steps = 5
            for i in range(num_steps):
                top_z = (i + 1) * step_rise
                cx = start_x + i * step_tread + step_tread / 2.0
                obs.append({"type": "box", "pos": [cx, 0.0, top_z / 2.0], "hx": step_tread / 2.0, "hy": 1.58, "hz": top_z / 2.0})
            top_h = num_steps * step_rise
            obs.append({"type": "box", "pos": [9.875, 0.0, top_h / 2.0], "hx": 3.925, "hy": 1.58, "hz": top_h / 2.0})
        return obs

    def sample_environmental_hazards(self, rover_x: float, rover_y: float, rover_z: float = 0.28) -> Dict[str, Any]:
        """
        Returns environmental multi-gas sensor readings based on 3D mine location.
        Includes 3D buoyant stratification: Methane (CH4, density ~0.55) concentrates
        exponentially higher near mine ceiling (z > 1.8m) and unventilated blind faces.
        """
        o2 = 20.9
        methane = 0.0
        dust = 0.05 + 0.01 * np.random.randn()
        water = False

        # Water Sump in Chamber A (floor pool)
        if self.water_hazard_x[0] <= rover_x <= self.water_hazard_x[1] and \
           self.water_hazard_y[0] <= rover_y <= self.water_hazard_y[1]:
            water = True

        # Vertical stratification buoyancy factor for CH4:
        # At floor (z ~ 0.25m), factor ~ 1.0; at mast height (z ~ 0.50m), factor ~ 1.25; near roof (z > 2.0m), factor ~ 2.5
        z_clamped = float(np.clip(rover_z, 0.2, self.wall_h))
        z_stratification = float(np.exp(0.5 * (z_clamped - 0.25)))

        # Gas Hazard in Chamber C (Deep end face, x >= 16.5m)
        if rover_x >= self.gas_hazard_c_x and rover_y >= -1.6:
            penetration = (rover_x - self.gas_hazard_c_x) / (self.length - self.gas_hazard_c_x + 1e-4)
            methane = min(100.0, float(penetration * 32.0 * z_stratification))
            o2 = max(15.0, float(20.9 - penetration * 5.5))
            dust = float(0.05 + penetration * 0.45)

        # Gas Hazard in Chamber B (Deep crosscut face, y <= -7.0m)
        if rover_y <= self.gas_hazard_b_y and self.crosscut_x_start <= rover_x <= self.crosscut_x_end:
            penetration_b = abs(rover_y - self.gas_hazard_b_y) / (self.crosscut_depth - abs(self.gas_hazard_b_y) + 1e-4)
            methane = max(methane, min(100.0, float(penetration_b * 26.0 * z_stratification)))
            o2 = min(o2, max(16.5, float(20.9 - penetration_b * 4.2)))

        return {
            "o2_pct": float(o2),
            "methane_lel_pct": float(methane),
            "coal_dust_mg_m3": float(dust),
            "water_detected": bool(water),
        }

