"""
M.I.N.E.R.S. Step 3: Domain-Randomized Parallel Newton RL Traction & Slip Environment
Supports heterogeneous multi-world training on GPU with randomized:
  - Rover body sizes (chassis/rocker-bogie scale)
  - Wheel radii & widths (compact rock-crawler to wide outdoor tires)
  - Motor max speeds & stall torques
  - Subterranean terrain friction patches (mud mu=0.25, slurry mu=0.45, gravel mu=0.65, rock mu=1.6)
  - Procedural 3D rough terrain (steps, humps, ruts, tilted slabs) or optional external .obj/.stl terrain mesh
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
import math
import os
import random

import numpy as np
import trimesh
import warp as wp
import newton
from newton.solvers import SolverMuJoCo

from source.miners.robot.rover import MinersRover
from source.miners.robot.rover_config import RoverConfig


@dataclass
class EnvDomainParams:
    world_idx: int
    body_scale: float
    wheel_radius: float
    wheel_width: float
    mass_scale: float
    max_omega: float       # rad/s (motor speed limit)
    max_torque: float      # N*m (motor torque limit)
    wheel_mu: float
    ground_mu: float
    terrain_kind: str      # "mud", "slurry", "gravel", "rock_steps", "ruts"
    wheelbase: float
    track_width: float
    chassis_length: float


def make_scaled_rover_config(
    body_scale: float,
    wheel_radius: float,
    wheel_width: float,
    mass_scale: float,
    wheel_mu: float,
    ground_mu: float,
) -> RoverConfig:
    """Creates a kinematically consistent RoverConfig scaled for Sim2Real domain randomization."""
    base = RoverConfig()
    return RoverConfig(
        target_mass=base.target_mass * mass_scale,
        chassis_length=base.chassis_length * body_scale,
        chassis_width=base.chassis_width * body_scale,
        chassis_height=base.chassis_height * body_scale,
        ground_clearance=base.ground_clearance * body_scale,
        wheel_radius=wheel_radius,
        wheel_width=wheel_width,
        wheel_mass=base.wheel_mass * mass_scale * (wheel_radius / base.wheel_radius),
        chassis_mass=base.chassis_mass * mass_scale,
        rocker_mass=base.rocker_mass * mass_scale,
        bogie_mass=base.bogie_mass * mass_scale,
        corner_mass=base.corner_mass * mass_scale,
        rocker_pivot_x=base.rocker_pivot_x * body_scale,
        rocker_pivot_y=base.rocker_pivot_y * body_scale,
        rocker_pivot_z=base.rocker_pivot_z * body_scale,
        front_corner_x=base.front_corner_x * body_scale,
        front_corner_y=base.front_corner_y * body_scale,
        front_corner_z=base.front_corner_z * body_scale,
        corner_wheel_drop_z=base.corner_wheel_drop_z * body_scale,
        bogie_pivot_x=base.bogie_pivot_x * body_scale,
        bogie_pivot_y=base.bogie_pivot_y * body_scale,
        bogie_pivot_z=base.bogie_pivot_z * body_scale,
        mid_wheel_x=base.mid_wheel_x * body_scale,
        mid_wheel_y=base.mid_wheel_y * body_scale,
        mid_wheel_z=base.mid_wheel_z * body_scale,
        back_corner_x=base.back_corner_x * body_scale,
        back_corner_y=base.back_corner_y * body_scale,
        back_corner_z=base.back_corner_z * body_scale,
        diff_pivot_z=base.diff_pivot_z * body_scale,
        lidar_pos_x=base.lidar_pos_x * body_scale,
        lidar_pos_y=base.lidar_pos_y * body_scale,
        lidar_pos_z=base.lidar_pos_z * body_scale,
        wheel_friction=wheel_mu,
        ground_friction=ground_mu,
    )


def _quat_to_euler(q: np.ndarray) -> Tuple[float, float, float]:
    """Converts [x, y, z, w] quaternion to (roll, pitch, yaw) radians."""
    qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


class DomainRandomizedTractionEnv:
    """
    Vectorized multi-world Newton physics environment for Model 2 (RL Traction & All-Wheel Slip).

    Observation (26 dims, strictly hardware-agnostic / normalized):
      [0]     v_cmd / v_max_env
      [1]     w_cmd / w_max_env
      [2]     v_true_fwd / v_max_env
      [3]     wz_true / w_max_env
      [4]     roll / 0.785
      [5]     pitch / 0.785
      [6:12]  wheel_speed_norm = (omega_i * R_i) / v_max_env   (6 wheels: LF, LM, LR, RF, RM, RR)
      [12:18] wheel_slip_i                                      (6 wheels)
      [18:24] motor_load_norm = |tau_i| / max_torque_env        (6 wheels)
      [24]    wheel_radius / chassis_length                     (tire-to-chassis ratio)
      [25]    track_width / wheelbase                           (stance aspect ratio)

    Action (11 dims in [-1, 1] from tanh/MLP, mapped inside env):
      [0:6]   alpha_i -> mapped to [0.25, 1.50] per-wheel drive multiplier
      [6:10]  delta_steer_j -> mapped to [-0.18, +0.18] rad micro-steer bite on [LF, LR, RF, RR]
      [10]    p_slip_logit -> sigmoid -> predicted global slip probability [0, 1]
    """

    OBS_DIM = 26
    ACT_DIM = 11
    WHEEL_ORDER = ["wheel_lf", "wheel_lm", "wheel_lr", "wheel_rf", "wheel_rm", "wheel_rr"]
    STEER_ORDER = ["steer_lf", "steer_lr", "steer_rf", "steer_rr"]

    def __init__(
        self,
        num_envs: int = 12,
        device: str = "cuda:0",
        sim_dt: float = 0.005,
        control_decimation: int = 4,  # 200 Hz physics / 4 = 50 Hz RL control
        episode_steps: int = 180,     # 3.6 seconds per episode @ 50 Hz
        terrain_mesh_path: Optional[str] = None,
        world_spacing_y: float = 0.0,
        seed: int = 42,
    ):
        self.num_envs = num_envs
        self.device = device
        self.sim_dt = sim_dt
        self.control_decimation = control_decimation
        self.ctrl_dt = sim_dt * control_decimation
        self.episode_steps = episode_steps
        self.terrain_mesh_path = terrain_mesh_path
        self.world_spacing_y = world_spacing_y
        self.rng = np.random.default_rng(seed)
        random.seed(seed)

        wp.init()
        self._build_worlds()

    def _sample_domain_params(self, world_idx: int) -> EnvDomainParams:
        terrain_cycle = ["mud", "slurry", "gravel", "rock_steps", "ruts"]
        kind = terrain_cycle[world_idx % len(terrain_cycle)]

        if kind == "mud":
            w_mu = float(self.rng.uniform(0.25, 0.38))
            g_mu = float(self.rng.uniform(0.22, 0.35))
        elif kind == "slurry":
            w_mu = float(self.rng.uniform(0.38, 0.55))
            g_mu = float(self.rng.uniform(0.35, 0.50))
        elif kind == "gravel":
            w_mu = float(self.rng.uniform(0.55, 0.85))
            g_mu = float(self.rng.uniform(0.55, 0.80))
        elif kind == "ruts":
            w_mu = float(self.rng.uniform(0.45, 1.10))
            g_mu = float(self.rng.uniform(0.40, 0.95))
        else:  # rock_steps
            w_mu = float(self.rng.uniform(1.10, 2.20))
            g_mu = float(self.rng.uniform(0.95, 1.60))

        # Diverse rover geometries & tires (small agile -> heavy wide rock-crawler)
        body_scale = float(self.rng.uniform(0.80, 1.25))
        wheel_radius = float(self.rng.uniform(0.052, 0.092))   # 104mm to 184mm tire dia
        wheel_width = float(self.rng.uniform(0.055, 0.115))    # narrow crawler to wide Jeep tire
        mass_scale = float(self.rng.uniform(0.75, 1.35)) * (body_scale ** 1.5)
        max_omega = float(self.rng.uniform(7.5, 17.5))         # motor max rad/s
        max_torque = float(self.rng.uniform(12.0, 32.0))       # motor max torque Nm

        cfg_tmp = make_scaled_rover_config(body_scale, wheel_radius, wheel_width, mass_scale, w_mu, g_mu)
        wf_x = cfg_tmp.rocker_pivot_x + cfg_tmp.front_corner_x
        wb_x = cfg_tmp.rocker_pivot_x + cfg_tmp.bogie_pivot_x + cfg_tmp.back_corner_x
        wheelbase = wf_x - wb_x
        track_width = 2.0 * (cfg_tmp.rocker_pivot_y + cfg_tmp.front_corner_y)

        return EnvDomainParams(
            world_idx=world_idx,
            body_scale=body_scale,
            wheel_radius=wheel_radius,
            wheel_width=wheel_width,
            mass_scale=mass_scale,
            max_omega=max_omega,
            max_torque=max_torque,
            wheel_mu=w_mu,
            ground_mu=g_mu,
            terrain_kind=kind,
            wheelbase=wheelbase,
            track_width=track_width,
            chassis_length=cfg_tmp.chassis_length,
        )

    def _build_worlds(self) -> None:
        builder = newton.ModelBuilder()
        builder.add_ground_plane()

        self.env_params: List[EnvDomainParams] = []
        self.rovers: List[MinersRover] = []
        self.spawn_positions: List[np.ndarray] = []

        ext_mesh = None
        if self.terrain_mesh_path and os.path.exists(self.terrain_mesh_path):
            tm = trimesh.load(self.terrain_mesh_path, force="mesh")
            ext_mesh = newton.Mesh(tm.vertices, tm.faces, is_solid=True, compute_inertia=False)

        for i in range(self.num_envs):
            p = self._sample_domain_params(i)
            self.env_params.append(p)
            wy = (i - 0.5 * (self.num_envs - 1)) * self.world_spacing_y if self.world_spacing_y > 0.0 else 0.0

            builder.begin_world(label=f"traction_env_{i}_{p.terrain_kind}")

            pad_colors = {
                "mud": wp.vec3(0.22, 0.14, 0.08),
                "slurry": wp.vec3(0.18, 0.22, 0.24),
                "gravel": wp.vec3(0.42, 0.40, 0.36),
                "rock_steps": wp.vec3(0.32, 0.30, 0.28),
                "ruts": wp.vec3(0.30, 0.23, 0.16),
            }
            # Ground friction floor slab per world so every world gets its own mu
            ground_id = builder.add_shape_box(
                body=-1,
                xform=wp.transform(wp.vec3(3.0, wy, -0.05), wp.quat_identity()),
                hx=12.0, hy=1.35 if self.world_spacing_y > 0.0 else 4.0, hz=0.05,
                color=pad_colors.get(p.terrain_kind, wp.vec3(0.3, 0.25, 0.2)),
                label=f"terrain_pad_{i}",
            )
            builder.shape_material_mu[ground_id] = p.ground_mu
            builder.shape_collision_group[ground_id] = 1

            # Procedural rough terrain geometry inside corridor (x = 0.65m .. 9.5m)
            if ext_mesh is not None:
                m_sid = builder.add_shape_mesh(
                    body=-1,
                    xform=wp.transform(wp.vec3(0.0, wy, 0.0), wp.quat_identity()),
                    mesh=ext_mesh,
                    label=f"ext_terrain_{i}",
                )
                builder.shape_material_mu[m_sid] = p.ground_mu
                builder.shape_collision_group[m_sid] = 1
            elif p.terrain_kind in ("rock_steps", "gravel", "ruts"):
                num_bumps = 12
                for k in range(num_bumps):
                    bx = 0.75 + k * 0.65 + float(self.rng.uniform(-0.10, 0.10))
                    by = wy + (0.0 if p.terrain_kind == "rock_steps" else float(self.rng.uniform(-0.38, 0.38)))
                    bh = (
                        float(self.rng.uniform(0.035, 0.075))
                        if p.terrain_kind == "rock_steps"
                        else float(self.rng.uniform(0.015, 0.045))
                    )
                    hx = float(self.rng.uniform(0.12, 0.28))
                    hy = 1.25 if p.terrain_kind == "rock_steps" else float(self.rng.uniform(0.22, 0.55))
                    pitch = float(self.rng.uniform(-0.18, 0.18))
                    roll = float(self.rng.uniform(-0.15, 0.15)) if p.terrain_kind == "ruts" else 0.0
                    s_id = builder.add_shape_box(
                        body=-1,
                        xform=wp.transform(wp.vec3(bx, by, bh * 0.5), wp.quat_rpy(roll, pitch, 0.0)),
                        hx=hx, hy=hy, hz=bh * 0.5,
                        color=wp.vec3(0.48, 0.45, 0.40),
                        label=f"bump_{i}_{k}",
                    )
                    builder.shape_material_mu[s_id] = p.ground_mu
                    builder.shape_collision_group[s_id] = 1
            else:
                # Mud / Slurry: keep identical shape count (12) with slick micro-undulations
                for k in range(12):
                    bx = 0.75 + k * 0.65
                    by = wy + float(self.rng.uniform(-0.25, 0.25))
                    bh = float(self.rng.uniform(0.004, 0.012))
                    s_id = builder.add_shape_box(
                        body=-1,
                        xform=wp.transform(wp.vec3(bx, by, -0.02 + bh * 0.5), wp.quat_identity()),
                        hx=0.30, hy=1.25, hz=0.02,
                        color=wp.vec3(0.26, 0.20, 0.14),
                        label=f"bump_{i}_{k}",
                    )
                    builder.shape_material_mu[s_id] = p.ground_mu
                    builder.shape_collision_group[s_id] = 1

            # Spawn kinematically scaled rover
            cfg = make_scaled_rover_config(
                p.body_scale, p.wheel_radius, p.wheel_width, p.mass_scale, p.wheel_mu, p.ground_mu
            )
            drop_z = abs(cfg.rocker_pivot_z + cfg.front_corner_z + cfg.corner_wheel_drop_z)
            spawn_z = drop_z + p.wheel_radius + 0.015
            rover = MinersRover(cfg)
            rover.build(builder, spawn_pos=wp.vec3(0.0, wy, spawn_z))
            self.rovers.append(rover)
            self.spawn_positions.append(np.array([0.0, wy, spawn_z], dtype=np.float32))

            builder.end_world()

        self.model = builder.finalize(device=self.device)
        self.solver = SolverMuJoCo(
            self.model,
            separate_worlds=True,
            skip_visual_only_geoms=True,
            use_mujoco_contacts=True,
            nconmax=250 * self.num_envs,
            njmax=120 * self.num_envs,
        )
        self.state_in = self.model.state()
        self.state_out = self.model.state()
        self.control = self.model.control()

        # Cache initial states for ultra-fast reset
        self.init_body_q = self.state_in.body_q.to("cpu").numpy().copy()
        self.init_body_qd = self.state_in.body_qd.to("cpu").numpy().copy()
        self.init_joint_q = self.state_in.joint_q.to("cpu").numpy().copy()
        self.init_joint_qd = self.state_in.joint_qd.to("cpu").numpy().copy()

        # Index DOF maps per world
        qd_starts = self.model.joint_qd_start.numpy()
        q_starts = self.model.joint_q_start.numpy()
        self.wheel_dofs = np.zeros((self.num_envs, 6), dtype=np.int32)
        self.steer_dofs = np.zeros((self.num_envs, 4), dtype=np.int32)
        self.steer_q_idx = np.zeros((self.num_envs, 4), dtype=np.int32)
        self.chassis_body_idx = np.zeros(self.num_envs, dtype=np.int32)
        self.world_root_q_slice: List[slice] = []
        self.world_root_qd_slice: List[slice] = []

        for i, rover in enumerate(self.rovers):
            self.chassis_body_idx[i] = rover.chassis_id
            rq_s = int(q_starts[rover.root_joint_id])
            rqd_s = int(qd_starts[rover.root_joint_id])
            self.world_root_q_slice.append(slice(rq_s, rq_s + 7))
            self.world_root_qd_slice.append(slice(rqd_s, rqd_s + 6))
            for k, wn in enumerate(self.WHEEL_ORDER):
                self.wheel_dofs[i, k] = int(qd_starts[rover.wheel_joint_ids[wn]])
            for k, sn in enumerate(self.STEER_ORDER):
                self.steer_dofs[i, k] = int(qd_starts[rover.steer_joint_ids[sn]])
                self.steer_q_idx[i, k] = int(q_starts[rover.steer_joint_ids[sn]])

        # Per-env joint/body index masks for vectorized reset
        body_world = self.model.body_world.numpy()
        joint_world = self.model.joint_world.numpy()
        self.env_body_masks = [body_world == i for i in range(self.num_envs)]
        self.env_q_masks: List[np.ndarray] = []
        self.env_qd_masks: List[np.ndarray] = []
        n_joints = self.model.joint_count
        total_q = len(self.init_joint_q)
        total_qd = len(self.init_joint_qd)
        for i in range(self.num_envs):
            qm = np.zeros(total_q, dtype=bool)
            qdm = np.zeros(total_qd, dtype=bool)
            for j in range(n_joints):
                if joint_world[j] == i:
                    q_end = int(q_starts[j + 1]) if j + 1 < n_joints else total_q
                    qd_end = int(qd_starts[j + 1]) if j + 1 < n_joints else total_qd
                    qm[int(q_starts[j]):q_end] = True
                    qdm[int(qd_starts[j]):qd_end] = True
            self.env_q_masks.append(qm)
            self.env_qd_masks.append(qdm)

        self.joint_f_np = np.zeros(total_qd, dtype=np.float32)

        # Episode tracking buffers
        self.step_counts = np.zeros(self.num_envs, dtype=np.int32)
        self.cmd_v = np.zeros(self.num_envs, dtype=np.float32)
        self.cmd_w = np.zeros(self.num_envs, dtype=np.float32)
        self.prev_torques = np.zeros((self.num_envs, 6), dtype=np.float32)
        self.prev_actions = np.zeros((self.num_envs, self.ACT_DIM), dtype=np.float32)
        self.last_true_slip = np.zeros(self.num_envs, dtype=np.float32)

    def reset(self, env_ids: Optional[np.ndarray] = None) -> np.ndarray:
        if env_ids is None:
            env_ids = np.arange(self.num_envs, dtype=np.int32)

        body_q = self.state_in.body_q.to("cpu").numpy()
        body_qd = self.state_in.body_qd.to("cpu").numpy()
        joint_q = self.state_in.joint_q.to("cpu").numpy()
        joint_qd = self.state_in.joint_qd.to("cpu").numpy()

        for i in env_ids:
            bm = self.env_body_masks[i]
            qm = self.env_q_masks[i]
            qdm = self.env_qd_masks[i]
            body_q[bm] = self.init_body_q[bm]
            body_qd[bm] = self.init_body_qd[bm]
            joint_q[qm] = self.init_joint_q[qm]
            joint_qd[qdm] = self.init_joint_qd[qdm]

            self.step_counts[i] = 0
            p = self.env_params[i]
            v_max_env = p.max_omega * p.wheel_radius
            # Target forward driving + occasional gentle curve commands
            self.cmd_v[i] = float(self.rng.uniform(0.35, 0.90)) * v_max_env
            self.cmd_w[i] = float(self.rng.uniform(-0.25, 0.25))
            self.prev_torques[i] = 0.0
            self.prev_actions[i] = 0.0
            self.last_true_slip[i] = 0.0

        self.state_in.body_q.assign(wp.array(body_q, dtype=self.state_in.body_q.dtype, device=self.device))
        self.state_in.body_qd.assign(wp.array(body_qd, dtype=self.state_in.body_qd.dtype, device=self.device))
        self.state_in.joint_q.assign(wp.array(joint_q, dtype=wp.float32, device=self.device))
        self.state_in.joint_qd.assign(wp.array(joint_qd, dtype=wp.float32, device=self.device))

        return self._compute_observations()[0]

    def _compute_observations(self) -> Tuple[np.ndarray, Dict[str, np.ndarray]]:
        body_q = self.state_in.body_q.to("cpu").numpy()
        body_qd = self.state_in.body_qd.to("cpu").numpy()
        joint_qd = self.state_in.joint_qd.to("cpu").numpy()

        obs = np.zeros((self.num_envs, self.OBS_DIM), dtype=np.float32)
        true_v_fwd = np.zeros(self.num_envs, dtype=np.float32)
        true_wz = np.zeros(self.num_envs, dtype=np.float32)
        roll_arr = np.zeros(self.num_envs, dtype=np.float32)
        pitch_arr = np.zeros(self.num_envs, dtype=np.float32)
        slip_mean = np.zeros(self.num_envs, dtype=np.float32)
        s_global_arr = np.zeros(self.num_envs, dtype=np.float32)

        for i in range(self.num_envs):
            p = self.env_params[i]
            v_max_env = max(p.max_omega * p.wheel_radius, 0.1)
            w_max_env = 2.0

            c_idx = self.chassis_body_idx[i]
            quat = body_q[c_idx, 3:7]
            roll, pitch, yaw = _quat_to_euler(quat)
            roll_arr[i] = roll
            pitch_arr[i] = pitch

            # body_qd for floating root is linear vel (first 3) & angular vel (last 3) in Newton
            vx_w, vy_w, vz_w = float(body_qd[c_idx, 0]), float(body_qd[c_idx, 1]), float(body_qd[c_idx, 2])
            wz = float(body_qd[c_idx, 5])
            v_fwd = vx_w * math.cos(yaw) + vy_w * math.sin(yaw)
            true_v_fwd[i] = v_fwd
            true_wz[i] = wz

            w_speeds = joint_qd[self.wheel_dofs[i]]
            v_wheels = np.abs(w_speeds) * p.wheel_radius
            v_wheel_mean = float(np.mean(v_wheels))
            if v_wheel_mean > 0.10:
                s_glob = float(np.clip(1.0 - abs(v_fwd) / (v_wheel_mean + 1e-3), 0.0, 1.0))
            else:
                s_glob = 0.0
            s_global_arr[i] = s_glob

            slips = np.zeros(6, dtype=np.float32)
            for k in range(6):
                vw = abs(float(w_speeds[k]) * p.wheel_radius)
                denom = max(vw, abs(v_fwd), 0.05)
                slips[k] = float(np.clip(abs(vw - abs(v_fwd)) / denom, 0.0, 1.0))
            slip_mean[i] = float(np.mean(slips))

            obs[i, 0] = self.cmd_v[i] / v_max_env
            obs[i, 1] = self.cmd_w[i] / w_max_env
            obs[i, 2] = float(np.clip(v_fwd / v_max_env, -1.5, 1.5))
            obs[i, 3] = float(np.clip(wz / w_max_env, -1.5, 1.5))
            obs[i, 4] = float(np.clip(roll / 0.785, -1.5, 1.5))
            obs[i, 5] = float(np.clip(pitch / 0.785, -1.5, 1.5))
            obs[i, 6:12] = np.clip((w_speeds * p.wheel_radius) / v_max_env, -1.5, 1.5)
            obs[i, 12:18] = slips
            obs[i, 18:24] = np.clip(np.abs(self.prev_torques[i]) / p.max_torque, 0.0, 1.5)
            obs[i, 24] = p.wheel_radius / p.chassis_length
            obs[i, 25] = p.track_width / p.wheelbase

        self.last_true_slip = s_global_arr
        info = {
            "true_v_fwd": true_v_fwd,
            "true_wz": true_wz,
            "roll": roll_arr,
            "pitch": pitch_arr,
            "slip_mean": slip_mean,
            "s_global": s_global_arr,
        }
        return obs, info

    def step(self, actions: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, Dict[str, np.ndarray]]:
        """
        Steps all parallel worlds by `control_decimation` physics substeps (20 ms @ 50 Hz).
        actions: shape (num_envs, 11) in [-1, 1]
        """
        act = np.clip(actions, -1.0, 1.0).astype(np.float32)

        # Decode actions
        alphas = 0.875 + 0.625 * act[:, :6]          # -> [0.25, 1.50] torque/speed multipliers
        delta_steers = 0.18 * act[:, 6:10]           # -> [-0.18, +0.18] rad micro-steer bite
        p_slip_pred = 0.5 * (act[:, 10] + 1.0)       # -> [0.0, 1.0] slip probability

        # Execute physics substeps
        for _ in range(self.control_decimation):
            joint_q = self.state_in.joint_q.to("cpu").numpy()
            joint_qd = self.state_in.joint_qd.to("cpu").numpy()
            self.joint_f_np[:] = 0.0

            for i in range(self.num_envs):
                p = self.env_params[i]
                base_omega = self.cmd_v[i] / p.wheel_radius
                # Slight differential yaw bias for gentle curve tracking
                yaw_diff_omega = (self.cmd_w[i] * (p.track_width * 0.5)) / p.wheel_radius
                w_target = np.array([
                    (base_omega - yaw_diff_omega) * alphas[i, 0],
                    (base_omega - yaw_diff_omega) * alphas[i, 1],
                    (base_omega - yaw_diff_omega) * alphas[i, 2],
                    (base_omega + yaw_diff_omega) * alphas[i, 3],
                    (base_omega + yaw_diff_omega) * alphas[i, 4],
                    (base_omega + yaw_diff_omega) * alphas[i, 5],
                ], dtype=np.float32)
                w_target = np.clip(w_target, -p.max_omega, p.max_omega)

                w_cur = joint_qd[self.wheel_dofs[i]]
                kp_w = max(2.0, p.max_torque * 0.25)
                tau_w = np.clip(kp_w * (w_target - w_cur) - 0.08 * w_cur, -p.max_torque, p.max_torque)
                self.prev_torques[i] = tau_w
                for k in range(6):
                    self.joint_f_np[self.wheel_dofs[i, k]] = float(tau_w[k])

                # Micro-steer PD servo control (+-0.18 rad around straight/Ackermann)
                s_cur = joint_q[self.steer_q_idx[i]]
                s_vel = joint_qd[self.steer_dofs[i]]
                tau_s = np.clip(95.0 * (delta_steers[i] - s_cur) - 4.0 * s_vel, -15.0, 15.0)
                for k in range(4):
                    self.joint_f_np[self.steer_dofs[i, k]] = float(tau_s[k])

            self.control.joint_f.assign(wp.array(self.joint_f_np, dtype=wp.float32, device=self.device))
            self.solver.step(self.state_in, self.state_out, self.control, None, self.sim_dt)
            self.state_in.assign(self.state_out)

        self.step_counts += 1
        obs, info = self._compute_observations()

        # Compute multi-objective traction + anti-slip + calibration reward
        rewards = np.zeros(self.num_envs, dtype=np.float32)
        dones = np.zeros(self.num_envs, dtype=bool)
        for i in range(self.num_envs):
            p = self.env_params[i]
            v_t = info["true_v_fwd"][i]
            v_err = abs(v_t - self.cmd_v[i]) / max(abs(self.cmd_v[i]), 0.20)
            r_track = 2.0 * max(0.0, 1.0 - v_err) + 0.8 * (v_t / max(p.max_omega * p.wheel_radius, 0.1))
            r_slip = -1.8 * max(0.0, float(info["slip_mean"][i]) - 0.12)
            load_sq = float(np.mean((self.prev_torques[i] / p.max_torque) ** 2))
            r_energy = -0.15 * load_sq
            r_stab = -0.4 * (info["roll"][i] ** 2 + info["pitch"][i] ** 2)
            r_smooth = -0.05 * float(np.mean((act[i] - self.prev_actions[i]) ** 2))
            # Calibrate p_slip head accurately against ground-truth S_global
            r_slip_cal = -0.8 * float((p_slip_pred[i] - info["s_global"][i]) ** 2)

            rewards[i] = r_track + r_slip + r_energy + r_stab + r_smooth + r_slip_cal

            body_z = float(self.state_in.body_q.to("cpu").numpy()[self.chassis_body_idx[i], 2])
            flipped = (abs(info["roll"][i]) > 0.95) or (abs(info["pitch"][i]) > 0.95) or (body_z < 0.05) or (body_z > 2.5)
            timeout = self.step_counts[i] >= self.episode_steps
            if flipped:
                rewards[i] -= 5.0
                dones[i] = True
            elif timeout:
                dones[i] = True

        self.prev_actions = act.copy()
        info["p_slip_pred"] = p_slip_pred
        info["true_s_global"] = info["s_global"].copy()

        # Auto-reset finished environments
        done_ids = np.where(dones)[0]
        if len(done_ids) > 0:
            obs_reset = self.reset(done_ids)
            obs[done_ids] = obs_reset

        return obs, rewards, dones, info
