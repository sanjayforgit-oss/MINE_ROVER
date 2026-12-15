"""
M.I.N.E.R.S. NASA JPL Open Source Rover (OSR) Digital Twin Builder
Constructs the authentic articulated NASA JPL OSR model in NVIDIA Newton / Warp.
Uses real CAD meshes for all components with zero simplified block geometries.
"""

from typing import Dict, List
import warp as wp
import newton

from .rover_config import RoverConfig
from .geometry import (
    attach_nasa_chassis_mesh,
    attach_nasa_rocker_mesh,
    attach_nasa_bogie_mesh,
    attach_nasa_corner_mesh,
    attach_nasa_wheel_mesh
)
from .joints import (
    add_rocker_joint,
    add_bogie_joint,
    add_corner_joint,
    add_wheel_joint
)

class MinersRover:
    """
    Authentic NASA JPL Open Source Rover (OSR) 6-Wheel Rocker-Bogie Robot.
    Architecture:
      - 1 Central Space-Frame Chassis (body_box.stl + differential.stl + LiDAR)
      - 2 Articulated Rocker Arms (left/right_rocker_asm.stl)
      - 2 Articulated Bogie Arms (left/right_bogie_asm.stl)
      - 4 Corner Steering Knuckles with Servos (front/back_left/right_steering_asm.stl)
      - 6 Authentic NASA Treaded Wheels (wheel_asm.stl)
      - 1 Mechanical Differential Mimic Coupling (top rocker differential constraint)
      - 4-Wheel Steering (4WS) + 6WD drive with zero-scrub point turns
    """
    
    def __init__(self, config: RoverConfig = None):
        self.config = config or RoverConfig()
        
        # Link / Body IDs
        self.chassis_id: int = -1
        self.rocker_ids: Dict[str, int] = {}
        self.bogie_ids: Dict[str, int] = {}
        self.corner_ids: Dict[str, int] = {}
        self.wheel_ids: Dict[str, int] = {}
        
        # Joint IDs
        self.root_joint_id: int = -1
        self.rocker_joint_ids: Dict[str, int] = {}
        self.bogie_joint_ids: Dict[str, int] = {}
        self.steer_joint_ids: Dict[str, int] = {}
        self.wheel_joint_ids: Dict[str, int] = {}
        self.all_joint_ids: List[int] = []
        self.differential_constraint_id: int = -1
        
    def build(
        self,
        builder: newton.ModelBuilder,
        spawn_pos: wp.vec3 = wp.vec3(0.0, 0.0, 0.35),
        enable_6ws: bool = False,
    ) -> int:
        """
        Builds the authentic NASA JPL OSR in the Newton ModelBuilder.
        When enable_6ws=True, adds active Z-axis steering servos to the middle wheels too (6WS crab-walk).
        """
        cfg = self.config
        
        # 1. Central Chassis Link (NASA Space-Frame + Differential + LiDAR)
        self.chassis_id = builder.add_link(
            mass=cfg.chassis_mass,
            label="nasa_osr_chassis"
        )
        attach_nasa_chassis_mesh(builder, self.chassis_id, cfg)
        builder.body_q[self.chassis_id] = wp.transform(spawn_pos, wp.quat_identity())
        self.root_joint_id = builder.add_joint_free(self.chassis_id)
        self.all_joint_ids.append(self.root_joint_id)
        
        # 2. Left and Right Rocker-Bogie Suspension Assemblies
        for side in ["left", "right"]:
            sign = 1.0 if side == "left" else -1.0
            
            # --- Main Rocker Arm ---
            rocker_pos = wp.vec3(
                spawn_pos[0] + cfg.rocker_pivot_x,
                spawn_pos[1] + sign * cfg.rocker_pivot_y,
                spawn_pos[2] + cfg.rocker_pivot_z
            )
            rocker_id = builder.add_link(
                mass=cfg.rocker_mass,
                label=f"nasa_rocker_{side}"
            )
            attach_nasa_rocker_mesh(builder, rocker_id, side, cfg)
            builder.body_q[rocker_id] = wp.transform(rocker_pos, wp.quat_identity())
            self.rocker_ids[side] = rocker_id
            
            # Rocker Pivot Joint to Chassis (Pitch articulation)
            j_rocker = add_rocker_joint(builder, self.chassis_id, rocker_id, side, cfg)
            self.rocker_joint_ids[side] = j_rocker
            self.all_joint_ids.append(j_rocker)
            
            # --- Front Corner Steering Knuckle (mounted on Rocker tip) ---
            corner_f_label = f"corner_{side[0]}f"
            corner_f_rel = wp.vec3(
                cfg.front_corner_x,
                sign * cfg.front_corner_y,
                cfg.front_corner_z
            )
            corner_f_pos = wp.vec3(
                rocker_pos[0] + corner_f_rel[0],
                rocker_pos[1] + corner_f_rel[1],
                rocker_pos[2] + corner_f_rel[2]
            )
            corner_f_id = builder.add_link(
                mass=cfg.corner_mass,
                label=corner_f_label
            )
            attach_nasa_corner_mesh(builder, corner_f_id, side, "front", cfg)
            builder.body_q[corner_f_id] = wp.transform(corner_f_pos, wp.quat_identity())
            self.corner_ids[corner_f_label] = corner_f_id
            
            steer_f_name = f"steer_{side[0]}f"
            j_steer_f = add_corner_joint(builder, rocker_id, corner_f_id, corner_f_rel, label=steer_f_name, config=cfg)
            self.steer_joint_ids[steer_f_name] = j_steer_f
            self.all_joint_ids.append(j_steer_f)
            
            # --- Front Wheel (mounted on Front Corner Knuckle) ---
            wf_label = f"wheel_{side[0]}f"  # wheel_lf or wheel_rf
            wf_rel = wp.vec3(0.0, 0.0, cfg.corner_wheel_drop_z)
            wf_pos = wp.vec3(
                corner_f_pos[0] + wf_rel[0],
                corner_f_pos[1] + wf_rel[1],
                corner_f_pos[2] + wf_rel[2]
            )
            wf_id = builder.add_link(
                mass=cfg.wheel_mass,
                label=wf_label
            )
            attach_nasa_wheel_mesh(builder, wf_id, side, cfg, label=wf_label)
            builder.body_q[wf_id] = wp.transform(wf_pos, wp.quat_identity())
            self.wheel_ids[wf_label] = wf_id
            
            j_wf = add_wheel_joint(builder, corner_f_id, wf_id, wf_rel, label=f"joint_{wf_label}", config=cfg)
            self.wheel_joint_ids[wf_label] = j_wf
            self.all_joint_ids.append(j_wf)
            
            # --- Bogie Arm (pivot mounted on Rocker) ---
            bogie_rel = wp.vec3(
                cfg.bogie_pivot_x,
                sign * cfg.bogie_pivot_y,
                cfg.bogie_pivot_z
            )
            bogie_pos = wp.vec3(
                rocker_pos[0] + bogie_rel[0],
                rocker_pos[1] + bogie_rel[1],
                rocker_pos[2] + bogie_rel[2]
            )
            bogie_id = builder.add_link(
                mass=cfg.bogie_mass,
                label=f"nasa_bogie_{side}"
            )
            attach_nasa_bogie_mesh(builder, bogie_id, side, cfg)
            builder.body_q[bogie_id] = wp.transform(bogie_pos, wp.quat_identity())
            self.bogie_ids[side] = bogie_id
            
            j_bogie = add_bogie_joint(builder, rocker_id, bogie_id, side, cfg)
            self.bogie_joint_ids[side] = j_bogie
            self.all_joint_ids.append(j_bogie)
            
            # --- Middle Wheel (mounted on Bogie; active steering knuckle if enable_6ws) ---
            wm_label = f"wheel_{side[0]}m"  # wheel_lm or wheel_rm
            wm_rel = wp.vec3(
                cfg.mid_wheel_x,
                sign * cfg.mid_wheel_y,
                cfg.mid_wheel_z
            )
            wm_pos = wp.vec3(
                bogie_pos[0] + wm_rel[0],
                bogie_pos[1] + wm_rel[1],
                bogie_pos[2] + wm_rel[2]
            )
            if enable_6ws:
                cm_label = f"corner_{side[0]}m"
                cm_id = builder.add_link(mass=cfg.corner_mass, label=cm_label)
                builder.body_q[cm_id] = wp.transform(wm_pos, wp.quat_identity())
                self.corner_ids[cm_label] = cm_id
                j_steer_m = add_corner_joint(builder, bogie_id, cm_id, wm_rel, label=f"steer_{side[0]}m", config=cfg)
                self.steer_joint_ids[f"steer_{side[0]}m"] = j_steer_m
                self.all_joint_ids.append(j_steer_m)

                wm_id = builder.add_link(mass=cfg.wheel_mass, label=wm_label)
                attach_nasa_wheel_mesh(builder, wm_id, side, cfg, label=wm_label)
                builder.body_q[wm_id] = wp.transform(wm_pos, wp.quat_identity())
                self.wheel_ids[wm_label] = wm_id

                j_wm = add_wheel_joint(builder, cm_id, wm_id, wp.vec3(0.0, 0.0, 0.0), label=f"joint_{wm_label}", config=cfg)
                self.wheel_joint_ids[wm_label] = j_wm
                self.all_joint_ids.append(j_wm)
            else:
                wm_id = builder.add_link(
                    mass=cfg.wheel_mass,
                    label=wm_label
                )
                attach_nasa_wheel_mesh(builder, wm_id, side, cfg, label=wm_label)
                builder.body_q[wm_id] = wp.transform(wm_pos, wp.quat_identity())
                self.wheel_ids[wm_label] = wm_id
                
                j_wm = add_wheel_joint(builder, bogie_id, wm_id, wm_rel, label=f"joint_{wm_label}", config=cfg)
                self.wheel_joint_ids[wm_label] = j_wm
                self.all_joint_ids.append(j_wm)
            
            # --- Back Corner Steering Knuckle (mounted on Bogie tip) ---
            corner_r_label = f"corner_{side[0]}r"
            corner_r_rel = wp.vec3(
                cfg.back_corner_x,
                sign * cfg.back_corner_y,
                cfg.back_corner_z
            )
            corner_r_pos = wp.vec3(
                bogie_pos[0] + corner_r_rel[0],
                bogie_pos[1] + corner_r_rel[1],
                bogie_pos[2] + corner_r_rel[2]
            )
            corner_r_id = builder.add_link(
                mass=cfg.corner_mass,
                label=corner_r_label
            )
            attach_nasa_corner_mesh(builder, corner_r_id, side, "back", cfg)
            builder.body_q[corner_r_id] = wp.transform(corner_r_pos, wp.quat_identity())
            self.corner_ids[corner_r_label] = corner_r_id
            
            steer_r_name = f"steer_{side[0]}r"
            j_steer_r = add_corner_joint(builder, bogie_id, corner_r_id, corner_r_rel, label=steer_r_name, config=cfg)
            self.steer_joint_ids[steer_r_name] = j_steer_r
            self.all_joint_ids.append(j_steer_r)
            
            # --- Back Wheel (mounted on Back Corner Knuckle) ---
            wr_label = f"wheel_{side[0]}r"  # wheel_lr or wheel_rr
            wr_rel = wp.vec3(0.0, 0.0, cfg.corner_wheel_drop_z)
            wr_pos = wp.vec3(
                corner_r_pos[0] + wr_rel[0],
                corner_r_pos[1] + wr_rel[1],
                corner_r_pos[2] + wr_rel[2]
            )
            wr_id = builder.add_link(
                mass=cfg.wheel_mass,
                label=wr_label
            )
            attach_nasa_wheel_mesh(builder, wr_id, side, cfg, label=wr_label)
            builder.body_q[wr_id] = wp.transform(wr_pos, wp.quat_identity())
            self.wheel_ids[wr_label] = wr_id
            
            j_wr = add_wheel_joint(builder, corner_r_id, wr_id, wr_rel, label=f"joint_{wr_label}", config=cfg)
            self.wheel_joint_ids[wr_label] = j_wr
            self.all_joint_ids.append(j_wr)
            
        # 3. Differential Rocker Mimic Coupling Constraint
        # Mechanically couples Left and Right rockers: theta_left = -theta_right
        j_rocker_l = self.rocker_joint_ids["left"]
        j_rocker_r = self.rocker_joint_ids["right"]
        self.differential_constraint_id = builder.add_constraint_mimic(
            j_rocker_l,
            j_rocker_r,
            coef1=-1.0
        )
        
        # 4. Group all joints into the main rover articulation
        builder.add_articulation(self.all_joint_ids, label="nasa_osr_rover")
        
        return self.chassis_id
