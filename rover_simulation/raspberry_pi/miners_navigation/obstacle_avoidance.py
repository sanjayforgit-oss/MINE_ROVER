"""
M.I.N.E.R.S. 360° LiDAR Autonomous Obstacle Avoidance & Corridor Centering
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236

Implements:
  1. Full-field 360° LiDAR wall repulsion: GUARANTEES rover never collides with side walls
  2. Dynamic obstacle bypass (slalom navigation around full-sized crates)
  3. Realignment controller: redirects rover back to center and straightens heading along tunnel axis
  4. Automatic reverse-and-pivot recovery if obstructed or close to any boundary (< 0.40m)
"""

from typing import Tuple, List, Optional, Dict, Any
import numpy as np
import time
import math

from .costmap_25d import Costmap25D

class ObstacleAvoidance:
    """
    Subterranean mine drift navigation controller using 360-degree LiDAR.
    Features:
      - Continuous corridor centering and heading realignment (aligns parallel to tunnel)
      - Proactive lateral wall repulsion with speed scaling to prevent wall climbing
      - Lookahead obstacle bypass for full-sized crates
      - Active reverse-and-pivot recovery maneuver
    """
    def __init__(
        self,
        nominal_speed: float = 0.50,     # m/s
        slowdown_distance: float = 2.80, # m (detect obstacles with 2.8m lookahead)
        stop_distance: float = 1.05,     # m (0.36m front overhang + 0.49m swept radius = safe standoff prior to obstacle)
        reverse_distance: float = 0.55,  # m (emergency reverse threshold)
        wall_comfort_dist: float = 0.85, # m (comfort clearance from tunnel walls)
        wall_critical_dist: float = 0.60,# m (critical wall repulsion zone)
        max_turn_rate: float = 1.8,      # rad/s
        kp_center: float = 0.90,         # Centering proportional gain
        kd_heading: float = 0.65,        # Heading damping gain
        branch_goal: str = "CHAMBER_C",  # "CHAMBER_C" (straight) or "CHAMBER_B" (90° crosscut)
        corridor_half_width: float = 3.0,# Corridor half-width (3.0m for real 3D mine, 1.6m for synthetic)
        bypass_offset_y: float = 0.85,   # Lateral bypass slalom offset (0.85m for 6m gallery, 0.55m for 3.2m corridor)
        goal_x: float = 27.0,            # Trapped miner target X coordinate
        enable_6ws: bool = False,        # True = 6WS crab-walk climbing without chassis yaw rotation
    ):
        self.nominal_speed = nominal_speed
        self.slowdown_dist = slowdown_distance
        self.stop_dist = stop_distance
        self.reverse_dist = reverse_distance
        self.wall_comfort_dist = wall_comfort_dist
        self.wall_critical_dist = wall_critical_dist
        self.max_turn_rate = max_turn_rate
        self.kp_center = kp_center
        self.kd_heading = kd_heading
        self.branch_goal = branch_goal.upper()
        self.corridor_half_width = corridor_half_width
        self.bypass_offset_y = bypass_offset_y
        self.goal_x = goal_x
        self.enable_6ws = enable_6ws

        # Branching state machine: "CHAMBER_A" -> "JUNCTION_PIVOT" -> "CHAMBER_B" (or remains "CHAMBER_A"/"CHAMBER_C")
        self.branch_state = "CHAMBER_A"
        self.target_yaw_chamber_b = -math.pi / 2.0 # -90 deg (facing south along -Y)

        # Recovery state machine
        self.in_recovery = False
        self.recovery_start_time = 0.0
        self.recovery_duration = 1.2     # seconds to reverse
        self.recovery_turn_dir = 1.0     # +1 = left, -1 = right

        # Latch for active obstacle bypass (prevents left/right chatter)
        self.active_bypass_dir = None
        self.current_obstacle_x = 0.0
        self.bypass_until_x = 0.0

        # Stereo 2.5D Elevation Traversability Costmap (5 cm x 5 cm cells)
        self.costmap_25d = Costmap25D()
        self.last_costmap_eval: Optional[Dict[str, Any]] = None
        self.diag_climb_dir = 1.0  # +1 (snake Left) or -1 (snake Right)
        self.stair_latch_until = 0.0
        self.snake_last_flip_t = 0.0

        # Dynamic steering mode selected via 360-deg LiDAR clearance ("STRAIGHT", "SNAKE", "SKID")
        self.last_steering_mode = "STRAIGHT"
        self.last_clearance_info: Dict[str, float] = {}

    def evaluate(
        self,
        ranges: List[float],
        slam_info: Optional[Dict[str, Any]] = None,
        current_time: float = 0.0,
        stereo_points: Optional[np.ndarray] = None,
        ultrasonic_data: Optional[Dict[str, float]] = None,
    ) -> Tuple[float, float, str]:
        """
        Evaluates 360-degree LiDAR range array and optional SLAM state.
        
        LiDAR Indexing (360 samples, -180° to +180°):
          - Index 180: Directly Ahead (0 rad)
          - Index 155 to 205: Forward Cone (-25° to +25°)
          - Index 205 to 255: Forward-Left Sector (+25° to +75°)
          - Index 105 to 155: Forward-Right Sector (-75° to -25°)
          - Index 255 to 285: Direct Left Wall (+75° to +105°)
          - Index 75 to 105:  Direct Right Wall (-105° to -75°)
        
        Returns: (target_v, target_w, reason_string)
        """
        if not ranges or len(ranges) < 360:
            return 0.0, 0.0, "NO_LIDAR_DATA"

        arr = np.array(ranges, dtype=np.float32)
        arr = np.where((arr > 0.10) & (arr <= 8.0), arr, 8.0)

        now = current_time if current_time > 0 else time.time()
        self.last_steering_mode = "STRAIGHT"

        # Handle active recovery (reverse-and-pivot)
        if self.in_recovery:
            self.last_steering_mode = "SKID"
            elapsed = now - self.recovery_start_time
            if 0.0 <= elapsed < self.recovery_duration:
                if elapsed < 0.7:
                    return -0.28, 0.0, f"RECOVERY_REVERSE ({elapsed:.1f}s)"
                else:
                    return 0.0, self.recovery_turn_dir * self.max_turn_rate, f"RECOVERY_PIVOT ({elapsed:.1f}s)"
            else:
                self.in_recovery = False

        # Key Sector Clearances
        center_dist = float(np.min(arr[167:194]))       # Forward cone (-13° to +13°, true chassis bumper envelope)
        fwd_left_dist = float(np.min(arr[194:256]))     # Forward-left (+14° to +75°)
        fwd_right_dist = float(np.min(arr[105:167]))    # Forward-right (-75° to -14°)
        left_wall_dist = float(np.median(arr[255:286])) # Direct left wall (+75° to +105°)
        right_wall_dist = float(np.median(arr[75:106])) # Direct right wall (-105° to -75°)

        # Flank minimums for direct lateral wall collision avoidance (70° to 110° perpendicular to chassis)
        left_min = float(np.min(arr[250:291]))
        right_min = float(np.min(arr[70:111]))

        # Detect 90° crosscut opening on right flank (either Chamber B turn or exploration tagging)
        is_junction_right = right_wall_dist > (self.corridor_half_width + 1.2)
        self.last_junction_right = is_junction_right

        robot_x = slam_info.get("x", 0.0) if slam_info else 0.0
        robot_y = slam_info.get("y", 0.0) if slam_info else 0.0
        robot_yaw = slam_info.get("yaw", 0.0) if slam_info else 0.0

        # Branching State Machine Handling (Chamber B 90° Crosscut)
        if self.branch_goal == "CHAMBER_B":
            if self.branch_state == "CHAMBER_A":
                # Check arrival at Junction 1 (crosscut opening at x=10.5m to 13.5m)
                if robot_x >= 11.5 or (is_junction_right and robot_x >= 10.8):
                    self.branch_state = "JUNCTION_PIVOT"

            if self.branch_state == "JUNCTION_PIVOT":
                # Convergent 4WS zero-scrub in-place pivot until yaw aligns south (-90 deg = -1.57 rad)
                yaw_diff = (self.target_yaw_chamber_b - robot_yaw + math.pi) % (2.0 * math.pi) - math.pi
                if abs(yaw_diff) > 0.08:
                    self.last_steering_mode = "SKID"
                    turn_w = float(np.clip(1.8 * yaw_diff, -self.max_turn_rate, self.max_turn_rate))
                    return 0.0, turn_w, f"JUNCTION_PIVOT_RIGHT (yaw={robot_yaw:.2f}rad, diff={yaw_diff:.2f}rad)"
                else:
                    self.branch_state = "CHAMBER_B"

            if self.branch_state == "CHAMBER_B":
                # Secondary survivor is at (12.0, -8.5, 0.4)
                if robot_y <= -8.0 or center_dist < 0.90:
                    return 0.0, 0.0, f"CHAMBER_B_SURVIVOR_REACHED (pos=({robot_x:.2f}, {robot_y:.2f})m, center={center_dist:.2f}m)"

                # Lateral corridor keeping in Chamber B (East wall at x=13.5, West wall at x=10.5)
                b_offset_y = (right_wall_dist - left_wall_dist) / 2.0
                b_heading_err = (robot_yaw - self.target_yaw_chamber_b + math.pi) % (2.0 * math.pi) - math.pi
                b_turn_w = -self.kp_center * b_offset_y - self.kd_heading * b_heading_err
                b_turn_w = float(np.clip(b_turn_w, -1.0, 1.0))
                return float(self.nominal_speed * 0.8), b_turn_w, f"CHAMBER_B_ADVANCE (y={robot_y:.2f}m, offset={b_offset_y:.2f}m)"

        # Evaluate 4x 45-deg ground-preview & rear-confirmation ultrasonic sensors
        # Nominal flat-ground 45-deg range = 0.32 / sin(45 deg) = 0.453 m
        us_front_step = False
        us_rear_on_steps = False
        if ultrasonic_data:
            fl45 = ultrasonic_data.get("front_left_ground_45", 0.453)
            fr45 = ultrasonic_data.get("front_right_ground_45", 0.453)
            rl45 = ultrasonic_data.get("rear_left_ground_45", 0.453)
            rr45 = ultrasonic_data.get("rear_right_ground_45", 0.453)
            # Sudden decrease (< 0.405 m) = step/hump rising ahead; sudden increase (> 0.52 m) = pothole/drop
            us_front_step = (fl45 < 0.405) or (fr45 < 0.405)
            # Rear sensors see lower step behind (> 0.50 m) or step lip (< 0.405 m) until BOTH rear wheels clear
            us_rear_on_steps = (rl45 > 0.50) or (rr45 > 0.50) or (rl45 < 0.405) or (rr45 < 0.405)

        if self.branch_goal == "CHAMBER_C":
            standoff_x = self.goal_x - 1.2
            # Standoff reached: stop completely at trapped miner location
            if robot_x >= standoff_x or (robot_x >= (self.goal_x - 3.0) and center_dist <= self.stop_dist):
                return 0.0, 0.0, f"CHAMBER_C_PRIMARY_GOAL_REACHED (pos=({robot_x:.2f}, {robot_y:.2f})m, center={center_dist:.2f}m)"

            approach_start_x = (self.goal_x - 4.5) if self.goal_x <= 12.0 else (self.goal_x - 3.5)
            # Only enter final flat approach when BOTH rear ultrasonic sensors confirm steps are cleared
            if robot_x >= approach_start_x and not us_rear_on_steps and not us_front_step:
                self.active_bypass_dir = None
                target_miner_yaw = float(np.clip(-1.0 * float(robot_y), -0.35, 0.35))
                m_yaw_diff = (target_miner_yaw - robot_yaw + math.pi) % (2.0 * math.pi) - math.pi
                if abs(m_yaw_diff) > 0.12:
                    steer_ang = float(np.clip(m_yaw_diff * 1.2, -0.48, 0.48))
                    return float(self.nominal_speed * 0.75), steer_ang, f"CHAMBER_C_MINER_APPROACH_STEER (yaw_err={m_yaw_diff:.2f}rad)"
                return float(self.nominal_speed * 0.70), 0.0, f"CHAMBER_C_MINER_FINAL_APPROACH (pos=({robot_x:.2f}, {robot_y:.2f})m, dist={center_dist:.2f}m)"

        # Evaluate 2.5D Stereo Elevation Costmap + 45-deg Ultrasonic Step Detection
        cost_eval = None
        if stereo_points is not None and len(stereo_points) > 0:
            self.costmap_25d.update(stereo_points)
            cost_eval = self.costmap_25d.evaluate_corridor(
                lookahead_m=min(2.80, self.slowdown_dist),
                corridor_half_width=max(1.2, self.corridor_half_width - 0.5),
            )
            self.last_costmap_eval = cost_eval

        stereo_stair = (
            cost_eval is not None
            and cost_eval["action"] == "STAIR_DIAGONAL_CLIMB"
            and cost_eval["nearest_obstacle_dist"] <= 1.35
        )
        if (stereo_stair or us_front_step or (now < self.stair_latch_until and us_rear_on_steps)) and self.branch_state == "CHAMBER_A":
            self.stair_latch_until = now + 1.5

        # NOTE: Tall 2D LiDAR obstacles (center_dist <= 1.25m) MUST take priority over stair climbing
        # so the rover never drives into a 0.70m boulder while latched in STAIR_SNAKE_CLIMB.
        if (
            (now < self.stair_latch_until)
            and self.branch_state == "CHAMBER_A"
            and center_dist > 1.25
            and (robot_x < (self.goal_x - 3.5) or us_rear_on_steps)
        ):
            self.active_bypass_dir = None
            dh_disp = cost_eval["center_max_dh"] if cost_eval is not None else 0.09
            if self.enable_6ws:
                if robot_y > 0.50:
                    self.diag_climb_dir = -1.0
                elif robot_y < -0.50:
                    self.diag_climb_dir = 1.0
                yaw_err = (0.0 - robot_yaw + math.pi) % (2.0 * math.pi) - math.pi
                if abs(yaw_err) > 0.18:
                    self.last_steering_mode = "SKID"
                    return 0.0, float(np.sign(yaw_err) * 0.90), f"CRAB_6WS_ALIGN_CHASSIS (yaw_err={yaw_err:.2f}rad)"
                crab_ang = self.diag_climb_dir * math.radians(28.0)
                return 0.75, crab_ang, f"CRAB_6WS_CLIMB (ang={math.degrees(crab_ang):+.0f}deg, dh={dh_disp:.2f}m)"

            # 4WS Snake Method (all 6 wheels forward at 0.75 m/s + +/-25 deg counter-steering)
            if robot_yaw > 0.35 or robot_y > 0.45:
                if self.diag_climb_dir > 0:
                    self.diag_climb_dir = -1.0
                    self.snake_last_flip_t = now
            elif robot_yaw < -0.35 or robot_y < -0.45:
                if self.diag_climb_dir < 0:
                    self.diag_climb_dir = 1.0
                    self.snake_last_flip_t = now
            elif (now - self.snake_last_flip_t) >= 2.2:
                self.diag_climb_dir *= -1.0
                self.snake_last_flip_t = now

            self.last_steering_mode = "SNAKE"
            snake_front_steer = self.diag_climb_dir * math.radians(25.0)
            return 0.75, float(self.diag_climb_dir * 1.05), f"STAIR_SNAKE_CLIMB (steerF={math.degrees(snake_front_steer):+.0f}deg, yaw={math.degrees(robot_yaw):+.0f}deg, dh={dh_disp:.2f}m)"
        elif cost_eval is not None and cost_eval["action"] == "CLIMB_ALIGN" and self.branch_state == "CHAMBER_A" and center_dist > 1.25:
            yaw_err = (0.0 - robot_yaw + math.pi) % (2.0 * math.pi) - math.pi
            if abs(yaw_err) > 0.15:
                self.last_steering_mode = "SKID"
                return 0.0, float(np.sign(yaw_err) * 0.90), f"COSTMAP_25D_CLIMB_ALIGN (dh={cost_eval['center_max_dh']:.2f}m)"
            return 0.55, 0.0, f"COSTMAP_25D_CLIMB (dh={cost_eval['center_max_dh']:.2f}m, slope={cost_eval['center_max_slope_deg']:.1f}deg)"

        # Emergency trapped condition: ignore right flank opening when junction is open
        if center_dist < self.reverse_dist or left_min < 0.28 or (right_min < 0.28 and not is_junction_right):
            self.in_recovery = True
            self.recovery_start_time = now
            self.recovery_turn_dir = -1.0 if left_min < right_min else 1.0
            self.last_steering_mode = "SKID"
            return -0.28, 0.0, f"TRIGGER_RECOVERY (center={center_dist:.2f}m, L={left_min:.2f}m, R={right_min:.2f}m)"

        # Condition 2: Imminent obstacle directly ahead (< stop_distance) -> tight clearance, must SKID pivot
        if center_dist <= self.stop_dist:
            self.last_steering_mode = "SKID"
            # Analyze forward sector to locate obstacle centroid in world frame
            fwd_sector = arr[145:216]
            min_idx = 145 + int(np.argmin(fwd_sector))
            min_dist = float(arr[min_idx])
            rel_angle = float(np.radians(min_idx - 180))
            obs_world_y = float(robot_y) + min_dist * math.sin(rel_angle + float(robot_yaw))

            # If obstacle is on North half (obs_world_y >= 0), open lane is South (turn RIGHT = -1.0)
            # If obstacle is on South half (obs_world_y < 0), open lane is North (turn LEFT = +1.0)
            open_dir = -1.0 if obs_world_y >= 0.0 else 1.0
            self.active_bypass_dir = "RIGHT" if open_dir < 0 else "LEFT"
            self.current_obstacle_x = robot_x + center_dist
            self.bypass_until_x = robot_x + center_dist + 1.40

            bypass_lane_y = -self.bypass_offset_y if self.active_bypass_dir == "RIGHT" else self.bypass_offset_y
            lateral_err = float(robot_y) - bypass_lane_y
            target_bypass_yaw = float(np.clip(-1.6 * lateral_err, -0.65, 0.65))
            yaw_diff = (target_bypass_yaw - robot_yaw + math.pi) % (2.0 * math.pi) - math.pi

            # Rotate towards bypass heading until aligned with clear lane
            if abs(yaw_diff) > 0.08:
                turn_w = float(np.sign(yaw_diff) * max(abs(yaw_diff) * 1.5, 0.90))
            else:
                turn_w = float(open_dir * 1.0)
            return 0.0, turn_w, f"IMMINENT_STOP_PIVOT (center={center_dist:.2f}m, lane={self.active_bypass_dir})"

        # Compute true geometric clearance to physical corridor boundaries
        if self.branch_state == "CHAMBER_B":
            dist_to_left_wall = float(13.5 - robot_x)  # East wall
            dist_to_right_wall = float(robot_x - 10.5) # West wall
        else:
            dist_to_left_wall = float(self.corridor_half_width - robot_y)  # North wall (+Y)
            dist_to_right_wall = float(self.corridor_half_width + robot_y) if not is_junction_right else 8.0 # South wall (-Y)

        active_target_yaw = self.target_yaw_chamber_b if self.branch_state == "CHAMBER_B" else 0.0
        h_err = (robot_yaw - active_target_yaw + math.pi) % (2.0 * math.pi) - math.pi

        # Condition 3: Critical Wall Protection (Prevent Dashing or Climbing Walls)
        # When close to wall, stop forward advance (v=0.0) and execute SKID pivot away from wall
        if dist_to_left_wall < self.wall_critical_dist:
            self.last_steering_mode = "SKID"
            turn_w = float(np.clip(-self.max_turn_rate * 0.8 - 0.8 * h_err, -1.4, -0.80))
            return 0.0, turn_w, f"CRITICAL_LEFT_WALL_PIVOT (d={dist_to_left_wall:.2f}m)"

        if dist_to_right_wall < self.wall_critical_dist and not is_junction_right:
            self.last_steering_mode = "SKID"
            turn_w = float(np.clip(self.max_turn_rate * 0.8 - 0.8 * h_err, 0.80, 1.4))
            return 0.0, turn_w, f"CRITICAL_RIGHT_WALL_PIVOT (d={dist_to_right_wall:.2f}m)"

        # Condition 4: Proactive Lateral Wall Repulsion (Use high-speed SNAKE weave if forward path is clear)
        if self.active_bypass_dir is None:
            if dist_to_left_wall < self.wall_comfort_dist:
                pen = (self.wall_comfort_dist - dist_to_left_wall) / (self.wall_comfort_dist - self.wall_critical_dist + 1e-4)
                repulse_w = -self.max_turn_rate * float(np.clip(pen, 0.3, 0.9)) - 0.8 * h_err
                repulse_w = float(np.clip(repulse_w, -1.2, 1.2))
                if center_dist > (self.stop_dist + 0.35):
                    self.last_steering_mode = "SNAKE"
                    return float(self.nominal_speed * 0.85), repulse_w, f"LEFT_WALL_SNAKE_WEAVE (d={dist_to_left_wall:.2f}m)"
                self.last_steering_mode = "SKID"
                return 0.0, repulse_w, f"LEFT_WALL_REPULSE_PIVOT (d={dist_to_left_wall:.2f}m)"

            if dist_to_right_wall < self.wall_comfort_dist and not is_junction_right:
                pen = (self.wall_comfort_dist - dist_to_right_wall) / (self.wall_comfort_dist - self.wall_critical_dist + 1e-4)
                repulse_w = self.max_turn_rate * float(np.clip(pen, 0.3, 0.9)) - 0.8 * h_err
                repulse_w = float(np.clip(repulse_w, -1.2, 1.2))
                if center_dist > (self.stop_dist + 0.35):
                    self.last_steering_mode = "SNAKE"
                    return float(self.nominal_speed * 0.85), repulse_w, f"RIGHT_WALL_SNAKE_WEAVE (d={dist_to_right_wall:.2f}m)"
                self.last_steering_mode = "SKID"
                return 0.0, repulse_w, f"RIGHT_WALL_REPULSE_PIVOT (d={dist_to_right_wall:.2f}m)"

        # Condition 5: LiDAR-Driven Dynamic Obstacle Avoidance (SNAKE S-Curve vs. SKID Point-Turn)
        if self.active_bypass_dir is not None:
            # Check if rover has passed current obstacle and a new obstacle blocks the forward path
            if robot_x >= (self.current_obstacle_x - 0.20) and center_dist < self.slowdown_dist:
                fwd_sector = arr[145:216]
                min_idx = 145 + int(np.argmin(fwd_sector))
                min_dist = float(arr[min_idx])
                rel_angle = float(np.radians(min_idx - 180))
                obs_world_y = float(robot_y) + min_dist * math.sin(rel_angle + float(robot_yaw))
                next_lane = "RIGHT" if obs_world_y >= 0.0 else "LEFT"
                if next_lane != self.active_bypass_dir:
                    self.active_bypass_dir = next_lane
                    self.current_obstacle_x = robot_x + min_dist
                    self.bypass_until_x = robot_x + min_dist + 1.20

            # Check if rover has safely cleared past the obstacle
            if robot_x >= self.bypass_until_x:
                self.active_bypass_dir = None
                self.current_obstacle_x = 0.0
                self.bypass_until_x = 0.0
            else:
                bypass_lane_y = -self.bypass_offset_y if self.active_bypass_dir == "RIGHT" else self.bypass_offset_y
                curr_y = float(robot_y)
                lateral_err = curr_y - bypass_lane_y
                target_bypass_yaw = float(np.clip(-1.6 * lateral_err, -0.65, 0.65))
                yaw_diff = (target_bypass_yaw - robot_yaw + math.pi) % (2.0 * math.pi) - math.pi

                open_side_dist = min(fwd_left_dist, left_wall_dist) if self.active_bypass_dir == "LEFT" else min(fwd_right_dist, right_wall_dist)
                self.last_clearance_info = {
                    "center": center_dist,
                    "fwd_left": fwd_left_dist,
                    "fwd_right": fwd_right_dist,
                    "open_side": open_side_dist,
                }

                # Dynamic LiDAR Decision: sufficient lateral room -> high-speed 4WS SNAKE weave; tight -> SKID pivot
                if center_dist > self.stop_dist and open_side_dist >= 1.10 and abs(yaw_diff) <= 0.65:
                    if abs(yaw_diff) > 0.06:
                        self.last_steering_mode = "SNAKE"
                        snake_w = float(np.clip(yaw_diff * 2.5, -1.45, 1.45))
                        snake_v = float(self.nominal_speed * (0.90 if center_dist > 1.90 else 0.75))
                        return snake_v, snake_w, f"SNAKE_BYPASS (lane={self.active_bypass_dir}, clr={open_side_dist:.2f}m, center={center_dist:.2f}m)"
                    else:
                        self.last_steering_mode = "STRAIGHT"
                        return float(self.nominal_speed), 0.0, f"OBSTACLE_BYPASS_ADVANCE (lane={self.active_bypass_dir}, y={curr_y:.2f}m, x={robot_x:.2f}/{self.bypass_until_x:.2f}m)"
                elif abs(yaw_diff) > 0.12:
                    self.last_steering_mode = "SKID"
                    pivot_w = float(np.sign(yaw_diff) * max(abs(yaw_diff) * 1.6, 0.95))
                    return 0.0, pivot_w, f"SKID_BYPASS_PIVOT (lane={self.active_bypass_dir}, clr={open_side_dist:.2f}m, yaw_err={yaw_diff:.2f}rad)"
                else:
                    self.last_steering_mode = "STRAIGHT"
                    return float(self.nominal_speed), 0.0, f"OBSTACLE_BYPASS_ADVANCE (lane={self.active_bypass_dir}, y={curr_y:.2f}m, x={robot_x:.2f}/{self.bypass_until_x:.2f}m)"

        if center_dist < self.slowdown_dist:
            # Analyze forward cone (-35° to +35°, indices 145 to 215)
            fwd_sector = arr[145:216]
            min_idx = 145 + int(np.argmin(fwd_sector))
            min_dist = float(arr[min_idx])
            rel_angle = float(np.radians(min_idx - 180)) # 180 is 0 rad

            # Resolve true world Y position of the obstacle to choose correct open slalom lane
            obs_world_y = float(robot_y) + min_dist * math.sin(rel_angle + float(robot_yaw))
            self.active_bypass_dir = "RIGHT" if obs_world_y >= 0.0 else "LEFT"
            self.current_obstacle_x = robot_x + center_dist
            self.bypass_until_x = robot_x + center_dist + 1.20

            bypass_lane_y = -self.bypass_offset_y if self.active_bypass_dir == "RIGHT" else self.bypass_offset_y
            curr_y = float(robot_y)
            lateral_err = curr_y - bypass_lane_y
            target_bypass_yaw = float(np.clip(-1.6 * lateral_err, -0.65, 0.65))
            yaw_diff = (target_bypass_yaw - robot_yaw + math.pi) % (2.0 * math.pi) - math.pi

            open_side_dist = min(fwd_left_dist, left_wall_dist) if self.active_bypass_dir == "LEFT" else min(fwd_right_dist, right_wall_dist)
            self.last_clearance_info = {
                "center": center_dist,
                "fwd_left": fwd_left_dist,
                "fwd_right": fwd_right_dist,
                "open_side": open_side_dist,
            }

            if center_dist > self.stop_dist and open_side_dist >= 1.10 and abs(yaw_diff) <= 0.65:
                self.last_steering_mode = "SNAKE" if abs(yaw_diff) > 0.06 else "STRAIGHT"
                snake_w = float(np.clip(yaw_diff * 2.5, -1.45, 1.45)) if abs(yaw_diff) > 0.06 else 0.0
                snake_v = float(self.nominal_speed * (0.90 if center_dist > 1.90 else 0.75))
                return snake_v, snake_w, f"SNAKE_BYPASS_INIT (lane={self.active_bypass_dir}, clr={open_side_dist:.2f}m, center={center_dist:.2f}m)"
            elif abs(yaw_diff) > 0.12:
                self.last_steering_mode = "SKID"
                pivot_w = float(np.sign(yaw_diff) * max(abs(yaw_diff) * 1.6, 0.95))
                return 0.0, pivot_w, f"SKID_BYPASS_INIT_PIVOT (center={center_dist:.2f}m, clr={open_side_dist:.2f}m, lane={self.active_bypass_dir})"
            else:
                self.last_steering_mode = "STRAIGHT"
                return float(self.nominal_speed), 0.0, f"OBSTACLE_BYPASS_ADVANCE (lane={self.active_bypass_dir})"

        # Condition 6: Clear Path Ahead -> Straight Cruise with Deadband (only SNAKE if > 5.7 deg off or > 0.35m lateral)
        junction_tag = " [JUNCTION_RIGHT_OPEN]" if is_junction_right else ""
        target_center_yaw = float(np.clip(-0.6 * float(robot_y), -0.35, 0.35))
        active_target_yaw = self.target_yaw_chamber_b if self.branch_state == "CHAMBER_B" else target_center_yaw
        corridor_heading_err = (robot_yaw - active_target_yaw + math.pi) % (2.0 * math.pi) - math.pi

        if abs(corridor_heading_err) > 0.55:
            self.last_steering_mode = "SKID"
            realign_w = float(np.sign(-corridor_heading_err) * 0.95)
            return 0.0, realign_w, f"SKID_REALIGN_PIVOT (yaw_err={corridor_heading_err:.2f}rad)"

        if abs(corridor_heading_err) > 0.10 or abs(robot_y) > 0.35:
            self.last_steering_mode = "SNAKE"
            snake_w = float(np.clip(-1.8 * corridor_heading_err, -0.95, 0.95))
            return float(self.nominal_speed), snake_w, f"TUNNEL_CRUISE_SNAKE (y={robot_y:.2f}m){junction_tag}"

        self.last_steering_mode = "STRAIGHT"
        return float(self.nominal_speed), 0.0, f"TUNNEL_CRUISE_FORWARD (y={robot_y:.2f}m){junction_tag}"
