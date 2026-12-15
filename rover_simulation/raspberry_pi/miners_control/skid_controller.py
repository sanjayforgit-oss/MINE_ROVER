"""
M.I.N.E.R.S. 6-Wheel Drive & 4-Wheel Steering (4WS) Controller
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

from typing import Tuple, List, Optional
import math
import numpy as np

class SkidSteerController:
    """
    Kinematic and safety controller for 6-wheel rocker-bogie rover.
    Supports:
      1. Forward / Reverse straight travel with 4 corners straightened (0 rad)
      2. Zero-Scrub Point Turn (Rotate-in-place) with 4 corners converged tangentially
         to the rotation circle centered at chassis origin (NASA JPL OSR / Curiosity architecture).
         Eliminates lateral scrubbing, rocker-bogie twist, and wheel lift.
      3. Coordinated Ackermann curve steering during simultaneous linear translation and turning.
    """
    def __init__(
        self,
        wheel_radius: float = 0.075,
        track_width: float = 0.46,
        max_linear_v: float = 1.25,    # m/s (matches 150 RPM ~1.18 m/s motors)
        max_angular_w: float = 2.0,    # rad/s
        max_accel_v: float = 3.0,      # m/s^2 (crisp acceleration on dry rock)
        max_accel_w: float = 4.5,      # rad/s^2
    ):
        self.r = wheel_radius
        self.w = track_width
        self.max_v = max_linear_v
        self.max_w = max_angular_w
        self.max_a_v = max_accel_v
        self.max_a_w = max_accel_w

        # Authentic NASA JPL OSR geometry offsets (meters)
        self.Lf = 0.2826   # Distance to front axle
        self.Lr = 0.2590   # Distance to rear axle
        self.Wf = 0.2300   # Half track width at front corners
        self.Wr = 0.2300   # Half track width at rear corners
        self.Wm = 0.2729   # Half track width at middle wheels

        # Radii to wheel contact patches from chassis center
        self.Rf = math.hypot(self.Lf, self.Wf)  # ~0.364 m
        self.Rr = math.hypot(self.Lr, self.Wr)  # ~0.346 m
        self.Rm = self.Wm                       # ~0.273 m

        # Maximum corner steering angle bound: 40.0 degrees (0.698 rad)
        # Prevents wheel-suspension binding, scrub chatter, and chassis vibration
        self.max_steer_angle = math.radians(40.0)

        # Tangential point-turn angles (radians) bounded strictly by max_steer_angle <= 40 deg
        self.theta_f = min(math.atan2(self.Lf, self.Wf), self.max_steer_angle)  # 40.0 deg (0.698 rad)
        self.theta_r = min(math.atan2(self.Lr, self.Wr), self.max_steer_angle)  # 40.0 deg (0.698 rad)

        self.current_v = 0.0
        self.current_w = 0.0

        # Corner steer angles: [steer_lf, steer_lr, steer_rf, steer_rr] in radians
        self.current_steer_angles = [0.0, 0.0, 0.0, 0.0]
        self.target_steer_angles = [0.0, 0.0, 0.0, 0.0]

    def compute_4ws(
        self,
        target_v: float,
        target_w: float,
        dt: float = 0.02,
        actual_steer_angles: Optional[List[float]] = None
    ) -> Tuple[float, float, List[float], List[float]]:
        """
        Computes rate-limited chassis velocities, 6 wheel drive speeds, and 4 corner steering servo angles.
        Implements Steer-Before-Drive (NASA Mars Rover Protocol): holds drive wheels stationary while
        servos articulate to target angles to eliminate tire scrubbing and suspension disruption.
        Returns: (ramped_v, ramped_w, [w_lf, w_lm, w_lr, w_rf, w_rm, w_rr], [steer_lf, steer_lr, steer_rf, steer_rr])
        """
        # Clamp targets
        clamped_v = float(np.clip(target_v, -self.max_v, self.max_v))
        clamped_w = float(np.clip(target_w, -self.max_w, self.max_w))

        # Acceleration rate limiting
        dv_max = self.max_a_v * dt
        dw_max = self.max_a_w * dt

        diff_v = clamped_v - self.current_v
        diff_w = clamped_w - self.current_w

        self.current_v += float(np.clip(diff_v, -dv_max, dv_max))
        self.current_w += float(np.clip(diff_w, -dw_max, dw_max))

        v = self.current_v
        w = self.current_w

        # Mode Selection:
        # Convergent 4WS Skid-Steering:
        # A true turn is commanded when |w| > 0.05 or |clamped_w| > 0.05 or (|v| < 0.05 and |w| > 0.02)
        # During any true turn:
        # 1. Zero-Forward Advance: Linear velocity v is zeroed during turns to execute an in-place pivot.
        # 2. 4 Corner wheels ALWAYS converge toward the center circle
        #    (LF: -theta_f inward right, RF: +theta_f inward left,
        #     LR: +theta_r outward left, RR: -theta_r outward right)
        # 3. Universal Opposite Wheel Rotation Rule:
        #    - Turn LEFT (w > 0): ALL 3 left wheels rotate BACK (-), ALL 3 right wheels rotate FRONT (+)
        #    - Turn RIGHT (w < 0): ALL 3 left wheels rotate FRONT (+), ALL 3 right wheels rotate BACK (-)
        #    - Left and right wheels must NEVER both rotate forward during a turn!
        is_turning = (abs(w) > 0.05) or (abs(clamped_w) > 0.05) or (abs(v) < 0.05 and abs(w) > 0.02)
        if is_turning:
            self.current_v = 0.0  # Decouple forward motion: turning is a pure skid point-turn
            self.target_steer_angles = [
                -self.theta_f,  # LF: inward right toward middle
                +self.theta_r,  # LR: outward left tangent
                +self.theta_f,  # RF: inward left toward middle
                -self.theta_r,  # RR: outward right tangent
            ]

            # Enforce authoritative minimum turning yaw velocity for clean pivot
            turn_direction = clamped_w if abs(clamped_w) > abs(w) else w
            effective_w = float(np.sign(turn_direction) * max(abs(w), abs(clamped_w), 0.80))

            v_lf = -effective_w * self.Rf
            v_lm = -effective_w * self.Rm
            v_lr = -effective_w * self.Rr
            v_rf = +effective_w * self.Rf
            v_rm = +effective_w * self.Rm
            v_rr = +effective_w * self.Rr

            wheel_speeds = [
                float(v_lf / self.r),
                float(v_lm / self.r),
                float(v_lr / self.r),
                float(v_rf / self.r),
                float(v_rm / self.r),
                float(v_rr / self.r),
            ]

            # Universal Turning Rule Enforcement:
            # Enforce that left and right wheels strictly rotate in opposite directions
            if effective_w > 0:  # Turn Left: Left BACK (-), Right FRONT (+)
                for idx in range(3):
                    wheel_speeds[idx] = -abs(wheel_speeds[idx]) if wheel_speeds[idx] != 0 else -3.5
                for idx in range(3, 6):
                    wheel_speeds[idx] = +abs(wheel_speeds[idx]) if wheel_speeds[idx] != 0 else +3.5
            elif effective_w < 0:  # Turn Right: Left FRONT (+), Right BACK (-)
                for idx in range(3):
                    wheel_speeds[idx] = +abs(wheel_speeds[idx]) if wheel_speeds[idx] != 0 else +3.5
                for idx in range(3, 6):
                    wheel_speeds[idx] = -abs(wheel_speeds[idx]) if wheel_speeds[idx] != 0 else -3.5
        else:
            # Pure straight driving: all 4 corners straight ahead (0 rad)
            self.target_steer_angles = [0.0, 0.0, 0.0, 0.0]
            omega = float(v / self.r)
            wheel_speeds = [omega] * 6

        # Servo slew rate filter (smooth steering motion without sudden jerk)
        max_steer_rate = 3.5  # rad/s (~200 deg/s for high-torque digital servos)
        d_steer_max = max_steer_rate * dt
        for i in range(4):
            err = self.target_steer_angles[i] - self.current_steer_angles[i]
            self.current_steer_angles[i] += float(np.clip(err, -d_steer_max, d_steer_max))
            # Enforce hard clamp on current steer angle
            self.current_steer_angles[i] = float(np.clip(self.current_steer_angles[i], -self.max_steer_angle, self.max_steer_angle))

        # Steer-Before-Drive Interlock (NASA Mars Rover Protocol):
        # When entering or changing steering geometry (especially point turns or major reorientations),
        # hold wheel velocities at zero until the 4 corner servos have articulated to within alignment tolerance.
        # This completely prevents tire dragging and lateral suspension disruption while steering.
        check_angles = actual_steer_angles if actual_steer_angles is not None else self.current_steer_angles
        max_steer_err = max(abs(self.target_steer_angles[i] - check_angles[i]) for i in range(4))
        if max_steer_err > 0.22:  # ~12.5 degrees tolerance to account for ground friction compliance
            wheel_speeds = [0.0] * 6

        return float(self.current_v), float(self.current_w), wheel_speeds, list(self.current_steer_angles)

    def compute_6ws_crab(
        self,
        target_v: float,
        crab_angle_rad: float,
        dt: float = 0.02,
        actual_steer_angles_6: Optional[List[float]] = None,
    ) -> Tuple[float, float, List[float], List[float]]:
        """
        6WS Crab-Walk Controller: steers all 6 wheels [LF, LM, LR, RF, RM, RR] to the
        same crab angle without rotating the chassis, so each wheel climbs step risers
        individually while the chassis stays level and forward-facing.
        """
        crab_ang = float(np.clip(crab_angle_rad, -self.max_steer_angle, self.max_steer_angle))
        target_6 = [crab_ang] * 6

        steer_converged = True
        if actual_steer_angles_6 is not None and len(actual_steer_angles_6) == 6:
            max_err = max(abs(actual_steer_angles_6[i] - target_6[i]) for i in range(6))
            if max_err > 0.12:
                steer_converged = False

        if not steer_converged:
            # Steer-Before-Drive: hold wheels stationary while all 6 servos align
            return 0.0, 0.0, [0.0] * 6, target_6

        clamped_v = float(np.clip(target_v, -self.max_v, self.max_v))
        w_wheel = clamped_v / self.r
        return clamped_v, 0.0, [w_wheel] * 6, target_6

    def compute_4ws_snake(
        self,
        target_v: float,
        front_steer_rad: float,
        dt: float = 0.02,
    ) -> Tuple[float, float, List[float], List[float]]:
        """
        Dynamic 4WS 'Snake Method' for climbing stairs and inclined rubble:
          - All 6 wheels continuously drive forward (v > 0) so every wheel pushes uphill.
          - Front corners (LF, RF) steer +front_steer_rad while rear corners (LR, RR)
            counter-steer -front_steer_rad, swinging the rover diagonally left/right
            in an S-curve so wheels climb risers one at a time without stalling.
        """
        delta = float(np.clip(front_steer_rad, -self.max_steer_angle, self.max_steer_angle))
        # [steer_lf, steer_lr, steer_rf, steer_rr]
        self.target_steer_angles = [delta, -delta, delta, -delta]

        max_steer_rate = 3.5
        d_steer_max = max_steer_rate * dt
        for i in range(4):
            err = self.target_steer_angles[i] - self.current_steer_angles[i]
            self.current_steer_angles[i] += float(np.clip(err, -d_steer_max, d_steer_max))
            self.current_steer_angles[i] = float(np.clip(self.current_steer_angles[i], -self.max_steer_angle, self.max_steer_angle))

        clamped_v = float(np.clip(target_v, -self.max_v, self.max_v))
        self.current_v = clamped_v
        self.current_w = 0.0
        omega = float(clamped_v / self.r)
        return clamped_v, 0.0, [omega] * 6, list(self.current_steer_angles)

    def compute_4ws_dynamic(
        self,
        target_v: float,
        target_w: float,
        steering_mode: str = "AUTO",
        dt: float = 0.02,
        actual_steer_angles: Optional[List[float]] = None,
    ) -> Tuple[float, float, List[float], List[float]]:
        """
        Dynamic 4WS Steering Dispatcher:
          - SNAKE: High-speed coordinated S-curve steering while driving forward.
            Front two wheels (LF, RF) turn in the SAME direction (+delta) and rear two
            wheels (LR, RR) turn in the OPPOSITE direction (-delta), allowing smooth
            obstacle bypass & corridor centering without stopping.
          - SKID: Convergent 4WS zero-scrub in-place point turn (v = 0, opposite L/R wheels).
          - STRAIGHT: All 4 corners aligned at 0 rad for maximum forward speed.
        """
        mode = steering_mode.upper()
        use_snake = (mode == "SNAKE") or (mode == "AUTO" and abs(target_v) > 0.12 and abs(target_w) > 0.02)

        if use_snake and abs(target_v) > 0.05:
            clamped_v = float(np.clip(target_v, -self.max_v, self.max_v))
            dv_max = self.max_a_v * dt
            self.current_v += float(np.clip(clamped_v - self.current_v, -dv_max, dv_max))
            self.current_w = float(np.clip(target_w, -self.max_w, self.max_w))

            # Front corners steer +delta (same direction), rear corners steer -delta (opposite direction)
            delta = float(np.clip(self.current_w * 0.42, -self.max_steer_angle, self.max_steer_angle))
            self.target_steer_angles = [delta, -delta, delta, -delta]

            max_steer_rate = 4.5  # rad/s responsive servo slew for high-speed snake steering
            d_steer_max = max_steer_rate * dt
            for i in range(4):
                err = self.target_steer_angles[i] - self.current_steer_angles[i]
                self.current_steer_angles[i] += float(np.clip(err, -d_steer_max, d_steer_max))
                self.current_steer_angles[i] = float(
                    np.clip(self.current_steer_angles[i], -self.max_steer_angle, self.max_steer_angle)
                )

            # Gentle differential arc scaling (inner side slightly slower, outer side slightly faster)
            omega_base = float(self.current_v / self.r)
            arc_diff = 0.12 * math.sin(delta)
            omega_l = omega_base * (1.0 - arc_diff)
            omega_r = omega_base * (1.0 + arc_diff)
            wheel_speeds = [omega_l, omega_l, omega_l, omega_r, omega_r, omega_r]
            return float(self.current_v), float(self.current_w), wheel_speeds, list(self.current_steer_angles)

        # Tight clearance or pure pivot -> fall back to convergent 4WS zero-scrub skid/point-turn
        return self.compute_4ws(target_v, target_w, dt=dt, actual_steer_angles=actual_steer_angles)

    def compute(self, target_v: float, target_w: float, dt: float = 0.02) -> Tuple[float, float, List[float]]:
        """
        Backwards-compatible API returning 3 items (v, w, wheel_speeds).
        Updates self.current_steer_angles internally.
        """
        v, w, wheel_speeds, _ = self.compute_4ws(target_v, target_w, dt=dt)
        return v, w, wheel_speeds

    def apply_traction_control(
        self,
        wheel_speeds: List[float],
        wheel_slips: List[float],
        slip_threshold: float = 0.25
    ) -> List[float]:
        """
        Electronic Traction Control System (TCS).
        When wheel slip ratio s_i > slip_threshold (25%), throttles back
        speed target on slipping wheel and redistributes drive torque.
        """
        if not wheel_slips or len(wheel_slips) != 6 or len(wheel_speeds) != 6:
            return list(wheel_speeds)

        tcs_speeds = list(wheel_speeds)
        for i in range(6):
            s = wheel_slips[i]
            if s > slip_threshold:
                # Scale down wheel speed progressively as slip increases
                # At s = 0.25 -> factor 1.0; at s = 1.0 -> factor 0.25
                attenuation = max(0.20, 1.0 - 0.75 * ((s - slip_threshold) / (1.0 - slip_threshold + 1e-4)))
                tcs_speeds[i] = wheel_speeds[i] * attenuation

        return tcs_speeds

    def apply_rl_traction(
        self,
        wheel_speeds: List[float],
        steer_angles: List[float],
        alphas: List[float],
        delta_steers: List[float],
        enable_6ws: bool = False,
        apply_steer_bite: bool = True,
    ) -> Tuple[List[float], List[float]]:
        """Applies Model 2 (RL Traction Policy) per-wheel drive multipliers and micro-steer bite offsets."""
        out_wheels = [
            float(np.clip(wheel_speeds[i] * float(alphas[i]), -22.0, 22.0))
            for i in range(min(6, len(wheel_speeds)))
        ]
        out_steer = list(steer_angles)
        if apply_steer_bite and len(delta_steers) == 4:
            if enable_6ws and len(out_steer) == 6:
                corner_map = [0, 2, 3, 5]
                for idx, c_i in enumerate(corner_map):
                    out_steer[c_i] = float(np.clip(out_steer[c_i] + delta_steers[idx], -self.max_steer_angle, self.max_steer_angle))
            elif len(out_steer) == 4:
                for i in range(4):
                    out_steer[i] = float(np.clip(out_steer[i] + delta_steers[i], -self.max_steer_angle, self.max_steer_angle))
        return out_wheels, out_steer

    def emergency_stop(self) -> Tuple[float, float, List[float]]:
        self.current_v = 0.0
        self.current_w = 0.0
        self.target_steer_angles = [0.0, 0.0, 0.0, 0.0]
        self.current_steer_angles = [0.0, 0.0, 0.0, 0.0]
        return 0.0, 0.0, [0.0]*6

