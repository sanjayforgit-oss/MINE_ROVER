"""
M.I.N.E.R.S. Hardware-in-the-Loop (HIL) Simulation Server & Watchdog
Project: M.I.N.E.R.S. (Mobile Intelligent Navigation & Emergency Rescue System)
Team: VK26-IITH-SM-0236
"""

import socket
import select
import time
import random
import threading
from typing import Optional, Tuple, List
import numpy as np

from source.miners.hil_bridge.protocol import (
    TelemetryPacket,
    MotorCommandPacket,
    ImuPacket,
    OdometryPacket,
    EnvironmentalPacket,
    LidarPacket,
)

class NetworkFaultInjector:
    """Simulates realistic subterranean underground mine wireless conditions."""
    def __init__(self, latency_ms: float = 0.0, jitter_ms: float = 0.0, packet_loss_rate: float = 0.0):
        self.latency_ms = latency_ms
        self.jitter_ms = jitter_ms
        self.packet_loss_rate = packet_loss_rate
        self.drop_all = False

    def should_drop(self) -> bool:
        if self.drop_all:
            return True
        if self.packet_loss_rate <= 0.0:
            return False
        return random.random() < self.packet_loss_rate

    def get_delay_s(self) -> float:
        if self.latency_ms <= 0.0:
            return 0.0
        jitter = random.uniform(-self.jitter_ms, self.jitter_ms) if self.jitter_ms > 0 else 0.0
        delay = max(0.0, (self.latency_ms + jitter) / 1000.0)
        return delay


class HilServer:
    """
    Simulation side of the Hardware-in-the-Loop communication.
    Serves telemetry to the Raspberry Pi and receives motor commands.
    Includes active safety watchdog with fail-safe stop.
    """
    def __init__(
        self,
        pi_ip: str = "127.0.0.1",
        telemetry_port: int = 9870,
        command_port: int = 9871,
        watchdog_timeout_s: float = 0.35,  # 350 ms safety limit
        wheel_radius: float = 0.075,
        track_width: float = 0.45,
        num_steer_joints: int = 4,
    ):
        self.pi_ip = pi_ip
        self.telemetry_port = telemetry_port
        self.command_port = command_port
        self.watchdog_timeout_s = watchdog_timeout_s
        self.wheel_radius = wheel_radius
        self.track_width = track_width

        # Sockets
        self.tx_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx_socket.bind(("0.0.0.0", self.command_port))
        self.rx_socket.setblocking(False)

        # Fault injector
        self.fault_injector = NetworkFaultInjector()

        # Telemetry state
        self.telemetry_sequence = 0

        # Command & Watchdog state
        self.latest_command = MotorCommandPacket(sequence=0, timestamp=time.time(), e_stop=False)
        self.last_command_time = time.time()
        self.watchdog_tripped = False
        self.total_commands_received = 0
        self.total_watchdog_events = 0

        # Wheel velocity target setpoints [LF, LM, LR, RF, RM, RR] in rad/s
        self.target_wheel_velocities = np.zeros(6, dtype=np.float32)

        # Steering servo targets ([LF, LR, RF, RR] for 4WS or [LF, LM, LR, RF, RM, RR] for 6WS) in rad
        self.target_steer_angles = np.zeros(num_steer_joints, dtype=np.float32)

        # Velocity and torque limits (Planetary gearmotor specification)
        self.max_linear_v = 1.5  # m/s
        self.max_angular_w = 2.5 # rad/s
        self.max_torque = 24.0   # N*m full stall torque for planetary gearmotors climbing rock slabs
        self.max_steer_torque = 15.0 # N*m high-torque digital steering servos

    def send_telemetry(self, packet: TelemetryPacket) -> bool:
        """Sends telemetry packet to the Raspberry Pi over UDP."""
        if self.fault_injector.should_drop():
            return False

        packet.sequence = self.telemetry_sequence
        self.telemetry_sequence += 1
        data = packet.to_json().encode("utf-8")

        try:
            self.tx_socket.sendto(data, (self.pi_ip, self.telemetry_port))
            return True
        except Exception as e:
            return False

    def poll_commands(self) -> None:
        """Polls for incoming motor commands and updates watchdog."""
        now = time.time()

        # Read all pending packets from socket buffer to get freshest command
        latest_valid_pkt = None
        while True:
            try:
                data, addr = self.rx_socket.recvfrom(65535)
                if self.fault_injector.should_drop():
                    continue

                pkt = MotorCommandPacket.from_json(data.decode("utf-8"))
                latest_valid_pkt = pkt
            except BlockingIOError:
                break
            except Exception:
                break

        if latest_valid_pkt is not None:
            self.latest_command = latest_valid_pkt
            self.last_command_time = now
            self.total_commands_received += 1
            if self.watchdog_tripped:
                # Recovered from watchdog
                self.watchdog_tripped = False

        # Evaluate Watchdog timeout
        dt_since_last_cmd = now - self.last_command_time
        if dt_since_last_cmd > self.watchdog_timeout_s:
            if not self.watchdog_tripped:
                self.watchdog_tripped = True
                self.total_watchdog_events += 1
            self._apply_safe_stop()
        else:
            self._update_targets_from_command()

    def _apply_safe_stop(self) -> None:
        """Enforces zero velocity setpoint on safety violation or watchdog trip."""
        self.target_wheel_velocities[:] = 0.0

    def _update_targets_from_command(self) -> None:
        """Converts incoming motor command to 6 wheel rad/s and 4 corner steer targets."""
        if self.latest_command.e_stop:
            self._apply_safe_stop()
            return

        # Update corner steering targets if provided [steer_lf, steer_lr, steer_rf, steer_rr]
        # Clamped strictly to safe +-42.0 degrees (+-0.733 rad) to prevent chassis binding and vibration
        if hasattr(self.latest_command, 'steer_angles') and len(self.latest_command.steer_angles) == 4:
            self.target_steer_angles[:] = np.clip(self.latest_command.steer_angles, -0.733, 0.733)

        # Universal Skid-Steering Rule for All Simulations:
        # For ANY turn (|w| > 0.02 rad/s):
        # Left and Right wheels MUST rotate in OPPOSITE directions!
        # - Turn LEFT  (w > 0): Left wheels rotate BACK (-), Right wheels rotate FRONT (+)
        # - Turn RIGHT (w < 0): Left wheels rotate FRONT (+), Right wheels rotate BACK (-)
        # Left and right wheels must NEVER both rotate forward during a turn.
        w = float(np.clip(self.latest_command.angular_w, -self.max_angular_w, self.max_angular_w))
        v = float(np.clip(self.latest_command.linear_v, -self.max_linear_v, self.max_linear_v))

        if self.latest_command.mode == "individual":
            wheels = list(self.latest_command.individual_wheels)
            if len(wheels) == 6:
                self.target_wheel_velocities[:] = np.clip(wheels, -25.0, 25.0)
                # Universal Rule Guard: verify left and right wheels rotate oppositely if a turn is commanded
                if abs(w) > 0.02:
                    left_mean = float(np.mean(self.target_wheel_velocities[:3]))
                    right_mean = float(np.mean(self.target_wheel_velocities[3:]))
                    # If both sides are trying to move forward together during a turn, enforce opposite rotation
                    if (left_mean * right_mean >= 0) or (w > 0 and left_mean > 0) or (w < 0 and right_mean > 0):
                        mag = max(abs(left_mean), abs(right_mean), abs(w) * (self.track_width / 2.0) / self.wheel_radius, 3.5)
                        if w > 0:  # Turn Left: Left BACK, Right FRONT
                            self.target_wheel_velocities[:3] = -mag
                            self.target_wheel_velocities[3:] = +mag
                        else:      # Turn Right: Left FRONT, Right BACK
                            self.target_wheel_velocities[:3] = +mag
                            self.target_wheel_velocities[3:] = -mag
                return

        # Pure Skid-Steering Kinematic Calculation
        if abs(w) > 0.02:
            v_turn = abs(w) * (self.track_width / 2.0)
            v_turn = max(v_turn, 0.25)  # Authoritative minimum turn velocity
            sign_w = np.sign(w)
            omega_left = float(-sign_w * v_turn / self.wheel_radius)
            omega_right = float(+sign_w * v_turn / self.wheel_radius)

            # 4WS corner steer angles converge to tangent circle (~40 deg = 0.70 rad)
            theta_corner = 0.70
            self.target_steer_angles[:] = [-theta_corner, +theta_corner, +theta_corner, -theta_corner]
        else:
            omega = float(v / self.wheel_radius)
            omega_left = omega
            omega_right = omega
            self.target_steer_angles[:] = 0.0

        # 6 wheels: [LF, LM, LR, RF, RM, RR]
        self.target_wheel_velocities[0] = omega_left   # LF
        self.target_wheel_velocities[1] = omega_left   # LM
        self.target_wheel_velocities[2] = omega_left   # LR
        self.target_wheel_velocities[3] = omega_right  # RF
        self.target_wheel_velocities[4] = omega_right  # RM
        self.target_wheel_velocities[5] = omega_right  # RR

    def compute_joint_torques(self, current_wheel_velocities: np.ndarray, kp: float = 3.5, kd: float = 0.08) -> np.ndarray:
        """
        Calculates joint torques (N*m) for Newton SolverMuJoCo control.joint_f
        given current angular velocities of the 6 wheels.
        """
        error = self.target_wheel_velocities - current_wheel_velocities
        torques = kp * error
        return np.clip(torques, -self.max_torque, self.max_torque)

    def compute_steer_torques(self, current_steer_positions: np.ndarray, current_steer_velocities: np.ndarray,
                             kp: float = 120.0, kd: float = 5.0) -> np.ndarray:
        """
        Calculates servo joint torques (N*m) for the 4 corner steering servos:
        [steer_lf, steer_lr, steer_rf, steer_rr].
        Uses closed-loop PD control to track commanded steering angles precisely.
        """
        pos_err = self.target_steer_angles - current_steer_positions
        torques = kp * pos_err - kd * current_steer_velocities
        return np.clip(torques, -self.max_steer_torque, self.max_steer_torque)

    def close(self) -> None:
        try:
            self.tx_socket.close()
            self.rx_socket.close()
        except Exception:
            pass
