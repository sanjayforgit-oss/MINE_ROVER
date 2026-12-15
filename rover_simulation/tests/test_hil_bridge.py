"""
Test M.I.N.E.R.S. HIL Server and Safety Watchdog
"""

import time
import socket
import sys
from pathlib import Path

# Add project root to path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

from source.miners.hil_bridge.protocol import (
    TelemetryPacket,
    MotorCommandPacket,
    ImuPacket,
    OdometryPacket,
    EnvironmentalPacket,
)
from source.miners.hil_bridge.hil_server import HilServer

def test_hil_server():
    print("=" * 60)
    print("TESTING M.I.N.E.R.S. HIL SERVER & SAFETY WATCHDOG")
    print("=" * 60)

    # 1. Initialize Server (listening on 9871, sending to 9870)
    server = HilServer(pi_ip="127.0.0.1", telemetry_port=9870, command_port=9871, watchdog_timeout_s=0.25)
    
    # Client socket (simulating Raspberry Pi)
    client_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client_rx.bind(("127.0.0.1", 9870))
    client_rx.settimeout(0.5)

    client_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    try:
        # A. Test Telemetry Transmission
        telemetry = TelemetryPacket(
            sequence=1,
            sim_time=0.5,
            wall_time=time.time(),
            imu=ImuPacket(timestamp=0.5, accel_z=9.81),
            odometry=OdometryPacket(timestamp=0.5, x=1.2, linear_velocity=0.8),
            environmental=EnvironmentalPacket(timestamp=0.5, o2_pct=20.9),
        )
        sent = server.send_telemetry(telemetry)
        assert sent, "Telemetry should be successfully sent"

        data, _ = client_rx.recvfrom(65535)
        received_pkt = TelemetryPacket.from_json(data.decode("utf-8"))
        print(f"[Telemetry Test] Received Seq #{received_pkt.sequence}, Odom X={received_pkt.odometry.x:.2f}m")
        assert received_pkt.odometry.x == 1.2
        assert received_pkt.imu.accel_z == 9.81

        # B. Test Motor Command Processing (Skid steer forward 1.0 m/s)
        cmd = MotorCommandPacket(
            sequence=101,
            timestamp=time.time(),
            mode="skid",
            linear_v=1.0,
            angular_w=0.0,
        )
        client_tx.sendto(cmd.to_json().encode("utf-8"), ("127.0.0.1", 9871))
        time.sleep(0.02)
        server.poll_commands()

        # Expected wheel omega: v / R = 1.0 / 0.075 = 13.333 rad/s
        expected_omega = 1.0 / 0.075
        print(f"[Command Test - Skid] Target wheel speeds: {server.target_wheel_velocities}")
        for w in server.target_wheel_velocities:
            assert abs(w - expected_omega) < 1e-3, f"Expected {expected_omega}, got {w}"
        assert not server.watchdog_tripped, "Watchdog should be active and happy"

        # C. Test Skid Turn (w = 1.0 rad/s, v = 0)
        # v_left = - (1.0 * 0.45 / 2) = -0.225 m/s -> omega = -3.0 rad/s
        # v_right = + (1.0 * 0.45 / 2) = +0.225 m/s -> omega = +3.0 rad/s
        cmd_turn = MotorCommandPacket(
            sequence=102,
            timestamp=time.time(),
            mode="skid",
            linear_v=0.0,
            angular_w=1.0,
        )
        client_tx.sendto(cmd_turn.to_json().encode("utf-8"), ("127.0.0.1", 9871))
        time.sleep(0.02)
        server.poll_commands()
        print(f"[Command Test - Turn] Left: {server.target_wheel_velocities[0]:.2f} rad/s, Right: {server.target_wheel_velocities[3]:.2f} rad/s")
        assert abs(server.target_wheel_velocities[0] - (-3.0)) < 1e-3
        assert abs(server.target_wheel_velocities[3] - 3.0) < 1e-3

        # D. Test Safety Watchdog Timeout Trigger
        print("[Watchdog Test] Simulating connection loss (waiting 300ms > timeout 250ms)...")
        time.sleep(0.30)
        server.poll_commands()
        assert server.watchdog_tripped, "Watchdog MUST trip after 250ms without commands"
        assert np.all(server.target_wheel_velocities == 0.0), "All wheel speeds must be zeroed on watchdog trip"
        print(f"[Watchdog Test] PASS! Watchdog tripped. Wheel targets: {server.target_wheel_velocities}")

        # E. Test Safety Recovery
        print("[Recovery Test] Sending valid command to recover from watchdog...")
        cmd_recover = MotorCommandPacket(
            sequence=103,
            timestamp=time.time(),
            mode="skid",
            linear_v=0.5,
            angular_w=0.0,
        )
        client_tx.sendto(cmd_recover.to_json().encode("utf-8"), ("127.0.0.1", 9871))
        time.sleep(0.02)
        server.poll_commands()
        assert not server.watchdog_tripped, "Watchdog should clear when valid commands resume"
        expected_recovered_omega = 0.5 / 0.075
        assert abs(server.target_wheel_velocities[0] - expected_recovered_omega) < 1e-3
        print(f"[Recovery Test] PASS! Rover resumed operation. Wheel targets: {server.target_wheel_velocities}")

        # F. Test E-Stop command
        cmd_estop = MotorCommandPacket(sequence=104, timestamp=time.time(), e_stop=True)
        client_tx.sendto(cmd_estop.to_json().encode("utf-8"), ("127.0.0.1", 9871))
        time.sleep(0.02)
        server.poll_commands()
        assert np.all(server.target_wheel_velocities == 0.0), "E-Stop must zero all targets"
        print("[E-Stop Test] PASS! Target speeds immediately zeroed.")

        # G. Test Joint Torque Calculation
        current_w = np.zeros(6, dtype=np.float32)
        server.target_wheel_velocities[:] = 10.0
        torques = server.compute_joint_torques(current_w, kp=0.5)
        print(f"[Torque Test] Computed torques: {torques} N*m")
        assert np.all(torques == 5.0), "Torques should be at max limit (5.0 N*m)"

        print("\nAll HIL Server & Watchdog tests PASSED successfully!")

    finally:
        server.close()
        client_rx.close()
        client_tx.close()

if __name__ == "__main__":
    test_hil_server()
