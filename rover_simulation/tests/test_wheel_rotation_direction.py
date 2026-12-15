"""
M.I.N.E.R.S. Wheel Rotation Direction Verification Test
Tests that:
  1. To turn LEFT (w > 0): ALL left wheels rotate BACK (negative), ALL right wheels rotate FRONT (positive).
  2. To turn RIGHT (w < 0): ALL left wheels rotate FRONT (positive), ALL right wheels rotate BACK (negative).
  3. When turning, front wheels steer in opposite directions (converging towards the middle).
  4. When driving straight, all wheels rotate forward.
"""

import sys
sys.path.insert(0, r"E:\miners\rover_simulation")
from raspberry_pi.miners_control.skid_controller import SkidSteerController

def test_skid_wheel_directions():
    controller = SkidSteerController()

    print("=================================================================")
    print("TEST: SKID-STEER WHEEL ROTATION DIRECTIONS")
    print("=================================================================")

    # Test 1: Turn Left (w = +1.2 rad/s)
    # Even if v > 0 is requested, turning direction MUST have:
    # Left wheels BACK (< 0) and Right wheels FRONT (> 0)
    for v_test in [0.0, 0.35, 0.60]:
        v, w, wheel_speeds, steer_angles = controller.compute_4ws(target_v=v_test, target_w=1.2, dt=0.02)
        # Advance slew filter so angles settle
        for _ in range(25):
            v, w, wheel_speeds, steer_angles = controller.compute_4ws(target_v=v_test, target_w=1.2, dt=0.02)

        w_lf, w_lm, w_lr, w_rf, w_rm, w_rr = wheel_speeds
        print(f"\n[Turn Left | v_cmd={v_test:.2f}m/s, w_cmd=+1.2rad/s]")
        print(f"  Left Wheels (LF, LM, LR):  [{w_lf:.2f}, {w_lm:.2f}, {w_lr:.2f}] rad/s")
        print(f"  Right Wheels (RF, RM, RR): [{w_rf:.2f}, {w_rm:.2f}, {w_rr:.2f}] rad/s")
        print(f"  Corner Steer Angles:       {[round(s, 2) for s in steer_angles]} rad")

        assert w_lf < 0 and w_lm < 0 and w_lr < 0, "ERROR: Left wheels must rotate BACK (negative) for left turn!"
        assert w_rf > 0 and w_rm > 0 and w_rr > 0, "ERROR: Right wheels must rotate FRONT (positive) for left turn!"
        # Check convergent angles: LF inward-right (<0), RF inward-left (>0)
        assert steer_angles[0] < -0.40, "LF must point inward right"
        assert steer_angles[2] > 0.40,  "RF must point inward left"
        print("  -> Turn Left wheel rotation & convergence: PASS!")

    # Test 2: Turn Right (w = -1.2 rad/s)
    for v_test in [0.0, 0.35, 0.60]:
        for _ in range(25):
            v, w, wheel_speeds, steer_angles = controller.compute_4ws(target_v=v_test, target_w=-1.2, dt=0.02)

        w_lf, w_lm, w_lr, w_rf, w_rm, w_rr = wheel_speeds
        print(f"\n[Turn Right | v_cmd={v_test:.2f}m/s, w_cmd=-1.2rad/s]")
        print(f"  Left Wheels (LF, LM, LR):  [{w_lf:.2f}, {w_lm:.2f}, {w_lr:.2f}] rad/s")
        print(f"  Right Wheels (RF, RM, RR): [{w_rf:.2f}, {w_rm:.2f}, {w_rr:.2f}] rad/s")

        assert w_lf > 0 and w_lm > 0 and w_lr > 0, "ERROR: Left wheels must rotate FRONT (positive) for right turn!"
        assert w_rf < 0 and w_rm < 0 and w_rr < 0, "ERROR: Right wheels must rotate BACK (negative) for right turn!"
        print("  -> Turn Right wheel rotation & convergence: PASS!")

    # Test 3: Straight Driving (w = 0, v = 0.50 m/s)
    for _ in range(25):
        v, w, wheel_speeds, steer_angles = controller.compute_4ws(target_v=0.50, target_w=0.0, dt=0.02)

    w_lf, w_lm, w_lr, w_rf, w_rm, w_rr = wheel_speeds
    print(f"\n[Straight Forward | v_cmd=0.50m/s, w_cmd=0.0rad/s]")
    print(f"  All Wheels: [{w_lf:.2f}, {w_lm:.2f}, {w_lr:.2f}, {w_rf:.2f}, {w_rm:.2f}, {w_rr:.2f}] rad/s")
    print(f"  Corner Steer Angles: {[round(s, 2) for s in steer_angles]} rad")
    assert all(ws > 0 for ws in wheel_speeds), "ERROR: All wheels must rotate forward for straight driving!"
    assert all(abs(s) < 0.05 for s in steer_angles), "ERROR: All steer angles must be straight (0 rad)!"
    print("  -> Straight Driving: PASS!")

    print("\n=================================================================")
    print("ALL WHEEL ROTATION & CONVERGENCE TESTS PASSED 100%!")
    print("=================================================================")

def test_hil_server_universal_rule():
    from source.miners.hil_bridge.hil_server import HilServer
    from source.miners.hil_bridge.protocol import MotorCommandPacket
    import numpy as np

    server = HilServer()

    print("\n=================================================================")
    print("TEST: HIL SERVER UNIVERSAL SKID-STEER TURNING RULE")
    print("=================================================================")

    # Test Turn Left in skid mode
    cmd_left = MotorCommandPacket(sequence=1, timestamp=0.0, mode="skid", linear_v=0.45, angular_w=1.2)
    server.latest_command = cmd_left
    server._update_targets_from_command()

    left_w = server.target_wheel_velocities[:3]
    right_w = server.target_wheel_velocities[3:]
    print(f"[HIL Server Turn Left (skid mode)] Left={left_w} | Right={right_w}")
    assert all(w < 0 for w in left_w), "HIL Server: Left wheels must be NEGATIVE (back) for turn left!"
    assert all(w > 0 for w in right_w), "HIL Server: Right wheels must be POSITIVE (front) for turn left!"

    # Test Turn Right in skid mode
    cmd_right = MotorCommandPacket(sequence=2, timestamp=0.0, mode="skid", linear_v=0.45, angular_w=-1.2)
    server.latest_command = cmd_right
    server._update_targets_from_command()

    left_w = server.target_wheel_velocities[:3]
    right_w = server.target_wheel_velocities[3:]
    print(f"[HIL Server Turn Right (skid mode)] Left={left_w} | Right={right_w}")
    assert all(w > 0 for w in left_w), "HIL Server: Left wheels must be POSITIVE (front) for turn right!"
    assert all(w < 0 for w in right_w), "HIL Server: Right wheels must be NEGATIVE (back) for turn right!"

    # Test Guard against faulty individual command where all wheels are positive during a turn
    cmd_faulty = MotorCommandPacket(
        sequence=3, timestamp=0.0, mode="individual", linear_v=0.45, angular_w=1.2,
        individual_wheels=[5.0, 5.0, 5.0, 5.0, 5.0, 5.0]  # Faulty: all positive!
    )
    server.latest_command = cmd_faulty
    server._update_targets_from_command()

    left_w = server.target_wheel_velocities[:3]
    right_w = server.target_wheel_velocities[3:]
    print(f"[HIL Server Faulty Individual Override] Left={left_w} | Right={right_w}")
    assert all(w < 0 for w in left_w), "HIL Server Guard: Must force Left wheels NEGATIVE!"
    assert all(w > 0 for w in right_w), "HIL Server Guard: Must force Right wheels POSITIVE!"

    server.close()
    print("  -> HIL Server Universal Rule: PASS!")

if __name__ == "__main__":
    test_skid_wheel_directions()
    test_hil_server_universal_rule()
