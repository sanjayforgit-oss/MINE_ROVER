"""
M.I.N.E.R.S. Model 2: 50 Hz RL Traction & All-Wheel Slip Inference Engine
Runs on Raspberry Pi 5 CPU (ONNX Runtime when available, or ultra-fast pure-NumPy MLP fallback < 0.05 ms).
Falls back gracefully to analytical TCS when no trained model weights exist yet.
"""

import os
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import numpy as np


class RLTractionController:
    """
    Hardware-agnostic 50 Hz RL traction & slip estimation policy.
    Uses normalized, dimensionless inputs so changing rover dimensions, wheel radius/width,
    or motor speed/torque in config requires zero retraining.
    """

    def __init__(
        self,
        model_path: str = "raspberry_pi/miners_ai/models/traction_policy.onnx",
        wheel_radius: float = 0.075,
        chassis_length: float = 0.425,
        track_width: float = 0.460,
        wheelbase: float = 0.5416,
        max_omega: float = 12.0,
        max_torque: float = 24.0,
    ):
        self.model_path = Path(model_path)
        self.npz_path = self.model_path.with_suffix(".npz")
        self.wheel_radius = wheel_radius
        self.chassis_length = chassis_length
        self.track_width = track_width
        self.wheelbase = wheelbase
        self.max_omega = max_omega
        self.max_torque = max_torque

        self.ort_session = None
        self.npz_weights: Optional[Dict[str, np.ndarray]] = None
        self.backend = "analytical_fallback"
        self.reload()

    def reload(self) -> str:
        """Loads ONNX Runtime session if available, else NumPy exported weights (.npz)."""
        if self.model_path.exists():
            try:
                import onnxruntime as ort  # type: ignore

                opts = ort.SessionOptions()
                opts.intra_op_num_threads = 1
                self.ort_session = ort.InferenceSession(str(self.model_path), sess_options=opts, providers=["CPUExecutionProvider"])
                self.backend = "onnxruntime"
                return self.backend
            except Exception:
                pass

        if self.npz_path.exists():
            data = np.load(str(self.npz_path))
            self.npz_weights = {k: data[k].astype(np.float32) for k in data.files}
            self.backend = "numpy_mlp"
            return self.backend

        self.backend = "analytical_fallback"
        return self.backend

    def build_observation(
        self,
        cmd_v: float,
        cmd_w: float,
        true_v_fwd: float,
        true_wz: float,
        roll: float,
        pitch: float,
        wheel_velocities: List[float],
        wheel_torques: Optional[List[float]] = None,
    ) -> np.ndarray:
        """Builds the 26-D hardware-agnostic normalized observation vector."""
        v_max = max(self.max_omega * self.wheel_radius, 0.1)
        w_max = 2.0
        w_arr = np.array(wheel_velocities if len(wheel_velocities) == 6 else [0.0] * 6, dtype=np.float32)
        t_arr = np.array(wheel_torques if (wheel_torques and len(wheel_torques) == 6) else [0.0] * 6, dtype=np.float32)

        slips = np.zeros(6, dtype=np.float32)
        for k in range(6):
            vw = abs(float(w_arr[k]) * self.wheel_radius)
            denom = max(vw, abs(true_v_fwd), 0.05)
            slips[k] = float(np.clip(abs(vw - abs(true_v_fwd)) / denom, 0.0, 1.0))

        obs = np.zeros(26, dtype=np.float32)
        obs[0] = np.clip(cmd_v / v_max, -1.5, 1.5)
        obs[1] = np.clip(cmd_w / w_max, -1.5, 1.5)
        obs[2] = np.clip(true_v_fwd / v_max, -1.5, 1.5)
        obs[3] = np.clip(true_wz / w_max, -1.5, 1.5)
        obs[4] = np.clip(roll / 0.785, -1.5, 1.5)
        obs[5] = np.clip(pitch / 0.785, -1.5, 1.5)
        obs[6:12] = np.clip((w_arr * self.wheel_radius) / v_max, -1.5, 1.5)
        obs[12:18] = slips
        obs[18:24] = np.clip(np.abs(t_arr) / max(self.max_torque, 1.0), 0.0, 1.5)
        obs[24] = self.wheel_radius / max(self.chassis_length, 0.1)
        obs[25] = self.track_width / max(self.wheelbase, 0.1)
        return obs

    def _infer_raw_numpy(self, obs: np.ndarray) -> np.ndarray:
        w = self.npz_weights
        x = np.clip((obs - w["mean"]) * w["inv_std"], -10.0, 10.0)
        h0 = np.tanh(x @ w["w0"].T + w["b0"])
        h1 = np.tanh(h0 @ w["w1"].T + w["b1"])
        raw_act = np.tanh(h1 @ w["w2"].T + w["b2"])
        alphas = 0.875 + 0.625 * raw_act[:6]
        steers = 0.18 * raw_act[6:10]
        p_slip = float(0.5 * (raw_act[10] + 1.0))
        return np.concatenate([alphas, steers, [p_slip]]).astype(np.float32)

    def evaluate(
        self,
        cmd_v: float,
        cmd_w: float,
        true_v_fwd: float,
        true_wz: float,
        roll: float,
        pitch: float,
        wheel_velocities: List[float],
        wheel_torques: Optional[List[float]] = None,
    ) -> Tuple[List[float], List[float], float]:
        """
        Runs 50 Hz inference returning:
          - alphas: 6 per-wheel drive multipliers [0.25, 1.50]
          - delta_steers: 4 micro-steer bite offsets (rad) [-0.18, +0.18]
          - p_slip: predicted global slip probability [0.0, 1.0]
        """
        obs = self.build_observation(cmd_v, cmd_w, true_v_fwd, true_wz, roll, pitch, wheel_velocities, wheel_torques)

        if self.ort_session is not None:
            out = self.ort_session.run(None, {"obs": obs[None, :]})[0][0]
            return out[:6].tolist(), out[6:10].tolist(), float(np.clip(out[10], 0.0, 1.0))

        if self.npz_weights is not None:
            out = self._infer_raw_numpy(obs)
            return out[:6].tolist(), out[6:10].tolist(), float(np.clip(out[10], 0.0, 1.0))

        # Analytical fallback if trained weights are not loaded
        slips = obs[12:18]
        alphas = [max(0.25, 1.0 - 0.65 * float(s)) if s > 0.20 else 1.0 for s in slips]
        p_slip = float(np.clip(np.mean(slips), 0.0, 1.0))
        return alphas, [0.0, 0.0, 0.0, 0.0], p_slip
