"""
M.I.N.E.R.S. Step 3: PPO Trainer for Model 2 (RL Traction & All-Wheel Slip Controller)
Features:
  - Parallel Domain-Randomized Newton simulation (varying rover size, wheel R/W, motor torque/speed, mud/slurry/gravel/rock)
  - Lossless Pause & Resume via checkpoints (`last.pt`, `best.pt`) including optimizer state, RMS normalizer, and RNG states
  - Safe Ctrl+C (SIGINT) handler that saves `last.pt` + exports ONNX before exiting
  - Supervised slip-calibration loss so `p_slip` accurately predicts true slip ratio
  - Exports `< 100 KB` ONNX MLP (`traction_policy.onnx`) + NumPy weights (`traction_policy.npz`) with baked-in obs normalization
"""

import argparse
import csv
import os
import signal
import sys
import time
from pathlib import Path
from typing import Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import numpy as np
import torch
import torch.nn as nn
from torch.distributions import Normal

from source.miners.rl.traction_env import DomainRandomizedTractionEnv


class RunningMeanStd:
    """Welford online mean/variance tracker for lossless checkpointable normalization."""

    def __init__(self, shape: Tuple[int, ...], epsilon: float = 1e-4):
        self.mean = np.zeros(shape, dtype=np.float64)
        self.var = np.ones(shape, dtype=np.float64)
        self.count = epsilon

    def update(self, x: np.ndarray) -> None:
        batch_mean = np.mean(x, axis=0)
        batch_var = np.var(x, axis=0)
        batch_count = x.shape[0]
        delta = batch_mean - self.mean
        tot_count = self.count + batch_count
        new_mean = self.mean + delta * batch_count / tot_count
        m_a = self.var * self.count
        m_b = batch_var * batch_count
        m2 = m_a + m_b + np.square(delta) * self.count * batch_count / tot_count
        self.mean = new_mean
        self.var = m2 / tot_count
        self.count = tot_count

    def normalize(self, x: np.ndarray) -> np.ndarray:
        return np.clip((x - self.mean) / np.sqrt(self.var + 1e-8), -10.0, 10.0).astype(np.float32)

    def state_dict(self) -> dict:
        return {"mean": self.mean.copy(), "var": self.var.copy(), "count": float(self.count)}

    def load_state_dict(self, state: dict) -> None:
        self.mean = state["mean"].copy()
        self.var = state["var"].copy()
        self.count = float(state["count"])


class TractionActorCritic(nn.Module):
    """Lightweight 128x128 Tanh MLP (< 100 KB in ONNX) + Value head."""

    def __init__(self, obs_dim: int = 26, act_dim: int = 11, hidden: int = 96):
        super().__init__()
        self.actor = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.Tanh(),
            nn.Linear(hidden, hidden),
            nn.Tanh(),
            nn.Linear(hidden, act_dim),
            nn.Tanh(),
        )
        self.critic = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.Tanh(),
            nn.Linear(hidden, hidden),
            nn.Tanh(),
            nn.Linear(hidden, 1),
        )
        self.log_std = nn.Parameter(torch.full((act_dim,), -0.8))

        for m in self.modules():
            if isinstance(m, nn.Linear):
                nn.init.orthogonal_(m.weight, gain=np.sqrt(2))
                nn.init.constant_(m.bias, 0.0)
        nn.init.orthogonal_(self.actor[-2].weight, gain=0.1)

    def forward_actor(self, obs_norm: torch.Tensor) -> torch.Tensor:
        return self.actor(obs_norm)

    def get_action_and_value(
        self, obs_norm: torch.Tensor, action: torch.Tensor = None
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        mean = self.actor(obs_norm)
        std = torch.exp(torch.clamp(self.log_std, -3.0, 0.5)).expand_as(mean)
        dist = Normal(mean, std)
        if action is None:
            action = dist.sample()
        log_prob = dist.log_prob(action).sum(-1)
        entropy = dist.entropy().sum(-1)
        value = self.critic(obs_norm).squeeze(-1)
        return action, log_prob, entropy, value


class DeployableTractionONNX(nn.Module):
    """Wraps obs normalization + Actor MLP + physical output scaling into a single ONNX graph."""

    def __init__(self, actor: nn.Sequential, mean: np.ndarray, var: np.ndarray):
        super().__init__()
        self.actor = actor
        self.register_buffer("obs_mean", torch.tensor(mean, dtype=torch.float32))
        self.register_buffer("obs_inv_std", torch.tensor(1.0 / np.sqrt(var + 1e-8), dtype=torch.float32))

    def forward(self, raw_obs: torch.Tensor) -> torch.Tensor:
        x = torch.clamp((raw_obs - self.obs_mean) * self.obs_inv_std, -10.0, 10.0)
        raw_act = self.actor(x)
        # Scale [0:6] -> alphas [0.25, 1.50], [6:10] -> micro-steer [-0.18, 0.18], [10] -> p_slip [0, 1]
        alphas = 0.875 + 0.625 * raw_act[:, :6]
        steers = 0.18 * raw_act[:, 6:10]
        p_slip = 0.5 * (raw_act[:, 10:11] + 1.0)
        return torch.cat([alphas, steers, p_slip], dim=-1)


def export_policy(
    model: TractionActorCritic,
    obs_rms: RunningMeanStd,
    onnx_path: Path,
    npz_path: Path,
    obs_dim: int,
) -> None:
    """Exports `< 100 KB` ONNX policy and pure-NumPy fallback weights for Raspberry Pi 5."""
    onnx_path.parent.mkdir(parents=True, exist_ok=True)
    actor_cpu = TractionActorCritic(obs_dim, 11, hidden=model.actor[0].out_features)
    actor_cpu.load_state_dict(model.state_dict())
    actor_cpu.eval()

    deploy_mod = DeployableTractionONNX(actor_cpu.actor, obs_rms.mean, obs_rms.var).eval()
    dummy = torch.zeros((1, obs_dim), dtype=torch.float32)

    torch.onnx.export(
        deploy_mod,
        dummy,
        str(onnx_path),
        input_names=["obs"],
        output_names=["traction_cmd"],
        dynamic_axes={"obs": {0: "batch"}, "traction_cmd": {0: "batch"}},
        opset_version=17,
        dynamo=False,
    )

    # Save exact weights as compact .npz for zero-dependency Pi 5 / HIL NumPy fallback
    weights = {
        "mean": obs_rms.mean.astype(np.float32),
        "inv_std": (1.0 / np.sqrt(obs_rms.var + 1e-8)).astype(np.float32),
        "w0": actor_cpu.actor[0].weight.detach().numpy(),
        "b0": actor_cpu.actor[0].bias.detach().numpy(),
        "w1": actor_cpu.actor[2].weight.detach().numpy(),
        "b1": actor_cpu.actor[2].bias.detach().numpy(),
        "w2": actor_cpu.actor[4].weight.detach().numpy(),
        "b2": actor_cpu.actor[4].bias.detach().numpy(),
    }
    np.savez(str(npz_path), **weights)


def save_checkpoint(
    path: Path,
    model: TractionActorCritic,
    optimizer: torch.optim.Optimizer,
    obs_rms: RunningMeanStd,
    total_steps: int,
    update_idx: int,
    best_reward: float,
) -> None:
    """Saves full lossless checkpoint (`last.pt` / `best.pt`) for pause/resume."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = path.with_suffix(".pt.tmp")
    ckpt = {
        "model_state_dict": model.state_dict(),
        "optimizer_state_dict": optimizer.state_dict(),
        "obs_rms": obs_rms.state_dict(),
        "total_steps": int(total_steps),
        "update_idx": int(update_idx),
        "best_reward": float(best_reward),
        "torch_rng": torch.get_rng_state(),
        "cuda_rng": torch.cuda.get_rng_state() if torch.cuda.is_available() else None,
        "np_rng": np.random.get_state(),
    }
    torch.save(ckpt, tmp_path)
    os.replace(tmp_path, path)


def train(args: argparse.Namespace) -> None:
    stop_requested = False

    def _on_sigint(signum, frame):
        nonlocal stop_requested
        if not stop_requested:
            print("\n[PPO] Pause requested (Ctrl+C). Finishing current step and saving last.pt...")
            stop_requested = True

    signal.signal(signal.SIGINT, _on_sigint)

    # RTX 5050 Laptop 8 GB VRAM friendly env count when NewtonGL viewer is active
    num_envs = args.num_envs
    if args.visualizer == "newton_gl" and num_envs > 6 and not args.force_envs:
        num_envs = 6
        print("[Laptop 8GB VRAM] Using 6 parallel worlds for smooth NewtonGL rendering (pass --force-envs to override).")

    torch_device = "cuda:0" if (torch.cuda.is_available() and args.device.startswith("cuda")) else "cpu"
    print("=" * 74)
    print("  M.I.N.E.R.S. STEP 3 — PPO TRACTION & SLIP RL TRAINING")
    print(f"  Envs: {num_envs} | Physics: {args.device} | Torch: {torch_device} | Visualizer: {args.visualizer}")
    print(f"  Target Steps: {args.total_steps:,} | Rollout Horizon: {args.rollout_steps}")
    print(f"  Checkpoints: {args.checkpoint_dir} (last.pt / best.pt)")
    if args.terrain_mesh:
        print(f"  External Terrain Mesh: {args.terrain_mesh}")
    print("=" * 74)

    env = DomainRandomizedTractionEnv(
        num_envs=num_envs,
        device=args.device,
        terrain_mesh_path=args.terrain_mesh,
        world_spacing_y=3.0 if args.visualizer == "newton_gl" else 0.0,
        seed=args.seed,
    )

    viewer = None
    if args.visualizer == "newton_gl":
        from newton.viewer import ViewerGL
        import warp as wp
        viewer = ViewerGL(width=1280, height=720, vsync=False)
        viewer.set_model(env.model)
        viewer.set_camera(pos=wp.vec3(-4.5, 0.0, 5.5), pitch=-28.0, yaw=0.0)

    model = TractionActorCritic(obs_dim=env.OBS_DIM, act_dim=env.ACT_DIM, hidden=args.hidden).to(torch_device)
    optimizer = torch.optim.Adam(model.parameters(), lr=args.lr, eps=1e-5)
    obs_rms = RunningMeanStd((env.OBS_DIM,))

    ckpt_dir = Path(args.checkpoint_dir)
    onnx_path = Path(args.export_onnx)
    npz_path = onnx_path.with_suffix(".npz")
    metrics_csv_path = ckpt_dir / "training_metrics.csv"
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    if not metrics_csv_path.exists() or not args.resume:
        with open(metrics_csv_path, "w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerow([
                "update", "total_steps", "mean_reward", "best_reward",
                "mean_slip", "slip_pred_mse", "mean_fwd_speed_mps",
                "pg_loss", "v_loss", "entropy", "sps", "elapsed_s",
            ])

    total_steps = 0
    start_update = 1
    best_reward = -1e9

    if args.resume:
        resume_path = Path(args.resume)
        if not resume_path.exists():
            raise FileNotFoundError(f"Checkpoint not found: {resume_path}")
        ckpt = torch.load(resume_path, map_location=torch_device, weights_only=False)
        model.load_state_dict(ckpt["model_state_dict"])
        optimizer.load_state_dict(ckpt["optimizer_state_dict"])
        obs_rms.load_state_dict(ckpt["obs_rms"])
        total_steps = int(ckpt["total_steps"])
        start_update = int(ckpt["update_idx"]) + 1
        best_reward = float(ckpt["best_reward"])
        if "torch_rng" in ckpt:
            torch.set_rng_state(ckpt["torch_rng"].cpu())
        if "cuda_rng" in ckpt and ckpt["cuda_rng"] is not None and torch.cuda.is_available():
            torch.cuda.set_rng_state(ckpt["cuda_rng"].cpu())
        if "np_rng" in ckpt:
            np.random.set_state(ckpt["np_rng"])
        print(
            f"[PPO] Resumed seamlessly from {resume_path} | "
            f"Steps={total_steps:,} | Update={start_update - 1} | BestReward={best_reward:.3f}"
        )

    batch_size = num_envs * args.rollout_steps
    raw_obs = env.reset()
    obs_rms.update(raw_obs)

    t_start = time.time()
    update_idx = start_update - 1
    sim_vis_t = 0.0

    while total_steps < args.total_steps and not stop_requested:
        update_idx += 1
        obs_buf = np.zeros((args.rollout_steps, num_envs, env.OBS_DIM), dtype=np.float32)
        act_buf = np.zeros((args.rollout_steps, num_envs, env.ACT_DIM), dtype=np.float32)
        logp_buf = np.zeros((args.rollout_steps, num_envs), dtype=np.float32)
        rew_buf = np.zeros((args.rollout_steps, num_envs), dtype=np.float32)
        done_buf = np.zeros((args.rollout_steps, num_envs), dtype=np.float32)
        val_buf = np.zeros((args.rollout_steps, num_envs), dtype=np.float32)
        slip_target_buf = np.zeros((args.rollout_steps, num_envs), dtype=np.float32)
        slip_pred_buf = np.zeros((args.rollout_steps, num_envs), dtype=np.float32)
        fwd_speed_buf = np.zeros((args.rollout_steps, num_envs), dtype=np.float32)

        for step_t in range(args.rollout_steps):
            if viewer is not None:
                if not viewer.is_running():
                    print("\n[Visualizer] Window closed. Saving last.pt and exiting...")
                    stop_requested = True
                    break
                viewer.begin_frame(sim_vis_t)
                viewer.log_state(env.state_in)
                viewer.end_frame()
                sim_vis_t += env.ctrl_dt

            norm_obs = obs_rms.normalize(raw_obs)
            obs_buf[step_t] = norm_obs
            with torch.no_grad():
                obs_t = torch.tensor(norm_obs, device=torch_device)
                act_t, logp_t, _, val_t = model.get_action_and_value(obs_t)
            act_np = act_t.cpu().numpy()

            next_raw_obs, rewards, dones, info = env.step(act_np)
            obs_rms.update(next_raw_obs)

            act_buf[step_t] = act_np
            logp_buf[step_t] = logp_t.cpu().numpy()
            rew_buf[step_t] = rewards
            done_buf[step_t] = dones.astype(np.float32)
            val_buf[step_t] = val_t.cpu().numpy()
            slip_target_buf[step_t] = info["true_s_global"]
            slip_pred_buf[step_t] = info["p_slip_pred"]
            fwd_speed_buf[step_t] = info["true_v_fwd"]

            raw_obs = next_raw_obs
            total_steps += num_envs

            if stop_requested:
                break

        # Bootstrap value & GAE
        valid_steps = step_t if (stop_requested and viewer is not None and not viewer.is_running()) else (step_t + 1 if stop_requested else args.rollout_steps)
        if valid_steps == 0:
            break
        with torch.no_grad():
            next_val = model.critic(torch.tensor(obs_rms.normalize(raw_obs), device=torch_device)).squeeze(-1).cpu().numpy()

        adv_buf = np.zeros((valid_steps, num_envs), dtype=np.float32)
        last_gae = np.zeros(num_envs, dtype=np.float32)
        for t in reversed(range(valid_steps)):
            next_nonterminal = 1.0 - done_buf[t]
            next_values = next_val if t == valid_steps - 1 else val_buf[t + 1]
            delta = rew_buf[t] + args.gamma * next_values * next_nonterminal - val_buf[t]
            last_gae = delta + args.gamma * args.gae_lambda * next_nonterminal * last_gae
            adv_buf[t] = last_gae
        ret_buf = adv_buf + val_buf[:valid_steps]

        # Flatten batch
        b_obs = torch.tensor(obs_buf[:valid_steps].reshape(-1, env.OBS_DIM), device=torch_device)
        b_act = torch.tensor(act_buf[:valid_steps].reshape(-1, env.ACT_DIM), device=torch_device)
        b_logp = torch.tensor(logp_buf[:valid_steps].reshape(-1), device=torch_device)
        b_adv = torch.tensor(adv_buf.reshape(-1), device=torch_device)
        b_ret = torch.tensor(ret_buf.reshape(-1), device=torch_device)
        b_slip_tgt = torch.tensor(slip_target_buf[:valid_steps].reshape(-1), device=torch_device)

        n_samples = b_obs.shape[0]
        last_pg_loss, last_v_loss, last_ent = 0.0, 0.0, 0.0
        if n_samples >= 8:
            b_adv = (b_adv - b_adv.mean()) / (b_adv.std() + 1e-8)
            mb_size = min(args.minibatch_size, n_samples)
            inds = np.arange(n_samples)
            for _ in range(args.ppo_epochs):
                np.random.shuffle(inds)
                for start in range(0, n_samples, mb_size):
                    mb = inds[start:start + mb_size]
                    _, new_logp, entropy, new_val = model.get_action_and_value(b_obs[mb], b_act[mb])
                    ratio = torch.exp(new_logp - b_logp[mb])
                    pg_loss1 = -b_adv[mb] * ratio
                    pg_loss2 = -b_adv[mb] * torch.clamp(ratio, 1.0 - args.clip_coef, 1.0 + args.clip_coef)
                    pg_loss = torch.max(pg_loss1, pg_loss2).mean()
                    v_loss = 0.5 * ((new_val - b_ret[mb]) ** 2).mean()

                    # Direct slip-head calibration so p_slip matches ground-truth S_global
                    mean_act = model.forward_actor(b_obs[mb])
                    p_slip_hat = 0.5 * (mean_act[:, 10] + 1.0)
                    slip_loss = nn.functional.mse_loss(p_slip_hat, b_slip_tgt[mb])

                    loss = pg_loss - args.ent_coef * entropy.mean() + 0.5 * v_loss + 0.5 * slip_loss
                    optimizer.zero_grad()
                    loss.backward()
                    nn.utils.clip_grad_norm_(model.parameters(), 0.5)
                    optimizer.step()
                    last_pg_loss = float(pg_loss.item())
                    last_v_loss = float(v_loss.item())
                    last_ent = float(entropy.mean().item())

        mean_rew = float(np.mean(rew_buf[:valid_steps]))
        mean_slip = float(np.mean(slip_target_buf[:valid_steps]))
        slip_mse = float(np.mean((slip_pred_buf[:valid_steps] - slip_target_buf[:valid_steps]) ** 2))
        mean_fwd = float(np.mean(fwd_speed_buf[:valid_steps]))
        elapsed_s = time.time() - t_start
        sps = int((total_steps) / max(elapsed_s, 1e-3))
        print(
            f"[Update {update_idx:04d}] Steps={total_steps:,}/{args.total_steps:,} | "
            f"Rew={mean_rew:+.3f} | Slip={mean_slip:.3f} (MSE={slip_mse:.4f}) | "
            f"Fwd={mean_fwd:.2f}m/s | Best={best_reward:+.3f} | ~{sps} sps"
        )
        with open(metrics_csv_path, "a", newline="", encoding="utf-8") as f:
            csv.writer(f).writerow([
                update_idx, total_steps, f"{mean_rew:.5f}", f"{best_reward:.5f}",
                f"{mean_slip:.5f}", f"{slip_mse:.5f}", f"{mean_fwd:.5f}",
                f"{last_pg_loss:.5f}", f"{last_v_loss:.5f}", f"{last_ent:.5f}",
                sps, f"{elapsed_s:.1f}",
            ])

        # Save checkpoints (`last.pt` + `best.pt`)
        if (update_idx % args.save_interval == 0) or stop_requested or (total_steps >= args.total_steps):
            save_checkpoint(ckpt_dir / "last.pt", model, optimizer, obs_rms, total_steps, update_idx, best_reward)
            export_policy(model, obs_rms, onnx_path, npz_path, env.OBS_DIM)

        if mean_rew > best_reward:
            best_reward = mean_rew
            save_checkpoint(ckpt_dir / "best.pt", model, optimizer, obs_rms, total_steps, update_idx, best_reward)

    if viewer is not None:
        viewer.close()

    # Final export + size verification
    onnx_kb = onnx_path.stat().st_size / 1024.0 if onnx_path.exists() else 0.0
    print("=" * 74)
    print(f"  [DONE] Saved last checkpoint: {ckpt_dir / 'last.pt'}")
    print(f"  [DONE] Exported ONNX policy : {onnx_path} ({onnx_kb:.1f} KB)")
    print(f"  [DONE] Exported NumPy cache : {npz_path}")
    print("=" * 74)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="M.I.N.E.R.S. PPO Traction RL Trainer (Pause/Resume via last.pt)")
    p.add_argument("--num-envs", type=int, default=12, help="Parallel Newton worlds (12 headless / 6 NewtonGL on 8GB VRAM)")
    p.add_argument("--visualizer", type=str, default="none", choices=["none", "newton_gl"], help="Live 3D RL training visualizer")
    p.add_argument("--force-envs", action="store_true", help="Keep exact --num-envs even with NewtonGL active")
    p.add_argument("--total-steps", type=int, default=5_000_000, help="Target total environment steps")
    p.add_argument("--rollout-steps", type=int, default=32, help="Control ticks per rollout per env")
    p.add_argument("--ppo-epochs", type=int, default=6, help="PPO update epochs per rollout")
    p.add_argument("--minibatch-size", type=int, default=128, help="PPO minibatch size")
    p.add_argument("--hidden", type=int, default=96, help="MLP hidden width (<100KB ONNX)")
    p.add_argument("--lr", type=float, default=3e-4, help="Adam learning rate")
    p.add_argument("--gamma", type=float, default=0.98)
    p.add_argument("--gae-lambda", type=float, default=0.95)
    p.add_argument("--clip-coef", type=float, default=0.2)
    p.add_argument("--ent-coef", type=float, default=0.01)
    p.add_argument("--device", type=str, default="cuda:0")
    p.add_argument("--checkpoint-dir", type=str, default="checkpoints/rl_traction")
    p.add_argument("--save-interval", type=int, default=5, help="Save last.pt + ONNX every N updates")
    p.add_argument("--resume", type=str, default="", help="Path to last.pt / best.pt to resume seamlessly")
    p.add_argument("--export-onnx", type=str, default="raspberry_pi/miners_ai/models/traction_policy.onnx")
    p.add_argument("--terrain-mesh", type=str, default=None, help="Optional external .obj/.stl terrain mesh path")
    p.add_argument("--seed", type=int, default=42)
    return p.parse_args()


if __name__ == "__main__":
    train(parse_args())
