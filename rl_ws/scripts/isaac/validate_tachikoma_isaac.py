"""Validate the Tachikoma URDF and actuator integration in Isaac Lab."""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--num-envs", type=int, default=2, help="Number of validation environments.")
parser.add_argument("--steps", type=int, default=240, help="Number of control steps to simulate.")
parser.add_argument("--output", type=str, default=None, help="JSON report output path.")

from isaaclab.app import AppLauncher

AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

import gymnasium as gym
import torch

REPO_ROOT = Path(__file__).resolve().parents[3]
PYTHON_ROOT = REPO_ROOT / "rl_ws" / "python"
if str(PYTHON_ROOT) not in sys.path:
    sys.path.insert(0, str(PYTHON_ROOT))

import tachikoma_rl.tasks  # noqa: F401,E402
from tachikoma_rl.tasks.standing.standing_env_cfg import TachikomaStandingEnvCfgPlay  # noqa: E402


def main() -> int:
    cfg = TachikomaStandingEnvCfgPlay()
    cfg.scene.num_envs = args.num_envs
    env = gym.make("Tachikoma-Standing-Play-v0", cfg=cfg)
    try:
        env.reset()
        unwrapped = env.unwrapped
        robot = unwrapped.scene["robot"]
        device = unwrapped.device
        action_dim = unwrapped.action_manager.total_action_dim
        zero_action = torch.zeros(args.num_envs, action_dim, device=device)

        reset_root_z = robot.data.root_pos_w[:, 2].detach().cpu().clone()
        reset_joint_pos = robot.data.joint_pos[0].detach().cpu().clone()
        reset_body_pos = robot.data.body_pos_w[0].detach().cpu().clone()
        body_index = {name: index for index, name in enumerate(robot.body_names)}
        foot_positions = {}
        for leg in ("front_left", "front_right", "rear_left", "rear_right"):
            hip = reset_body_pos[body_index[f"{leg}_hip_cluster"]]
            wheel = reset_body_pos[body_index[f"{leg}_wheel"]]
            foot_positions[leg] = [float(value) for value in (wheel - hip).tolist()]
        root_z = []
        gravity_xy = []
        joint_abs_max = []
        applied_abs_max = []
        knee_mapping_error = []
        for _ in range(args.steps):
            _, _, terminated, time_out, _ = env.step(zero_action)
            root_z.append(robot.data.root_pos_w[:, 2].detach().cpu())
            gravity_xy.append((robot.data.projected_gravity_b[:, :2] ** 2).sum(dim=1).sqrt().detach().cpu())
            joint_abs_max.append(robot.data.joint_pos.abs().max().detach().cpu())
            leg_actuator = robot.actuators["legs"]
            applied_abs_max.append(leg_actuator.applied_effort.abs().max().detach().cpu())
            logical = leg_actuator.logical_applied_effort
            physical = leg_actuator.applied_effort
            max_error = torch.zeros((), device=device)
            for indices in leg_actuator._leg_maps:
                roll = indices["roll"]
                pitch = indices["pitch"]
                knee = indices["knee"]
                max_error = torch.maximum(max_error, (physical[:, roll] - logical[:, roll]).abs().max())
                max_error = torch.maximum(
                    max_error,
                    (physical[:, pitch] - (logical[:, pitch] + logical[:, knee])).abs().max(),
                )
                max_error = torch.maximum(max_error, (physical[:, knee] - logical[:, knee]).abs().max())
            knee_mapping_error.append(max_error.detach().cpu())
            if bool((terminated | time_out).any()):
                break

        root_z_tensor = torch.stack(root_z) if root_z else torch.empty(0)
        gravity_tensor = torch.stack(gravity_xy) if gravity_xy else torch.empty(0)
        masses = robot.data.default_mass[0].detach().cpu()
        body_masses = {name: float(masses[index]) for index, name in enumerate(robot.body_names)}
        report = {
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "isaac_sim_version": _package_version("isaacsim"),
            "isaac_lab_version": _package_version("isaaclab"),
            "torch_version": torch.__version__,
            "torch_cuda": torch.version.cuda,
            "torch_cuda_available": bool(torch.cuda.is_available()),
            "num_envs": int(args.num_envs),
            "completed_steps": len(root_z),
            "requested_steps": int(args.steps),
            "num_bodies": int(robot.num_bodies),
            "num_joints": int(robot.num_joints),
            "total_mass_kg": float(masses.sum()),
            "body_masses_kg": body_masses,
            "joint_names": list(robot.joint_names),
            "reset_joint_positions_rad": [float(value) for value in reset_joint_pos.tolist()],
            "reset_wheel_relative_to_hip_m": foot_positions,
            "leg_actuator_stiffness": [float(value) for value in robot.actuators["legs"].stiffness[0].detach().cpu().tolist()],
            "leg_actuator_damping": [float(value) for value in robot.actuators["legs"].damping[0].detach().cpu().tolist()],
            "root_height_at_reset_m": float(reset_root_z.mean()),
            "root_height_initial_m": float(root_z_tensor[0].mean()) if len(root_z) else None,
            "root_height_final_m": float(root_z_tensor[-1].mean()) if len(root_z) else None,
            "root_height_min_m": float(root_z_tensor.min()) if len(root_z) else None,
            "root_height_max_m": float(root_z_tensor.max()) if len(root_z) else None,
            "projected_gravity_xy_max": float(gravity_tensor.max()) if len(gravity_xy) else None,
            "max_abs_joint_position_rad": float(torch.stack(joint_abs_max).max()) if joint_abs_max else None,
            "max_abs_applied_leg_torque_nm": float(torch.stack(applied_abs_max).max()) if applied_abs_max else None,
            "parallel_knee_mapping_max_error_nm": float(torch.stack(knee_mapping_error).max())
            if knee_mapping_error
            else None,
            "terminated_early": len(root_z) < args.steps,
        }
        report["checks"] = {
            "cuda_torch": torch.version.cuda is not None,
            "expected_total_mass": abs(report["total_mass_kg"] - 7.140004) < 1.0e-6,
            "finite_rollout": bool(torch.isfinite(root_z_tensor).all()) if len(root_z) else False,
            "parallel_knee_mapping": (report["parallel_knee_mapping_max_error_nm"] or 0.0) < 1.0e-5,
        }
        report["passed"] = all(report["checks"].values()) and not report["terminated_early"]

        output = Path(args.output) if args.output else REPO_ROOT / "output" / "validation" / "stage1_isaac_foundation.json"
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
        print(json.dumps(report, indent=2, ensure_ascii=False))
        print(f"validation report written: {output}")
        return 0 if report["passed"] else 2
    finally:
        env.close()


def _package_version(name: str) -> str | None:
    try:
        from importlib.metadata import version

        return version(name)
    except Exception:
        return None


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    finally:
        simulation_app.close()
