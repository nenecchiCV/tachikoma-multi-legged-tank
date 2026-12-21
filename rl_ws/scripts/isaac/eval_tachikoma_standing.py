"""Evaluate the exported standing policy in Isaac Lab and record the response trace.

This is the Isaac side of the issue-#52 sim-to-sim gate. The policy weights are
loaded from the same JSON export consumed by the MATLAB/Simscape MIL harness
(rl_ws/../../matlab_ws/rl/standing_policy_mlp.json), so both simulators run the
bit-identical controller. The environment is the committed standing task with
all reset randomization removed and observation noise disabled; the initial
state matches the Simscape scenario exactly. The recorded trace is written as
JSON for compareSimToSimResponse on the MATLAB side.

Usage:
    python eval_tachikoma_standing.py --headless --duration 5.0 \
        --output <repo>/output/validation/stage2_simtosim_isaac_trace.json \
        --kit_args=--/app/vulkan=false

Non-interactive shells must accept the Omniverse EULA upfront, e.g. by setting
OMNI_KIT_ACCEPT_EULA=YES in the environment.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
PYTHON_ROOT = REPO_ROOT / "rl_ws" / "python"
if str(PYTHON_ROOT) not in sys.path:
    sys.path.insert(0, str(PYTHON_ROOT))

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--duration", type=float, default=5.0, help="Trace length in seconds.")
parser.add_argument("--seed", type=int, default=42, help="Environment seed.")
parser.add_argument("--output", type=Path, default=None, help="Trace JSON output path.")
parser.add_argument("--initial-velocity-x", type=float, default=0.0, help="Initial forward velocity in m/s.")
parser.add_argument("--initial-height", type=float, default=0.34, help="Initial base height in m.")

from isaaclab.app import AppLauncher

AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402

import tachikoma_rl.tasks  # noqa: F401,E402
from tachikoma_rl.tasks.standing.standing_env_cfg import TachikomaStandingEnvCfgPlay  # noqa: E402

POLICY_JSON = REPO_ROOT / "matlab_ws" / "rl" / "standing_policy_mlp.json"
LEG_NAMES = ("front_left", "front_right", "rear_left", "rear_right")


def load_policy_json(path: Path):
    raw = json.loads(path.read_text(encoding="utf-8"))
    weights = raw["weights"]
    net = {
        "W0": np.array(weights["actor.0.weight"], dtype=np.float64),
        "b0": np.array(weights["actor.0.bias"], dtype=np.float64),
        "W1": np.array(weights["actor.2.weight"], dtype=np.float64),
        "b1": np.array(weights["actor.2.bias"], dtype=np.float64),
        "W2": np.array(weights["actor.4.weight"], dtype=np.float64),
        "b2": np.array(weights["actor.4.bias"], dtype=np.float64),
    }
    return net


def infer_policy(net, obs: np.ndarray) -> np.ndarray:
    def elu(x):
        return np.where(x > 0, x, np.exp(x) - 1.0)

    h1 = elu(net["W0"] @ obs + net["b0"])
    h2 = elu(net["W1"] @ h1 + net["b1"])
    return net["W2"] @ h2 + net["b2"]


def make_cfg():
    cfg = TachikomaStandingEnvCfgPlay()
    cfg.scene.num_envs = 1
    cfg.seed = args.seed
    cfg.episode_length_s = args.duration + 1.0
    cfg.scene.robot.init_state.pos = (0.0, 0.0, args.initial_height)
    # The sim-to-sim gate compares nominal physics on both sides, so every
    # startup domain-randomization event is disabled for the trace.
    cfg.events.scale_total_mass = None
    cfg.events.randomize_wheel_friction = None
    cfg.events.randomize_leg_actuator_gains = None
    cfg.events.reset_base.params["pose_range"] = {"x": (0.0, 0.0), "y": (0.0, 0.0), "yaw": (0.0, 0.0)}
    cfg.events.reset_base.params["velocity_range"] = {
        "x": (args.initial_velocity_x, args.initial_velocity_x),
        "y": (0.0, 0.0),
        "z": (0.0, 0.0),
        "roll": (0.0, 0.0),
        "pitch": (0.0, 0.0),
        "yaw": (0.0, 0.0),
    }
    cfg.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
    cfg.events.reset_robot_joints.params["velocity_range"] = (0.0, 0.0)
    return cfg


def main():
    net = load_policy_json(POLICY_JSON)
    env = gym.make("Tachikoma-Standing-Play-v0", cfg=make_cfg())
    try:
        robot = env.unwrapped.scene["robot"]
        joint_names = list(robot.joint_names)
        index_of = {name: joint_names.index(name) for name in joint_names}

        obs_dict, _ = env.reset()
        control_dt = env.unwrapped.cfg.decimation * env.unwrapped.cfg.sim.dt
        steps = int(round(args.duration / control_dt))

        trace = {
            "time": [],
            "bodyPosition": [],
            "bodyQuatWxyz": [],
            "bodyLinVelWorld": [],
            "jointPositionLogicalLegMajor": [],
            "action": [],
        }

        for step in range(steps):
            obs = obs_dict["policy"][0].detach().cpu().numpy().astype(np.float64)
            action = infer_policy(net, obs)
            action_torch = torch.tensor(action, dtype=torch.float32, device=env.unwrapped.device).unsqueeze(0)
            obs_dict, _, terminated, truncated, _ = env.step(action_torch)

            t = (step + 1) * control_dt
            root_pos = robot.data.root_pos_w[0].detach().cpu().numpy()
            root_quat = robot.data.root_quat_w[0].detach().cpu().numpy()
            root_linvel = robot.data.root_lin_vel_w[0].detach().cpu().numpy()
            joint_pos = robot.data.joint_pos[0].detach().cpu().numpy()

            logical = []
            for leg in LEG_NAMES:
                roll = float(joint_pos[index_of[f"{leg}_hip_roll"]])
                pitch = float(joint_pos[index_of[f"{leg}_hip_pitch"]])
                knee_abs = pitch + float(joint_pos[index_of[f"{leg}_knee_relative"]])
                logical.extend([roll, pitch, knee_abs])

            trace["time"].append(t)
            trace["bodyPosition"].append([float(v) for v in root_pos])
            trace["bodyQuatWxyz"].append([float(v) for v in root_quat])
            trace["bodyLinVelWorld"].append([float(v) for v in root_linvel])
            trace["jointPositionLogicalLegMajor"].append(logical)
            trace["action"].append([float(v) for v in action])

            if terminated or truncated:
                print(f"[WARN] episode ended early at t={t:.2f}s (terminated={terminated}, truncated={truncated})")
                break

        trace["meta"] = {
            "task": "Tachikoma-Standing-Play-v0",
            "controlDt": control_dt,
            "duration": args.duration,
            "seed": args.seed,
            "initialHeight": args.initial_height,
            "initialVelocityX": args.initial_velocity_x,
            "policySource": str(POLICY_JSON.relative_to(REPO_ROOT)),
            "jointLayout": "leg-major logical [FL_r FL_p FL_k FR_r ...], knee absolute",
            "positionFrame": "world, x-forward y-left z-up at identity yaw",
        }

        out = args.output
        if out is None:
            out = REPO_ROOT / "output" / "validation" / "stage2_simtosim_isaac_trace.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(trace), encoding="utf-8")
        final_height = trace["bodyPosition"][-1][2]
        print(f"trace written: {out} ({len(trace['time'])} steps, final height {final_height:.3f} m)")
    finally:
        env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
