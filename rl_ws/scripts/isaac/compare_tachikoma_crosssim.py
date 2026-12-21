"""Compare Simscape and Isaac Lab static-support/freefall responses."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
PYTHON_ROOT = REPO_ROOT / "rl_ws" / "python"
if str(PYTHON_ROOT) not in sys.path:
    sys.path.insert(0, str(PYTHON_ROOT))

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--scenario", choices=("all", "freefall", "static"), default="all")
parser.add_argument("--output", type=Path, default=None, help="JSON comparison report path.")
parser.add_argument("--height-tolerance", type=float, default=0.02, help="Freefall height tolerance in m.")
parser.add_argument("--torque-tolerance", type=float, default=0.20, help="Static actuator torque tolerance in N m.")

from isaaclab.app import AppLauncher

AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()

VALIDATION_DIR = REPO_ROOT / "rl_ws" / "assets" / "validation"
LEG_NAMES = ("front_left", "front_right", "rear_left", "rear_right")
LOGICAL_NAMES = [
    f"{leg}_{suffix}"
    for leg in LEG_NAMES
    for suffix in ("hip_roll", "hip_pitch", "knee_relative")
]

simulation_app = None
gym = None
torch = None
TachikomaStandingEnvCfgPlay = None


def start_simulation_app():
    """Start Kit before importing Isaac Lab modules that depend on USD/pxr."""
    global simulation_app, gym, torch, TachikomaStandingEnvCfgPlay
    app_launcher = AppLauncher(args)
    simulation_app = app_launcher.app

    import gymnasium as gym_module
    import torch as torch_module

    import tachikoma_rl.tasks  # noqa: F401
    from tachikoma_rl.tasks.standing.standing_env_cfg import TachikomaStandingEnvCfgPlay as play_cfg

    gym = gym_module
    torch = torch_module
    TachikomaStandingEnvCfgPlay = play_cfg


def read_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open(newline="", encoding="utf-8") as fid:
        rows = list(csv.DictReader(fid))
    return {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}


def interpolate(reference: dict[str, np.ndarray], column: str, times: np.ndarray) -> np.ndarray:
    return np.interp(times, reference["time"], reference[column])


def make_cfg(initial_height: float):
    cfg = TachikomaStandingEnvCfgPlay()
    cfg.scene.num_envs = 1
    cfg.scene.robot.init_state.pos = (0.0, 0.0, initial_height)
    cfg.scene.robot.actuators["legs"].stiffness = 0.0
    cfg.scene.robot.actuators["legs"].damping = 0.0
    cfg.scene.robot.actuators["wheels"].stiffness = 0.0
    cfg.scene.robot.actuators["wheels"].damping = 0.0
    # Cross-simulator checks use nominal physics: disable every startup
    # domain-randomization event by its current name.
    cfg.events.scale_total_mass = None
    cfg.events.randomize_wheel_friction = None
    cfg.events.randomize_leg_actuator_gains = None
    cfg.events.reset_base.params["pose_range"] = {"x": (0.0, 0.0), "y": (0.0, 0.0), "yaw": (0.0, 0.0)}
    cfg.events.reset_base.params["velocity_range"] = {
        "x": (0.0, 0.0),
        "y": (0.0, 0.0),
        "z": (0.0, 0.0),
        "roll": (0.0, 0.0),
        "pitch": (0.0, 0.0),
        "yaw": (0.0, 0.0),
    }
    cfg.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
    cfg.events.reset_robot_joints.params["velocity_range"] = (0.0, 0.0)
    return cfg


def logical_order(names: list[str]) -> list[int]:
    return [names.index(name) for name in LOGICAL_NAMES]


def articulation_debug(robot) -> dict:
    body_pos = robot.data.body_pos_w[0].detach().cpu()
    joint_pos = robot.data.joint_pos[0].detach().cpu()
    body_index = {name: index for index, name in enumerate(robot.body_names)}
    joint_index = {name: index for index, name in enumerate(robot.joint_names)}
    feet = {}
    for leg in LEG_NAMES:
        hip = body_pos[body_index[f"{leg}_hip_cluster"]]
        wheel = body_pos[body_index[f"{leg}_wheel"]]
        feet[leg] = [float(value) for value in (wheel - hip).tolist()]
    return {
        "root_height_m": float(robot.data.root_pos_w[0, 2].detach().cpu()),
        "joint_positions": {name: float(joint_pos[index]) for name, index in joint_index.items()},
        "wheel_relative_to_hip_m": feet,
        "leg_stiffness": float(robot.actuators["legs"].stiffness.max().detach().cpu()),
        "leg_damping": float(robot.actuators["legs"].damping.max().detach().cpu()),
    }


def run_freefall() -> dict[str, float | int]:
    reference = read_csv(VALIDATION_DIR / "freefall_reference.csv")
    env = gym.make("Tachikoma-Standing-Play-v0", cfg=make_cfg(1.0))
    try:
        env.reset()
        unwrapped = env.unwrapped
        robot = unwrapped.scene["robot"]
        reset_debug = articulation_debug(robot)
        control_dt = unwrapped.step_dt
        steps = int(round(0.3 / control_dt))
        zero_action = torch.zeros(1, unwrapped.action_manager.total_action_dim, device=unwrapped.device)
        times = []
        height = []
        gravity_xy = []
        joint_motion = []
        for step in range(steps):
            env.step(zero_action)
            times.append((step + 1) * control_dt)
            height.append(float(robot.data.root_pos_w[0, 2].detach().cpu()))
            gravity_xy.append(float((robot.data.projected_gravity_b[0, :2] ** 2).sum().sqrt().detach().cpu()))
            joint_motion.append(
                float((robot.data.joint_pos[0, :12] - robot.data.default_joint_pos[0, :12]).abs().max().detach().cpu())
            )
        times_array = np.array(times)
        height_array = np.array(height)
        ref_height = interpolate(reference, "body_z", times_array)
        height_error = height_array - ref_height
        return {
            "scenario": "freefall",
            "steps": steps,
            "final_height_isaac": float(height_array[-1]),
            "final_height_simscape": float(ref_height[-1]),
            "max_abs_height_error_m": float(np.max(np.abs(height_error))),
            "final_height_error_m": float(height_error[-1]),
            "max_projected_gravity_xy": float(np.max(np.array(gravity_xy))),
            "max_joint_motion_rad": float(np.max(np.array(joint_motion))),
            "reset_state": reset_debug,
            "final_state": articulation_debug(robot),
        }
    finally:
        env.close()


def run_static() -> dict[str, float | int]:
    reference = read_csv(VALIDATION_DIR / "static_support_reference.csv")
    with (VALIDATION_DIR / "static_support_torque_command.csv").open(newline="", encoding="utf-8") as fid:
        torque_rows = list(csv.DictReader(fid))
    command_by_leg = [
        (
            float(row["hip_roll_torque"]),
            float(row["hip_pitch_torque"]),
            float(row["knee_torque"]),
        )
        for row in torque_rows
    ]
    env = gym.make("Tachikoma-Standing-Play-v0", cfg=make_cfg(0.34))
    try:
        env.reset()
        unwrapped = env.unwrapped
        robot = unwrapped.scene["robot"]
        reset_debug = articulation_debug(robot)
        control_dt = unwrapped.step_dt
        steps = int(round(0.5 / control_dt))
        zero_action = torch.zeros(1, unwrapped.action_manager.total_action_dim, device=unwrapped.device)
        effort = torch.zeros(1, robot.num_joints, device=unwrapped.device)
        joint_index = {name: index for index, name in enumerate(robot.joint_names)}
        for leg_index, leg in enumerate(LEG_NAMES):
            for joint_index_in_leg, suffix in enumerate(("hip_roll", "hip_pitch", "knee_relative")):
                effort[0, joint_index[f"{leg}_{suffix}"]] = command_by_leg[leg_index][joint_index_in_leg]

        actuator = robot.actuators["legs"]
        actuator_order = logical_order(list(actuator.joint_names))
        times = []
        heights = []
        logical_torques = []
        for step in range(steps):
            robot.set_joint_effort_target(effort)
            env.step(zero_action)
            times.append((step + 1) * control_dt)
            heights.append(float(robot.data.root_pos_w[0, 2].detach().cpu()))
            logical_torques.append(
                actuator.logical_applied_effort[0, actuator_order].detach().cpu().numpy().copy()
            )
        times_array = np.array(times)
        height_array = np.array(heights)
        torque_array = np.stack(logical_torques)
        ref_height = interpolate(reference, "body_z", times_array)
        ref_torque = np.zeros_like(torque_array)
        output_index = 0
        for leg in range(1, 5):
            for joint in range(1, 4):
                column = f"leg{leg}_tau{joint}"
                ref_torque[:, output_index] = interpolate(reference, column, times_array)
                output_index += 1
        settle = times_array >= 0.4
        torque_error = torque_array[settle] - ref_torque[settle]
        height_error = height_array - ref_height
        return {
            "scenario": "static",
            "steps": steps,
            "final_height_isaac": float(height_array[-1]),
            "final_height_simscape": float(ref_height[-1]),
            "final_height_error_m": float(height_error[-1]),
            "max_abs_height_error_m": float(np.max(np.abs(height_error[settle]))),
            "max_abs_settled_torque_error_nm": float(np.max(np.abs(torque_error))),
            "rms_settled_torque_error_nm": float(np.sqrt(np.mean(torque_error**2))),
            "max_abs_isaac_torque_nm": float(np.max(np.abs(torque_array[settle]))),
            "max_abs_reference_torque_nm": float(np.max(np.abs(ref_torque[settle]))),
            "reset_state": reset_debug,
            "final_state": articulation_debug(robot),
        }
    finally:
        env.close()


def write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def run_child_scenario() -> int:
    if args.scenario == "freefall":
        result = run_freefall()
    else:
        result = run_static()
    output = args.output or REPO_ROOT / "output" / "validation" / f"stage1_crosssim_{args.scenario}.json"
    write_json(output, result)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print(f"{args.scenario} comparison written: {output}")
    return 0


def evaluate_report(freefall: dict, static: dict) -> dict:
    checks = {
        "freefall_height": freefall["max_abs_height_error_m"] <= args.height_tolerance,
        "freefall_orientation": freefall["max_projected_gravity_xy"] <= 0.02,
        "freefall_joint_motion": freefall["max_joint_motion_rad"] <= 0.02,
        "static_height": static["max_abs_height_error_m"] <= args.height_tolerance,
        "static_torque": static["max_abs_settled_torque_error_nm"] <= args.torque_tolerance,
    }
    return {
        "tolerances": {
            "height_m": args.height_tolerance,
            "torque_nm": args.torque_tolerance,
            "freefall_orientation_projected_gravity": 0.02,
            "freefall_joint_motion_rad": 0.02,
        },
        "freefall": freefall,
        "static_support": static,
        "checks": checks,
        "passed": all(checks.values()),
    }


def child_command(scenario: str, output: Path) -> list[str]:
    command = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--scenario",
        scenario,
        "--output",
        str(output),
        "--height-tolerance",
        str(args.height_tolerance),
        "--torque-tolerance",
        str(args.torque_tolerance),
    ]
    if args.headless:
        command.append("--headless")
    if args.kit_args:
        command.append(f"--kit_args={args.kit_args}")
    return command


def run_all_scenarios() -> int:
    output = args.output or REPO_ROOT / "output" / "validation" / "stage1_crosssim_consistency.json"
    part_paths = {
        scenario: output.with_name(output.stem + f"_{scenario}.json")
        for scenario in ("freefall", "static")
    }
    for scenario, part_path in part_paths.items():
        completed = subprocess.run(child_command(scenario, part_path), cwd=REPO_ROOT, check=False)
        if completed.returncode != 0:
            print(f"cross-simulator {scenario} child process failed with exit code {completed.returncode}")
            return completed.returncode
    freefall = json.loads(part_paths["freefall"].read_text(encoding="utf-8"))
    static = json.loads(part_paths["static"].read_text(encoding="utf-8"))
    report = evaluate_report(freefall, static)
    write_json(output, report)
    print(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"cross-simulator comparison written: {output}")
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    if args.scenario == "all":
        raise SystemExit(run_all_scenarios())
    try:
        start_simulation_app()
        raise SystemExit(run_child_scenario())
    finally:
        if simulation_app is not None:
            simulation_app.close()
