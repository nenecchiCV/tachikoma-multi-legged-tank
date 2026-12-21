#!/usr/bin/env python
"""Validate the Isaac Lab QDD actuator adapter against the Python/MATLAB reference."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
import torch

from isaacsim import SimulationApp

# Isaac Lab imports pull in pxr/USD modules, so the lightweight app must exist
# even though this validation does not create a stage.
simulation_app = SimulationApp({"headless": True, "extra_args": ["--/app/vulkan=false"]})

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "rl_ws" / "python"))

from tachikoma_rl.isaac_actuator import TachikomaLegQddActuatorCfg  # noqa: E402
from tachikoma_rl.qdd_actuator import QddActuatorModel  # noqa: E402
from isaaclab.utils.types import ArticulationActions  # noqa: E402

LEGS = ("front_left", "front_right", "rear_left", "rear_right")
JOINT_NAMES = [
    f"{leg}_{suffix}"
    for leg in LEGS
    for suffix in ("hip_roll", "hip_pitch", "knee_relative")
]
ALPHA = math.acos(0.31 / (2.0 * 0.20))
NOMINAL_LOGICAL = np.tile(
    np.array([
        [0.0, ALPHA, -ALPHA],
        [0.0, ALPHA, -ALPHA],
        [0.0, -ALPHA, ALPHA],
        [0.0, -ALPHA, ALPHA],
    ]),
    (1, 1),
).reshape(-1)


def quantized(value: np.ndarray, quantum: float | None) -> np.ndarray:
    if quantum is None:
        return value.copy()
    return np.round(value / quantum) * quantum


def make_inputs(step_count: int, dt: float) -> dict[str, np.ndarray]:
    time = np.arange(step_count) * dt
    logical_pos = np.zeros((step_count, 12))
    logical_vel = np.zeros((step_count, 12))
    desired_pos = np.zeros((step_count, 12))
    desired_vel = np.zeros((step_count, 12))
    feedforward = np.zeros((step_count, 12))
    for joint in range(12):
        phase = 0.17 * joint
        logical_pos[:, joint] = NOMINAL_LOGICAL[joint] + 0.015 * np.sin(2.0 * math.pi * 2.0 * time + phase)
        logical_vel[:, joint] = 0.015 * 2.0 * math.pi * 2.0 * np.cos(2.0 * math.pi * 2.0 * time + phase)
        desired_pos[:, joint] = NOMINAL_LOGICAL[joint] + 0.025 * np.sin(2.0 * math.pi * 1.3 * time + 0.5 * phase)
        desired_vel[:, joint] = 0.025 * 2.0 * math.pi * 1.3 * np.cos(2.0 * math.pi * 1.3 * time + 0.5 * phase)
        feedforward[:, joint] = 0.15 * np.sin(2.0 * math.pi * 0.7 * time + 0.3 * phase)
    return {
        "time": time,
        "logical_pos": logical_pos,
        "logical_vel": logical_vel,
        "desired_pos": desired_pos,
        "desired_vel": desired_vel,
        "feedforward": feedforward,
    }


def physical_from_logical(position: np.ndarray, velocity: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    physical_pos = position.copy()
    physical_vel = velocity.copy()
    for leg in range(4):
        pitch = 3 * leg + 1
        knee = 3 * leg + 2
        physical_pos[knee] = position[knee] - position[pitch]
        physical_vel[knee] = velocity[knee] - velocity[pitch]
    return physical_pos, physical_vel


def physical_map(logical_torque: np.ndarray) -> np.ndarray:
    physical = np.zeros_like(logical_torque)
    for leg in range(4):
        roll = 3 * leg
        pitch = 3 * leg + 1
        knee = 3 * leg + 2
        physical[roll] = logical_torque[roll]
        physical[pitch] = logical_torque[pitch] + logical_torque[knee]
        physical[knee] = logical_torque[knee]
    return physical




def table_columns(data: np.ndarray, prefix: str) -> np.ndarray:
    return np.column_stack([data[f"{prefix}_{index}"] for index in range(1, 13)])


def load_matlab_reference() -> tuple[dict[str, np.ndarray], dict[str, dict[str, np.ndarray]]]:
    validation_dir = REPO_ROOT / "rl_ws" / "assets" / "validation"
    input_table = np.genfromtxt(validation_dir / "qdd_actuator_reference_inputs.csv", delimiter=",", names=True)
    inputs = {
        "time": input_table["time"],
        "logical_pos": table_columns(input_table, "logical_pos"),
        "logical_vel": table_columns(input_table, "logical_vel"),
        "desired_pos": table_columns(input_table, "desired_pos"),
        "desired_vel": table_columns(input_table, "desired_vel"),
        "feedforward": table_columns(input_table, "feedforward"),
    }
    references = {}
    for name in ("baseline", "quantized", "delayed_friction_variation"):
        output_table = np.genfromtxt(
            validation_dir / f"qdd_actuator_reference_{name}.csv", delimiter=",", names=True
        )
        references[name] = {
            "command_raw": table_columns(output_table, "command_raw"),
            "command_applied": table_columns(output_table, "command_applied"),
            "output": table_columns(output_table, "output"),
        }
    return inputs, references


def run_case(
    name: str, inputs: dict[str, np.ndarray], matlab_reference: dict[str, np.ndarray], dt: float, **overrides
) -> dict[str, float | int | str]:
    cfg_values = {
        "joint_names_expr": [".*"],
        "stiffness": 8.0,
        "damping": 0.35,
        "effort_limit": 22.0,
        "velocity_limit": 34.0,
        "dt": dt,
        "update_dt": dt,
        "torque_quantum": None,
        "position_quantum": None,
        "velocity_quantum": None,
        "delay_steps": 0,
        "friction_scale": 1.0,
    }
    cfg_values.update(overrides)
    cfg = TachikomaLegQddActuatorCfg(**cfg_values)
    device = "cpu"
    actuator = cfg.class_type(
        cfg,
        joint_names=list(JOINT_NAMES),
        joint_ids=torch.arange(12, device=device),
        num_envs=1,
        device=device,
        stiffness=0.0,
        damping=0.0,
        armature=0.0,
        friction=0.0,
        dynamic_friction=0.0,
        viscous_friction=0.0,
        effort_limit=22.0,
        velocity_limit=34.0,
    )
    reference = QddActuatorModel(
        "GIM8108-8",
        12,
        dt,
        friction_scale=cfg_values["friction_scale"],
        torque_quantum=cfg_values["torque_quantum"],
        delay_steps=cfg_values["delay_steps"],
    )
    max_logical_error = 0.0
    max_physical_error = 0.0
    max_mapping_error = 0.0
    max_command_error = 0.0
    max_matlab_logical_error = 0.0
    max_matlab_reference_error = 0.0
    steps = len(inputs["time"])
    for step in range(steps):
        logical_q = inputs["logical_pos"][step]
        logical_qd = inputs["logical_vel"][step]
        measured_q = quantized(logical_q, cfg_values["position_quantum"])
        measured_qd = quantized(logical_qd, cfg_values["velocity_quantum"])
        torque_command = (
            8.0 * (inputs["desired_pos"][step] - measured_q)
            + 0.35 * (inputs["desired_vel"][step] - measured_qd)
            + inputs["feedforward"][step]
        )
        reference_output, _ = reference.step(torque_command, logical_qd)
        reference_physical = physical_map(reference_output)
        max_command_error = max(max_command_error, float(np.max(np.abs(torque_command - matlab_reference["command_raw"][step]))))
        max_matlab_reference_error = max(
            max_matlab_reference_error, float(np.max(np.abs(reference_output - matlab_reference["output"][step])))
        )

        physical_q, physical_qd = physical_from_logical(logical_q, logical_qd)
        action = ArticulationActions(
            joint_positions=torch.tensor(inputs["desired_pos"][step], dtype=torch.float32).reshape(1, 12),
            joint_velocities=torch.tensor(inputs["desired_vel"][step], dtype=torch.float32).reshape(1, 12),
            joint_efforts=torch.tensor(inputs["feedforward"][step], dtype=torch.float32).reshape(1, 12),
            joint_indices=torch.arange(12),
        )
        result = actuator.compute(
            action,
            torch.tensor(physical_q, dtype=torch.float32).reshape(1, 12),
            torch.tensor(physical_qd, dtype=torch.float32).reshape(1, 12),
        )
        logical_actual = actuator.logical_applied_effort.detach().cpu().numpy().reshape(-1)
        physical_actual = result.joint_efforts.detach().cpu().numpy().reshape(-1)
        max_logical_error = max(max_logical_error, float(np.max(np.abs(logical_actual - reference_output))))
        max_matlab_logical_error = max(
            max_matlab_logical_error, float(np.max(np.abs(logical_actual - matlab_reference["output"][step])))
        )
        max_physical_error = max(max_physical_error, float(np.max(np.abs(physical_actual - reference_physical))))
        max_mapping_error = max(
            max_mapping_error,
            float(np.max(np.abs(physical_actual - physical_map(logical_actual)))),
        )
    return {
        "name": name,
        "steps": steps,
        "max_logical_error_nm": max_logical_error,
        "max_physical_error_nm": max_physical_error,
        "max_mapping_error_nm": max_mapping_error,
        "max_command_error_nm": max_command_error,
        "max_matlab_logical_error_nm": max_matlab_logical_error,
        "max_python_matlab_reference_error_nm": max_matlab_reference_error,
    }


def run_microstep_case(inputs: dict[str, np.ndarray]) -> dict[str, float | int | str]:
    """Check one default-config compute() call against 0.5 ms scalar updates.

    The MATLAB reference cases use one microstep per call, so they cannot see
    a wrong call interval. This case uses the shipped default update_dt.
    """
    physics_dt = 0.005
    cfg = TachikomaLegQddActuatorCfg(
        joint_names_expr=[".*"], stiffness=8.0, damping=0.35, effort_limit=22.0, velocity_limit=34.0
    )
    actuator = cfg.class_type(
        cfg, joint_names=list(JOINT_NAMES), joint_ids=torch.arange(12), num_envs=1, device="cpu",
        effort_limit=22.0, velocity_limit=34.0,
    )
    reference = QddActuatorModel("GIM8108-8", 12, cfg.dt)
    max_error = 0.0
    steps = len(inputs["time"])
    for step in range(steps):
        logical_q, logical_qd = inputs["logical_pos"][step], inputs["logical_vel"][step]
        command = (
            8.0 * (inputs["desired_pos"][step] - logical_q)
            + 0.35 * (inputs["desired_vel"][step] - logical_qd)
            + inputs["feedforward"][step]
        )
        for _ in range(round(physics_dt / cfg.dt)):
            expected, _ = reference.step(command, logical_qd)
        physical_q, physical_qd = physical_from_logical(logical_q, logical_qd)

        def row(value: np.ndarray) -> torch.Tensor:
            return torch.tensor(value, dtype=torch.float32).reshape(1, 12)

        actuator.compute(
            ArticulationActions(
                joint_positions=row(inputs["desired_pos"][step]),
                joint_velocities=row(inputs["desired_vel"][step]),
                joint_efforts=row(inputs["feedforward"][step]),
                joint_indices=torch.arange(12),
            ),
            row(physical_q),
            row(physical_qd),
        )
        actual = actuator.logical_applied_effort.detach().cpu().numpy().reshape(-1)
        max_error = max(max_error, float(np.max(np.abs(actual - expected))))
    return {"name": "physics_step_microsteps", "steps": steps, "max_logical_error_nm": max_error}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--tolerance", type=float, default=3.0e-5)
    parser.add_argument("--output", type=Path, default=REPO_ROOT / "output" / "validation" / "stage1_isaac_actuator.json")
    args = parser.parse_args()

    dt = 0.005
    inputs, matlab_references = load_matlab_reference()
    cases = [
        run_case("baseline", inputs, matlab_references["baseline"], dt),
        run_case(
            "quantized",
            inputs,
            matlab_references["quantized"],
            dt,
            torque_quantum=0.005,
            position_quantum=0.001,
            velocity_quantum=0.01,
        ),
        run_case(
            "delayed_friction_variation",
            inputs,
            matlab_references["delayed_friction_variation"],
            dt,
            delay_steps=2,
            friction_scale=1.2,
        ),
    ]
    passed = True
    for case in cases:
        case["passed"] = (
            case["max_logical_error_nm"] <= args.tolerance
            and case["max_physical_error_nm"] <= args.tolerance
            and case["max_mapping_error_nm"] <= args.tolerance
            and case["max_command_error_nm"] <= args.tolerance
            and case["max_matlab_logical_error_nm"] <= args.tolerance
            and case["max_python_matlab_reference_error_nm"] <= args.tolerance
        )
        passed = passed and case["passed"]
    microstep_case = run_microstep_case(inputs)
    microstep_case["passed"] = microstep_case["max_logical_error_nm"] <= args.tolerance
    passed = passed and microstep_case["passed"]
    cases.append(microstep_case)
    report = {
        "tolerance_nm": args.tolerance,
        "cases": cases,
        "passed": passed,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"actuator validation report written: {args.output}")
    return 0 if passed else 2


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    finally:
        simulation_app.close()
