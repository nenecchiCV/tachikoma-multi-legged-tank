"""Isaac Lab actuator classes for the Tachikoma QDD drives.

The leg actuator group implements the same ideal parallel-knee drive as the
Simscape model. Commands and feedback use logical joint coordinates
[hip_roll, hip_pitch, knee_absolute]. The URDF stores the knee as a relative
joint, so this class forms knee_absolute = hip_pitch + knee_relative before
the MIT-mode PD evaluation and maps the resulting knee torque back onto both
hip-pitch and knee-relative physical joints.
"""

from __future__ import annotations

from collections.abc import Sequence
import math

import torch

from isaaclab.actuators import ActuatorBase
from isaaclab.actuators.actuator_base_cfg import ActuatorBaseCfg
from isaaclab.utils import configclass
from isaaclab.utils.types import ArticulationActions

from .qdd_actuator import qdd_actuator_params


def _torch_envelope(speed: torch.Tensor, variant: str) -> torch.Tensor:
    p = qdd_actuator_params(variant)
    abs_speed = torch.abs(speed)
    corner = p.corner_speed
    no_load = p.no_load_speed
    tau_ideal = torch.where(
        abs_speed <= corner,
        torch.full_like(abs_speed, p.peak_torque),
        torch.where(
            abs_speed >= no_load,
            torch.zeros_like(abs_speed),
            p.peak_torque * (no_load - abs_speed) / (no_load - corner),
        ),
    )
    tau_power = p.power_limit / torch.clamp(abs_speed, min=1e-9)
    return p.voltage_derating * torch.minimum(tau_ideal, tau_power)


class _QddTorchCore:
    def _init_qdd(self, num_envs: int, num_joints: int, device: str, variant: str, cfg) -> None:
        self._qdd_params = qdd_actuator_params(variant)
        self._tau_state = torch.zeros(num_envs, num_joints, device=device)
        self._command_history = torch.zeros(cfg.delay_steps + 1, num_envs, num_joints, device=device)
        self._friction_scale = torch.full((num_envs, num_joints), float(cfg.friction_scale), device=device)

    def _reset_qdd(self, env_ids) -> None:
        self._tau_state[env_ids] = 0.0
        self._command_history[:, env_ids, :] = 0.0

    def _qdd_step(self, torque_command: torch.Tensor, speed: torch.Tensor) -> torch.Tensor:
        cfg = self.cfg
        if cfg.torque_quantum is not None:
            torque_command = torch.round(torque_command / cfg.torque_quantum) * cfg.torque_quantum
        if cfg.delay_steps > 0:
            self._command_history = torch.cat((torque_command.unsqueeze(0), self._command_history[:-1]), dim=0)
            torque_command = self._command_history[cfg.delay_steps]
        torque_limit = _torch_envelope(speed, self._qdd_params.id)
        limited = torch.clamp(torque_command, min=-torque_limit, max=torque_limit)
        # Isaac Lab calls explicit actuators on every physics step (decimation
        # times per control step). Advance the same fixed-step first-order
        # recurrence over the actuator microsteps inside that physics step. For
        # the 5 ms physics step and 0.5 ms actuator step this exactly represents
        # 10 scalar Euler updates.
        microsteps = cfg.update_dt / cfg.dt
        if microsteps <= 0.0:
            raise ValueError("update_dt and dt must be positive")
        alpha = cfg.dt / (self._qdd_params.response_time + cfg.dt)
        self._tau_state = limited + (self._tau_state - limited) * (1.0 - alpha) ** microsteps
        loss = self._friction_scale * (
            self._qdd_params.coulomb_friction * torch.tanh(speed / 0.02)
            + self._qdd_params.viscous_friction * speed
        )
        return self._tau_state - loss


class TachikomaWheelQddActuator(ActuatorBase, _QddTorchCore):
    """Independent Repeat Max wheel actuator with MIT-style command input."""

    cfg: "TachikomaWheelQddActuatorCfg"

    def __init__(self, cfg: "TachikomaWheelQddActuatorCfg", *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        self._init_qdd(self._num_envs, self.num_joints, self._device, cfg.variant, cfg)

    def reset(self, env_ids: Sequence[int]):
        self._reset_qdd(env_ids)

    def compute(
        self, control_action: ArticulationActions, joint_pos: torch.Tensor, joint_vel: torch.Tensor
    ) -> ArticulationActions:
        measured_pos = joint_pos
        measured_vel = joint_vel
        if self.cfg.position_quantum is not None:
            measured_pos = torch.round(measured_pos / self.cfg.position_quantum) * self.cfg.position_quantum
        if self.cfg.velocity_quantum is not None:
            measured_vel = torch.round(measured_vel / self.cfg.velocity_quantum) * self.cfg.velocity_quantum
        error_pos = control_action.joint_positions - measured_pos
        error_vel = control_action.joint_velocities - measured_vel
        torque_command = self.stiffness * error_pos + self.damping * error_vel + control_action.joint_efforts
        self.computed_effort = torque_command
        self.applied_effort = self._qdd_step(torque_command, joint_vel)
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


class TachikomaLegQddActuator(ActuatorBase, _QddTorchCore):
    """GIM8108-8 leg actuator group with ideal parallel knee-drive torque mapping."""

    cfg: "TachikomaLegQddActuatorCfg"

    def __init__(self, cfg: "TachikomaLegQddActuatorCfg", *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        self._init_qdd(self._num_envs, self.num_joints, self._device, cfg.variant, cfg)
        self._leg_maps: list[dict[str, int]] = []
        for leg in ("front_left", "front_right", "rear_left", "rear_right"):
            indices = {}
            for logical, suffix in (
                ("roll", "hip_roll"),
                ("pitch", "hip_pitch"),
                ("knee", "knee_relative"),
            ):
                name = f"{leg}_{suffix}"
                if name not in self.joint_names:
                    raise ValueError(f"required leg actuator joint is missing from group: {name}")
                indices[logical] = self.joint_names.index(name)
            self._leg_maps.append(indices)
        if len(self._leg_maps) * 3 != self.num_joints:
            raise ValueError("TachikomaLegQddActuator must contain exactly the 12 leg joints")

    def reset(self, env_ids: Sequence[int]):
        self._reset_qdd(env_ids)

    def _logical_measurements(self, joint_pos: torch.Tensor, joint_vel: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        logical_pos = joint_pos.clone()
        logical_vel = joint_vel.clone()
        for indices in self._leg_maps:
            pitch = indices["pitch"]
            knee = indices["knee"]
            logical_pos[:, knee] = joint_pos[:, pitch] + joint_pos[:, knee]
            logical_vel[:, knee] = joint_vel[:, pitch] + joint_vel[:, knee]
        return logical_pos, logical_vel

    def _map_parallel_knee_torque(self, logical_torque: torch.Tensor) -> torch.Tensor:
        physical = torch.zeros_like(logical_torque)
        for indices in self._leg_maps:
            roll = indices["roll"]
            pitch = indices["pitch"]
            knee = indices["knee"]
            physical[:, roll] = logical_torque[:, roll]
            physical[:, pitch] = logical_torque[:, pitch] + logical_torque[:, knee]
            physical[:, knee] = logical_torque[:, knee]
        return physical

    def compute(
        self, control_action: ArticulationActions, joint_pos: torch.Tensor, joint_vel: torch.Tensor
    ) -> ArticulationActions:
        logical_pos, logical_vel = self._logical_measurements(joint_pos, joint_vel)
        measured_pos = logical_pos
        measured_vel = logical_vel
        if self.cfg.position_quantum is not None:
            measured_pos = torch.round(measured_pos / self.cfg.position_quantum) * self.cfg.position_quantum
        if self.cfg.velocity_quantum is not None:
            measured_vel = torch.round(measured_vel / self.cfg.velocity_quantum) * self.cfg.velocity_quantum
        error_pos = control_action.joint_positions - measured_pos
        error_vel = control_action.joint_velocities - measured_vel
        torque_command = self.stiffness * error_pos + self.damping * error_vel + control_action.joint_efforts
        logical_output = self._qdd_step(torque_command, logical_vel)
        self.computed_effort = torque_command
        self.logical_applied_effort = logical_output
        self.applied_effort = self._map_parallel_knee_torque(logical_output)
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


@configclass
class TachikomaLegQddActuatorCfg(ActuatorBaseCfg):
    """Configuration for the parallel-knee leg QDD actuator group."""

    class_type: type = TachikomaLegQddActuator
    variant: str = "GIM8108-8"
    dt: float = 0.0005
    # Interval between compute() calls: the physics step, not the control step.
    update_dt: float = 0.005
    torque_quantum: float | None = None
    position_quantum: float | None = None
    velocity_quantum: float | None = None
    delay_steps: int = 0
    friction_scale: float = 1.0


@configclass
class TachikomaWheelQddActuatorCfg(ActuatorBaseCfg):
    """Configuration for the Repeat Max wheel QDD actuator group."""

    class_type: type = TachikomaWheelQddActuator
    variant: str = "RepeatMax24-27Hub"
    dt: float = 0.0005
    # Interval between compute() calls: the physics step, not the control step.
    update_dt: float = 0.005
    torque_quantum: float | None = None
    position_quantum: float | None = None
    velocity_quantum: float | None = None
    delay_steps: int = 0
    friction_scale: float = 1.0
