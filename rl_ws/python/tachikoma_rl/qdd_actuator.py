"""QDD actuator model matching matlab_ws/plant/actuator/qddActuatorStep.m.

The scalar functions in this module are intentionally dependency-light so they
can be regression-tested against MATLAB without Isaac Lab. QddActuatorModel
adds the vector state, torque-command quantization, and pipeline delay needed
by the Isaac Lab actuator integration.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np


@dataclass(frozen=True)
class QddActuatorParams:
    id: str
    peak_torque: float
    continuous_torque: float
    no_load_speed_rpm: float
    mass: float
    gear_ratio: float
    voltage: float
    power_limit: float
    response_time: float
    rotor_inertia_output: float
    coulomb_friction: float
    viscous_friction: float

    @property
    def no_load_speed(self) -> float:
        return self.no_load_speed_rpm * 2.0 * math.pi / 60.0

    @property
    def corner_speed(self) -> float:
        return 0.45 * self.no_load_speed

    @property
    def voltage_derating(self) -> float:
        return 0.92

    @property
    def efficiency(self) -> float:
        return 0.80


def qdd_actuator_params(variant: str = "GIM8108-8") -> QddActuatorParams:
    key = variant.upper()
    if key == "GIM8108-8":
        return QddActuatorParams(
            id=key,
            peak_torque=22.0,
            continuous_torque=7.5,
            no_load_speed_rpm=320.0,
            mass=0.375,
            gear_ratio=8.0,
            voltage=48.0,
            power_limit=260.0,
            response_time=0.004,
            rotor_inertia_output=5.0e-3,
            coulomb_friction=0.05,
            viscous_friction=4.0e-3,
        )
    if key == "GIM6010-8":
        return QddActuatorParams(
            id=key,
            peak_torque=11.0,
            continuous_torque=5.0,
            no_load_speed_rpm=420.0,
            mass=0.388,
            gear_ratio=8.0,
            voltage=48.0,
            power_limit=200.0,
            response_time=0.004,
            rotor_inertia_output=5.0e-3,
            coulomb_friction=0.05,
            viscous_friction=4.0e-3,
        )
    if key in {"GM3506-2HUB", "TACHIKOMA-HUB", "TACHIKOMAHUB"}:
        return QddActuatorParams(
            id="GM3506-2Hub",
            peak_torque=0.40,
            continuous_torque=0.15,
            no_load_speed_rpm=1100.0,
            mass=0.085,
            gear_ratio=2.0,
            voltage=16.0,
            power_limit=25.0,
            response_time=0.003,
            rotor_inertia_output=2.0e-4,
            coulomb_friction=0.012,
            viscous_friction=4.0e-4,
        )
    if key in {"REPEATMAX24-27HUB", "REPEATMAX24HUB", "BLDC24-27HUB"}:
        return QddActuatorParams(
            id="RepeatMax24-27Hub",
            peak_torque=1.50,
            continuous_torque=0.60,
            no_load_speed_rpm=1151.0,
            mass=0.085,
            gear_ratio=27.0,
            voltage=14.8,
            power_limit=100.0,
            response_time=0.005,
            rotor_inertia_output=1.5e-2,
            coulomb_friction=0.095,
            viscous_friction=1.9e-3,
        )
    raise ValueError(f"unknown actuator variant: {variant}")


def torque_envelope(params: QddActuatorParams, omega: float) -> float:
    """Positive output-torque magnitude available at output speed omega."""
    speed = abs(omega)
    if speed <= params.corner_speed:
        tau_ideal = params.peak_torque
    elif speed >= params.no_load_speed:
        tau_ideal = 0.0
    else:
        tau_ideal = params.peak_torque * (params.no_load_speed - speed) / (
            params.no_load_speed - params.corner_speed
        )
    tau_power = params.power_limit / max(speed, 1e-9)
    return params.voltage_derating * min(tau_ideal, tau_power)


def qdd_actuator_step(
    tau_state: float,
    tau_cmd: float,
    omega: float,
    dt: float,
    params: QddActuatorParams,
    friction_scale: float = 1.0,
) -> tuple[float, dict[str, float | bool]]:
    """One fixed-step update, bit-for-bit aligned with qddActuatorStep.m."""
    tau_limit = torque_envelope(params, omega)
    tau_cmd_limited = min(max(tau_cmd, -tau_limit), tau_limit)
    tau_state_next = tau_state + (tau_cmd_limited - tau_state) * dt / (params.response_time + dt)
    loss = friction_scale * (
        params.coulomb_friction * math.tanh(omega / 0.02) + params.viscous_friction * omega
    )
    tau_output = tau_state_next - loss
    info = {
        "tau_cmd_limited": tau_cmd_limited,
        "tau_limit": tau_limit,
        "tau_output": tau_output,
        "power": tau_output * omega,
        "saturated": abs(tau_cmd) > tau_limit + 1e-12,
    }
    return tau_state_next, info


class QddActuatorModel:
    """Vector actuator model with optional torque quantization and command delay."""

    def __init__(
        self,
        variant: str,
        count: int,
        dt: float,
        *,
        friction_scale: float | Iterable[float] = 1.0,
        torque_quantum: float | None = None,
        delay_steps: int = 0,
    ) -> None:
        self.params = qdd_actuator_params(variant)
        self.count = int(count)
        self.dt = float(dt)
        self.torque_quantum = torque_quantum
        self.delay_steps = int(delay_steps)
        if np.isscalar(friction_scale):
            self.friction_scale = np.full(self.count, float(friction_scale))
        else:
            self.friction_scale = np.asarray(list(friction_scale), dtype=float)
            if self.friction_scale.shape != (self.count,):
                raise ValueError("friction_scale must be scalar or length count")
        self.tau_state = np.zeros(self.count)
        self._delay_lines = [deque(maxlen=self.delay_steps + 1) for _ in range(self.count)]
        for line in self._delay_lines:
            line.append(0.0)

    def reset(self, tau_state: Iterable[float] | None = None) -> None:
        if tau_state is None:
            self.tau_state[:] = 0.0
        else:
            values = np.asarray(list(tau_state), dtype=float)
            if values.shape != (self.count,):
                raise ValueError("tau_state must have length count")
            self.tau_state[:] = values
        for line in self._delay_lines:
            line.clear()
            line.append(0.0)

    def _quantize_and_delay(self, command: np.ndarray) -> np.ndarray:
        if self.torque_quantum is not None:
            command = np.round(command / self.torque_quantum) * self.torque_quantum
        if self.delay_steps == 0:
            return command.copy()
        delayed = np.zeros(self.count)
        for index, value in enumerate(command):
            line = self._delay_lines[index]
            line.appendleft(float(value))
            delayed[index] = line[-1]
        return delayed

    def step(self, torque_command: Iterable[float], omega: Iterable[float]) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        command = np.asarray(list(torque_command), dtype=float)
        speed = np.asarray(list(omega), dtype=float)
        if command.shape != (self.count,) or speed.shape != (self.count,):
            raise ValueError("torque_command and omega must have length count")
        command = self._quantize_and_delay(command)
        tau_limit = np.array([torque_envelope(self.params, float(w)) for w in speed])
        limited = np.clip(command, -tau_limit, tau_limit)
        self.tau_state = self.tau_state + (limited - self.tau_state) * self.dt / (
            self.params.response_time + self.dt
        )
        loss = self.friction_scale * (
            self.params.coulomb_friction * np.tanh(speed / 0.02)
            + self.params.viscous_friction * speed
        )
        output = self.tau_state - loss
        info = {
            "tau_cmd_limited": limited,
            "tau_limit": tau_limit,
            "power": output * speed,
            "saturated": np.abs(command) > tau_limit + 1e-12,
        }
        return output, info


def mit_torque_command(
    q_des: np.ndarray,
    qd_des: np.ndarray,
    kp: np.ndarray,
    kd: np.ndarray,
    tau_ff: np.ndarray,
    q: np.ndarray,
    qd: np.ndarray,
    *,
    position_quantum: float | None = None,
    velocity_quantum: float | None = None,
) -> np.ndarray:
    """MIT-mode torque command with optional encoder quantization."""
    if position_quantum is not None:
        q = np.round(q / position_quantum) * position_quantum
    if velocity_quantum is not None:
        qd = np.round(qd / velocity_quantum) * velocity_quantum
    return kp * (q_des - q) + kd * (qd_des - qd) + tau_ff
