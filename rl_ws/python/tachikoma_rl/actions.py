"""Action terms exposing Tachikoma's logical MIT-mode joint coordinates."""

from __future__ import annotations

import torch

from isaaclab.envs import ManagerBasedEnv
from isaaclab.envs.mdp.actions.actions_cfg import JointPositionActionCfg
from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction
from isaaclab.utils import configclass


class TachikomaLogicalJointPositionAction(JointPositionAction):
    """Position action whose knee dimensions use absolute-angle commands.

    Isaac/URDF stores the knee as ``q_rel``. The Simscape MIT-mode interface
    uses ``q_abs``. The policy action dimensions are therefore interpreted as
    logical offsets around [hip_roll, hip_pitch, knee_absolute]. Only the
    default offset has to be converted here; the actuator class performs the
    feedback-side conversion and parallel-drive torque mapping.
    """

    def __init__(self, cfg: "TachikomaLogicalJointPositionActionCfg", env: ManagerBasedEnv):
        super().__init__(cfg, env)
        if not isinstance(self._offset, torch.Tensor):
            raise ValueError("Tachikoma logical position actions require per-joint tensor offsets")
        for leg in ("front_left", "front_right", "rear_left", "rear_right"):
            pitch_name = f"{leg}_hip_pitch"
            knee_name = f"{leg}_knee_relative"
            if pitch_name not in self._joint_names or knee_name not in self._joint_names:
                continue
            pitch_index = self._joint_names.index(pitch_name)
            knee_index = self._joint_names.index(knee_name)
            self._offset[:, knee_index] = self._offset[:, pitch_index] + self._offset[:, knee_index]


@configclass
class TachikomaLogicalJointPositionActionCfg(JointPositionActionCfg):
    """Configuration for logical absolute-knee position actions."""

    class_type: type = TachikomaLogicalJointPositionAction
