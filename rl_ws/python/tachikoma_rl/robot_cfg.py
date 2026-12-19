"""Isaac Lab articulation configuration generated from the authoritative URDF."""

from __future__ import annotations

import math
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg

from .isaac_actuator import TachikomaLegQddActuatorCfg, TachikomaWheelQddActuatorCfg

_REPO_ROOT = Path(__file__).resolve().parents[3]
URDF_PATH = _REPO_ROOT / "rl_ws" / "assets" / "urdf" / "tachikoma.urdf"
USD_DIR = _REPO_ROOT / "rl_ws" / "assets" / "usd"

_ALPHA_NOMINAL = math.acos(0.31 / (2.0 * 0.20))
_LEG_JOINT_EXPRS = [".*_hip_roll", ".*_hip_pitch", ".*_knee_relative"]
_WHEEL_JOINT_EXPRS = [".*_wheel_spin"]

TACHIKOMA_CFG = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=sim_utils.UrdfFileCfg(
        asset_path=str(URDF_PATH),
        usd_dir=str(USD_DIR),
        usd_file_name="tachikoma.usd",
        fix_base=False,
        root_link_name="base_link",
        merge_fixed_joints=False,
        self_collision=False,
        joint_drive=sim_utils.UrdfFileCfg.JointDriveCfg(
            target_type="none",
            gains=sim_utils.UrdfFileCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0),
        ),
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=100.0,
            max_angular_velocity=100.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=2,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.345),
        joint_pos={
            ".*_hip_roll": 0.0,
            "front_.*_hip_pitch": _ALPHA_NOMINAL,
            "rear_.*_hip_pitch": -_ALPHA_NOMINAL,
            "front_.*_knee_relative": -2.0 * _ALPHA_NOMINAL,
            "rear_.*_knee_relative": 2.0 * _ALPHA_NOMINAL,
            ".*_wheel_spin": 0.0,
        },
        joint_vel={".*": 0.0},
    ),
    actuators={
        "legs": TachikomaLegQddActuatorCfg(
            joint_names_expr=_LEG_JOINT_EXPRS,
            stiffness=8.0,
            damping=0.35,
            effort_limit=22.0,
            velocity_limit=33.5103,
            dt=0.0005,
        ),
        "wheels": TachikomaWheelQddActuatorCfg(
            joint_names_expr=_WHEEL_JOINT_EXPRS,
            stiffness=0.08,
            damping=0.015,
            effort_limit=1.5,
            velocity_limit=120.5326,
            dt=0.0005,
        ),
    },
    soft_joint_pos_limit_factor=0.95,
)
"""Tachikoma articulation with explicit QDD actuator dynamics."""
