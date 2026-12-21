"""Flat-standing reinforcement-learning environment for Tachikoma."""

from __future__ import annotations

import math

import torch

import isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.envs import mdp
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise

from ...actions import TachikomaLogicalJointPositionActionCfg
from ...robot_cfg import TACHIKOMA_CFG

_LEG_JOINT_NAMES = [".*_hip_roll", ".*_hip_pitch", ".*_knee_relative"]
_LEG_ASSET_CFG = SceneEntityCfg("robot", joint_names=_LEG_JOINT_NAMES)


def base_lin_vel_xy_l2(env, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")):
    """Penalize horizontal base velocity in the body frame."""
    asset = env.scene[asset_cfg.name]
    return (asset.data.root_lin_vel_b[:, :2] ** 2).sum(dim=1)


def scale_total_mass(env, env_ids, scale_range: tuple[float, float], asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")):
    """Scale every link mass and inertia by one common factor per environment.

    ``mdp.randomize_rigid_body_mass`` samples each body independently, so its
    per-body range does not translate into the same total-mass range.
    """
    asset = env.scene[asset_cfg.name]
    if env_ids is None:
        env_ids = torch.arange(env.scene.num_envs, device="cpu")
    else:
        env_ids = env_ids.cpu()
    scale = torch.empty(len(env_ids), 1).uniform_(*scale_range)
    masses = asset.root_physx_view.get_masses()
    masses[env_ids] = asset.data.default_mass[env_ids].cpu() * scale
    asset.root_physx_view.set_masses(masses, env_ids)
    inertias = asset.root_physx_view.get_inertias()
    inertias[env_ids] = asset.data.default_inertia[env_ids].cpu() * scale.unsqueeze(-1)
    asset.root_physx_view.set_inertias(inertias, env_ids)


@configclass
class TachikomaStandingSceneCfg(InteractiveSceneCfg):
    """Flat terrain scene with the Tachikoma articulation."""

    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        collision_group=-1,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.2,
            dynamic_friction=1.0,
        ),
        debug_vis=False,
    )
    robot = TACHIKOMA_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
    contact_forces = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/.*",
        history_length=3,
        track_air_time=True,
    )


@configclass
class ActionsCfg:
    """Logical MIT-coordinate position-offset actions for the 12 leg joints."""

    joint_pos = TachikomaLogicalJointPositionActionCfg(
        asset_name="robot",
        joint_names=_LEG_JOINT_NAMES,
        scale=0.15,
        use_default_offset=True,
    )


@configclass
class ObservationsCfg:
    """Observation terms for the standing policy."""

    @configclass
    class PolicyCfg(ObsGroup):
        base_lin_vel = ObsTerm(func=mdp.base_lin_vel, noise=Unoise(n_min=-0.05, n_max=0.05))
        base_ang_vel = ObsTerm(func=mdp.base_ang_vel, noise=Unoise(n_min=-0.1, n_max=0.1))
        projected_gravity = ObsTerm(func=mdp.projected_gravity, noise=Unoise(n_min=-0.02, n_max=0.02))
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel,
            params={"asset_cfg": _LEG_ASSET_CFG},
            noise=Unoise(n_min=-0.005, n_max=0.005),
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel,
            params={"asset_cfg": _LEG_ASSET_CFG},
            noise=Unoise(n_min=-0.5, n_max=0.5),
        )
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class CommandsCfg:
    """The standing smoke task has no exogenous command."""


@configclass
class EventCfg:
    """Reset and modest domain-randomization events."""

    reset_base = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {"x": (-0.05, 0.05), "y": (-0.05, 0.05), "yaw": (-math.pi, math.pi)},
            "velocity_range": {"x": (-0.05, 0.05), "y": (-0.05, 0.05), "z": (0.0, 0.0)},
        },
    )
    reset_robot_joints = EventTerm(
        func=mdp.reset_joints_by_scale,
        mode="reset",
        params={"position_range": (0.9, 1.1), "velocity_range": (0.0, 0.0)},
    )
    # W4 sweep range: total mass +/-10 %. The base link is only 1.5 kg of
    # 7.14 kg, so all links are scaled together.
    scale_total_mass = EventTerm(
        func=scale_total_mass,
        mode="startup",
        params={"scale_range": (0.9, 1.1)},
    )
    randomize_wheel_friction = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*_wheel"),
            # W4 sweep range: contact friction dispersion. Ranges are centered
            # on the nominal wheel material so the multiplied ground contact
            # spans the MIL friction uncertainty.
            "static_friction_range": (0.7, 1.3),
            "dynamic_friction_range": (0.6, 1.1),
            "restitution_range": (0.0, 0.0),
            "num_buckets": 64,
            "make_consistent": True,
        },
    )
    randomize_leg_actuator_gains = EventTerm(
        func=mdp.randomize_actuator_gains,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=_LEG_JOINT_NAMES),
            # Actuator-model dispersion covering gain and delay-class
            # uncertainty of the QDD drives.
            "stiffness_distribution_params": (0.85, 1.15),
            "damping_distribution_params": (0.85, 1.15),
            "operation": "scale",
        },
    )


@configclass
class RewardsCfg:
    """Standing rewards and regularization penalties."""

    alive = RewTerm(func=mdp.is_alive, weight=1.0)
    flat_orientation = RewTerm(func=mdp.flat_orientation_l2, weight=-4.0)
    base_height = RewTerm(func=mdp.base_height_l2, weight=-8.0, params={"target_height": 0.34})
    joint_deviation = RewTerm(func=mdp.joint_deviation_l1, weight=-0.04, params={"asset_cfg": _LEG_ASSET_CFG})
    dof_torques = RewTerm(func=mdp.joint_torques_l2, weight=-1.0e-5, params={"asset_cfg": _LEG_ASSET_CFG})
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-0.01)
    lin_vel_xy = RewTerm(func=base_lin_vel_xy_l2, weight=-0.2)
    ang_vel_xy = RewTerm(func=mdp.ang_vel_xy_l2, weight=-0.05)


@configclass
class TerminationsCfg:
    """Episode termination terms."""

    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    bad_orientation = DoneTerm(func=mdp.bad_orientation, params={"limit_angle": 0.9})
    base_contact = DoneTerm(
        func=mdp.illegal_contact,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names="base_link"), "threshold": 1.0},
    )


@configclass
class CurriculumCfg:
    """No curriculum is needed for the flat standing smoke task."""


@configclass
class TachikomaStandingEnvCfg(ManagerBasedRLEnvCfg):
    """Environment configuration for flat standing."""

    scene: TachikomaStandingSceneCfg = TachikomaStandingSceneCfg(num_envs=512, env_spacing=1.2)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):
        self.decimation = 4
        self.episode_length_s = 10.0
        self.sim.dt = 0.005
        self.sim.render_interval = self.decimation
        # Isaac Lab evaluates the actuator models once per physics step.
        for actuator in self.scene.robot.actuators.values():
            actuator.update_dt = self.sim.dt
        self.sim.physics_material = self.scene.terrain.physics_material
        self.sim.physx.gpu_max_rigid_patch_count = 10 * 2**15
        if self.scene.contact_forces is not None:
            self.scene.contact_forces.update_period = self.sim.dt


@configclass
class TachikomaStandingEnvCfgPlay(TachikomaStandingEnvCfg):
    """Small visualization/evaluation variant."""

    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 16
        self.scene.env_spacing = 1.5
        self.observations.policy.enable_corruption = False
