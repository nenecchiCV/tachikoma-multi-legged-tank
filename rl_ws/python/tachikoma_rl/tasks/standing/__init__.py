"""Gym registration for the Tachikoma standing task."""

import gymnasium as gym

gym.register(
    id="Tachikoma-Standing-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.standing_env_cfg:TachikomaStandingEnvCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.ppo_cfg:TachikomaStandingPPORunnerCfg",
    },
)

gym.register(
    id="Tachikoma-Standing-Play-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.standing_env_cfg:TachikomaStandingEnvCfgPlay",
        "rsl_rl_cfg_entry_point": f"{__name__}.ppo_cfg:TachikomaStandingPPORunnerCfg",
    },
)
