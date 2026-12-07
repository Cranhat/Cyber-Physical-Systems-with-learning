# SPDX-License-Identifier: MIT
"""Benny A->B navigation task for Isaac Lab. ``benny_nav.deploy`` must import without gymnasium."""

TASK_ID = "Isaac-Benny-Nav-v1"


def register() -> None:
    import gymnasium as gym

    if TASK_ID in gym.registry:
        return
    gym.register(
        id=TASK_ID,
        entry_point=f"{__name__}.benny_nav_env:BennyNavEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{__name__}.benny_nav_env_cfg:BennyNavEnvCfg",
            "rsl_rl_cfg_entry_point": f"{__name__}.agents.rsl_rl_ppo_cfg:BennyNavPPORunnerCfg",
            "default_agent": "rsl_rl",
        },
    )


try:
    register()
except ImportError:
    pass
