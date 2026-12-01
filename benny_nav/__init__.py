# SPDX-License-Identifier: MIT
"""Benny differential-drive robot: map-based A->B navigation with macro actions in Isaac Lab 3.0.

``benny_nav.deploy`` is ROS/Isaac independent (numpy + onnxruntime only); importing it must not require gymnasium,
so the Gym registration below is skipped when gymnasium is not installed.
"""

TASK_ID = "Isaac-Benny-Nav-v1"


def register() -> None:
    """Register the Gym task. Safe to call more than once."""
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
except ImportError:  # deployment without gymnasium
    pass
