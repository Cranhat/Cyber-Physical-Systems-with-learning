# SPDX-License-Identifier: MIT
"""rsl_rl PPO config. The actor is recurrent (GRU) so it sticks to the side of an obstacle it already chose."""

from __future__ import annotations

from isaaclab.utils import configclass

from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlRNNModelCfg


@configclass
class BennyNavPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 32  # also the truncated-BPTT length of the GRU
    max_iterations = 2500
    save_interval = 50
    experiment_name = "benny_nav"
    clip_actions = 1.0
    actor = RslRlRNNModelCfg(
        hidden_dims=[256, 128],
        activation="elu",
        obs_normalization=False,
        rnn_type="gru",
        rnn_hidden_dim=256,
        rnn_num_layers=1,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.6, std_type="log", std_range=(0.02, 1.5)),
    )
    critic = RslRlMLPModelCfg(
        hidden_dims=[512, 256, 128],
        activation="elu",
        obs_normalization=False,
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.005,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=3.0e-4,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )
