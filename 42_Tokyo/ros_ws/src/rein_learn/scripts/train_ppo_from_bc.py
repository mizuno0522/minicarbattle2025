#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import torch
import torch.nn as nn
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from rl_env import RLenv  # パスはあなたの環境に合わせて
from bc_train import BCPolicy


def load_bc_into_ppo(model: PPO, bc_path: str):
    """
    BC で学習したポリシー（BCPolicy）の重みを、
    Stable-Baselines3 の PPO(MlpPolicy) の actor 部分に流し込む。
    - BCPolicy: Linear(8→64) → Tanh → Linear(64→64) → Tanh → Linear(64→2)
    - PPO:     mlp_extractor.policy_net: 2層の Linear(8→64, 64→64)
               action_net: Linear(64→2)
    """
    # BC のポリシーネットを復元
    bc = BCPolicy()
    bc.load_state_dict(torch.load(bc_path, map_location="cpu"))
    bc.eval()

    with torch.no_grad():
        # --- BC 側の Linear 層を取り出し ---
        bc_layers = list(bc.net)
        bc_linears = [layer for layer in bc_layers if isinstance(layer, nn.Linear)]
        assert len(bc_linears) == 3, f"Unexpected BC linear layer count: {len(bc_linears)}"

        # --- PPO 側の actor MLP（policy_net）の Linear 層を取り出し ---
        ppo_policy_net = model.policy.mlp_extractor.policy_net
        ppo_policy_linears = [layer for layer in ppo_policy_net if isinstance(layer, nn.Linear)]
        assert len(ppo_policy_linears) == 2, f"Unexpected PPO policy_net linear layer count: {len(ppo_policy_linears)}"

        # --- 1,2層目: BC の 8→64, 64→64 を PPO の policy_net にコピー ---
        for bc_layer, ppo_layer in zip(bc_linears[:-1], ppo_policy_linears):
            if ppo_layer.weight.shape != bc_layer.weight.shape:
                raise RuntimeError(
                    f"Shape mismatch (policy_net): PPO {ppo_layer.weight.shape} vs BC {bc_layer.weight.shape}"
                )
            ppo_layer.weight.copy_(bc_layer.weight)
            ppo_layer.bias.copy_(bc_layer.bias)

        # --- 3層目: BC の 64→2 を PPO の action_net にコピー ---
        bc_last = bc_linears[-1]
        ppo_action = model.policy.action_net

        if ppo_action.weight.shape != bc_last.weight.shape:
            raise RuntimeError(
                f"Shape mismatch (action_net weight): PPO {ppo_action.weight.shape} vs BC {bc_last.weight.shape}"
            )
        if ppo_action.bias.shape != bc_last.bias.shape:
            raise RuntimeError(
                f"Shape mismatch (action_net bias): PPO {ppo_action.bias.shape} vs BC {bc_last.bias.shape}"
            )

        ppo_action.weight.copy_(bc_last.weight)
        ppo_action.bias.copy_(bc_last.bias)

    print("[INFO] BC weights successfully loaded into PPO policy.")


def main():
    # RLenv をラップして VecEnv 化
    def make_env():
        return RLenv()

    env = make_vec_env(make_env, n_envs=1)

    model = PPO(
        "MlpPolicy",
        env,
        verbose=1,
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.0,
    )

    # BC で学習した重みを PPO の初期ポリシーとして読み込む
    load_bc_into_ppo(model, "models/bc_policy.pth")

    # PPO の学習
    model.learn(total_timesteps=5_000_000)
    model.save("models/ppo_from_bc.zip")
    env.close()


if __name__ == "__main__":
    main()
