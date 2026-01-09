#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import torch
import torch.nn as nn
from stable_baselines3 import PPO

from rl_env import RLenv
from bc_train import BCPolicy


# ============================================================
# BC → PPO への重みコピー
# ============================================================
def load_bc_into_ppo(model: PPO, bc_path: str):
    """
    BCPolicy の重みを Stable-Baselines3 PPO(MlpPolicy) の
    actor 部分（policy_net + action_net）にコピーする。
    """

    bc = BCPolicy()
    bc.load_state_dict(torch.load(bc_path, map_location="cpu"))
    bc.eval()

    with torch.no_grad():
        # BC の Linear 層を抽出
        bc_layers = list(bc.net)
        bc_linears = [l for l in bc_layers if isinstance(l, nn.Linear)]
        assert len(bc_linears) == 3, "BCPolicy の Linear 層数が想定と違います"

        # PPO の actor MLP（policy_net）
        ppo_policy_net = model.policy.mlp_extractor.policy_net
        ppo_policy_linears = [l for l in ppo_policy_net if isinstance(l, nn.Linear)]
        assert len(ppo_policy_linears) == 2, "PPO policy_net の Linear 層数が想定と違います"

        # --- 1,2層目をコピー（8→64, 64→64） ---
        for bc_layer, ppo_layer in zip(bc_linears[:-1], ppo_policy_linears):
            ppo_layer.weight.copy_(bc_layer.weight)
            ppo_layer.bias.copy_(bc_layer.bias)

        # --- 最終層（64→2）を action_net にコピー ---
        bc_last = bc_linears[-1]
        ppo_action = model.policy.action_net

        ppo_action.weight.copy_(bc_last.weight)
        ppo_action.bias.copy_(bc_last.bias)

    print("[INFO] BC weights successfully loaded into PPO policy.")


# ============================================================
# PPO 初期ポリシーの挙動テスト（学習前）
# ============================================================
def test_policy_before_training(model, env, steps=800):
    """
    PPO に BC の重みを読み込んだ直後、
    本当に BC と同じ挙動になっているか確認するためのテスト。
    """

    print("\n[TEST] PPO policy behavior test BEFORE training")
    print("------------------------------------------------------")

    obs, _ = env.reset()
    total_reward = 0.0

    for i in range(steps):
        action, _ = model.predict(obs, deterministic=True)

        obs, reward, done, truncated, info = env.step(action)
        total_reward += reward

        if done or truncated:
            print(f"[TEST] Episode ended early at step {i}")
            obs, _ = env.reset()
            break

        time.sleep(0.02)

    print(f"[TEST] Total reward before training: {total_reward:.3f}")
    print("[TEST] 周回できていれば BC → PPO の重みコピー成功\n")


# ============================================================
# main
# ============================================================
def main():

    # VecEnv は使わず、RLenv をそのまま使う（ROS2 環境ではこれが正解）
    env = RLenv()

    # PPO モデル作成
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
        device="cpu",   # Jetson では CPU の方が安定
    )

    # ① BC の重みを PPO に読み込む
    load_bc_into_ppo(model, "models/bc_policy.pth")

    # ② 学習前に PPO の挙動が BC と一致しているかテスト
    test_policy_before_training(model, env)

    # ③ PPO の学習開始
    model.learn(total_timesteps=5_000_000)

    # 保存
    model.save("models/ppo_from_bc.zip")
    env.close()


if __name__ == "__main__":
    main()
