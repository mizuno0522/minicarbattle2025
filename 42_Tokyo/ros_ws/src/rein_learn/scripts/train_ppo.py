#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
from datetime import datetime

import gymnasium as gym
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecMonitor
from stable_baselines3.common.callbacks import CheckpointCallback

from minicar_rl.minicar_env import MiniCarEnv


def make_env():
    """
    MiniCarEnv を生成するためのラッパ関数。
    SB3 の DummyVecEnv は call 可能な関数を受け取るのでこれが必要。
    """
    def _init():
        env = MiniCarEnv()
        return env
    return _init


def main():
    # ------------------------------------------------------------
    # ログ / モデル保存ディレクトリ
    # ------------------------------------------------------------
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir = os.path.join("logs_minicar", timestamp)
    os.makedirs(log_dir, exist_ok=True)

    # ------------------------------------------------------------
    # 環境の作成（単一環境をベクトル化）
    # ------------------------------------------------------------
    # 物理ロボット or 単一シミュレーションなので並列環境は 1 で十分
    vec_env = DummyVecEnv([make_env()])
    vec_env = VecMonitor(vec_env, filename=os.path.join(log_dir, "monitor.csv"))

    # ------------------------------------------------------------
    # PPO モデル定義
    # ------------------------------------------------------------
    model = PPO(
        policy="MlpPolicy",
        env=vec_env,
        verbose=1,
        tensorboard_log=os.path.join(log_dir, "tb"),
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.0,
    )

    # ------------------------------------------------------------
    # チェックポイント保存コールバック
    # ------------------------------------------------------------
    checkpoint_callback = CheckpointCallback(
        save_freq=50_000,  # 50k ステップごとに保存
        save_path=os.path.join(log_dir, "checkpoints"),
        name_prefix="ppo_minicar",
        save_replay_buffer=False,
        save_vecnormalize=False,
    )

    # ------------------------------------------------------------
    # 学習
    # ------------------------------------------------------------
    total_timesteps = 500_000  # とりあえず 50 万ステップ
    model.learn(
        total_timesteps=total_timesteps,
        callback=checkpoint_callback,
        progress_bar=True,
    )

    # ------------------------------------------------------------
    # 最終モデル保存
    # ------------------------------------------------------------
    final_model_path = os.path.join(log_dir, "ppo_minicar_final")
    model.save(final_model_path)
    print(f"Saved final model to: {final_model_path}")

    # 後片付け
    vec_env.close()


if __name__ == "__main__":
    main()
