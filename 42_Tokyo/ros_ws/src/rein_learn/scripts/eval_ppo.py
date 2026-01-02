#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import time
from datetime import datetime
from stable_baselines3 import PPO
from rl_env.rl_env import RLenv

def main():
    # ------------------------------------------------------------
    # モデルのパス
    # ------------------------------------------------------------
    # 現在の日時を "YYYYMMDD_HHMMSS" 形式で取得
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    # ログディレクトリ
    log_dir = os.path.join("logs_minicar", timestamp)
    # モデルパス
    model_path = os.path.join(log_dir, "_ppo.zip")

    if not os.path.exists(model_path):
        raise FileNotFoundError(f"Model not found: {model_path}")

    print(f"Loading model from: {model_path}")
    model = PPO.load(model_path)

    # ------------------------------------------------------------
    # 環境の作成
    # ------------------------------------------------------------
    env = RLenv()

    # ------------------------------------------------------------
    # 評価ループ
    # ------------------------------------------------------------
    obs, _ = env.reset()
    print("Evaluation started. Press Ctrl+C to stop.")

    try:
        while True:
            # PPO で行動を決定
            action, _ = model.predict(obs, deterministic=True)

            # 環境に行動を送る
            obs, reward, done, truncated, info = env.step(action)

            # 必要ならログ出力
            # print(f"reward={reward:.3f}, action={action}")

            if done or truncated:
                print("Episode ended. Resetting...")
                obs, _ = env.reset()

            # 実機やシミュレーションの安定のため少し待つ
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("Evaluation stopped by user.")

    finally:
        env.close()

if __name__ == "__main__":
    main()
