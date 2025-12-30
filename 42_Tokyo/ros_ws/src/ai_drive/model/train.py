#######################
####モデル学習###########
#######################

import pandas as pd
import numpy as np
import pickle
from pathlib import Path
from sklearn.neural_network import MLPRegressor
from sklearn.preprocessing import StandardScaler
from sklearn.metrics import r2_score

# ================= 設定 =================
TRAIN_CSV = Path("teacher_data.csv") 
MODEL_OUT  = Path("mlp_steer_expert.pkl")
SCALER_OUT = Path("scaler_steer.pkl")

# 入力は5センサー
FEATURES = ["s_L90", "s_L45", "s_0", "s_R45", "s_R90"]
# 出力は舵角のみ
TARGET = "label_steer"

MAX_STEER = np.deg2rad(25) 
RANDOM_STATE = 42
# =======================================

def main():
    MODEL_OUT.parent.mkdir(parents=True, exist_ok=True)

    if not TRAIN_CSV.exists():
        print(f"Error: {TRAIN_CSV} が見つかりません。")
        return
    
    df = pd.read_csv(TRAIN_CSV)
    df = df.dropna(subset=FEATURES + [TARGET])
    df[TARGET] = df[TARGET].clip(-MAX_STEER, MAX_STEER)
    
    X = df[FEATURES]
    y = df[TARGET].values

    scaler = StandardScaler()
    X_norm = scaler.fit_transform(X)

    # 舵角予測に特化したネットワーク構成
    model = MLPRegressor(
        hidden_layer_sizes=(100, 100), 
        activation="tanh",
        solver="adam",
        alpha=0.0001,
        max_iter=3000,
        early_stopping=True,
        validation_fraction=0.1,
        random_state=RANDOM_STATE,
        verbose=True
    )

    print(f"学習開始... (Samples: {len(df)})")
    model.fit(X_norm, y)

    # 評価
    y_pred = model.predict(X_norm)
    r2 = r2_score(y, y_pred)
    print(f"\nSteer Prediction R2 Score: {r2:.4f}")

    # 保存
    with open(MODEL_OUT, "wb") as f:
        pickle.dump(model, f)
    with open(SCALER_OUT, "wb") as f:
        pickle.dump(scaler, f)

    print(f"\nSaved model  : {MODEL_OUT}")
    print(f"Saved scaler : {SCALER_OUT}")

if __name__ == "__main__":
    main()
