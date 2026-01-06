#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
import yaml
import sys

def fit_ellipsoid(data):
    """
    data: N x 3 (mx, my, mz)
    楕円体 A x^2 + B y^2 + C z^2 + 2D yz + 2E zx + 2F xy + 2G x + 2H y + 2I z + J = 0
    を最小二乗でフィットする。
    """

    x = data[:, 0]
    y = data[:, 1]
    z = data[:, 2]

    D = np.column_stack([
        x * x,
        y * y,
        z * z,
        2 * y * z,
        2 * z * x,
        2 * x * y,
        2 * x,
        2 * y,
        2 * z,
        np.ones_like(x)
    ])

    # 最小二乗解
    _, _, V = np.linalg.svd(D, full_matrices=False)
    v = V[-1, :]  # 最小固有値に対応するベクトル

    A, B, C, Dyz, Dzx, Dxy, G, H, I, J = v

    # 対称行列 Q (4x4) を構成
    Q = np.array([
        [A,   Dxy, Dzx, G],
        [Dxy, B,   Dyz, H],
        [Dzx, Dyz, C,   I],
        [G,   H,   I,   J]
    ])

    # 中心を求める（偏微分 = 0）
    Q3 = Q[0:3, 0:3]
    b = -np.linalg.inv(Q3).dot(v[6:9])  # G, H, I

    # 平行移動して中心原点に合わせた Q
    T = np.eye(4)
    T[3, 0:3] = b
    Qc = T.T.dot(Q).dot(T)

    # 上左 3x3 の行列とスカラー
    Q3c = Qc[0:3, 0:3]
    k = -Qc[3, 3]

    # 球への線形変換行列を求める
    # Q3c は 3x3 対称正定値行列 → 固有分解
    eigvals, eigvecs = np.linalg.eigh(Q3c / k)

    # スケーリング行列
    D_sqrt = np.diag(1.0 / np.sqrt(eigvals))

    # 補正行列
    # X_corrected = A_corr * (X_raw - b)
    A_corr = D_sqrt.dot(eigvecs.T)

    return b, A_corr

def main():
    if len(sys.argv) < 3:
        print("Usage: python mag_ellipsoid_calib.py mag_raw.csv output.yaml")
        sys.exit(1)

    csv_path = sys.argv[1]
    out_path = sys.argv[2]

    data = np.loadtxt(csv_path, delimiter=',', skiprows=1)  # mx,my,mz
    print("Loaded", data.shape[0], "samples")

    offset, A_corr = fit_ellipsoid(data)

    print("Offset (hard iron):", offset)
    print("Correction matrix (soft iron):")
    print(A_corr)

    calib = {
        'magnetometer': {
            'offset': offset.tolist(),
            'softiron_matrix': A_corr.tolist()
        }
    }

    with open(out_path, 'w') as f:
        yaml.dump(calib, f)

    print("Saved calibration to", out_path)

if __name__ == '__main__':
    main()