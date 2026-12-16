#!/usr/bin/env python3
"""
合成 bag の結果評価スクリプト
PIN-SLAM の推定軌跡を真の円軌道と比べ、出力メッシュの正解メッシュからの距離を測る。

使い方: python eval_synth.py <結果フォルダ> <正解メッシュ.ply> [メッシュ名 ...]
SLAM モードの結果（slam_poses_tum.txt あり）は最初のフレーム基準なので世界座標へ戻して比べる。
地図化モードの結果（slam_poses_tum.txt なし）は位置姿勢が map 座標なのでそのまま比べる。
"""
import os
import sys

import numpy as np
import open3d as o3d

# ===================== パラメータ（make_synth_bag.py と揃える） =====================
SCAN_HZ = 10.0           # 回転周波数 [Hz]
PATH_RADIUS_M = 12.0     # 走行円の半径 [m]
SPEED_MPS = 3.0          # 走行速度 [m/s]
SENSOR_HEIGHT_M = 1.8    # センサ高さ [m]
POSE_FILE = "slam_poses_tum.txt"   # 評価する軌跡ファイル
PERCENTILE = 90          # メッシュ誤差の上位パーセンタイル
# =================================================================================


def gt_in_first_frame(n):
    """
    機能: 真の軌跡を、最初のフレームのセンサ座標系で表す
    入力: n ... フレーム数
    出力: (n,2) の xy 位置 [m]
    """
    a = SPEED_MPS * (np.arange(n) / SCAN_HZ) / PATH_RADIUS_M
    rel = np.stack([PATH_RADIUS_M * (np.cos(a) - 1), PATH_RADIUS_M * np.sin(a)], axis=1)
    # 初期の向きは +y（yaw = pi/2）なので世界→センサは -90deg 回転
    return np.stack([rel[:, 1], -rel[:, 0]], axis=1)


def mesh_to_world(v):
    """
    機能: 最初のフレームのセンサ座標系の頂点を世界座標へ移す
    入力: v ... (N,3) 頂点
    出力: (N,3) float32 世界座標の頂点
    """
    return np.stack([-v[:, 1] + PATH_RADIUS_M, v[:, 0], v[:, 2] + SENSOR_HEIGHT_M], axis=1).astype(np.float32)


def main(run_dir, gt_path, mesh_names):
    """
    機能: 軌跡誤差とメッシュ誤差を表示する
    入力: run_dir ... 結果フォルダ, gt_path ... 正解メッシュ, mesh_names ... mesh/ 内のファイル名
    出力: なし（標準出力に表示）
    """
    slam_mode = os.path.exists(f"{run_dir}/{POSE_FILE}")
    if slam_mode:
        poses = np.loadtxt(f"{run_dir}/{POSE_FILE}", comments="#")
        gt = gt_in_first_frame(len(poses))
        err = np.linalg.norm(poses[:, 1:3] - gt, axis=1)
        length = np.sum(np.linalg.norm(np.diff(gt, axis=0), axis=1))
        print(f"軌跡: {len(poses)} フレーム, 走行 {length:.1f} m, 位置誤差 平均 {err.mean():.3f} m / 最大 {err.max():.3f} m,"
              f" 高さ誤差 最大 {np.abs(poses[:, 3]).max():.3f} m")
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(o3d.io.read_triangle_mesh(str(gt_path))))
    for name in mesh_names:
        mesh = o3d.io.read_triangle_mesh(f"{run_dir}/mesh/{name}")
        v = np.asarray(mesh.vertices)
        v = mesh_to_world(v) if slam_mode else v.astype(np.float32)
        d = np.abs(scene.compute_signed_distance(o3d.core.Tensor(v)).numpy())
        print(f"{name}: 頂点 {len(d)}, 三角形 {len(mesh.triangles)}, 正解面までの距離 中央値 {np.median(d):.3f} m"
              f" / {PERCENTILE}% {np.percentile(d, PERCENTILE):.3f} m")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3:])
