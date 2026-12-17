#!/usr/bin/env python3
"""
PoseStamped がどのフレーム（LiDAR か、取付をはさんだ base_link などか）の姿勢かを点群から確かめるスクリプト

bag 全体から点群の組（i, i+gap）を等間隔に選び、
  ΔL : 2つの点群を ICP（点と面）で合わせた LiDAR の相対運動（初期値は単位行列。姿勢の値は使わない）
  ΔP : 同じ時刻の PoseStamped の相対運動 inv(P_i) @ P_j
を比べる。姿勢が LiDAR のものなら ΔP = ΔL。姿勢が別フレーム B のもので取付が X（B → LiDAR）なら ΔP @ X = X @ ΔL なので、
全部の組から X を非線形最小二乗で求め、組を選び直すブートストラップでばらつきも表示する。
注意: 取付の並進のうち回転軸に沿う成分（平らな所を走るなら z）は、ほぼ yaw しか回らない走行では決まりにくい（ばらつきが大きく出る）。

使い方: python pose_vs_icp.py <bagフォルダ> [--pose-topic /current_pose] [--cloud-topic /velodyne_points] [--pairs 300] [--gap 4]
"""
import argparse
from pathlib import Path

import numpy as np
import open3d as o3d
from rosbags.highlevel import AnyReader
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from bag_to_pinslam import cloud_to_arrays, stamp_to_sec, tf_to_matrix

# ===================== パラメータ =====================
VOXEL_M = 0.2              # ICP の前の間引き [m]
MAX_CORR_M = 1.0           # ICP の対応点の最大距離 [m]
NORMAL_RADIUS_M = 0.6      # 法線を求める半径 [m]
MIN_RANGE_M = 1.5          # 近すぎる点（車体など）を除く距離 [m]
MAX_RANGE_M = 60.0         # 遠すぎる点を除く距離 [m]
MIN_FITNESS = 0.5          # ICP の fitness がこれ未満の組は使わない
MIN_ROT_DEG_FOR_AXIS = 2.0 # 「曲がっている組」とみなす回転 [deg]（表示用）
ROT_WEIGHT_M = 10.0        # 取付の推定で回転の残差 [rad] に掛ける重み [m/rad]
BOOTSTRAP = 200            # 取付の推定のばらつきを見るブートストラップの回数
STAMP_TOL_S = 1e-6         # 点群と姿勢の stamp を同じとみなす差 [s]
# ====================================================


def to_o3d(xyz):
    """
    機能: 点群を距離で切り、間引いて法線を付けた Open3D 点群にする
    入力: xyz ... (N,3)
    出力: open3d.geometry.PointCloud
    """
    r = np.linalg.norm(xyz, axis=1)
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz[(r > MIN_RANGE_M) & (r < MAX_RANGE_M)]))
    pc = pc.voxel_down_sample(VOXEL_M)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=NORMAL_RADIUS_M, max_nn=30))
    return pc


def icp(src, dst):
    """
    機能: src（後の点群）を dst（前の点群）に合わせる T_dst←src を求める
    入力: src, dst ... open3d 点群
    出力: (4x4, fitness, rmse)
    """
    res = o3d.pipelines.registration.registration_icp(
        src, dst, MAX_CORR_M, np.eye(4), o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
    return res.transformation, res.fitness, res.inlier_rmse


def rot_deg(R):
    """
    機能: 回転行列の回転角 [deg]
    入力: R ... (3,3)
    出力: float
    """
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(R).as_rotvec())))


def solve_mount(dP, dL):
    """
    機能: ΔP @ X = X @ ΔL を満たす X（姿勢のフレーム → LiDAR）を全部の組の非線形最小二乗で求める
    入力: dP, dL ... (M,4,4) 相対運動の組
    出力: (6,) [x, y, z, roll, pitch, yaw]（m, deg）
    """
    def residual(v):
        X = np.eye(4)
        X[:3, :3], X[:3, 3] = Rotation.from_euler("xyz", v[3:], degrees=True).as_matrix(), v[:3]
        E = np.linalg.inv(X @ dL) @ dP @ X          # 単位行列になるべき (M,4,4)
        return np.concatenate([ROT_WEIGHT_M * Rotation.from_matrix(E[:, :3, :3]).as_rotvec(), E[:, :3, 3]], axis=1).ravel()
    return least_squares(residual, np.zeros(6), loss="soft_l1", f_scale=0.05).x


def main():
    """
    機能: 点群の ICP と PoseStamped の相対運動を比べ、取付を推定して表示する
    入力: なし（コマンドライン引数）
    出力: なし
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--pose-topic", default="/current_pose")
    ap.add_argument("--cloud-topic", default="/velodyne_points")
    ap.add_argument("--pairs", type=int, default=300, help="比べる組の数（bag 全体から等間隔）")
    ap.add_argument("--gap", type=int, default=4, help="組の2つの点群の間隔（メッセージ数）")
    args = ap.parse_args()

    with AnyReader([args.bag]) as reader:
        poses = {}
        for conn, _, raw in reader.messages(connections=[c for c in reader.connections if c.topic == args.pose_topic]):
            msg = reader.deserialize(raw, conn.msgtype)
            poses[stamp_to_sec(msg.header.stamp)] = tf_to_matrix(msg.pose.position, msg.pose.orientation)
        pose_t = np.array(sorted(poses))
        conns = [c for c in reader.connections if c.topic == args.cloud_topic]
        n_cloud = sum(c.msgcount for c in conns)
        starts = set(np.linspace(0, n_cloud - args.gap - 1, args.pairs).astype(int).tolist())
        wanted = starts | {s + args.gap for s in starts}
        clouds = {}
        for k, (conn, _, raw) in enumerate(reader.messages(connections=conns)):
            if k in wanted:
                msg = reader.deserialize(raw, conn.msgtype)
                clouds[k] = (stamp_to_sec(msg.header.stamp), cloud_to_arrays(msg)[0])

    def pose_at(t):
        i = np.searchsorted(pose_t, t)
        for j in (i - 1, i):
            if 0 <= j < len(pose_t) and abs(pose_t[j] - t) <= STAMP_TOL_S:
                return poses[pose_t[j]]
        return None

    dP, dL, info = [], [], []
    for s in sorted(starts):
        (ti, xi), (tj, xj) = clouds[s], clouds[s + args.gap]
        Pi, Pj = pose_at(ti), pose_at(tj)
        if Pi is None or Pj is None:
            continue
        T, fit, rmse = icp(to_o3d(xj), to_o3d(xi))
        if fit < MIN_FITNESS:
            continue
        dP.append(np.linalg.inv(Pi) @ Pj)
        dL.append(T)
        info.append((fit, rmse))
    dP, dL = np.array(dP), np.array(dL)
    print(f"使えた組: {len(dP)}/{len(starts)}（間隔 {args.gap} メッセージ、ICP fitness の中央値 {np.median([f for f, _ in info]):.2f}）")

    # 1) そのまま比べる（姿勢が LiDAR のものなら差は ICP の誤差程度）
    dt = np.linalg.norm(dP[:, :3, 3] - dL[:, :3, 3], axis=1)
    dr = np.array([rot_deg(dP[k, :3, :3].T @ dL[k, :3, :3]) for k in range(len(dP))])
    mov = np.linalg.norm(dL[:, :3, 3], axis=1)
    rot = np.array([rot_deg(R) for R in dL[:, :3, :3]])
    print(f"組の動き: 並進 中央値 {np.median(mov):.3f} m（最大 {mov.max():.3f}）, 回転 中央値 {np.median(rot):.2f}°（最大 {rot.max():.2f}°）")
    print(f"ΔP と ΔL の差: 並進 中央値 {np.median(dt) * 1e3:.1f} mm, 95% {np.percentile(dt, 95) * 1e3:.1f} mm / "
          f"回転 中央値 {np.median(dr):.3f}°, 95% {np.percentile(dr, 95):.3f}°")
    turning = rot > MIN_ROT_DEG_FOR_AXIS
    if turning.any():
        print(f"  うち回転 {MIN_ROT_DEG_FOR_AXIS}° 超の {turning.sum()} 組: 並進の差 中央値 {np.median(dt[turning]) * 1e3:.1f} mm, "
              f"95% {np.percentile(dt[turning], 95) * 1e3:.1f} mm")
    # 進む向き: 姿勢のフレームと LiDAR のフレームで、主に何軸の向きに進んでいるか
    fwd = mov > 0.05
    if fwd.any():
        uP = dP[fwd, :3, 3] / np.linalg.norm(dP[fwd, :3, 3], axis=1, keepdims=True)
        uL = dL[fwd, :3, 3] / np.linalg.norm(dL[fwd, :3, 3], axis=1, keepdims=True)
        print(f"進む向きの平均（単位ベクトル, 5 cm 超動いた {fwd.sum()} 組）: 姿勢 {np.round(uP.mean(0), 3)}, LiDAR(ICP) {np.round(uL.mean(0), 3)}")

    # 2) 取付 X を推定（全部の組）し、ブートストラップでばらつきを見る
    v = solve_mount(dP, dL)
    rng = np.random.default_rng(0)
    boot = np.array([solve_mount(dP[idx], dL[idx]) for idx in (rng.integers(0, len(dP), len(dP)) for _ in range(BOOTSTRAP))])
    lo, hi = np.percentile(boot, 2.5, axis=0), np.percentile(boot, 97.5, axis=0)
    names = ["x [m]", "y [m]", "z [m]", "roll [deg]", "pitch [deg]", "yaw [deg]"]
    print(f"\n推定した取付 X（{args.pose_topic} のフレーム → LiDAR）, {len(dP)} 組, 95% 区間はブートストラップ {BOOTSTRAP} 回:")
    for n, a, b, c in zip(names, v, lo, hi):
        print(f"  {n:12s} {a:+8.3f}  [{b:+8.3f}, {c:+8.3f}]")

if __name__ == "__main__":
    main()
