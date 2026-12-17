#!/usr/bin/env python3
"""
軌跡を比べるスクリプト（bag の tf・PoseStamped と、PIN-SLAM の SLAM モードの推定軌跡）

点群の並び（bag の順、PIN-SLAM のフレーム番号と同じ）で、各点群の header.stamp の
  ref  : tf の map → LiDAR（--map-frame, --lidar-frame）
  pose : PoseStamped（--pose-topic、同じ stamp があるフレームだけ）
  slam : PIN-SLAM の slam_poses_tum.txt（rosbag 読み込みでは時刻の代わりにフレーム番号 × 0.1 s が入るので、行の順で対応させる）
を集め、ref 以外を ref に剛体（回転＋並進、Umeyama）で重ねて位置の差を表示し、上から見た図を描く。

使い方: python compare_traj.py <bagフォルダ> --slam experiments/<結果>/slam_poses_tum.txt --out <出力フォルダ>
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from rosbags.highlevel import AnyReader

from bag_to_pinslam import TfTree, stamp_to_sec, tf_to_matrix

# ===================== パラメータ =====================
CLOUD_TYPE = "sensor_msgs/msg/PointCloud2"
TF_TOPICS = {"/tf": False, "/tf_static": True}
STAMP_TOL_S = 1e-6        # 点群と PoseStamped の stamp を同じとみなす差 [s]
COLORS = {"ref": "k", "pose": "tab:blue", "slam": "tab:red"}
# ====================================================


def umeyama(src, dst):
    """
    機能: src を dst に重ねる剛体変換（回転・並進、倍率なし）を最小二乗で求める
    入力: src, dst ... (N,3)
    出力: (4,4)
    """
    ms, md = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((dst - md).T @ (src - ms))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    T = np.eye(4)
    T[:3, :3] = U @ D @ Vt
    T[:3, 3] = md - T[:3, :3] @ ms
    return T


def load_tum(path):
    """
    機能: TUM 形式（timestamp tx ty tz qx qy qz qw）の位置だけを読む
    入力: path
    出力: (N,3)
    """
    a = np.loadtxt(path, comments="#")
    return a[:, 1:4]


def main():
    """
    機能: 軌跡を集めて重ね、差を表示して図を描く
    入力: なし（コマンドライン引数）
    出力: なし
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--slam", type=Path, help="PIN-SLAM の slam_poses_tum.txt")
    ap.add_argument("--pose-topic", default="/current_pose")
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--lidar-frame", default="velodyne")
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]

    tf, poses, cloud_t = TfTree(), {}, []
    with AnyReader([args.bag]) as reader:
        conns = [c for c in reader.connections if c.topic in TF_TOPICS or c.topic == args.pose_topic or c.msgtype == CLOUD_TYPE]
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic in TF_TOPICS:
                tf.add(msg, TF_TOPICS[conn.topic])
            elif conn.topic == args.pose_topic:
                poses[stamp_to_sec(msg.header.stamp)] = tf_to_matrix(msg.pose.position, msg.pose.orientation)[:3, 3]
            else:
                cloud_t.append(stamp_to_sec(msg.header.stamp))
    tf.finalize()
    cloud_t = np.array(cloud_t)
    pose_t = np.array(sorted(poses))

    ref = np.full((len(cloud_t), 3), np.nan)
    pose = np.full((len(cloud_t), 3), np.nan)
    for k, t in enumerate(cloud_t):
        T = tf.lookup(args.map_frame, args.lidar_frame, t)
        if T is not None:
            ref[k] = T[:3, 3]
        i = np.clip(np.searchsorted(pose_t, t), 1, len(pose_t) - 1)
        j = i if abs(pose_t[i] - t) < abs(pose_t[i - 1] - t) else i - 1
        if abs(pose_t[j] - t) <= STAMP_TOL_S:
            pose[k] = poses[pose_t[j]]
    trajs = {"pose": pose}
    if args.slam:
        s = load_tum(args.slam)
        slam = np.full((len(cloud_t), 3), np.nan)
        slam[:min(len(s), len(cloud_t))] = s[:len(cloud_t)]
        trajs["slam"] = slam
        if len(s) != len(cloud_t):
            print(f"注意: SLAM の行数 {len(s)} と点群の数 {len(cloud_t)} が違う（先頭から対応させた）")

    names = {"ref": f"tf {args.map_frame}→{args.lidar_frame}（基準）", "pose": args.pose_topic, "slam": "PIN-SLAM（SLAM モード）"}
    result, aligned = {}, {"ref": ref}
    path_len = lambda p: float(np.nansum(np.linalg.norm(np.diff(p[np.isfinite(p).all(1)], axis=0), axis=1)))
    result["ref"] = {"frames": int(np.isfinite(ref).all(1).sum()), "path_length_m": path_len(ref)}
    for name, p in trajs.items():
        ok = np.isfinite(p).all(1) & np.isfinite(ref).all(1)
        T = umeyama(p[ok], ref[ok])
        q = (T[:3, :3] @ p.T).T + T[:3, 3]
        e = np.linalg.norm(q[ok] - ref[ok], axis=1)
        exy = np.linalg.norm(q[ok, :2] - ref[ok, :2], axis=1)
        ez = q[ok, 2] - ref[ok, 2]
        aligned[name] = q
        result[name] = {"frames": int(ok.sum()), "path_length_m": path_len(p),
                        "ate_rmse_m": float(np.sqrt((e ** 2).mean())), "ate_median_m": float(np.median(e)), "ate_max_m": float(e.max()),
                        "xy_median_m": float(np.median(exy)), "z_abs_median_m": float(np.median(np.abs(ez))),
                        "T_to_ref": T.tolist()}
        print(f"{names[name]}: {ok.sum()} フレーム, 経路長 {result[name]['path_length_m']:.1f} m（基準 {result['ref']['path_length_m']:.1f} m）, "
              f"基準との位置の差 RMSE {result[name]['ate_rmse_m']:.2f} m, 中央値 {result[name]['ate_median_m']:.2f} m, 最大 {result[name]['ate_max_m']:.2f} m "
              f"（水平 中央値 {result[name]['xy_median_m']:.2f} m, 高さ |dz| 中央値 {result[name]['z_abs_median_m']:.2f} m）")
    (args.out / "traj_summary.json").write_text(json.dumps(result, indent=2, ensure_ascii=False))

    fig, (ax, ae) = plt.subplots(1, 2, figsize=(14, 10), gridspec_kw={"width_ratios": [1, 1.4]})
    for name, q in aligned.items():
        ax.plot(q[:, 0], q[:, 1], color=COLORS[name], lw=0.8, label=names[name])
    ax.plot(*ref[np.isfinite(ref).all(1)][0, :2], "go", label="開始")
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="upper left", fontsize=8)
    ax.set_title("上から見た軌跡（基準に剛体で重ねた）")
    tt = cloud_t - cloud_t[0]
    for name, q in aligned.items():
        if name == "ref":
            continue
        ae.plot(tt, np.linalg.norm(q[:, :2] - ref[:, :2], axis=1), color=COLORS[name], lw=0.8, label=f"{names[name]} 水平")
        ae.plot(tt, q[:, 2] - ref[:, 2], color=COLORS[name], lw=0.8, ls="--", label=f"{names[name]} 高さ（− 基準）")
    ae.axhline(0, color="0.6", lw=0.5)
    ae.set_xlabel("bag の先頭からの時間 [s]")
    ae.set_ylabel("基準との位置の差 [m]")
    ae.legend(fontsize=8)
    ae.set_title("基準（tf）との位置の差")
    fig.tight_layout()
    fig.savefig(args.out / "traj_compare.png", dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    main()
