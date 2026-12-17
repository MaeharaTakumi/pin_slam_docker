#!/usr/bin/env python3
"""
PoseStamped トピックが tf のどのフレームの姿勢かを確かめるスクリプト

bag の PoseStamped（例 /current_pose）の各メッセージの時刻で、tf の map → LiDAR（例 map → velodyne）を補間で引き、
差 E = inv(T_pose) @ T_tf（姿勢の基準 → LiDAR）を求めて統計を表示する。
  E がほぼ単位行列           → PoseStamped は LiDAR の姿勢（bag_to_pinslam.py の外部パラメータは不要）
  E が一定で単位行列でない   → PoseStamped は別フレーム（base_link など）の姿勢。E の平均が外部パラメータ
  E がばらつく               → 時刻のずれか、別の推定値（tf と別の出どころ）
あわせて、PoseStamped・tf・点群の header.stamp がどれだけ一致するかも数える。

使い方: python compare_pose_tf.py <bagフォルダ> [--pose-topic /current_pose] [--map-frame map] [--lidar-frame velodyne]
"""
import argparse
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation

from bag_to_pinslam import TfTree, stamp_to_sec, tf_to_matrix

# ===================== パラメータ =====================
CLOUD_TYPE = "sensor_msgs/msg/PointCloud2"   # 点群の型名（stamp の一致を数える相手）
TF_TOPICS = {"/tf": False, "/tf_static": True}  # tf のトピックと static かどうか
STAMP_MATCH_S = 1e-6                          # stamp が「一致」とみなす差 [s]
SAME_POSE_TRANS_M = 0.01                      # E の並進がこれ未満なら単位行列とみなす [m]
SAME_POSE_ROT_DEG = 0.1                       # E の回転がこれ未満なら単位行列とみなす [deg]
# ====================================================


def match_count(a, b, tol):
    """
    機能: 時刻列 a の各値に、時刻列 b の中で差が tol 以内のものがあるかを数える
    入力: a, b ... 秒の配列, tol ... 許す差 [s]
    出力: 一致した個数
    """
    b = np.sort(np.asarray(b))
    i = np.clip(np.searchsorted(b, a), 1, len(b) - 1)
    d = np.minimum(np.abs(b[i] - a), np.abs(b[i - 1] - a))
    return int((d <= tol).sum())


def main():
    """
    機能: PoseStamped と tf を比べて表示する
    入力: なし（コマンドライン引数）
    出力: なし
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--pose-topic", default="/current_pose")
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--lidar-frame", default=None, help="既定は点群の header.frame_id")
    args = ap.parse_args()

    tf = TfTree()
    pose_t, pose_m, pose_frames, tf_t, cloud_t, lidar_frame = [], [], set(), [], [], args.lidar_frame
    with AnyReader([args.bag]) as reader:
        conns = [c for c in reader.connections if c.topic in TF_TOPICS or c.topic == args.pose_topic or c.msgtype == CLOUD_TYPE]
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic in TF_TOPICS:
                tf.add(msg, TF_TOPICS[conn.topic])
                tf_t += [stamp_to_sec(tr.header.stamp) for tr in msg.transforms]
            elif conn.topic == args.pose_topic:
                pose_t.append(stamp_to_sec(msg.header.stamp))
                pose_m.append(tf_to_matrix(msg.pose.position, msg.pose.orientation))
                pose_frames.add(msg.header.frame_id)
            else:
                cloud_t.append(stamp_to_sec(msg.header.stamp))
                lidar_frame = lidar_frame or msg.header.frame_id.lstrip("/")
    tf.finalize()
    pose_t = np.array(pose_t)
    print(f"{args.pose_topic}: {len(pose_t)} 件, header.frame_id = {sorted(pose_frames)}")
    print(f"比べる tf: {args.map_frame} → {lidar_frame}（連鎖 {' → '.join([args.map_frame] + tf.chain(args.map_frame, lidar_frame))}）")
    print(f"stamp の一致（差 {STAMP_MATCH_S * 1e6:.0f} µs 以内）: pose と tf {match_count(pose_t, tf_t, STAMP_MATCH_S)}/{len(pose_t)}, "
          f"pose と点群 {match_count(pose_t, cloud_t, STAMP_MATCH_S)}/{len(pose_t)}, 点群と tf {match_count(np.array(cloud_t), tf_t, STAMP_MATCH_S)}/{len(cloud_t)}")

    E_all = []
    for t, Tp in zip(pose_t, pose_m):
        Tt = tf.lookup(args.map_frame, lidar_frame, t)
        if Tt is not None:
            E_all.append(np.linalg.inv(Tp) @ Tt)
    if not E_all:
        raise SystemExit("tf を補間できる pose がありません")
    E_all = np.array(E_all)
    trans = E_all[:, :3, 3]
    rot_deg = np.degrees(np.linalg.norm(Rotation.from_matrix(E_all[:, :3, :3]).as_rotvec(), axis=1))
    tn = np.linalg.norm(trans, axis=1)
    print(f"\n差 E = inv(T_pose) @ T_tf（{len(E_all)} 件）")
    print(f"  並進の大きさ [m]: 中央値 {np.median(tn):.6f}, 95% {np.percentile(tn, 95):.6f}, 最大 {tn.max():.6f}")
    print(f"  並進の平均 xyz [m]: {np.round(trans.mean(0), 6)}, 標準偏差 {np.round(trans.std(0), 6)}")
    print(f"  回転の大きさ [deg]: 中央値 {np.median(rot_deg):.6f}, 95% {np.percentile(rot_deg, 95):.6f}, 最大 {rot_deg.max():.6f}")
    if np.percentile(tn, 95) < SAME_POSE_TRANS_M and np.percentile(rot_deg, 95) < SAME_POSE_ROT_DEG:
        print(f"→ {args.pose_topic} は {lidar_frame}（LiDAR）の姿勢と一致。外部パラメータは不要（EXTRINSIC_TF・EXTRINSIC は空）")
    else:
        q = Rotation.from_matrix(E_all[:, :3, :3]).mean().as_quat()
        t_mean = trans.mean(0)
        print(f"→ 一致しない。差が一定なら外部パラメータ（姿勢の基準 → {lidar_frame}）の候補: "
              f"EXTRINSIC=\"{' '.join(f'{v:.6f}' for v in list(t_mean) + list(q))}\"")


if __name__ == "__main__":
    main()
