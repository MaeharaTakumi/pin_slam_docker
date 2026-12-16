#!/usr/bin/env python3
"""
ros2 bag → PIN-SLAM 地図化モード用データ変換スクリプト

ros2 bag の点群トピックを1フレームずつ PLY（x, y, z, intensity, 点ごとの相対時刻 time）に連番で書き出し、
各フレームの時刻に補間で合わせた LiDAR の位置姿勢を TUM 形式（timestamp tx ty tz qx qy qz qw）で書き出す。
位置姿勢の元は次の2通りから選ぶ。
  pose : geometry_msgs/msg/PoseStamped（例 /current_pose）。外部パラメータ（姿勢の基準 → LiDAR）を足す
  tf   : /tf と /tf_static から map → LiDAR フレームの連鎖を組み立てる

出力:
  <out>/pointclouds/000000.ply ...   PIN-SLAM の pc_path に渡す
  <out>/poses_tum.txt                PIN-SLAM の pose_path に渡す（点群と同じ並び、同じ数）
  <out>/frames.csv                   フレーム番号・時刻・元のメッセージ時刻の対応

使い方の例:
  python bag_to_pinslam.py BAG OUT --cloud-topic /velodyne_points --pose-source pose --pose-topic /current_pose \
      --extrinsic-tf base_link velodyne
  python bag_to_pinslam.py BAG OUT --cloud-topic /velodyne_points --pose-source tf --map-frame map --lidar-frame velodyne
"""
import argparse
import csv
from collections import deque
from pathlib import Path

import numpy as np
import open3d as o3d
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation, Slerp

# ===================== パラメータ（既定値。多くは引数で上書きできる） =====================
TIME_FIELDS = ["t", "time", "timestamp", "ts", "timestamps"]  # 点ごとの時刻として探すフィールド名（先に見つかったもの）
INTENSITY_FIELDS = ["intensity", "i"]                          # 強度として探すフィールド名
POINTFIELD_DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}  # PointField.datatype → numpy
PLY_DIR_NAME = "pointclouds"     # 点群の出力フォルダ名
POSE_FILE_NAME = "poses_tum.txt"  # 位置姿勢ファイル名
FRAMES_CSV_NAME = "frames.csv"   # 対応表のファイル名
NAME_DIGITS = 6                  # 連番の桁数
MAX_POSE_GAP_S = 0.5             # 補間に使う前後の位置姿勢の間隔の上限 [s]（超えたらそのフレームは捨てる）
# =====================================================================================


def stamp_to_sec(stamp):
    """
    機能: builtin_interfaces/Time を秒に変換する
    入力: stamp ... sec と nanosec を持つメッセージ
    出力: float 秒
    """
    return stamp.sec + stamp.nanosec * 1e-9


def tf_to_matrix(translation, rotation):
    """
    機能: 並進と四元数から 4x4 同次変換行列を作る
    入力: translation ... x,y,z を持つもの, rotation ... x,y,z,w を持つもの
    出力: (4,4) numpy 配列
    """
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([rotation.x, rotation.y, rotation.z, rotation.w]).as_matrix()
    T[:3, 3] = [translation.x, translation.y, translation.z]
    return T


def parse_extrinsic(values):
    """
    機能: "x y z qx qy qz qw" の7値から外部パラメータ行列を作る
    入力: values ... 7個の数値のリスト、または None
    出力: (4,4) numpy 配列（None なら単位行列）
    """
    T = np.eye(4)
    if values:
        T[:3, :3] = Rotation.from_quat(values[3:7]).as_matrix()
        T[:3, 3] = values[:3]
    return T


class PoseTrack:
    """時刻つき位置姿勢の列を持ち、任意時刻の値を補間で返す"""

    def __init__(self, times, mats):
        """
        機能: 時刻順に並べて補間器を作る
        入力: times ... (N,) 秒, mats ... (N,4,4) 同次変換
        出力: なし
        """
        order = np.argsort(times)
        self.t = np.asarray(times)[order]
        mats = np.asarray(mats)[order]
        self.p = mats[:, :3, 3]
        self.slerp = Slerp(self.t, Rotation.from_matrix(mats[:, :3, :3])) if len(self.t) > 1 else None
        self.single = mats[0] if len(self.t) == 1 else None

    def at(self, t):
        """
        機能: 時刻 t の位置姿勢を線形補間＋球面線形補間で返す
        入力: t ... 秒
        出力: (4,4) numpy 配列。範囲外や前後の間隔が MAX_POSE_GAP_S を超える場合は None
        """
        if self.single is not None:
            return self.single
        if t < self.t[0] or t > self.t[-1]:
            return None
        i = np.searchsorted(self.t, t)
        lo, hi = max(i - 1, 0), min(i, len(self.t) - 1)
        if self.t[hi] - self.t[lo] > MAX_POSE_GAP_S:
            return None
        T = np.eye(4)
        T[:3, :3] = self.slerp([t]).as_matrix()[0]
        T[:3, 3] = [np.interp(t, self.t, self.p[:, k]) for k in range(3)]
        return T


class TfTree:
    """bag の /tf・/tf_static から座標系の木を作り、任意時刻の親→子の変換を返す"""

    def __init__(self):
        """
        機能: 空の木を作る
        入力: なし
        出力: なし
        """
        self.parent = {}    # 子フレーム → 親フレーム
        self.static = {}    # 子フレーム → 固定の変換（親←子）
        self.dynamic = {}   # 子フレーム → ([時刻], [変換])

    def add(self, msg, is_static):
        """
        機能: tf2_msgs/TFMessage の中身を登録する
        入力: msg ... TFMessage, is_static ... /tf_static なら True
        出力: なし
        """
        for tr in msg.transforms:
            child, par = tr.child_frame_id.lstrip("/"), tr.header.frame_id.lstrip("/")
            self.parent[child] = par
            T = tf_to_matrix(tr.transform.translation, tr.transform.rotation)
            if is_static:
                self.static[child] = T
            else:
                ts, ms = self.dynamic.setdefault(child, ([], []))
                ts.append(stamp_to_sec(tr.header.stamp))
                ms.append(T)

    def finalize(self):
        """
        機能: 動的な変換を補間器に変える（全メッセージ登録後に1回呼ぶ）
        入力: なし
        出力: なし
        """
        self.tracks = {c: PoseTrack(ts, ms) for c, (ts, ms) in self.dynamic.items()}

    def chain(self, root, frame):
        """
        機能: frame から root までの子フレームの並びを求める
        入力: root ... 基準フレーム, frame ... 対象フレーム
        出力: root 側から順に並んだ子フレームのリスト（つながらなければ例外）
        """
        path = deque()
        cur = frame
        while cur != root:
            if cur not in self.parent:
                raise KeyError(f"tf で {root} → {frame} がつながりません（{cur} の親が見つからない）")
            path.appendleft(cur)
            cur = self.parent[cur]
        return list(path)

    def lookup(self, root, frame, t):
        """
        機能: 時刻 t の root ← frame の変換を返す
        入力: root, frame ... フレーム名, t ... 秒
        出力: (4,4) numpy 配列。補間できなければ None
        """
        T = np.eye(4)
        for child in self.chain(root, frame):
            Ti = self.static.get(child)
            if Ti is None:
                Ti = self.tracks[child].at(t)
                if Ti is None:
                    return None
            T = T @ Ti
        return T


def cloud_to_arrays(msg):
    """
    機能: PointCloud2 を xyz・強度・点ごとの相対時刻の配列にする（NaN の点は全配列から一緒に除く）
    入力: msg ... sensor_msgs/msg/PointCloud2
    出力: (xyz (N,3) float64, intensity (N,) float32 または None, time (N,) float32 または None)
    """
    fields = {f.name: f for f in msg.fields}
    names = [n for n in ["x", "y", "z"] + INTENSITY_FIELDS + TIME_FIELDS if n in fields]
    dtype = np.dtype({"names": names,
                      "formats": [("<" if not msg.is_bigendian else ">") + POINTFIELD_DTYPES[fields[n].datatype] for n in names],
                      "offsets": [fields[n].offset for n in names], "itemsize": msg.point_step})
    arr = np.frombuffer(np.asarray(msg.data, dtype=np.uint8).tobytes(), dtype=dtype, count=msg.width * msg.height)
    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float64)
    ok = np.all(np.isfinite(xyz), axis=1)
    i_name = next((n for n in INTENSITY_FIELDS if n in fields), None)
    t_name = next((n for n in TIME_FIELDS if n in fields), None)
    inten = arr[i_name][ok].astype(np.float32) if i_name else None
    # 絶対時刻(float64秒)でも相対時刻でも、フレーム内の最小値を引いて float32 の相対時刻にする
    tt = arr[t_name][ok].astype(np.float64) if t_name else None
    tt = (tt - tt.min()).astype(np.float32) if tt is not None and len(tt) else None
    return xyz[ok], inten, tt


def write_ply(path, xyz, inten, tt):
    """
    機能: PIN-SLAM の汎用読み込みが読める PLY を書く（time 属性は deskew に使われる）
    入力: path ... 出力先, xyz (N,3), inten (N,) または None, tt (N,) または None
    出力: なし
    """
    pc = o3d.t.geometry.PointCloud(o3d.core.Tensor(xyz.astype(np.float32)))
    if inten is not None:
        pc.point["intensity"] = o3d.core.Tensor(inten[:, None])
    if tt is not None:
        pc.point["time"] = o3d.core.Tensor(tt[:, None])
    o3d.t.io.write_point_cloud(str(path), pc)


def matrix_to_tum(t, T):
    """
    機能: 4x4 行列を TUM 形式の1行にする
    入力: t ... 秒, T ... (4,4)
    出力: 文字列
    """
    q = Rotation.from_matrix(T[:3, :3]).as_quat()  # x, y, z, w
    return f"{t:.9f} {T[0, 3]:.6f} {T[1, 3]:.6f} {T[2, 3]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}"


def parse_args():
    """
    機能: コマンドライン引数を解釈する
    入力: なし
    出力: argparse.Namespace
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path, help="ros2 bag のフォルダ（metadata.yaml のある所）")
    ap.add_argument("out", type=Path, help="出力フォルダ")
    ap.add_argument("--cloud-topic", required=True, help="点群トピック（sensor_msgs/msg/PointCloud2）")
    ap.add_argument("--pose-source", choices=["pose", "tf"], required=True, help="位置姿勢の元")
    ap.add_argument("--pose-topic", default="/current_pose", help="pose のときの PoseStamped トピック")
    ap.add_argument("--extrinsic", type=float, nargs=7, metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"),
                    help="pose のとき: 姿勢の基準フレーム → LiDAR の固定変換（既定は単位行列）")
    ap.add_argument("--extrinsic-tf", nargs=2, metavar=("BODY_FRAME", "LIDAR_FRAME"),
                    help="pose のとき: 外部パラメータを bag の /tf_static（無ければ /tf の最初の値）から取る")
    ap.add_argument("--map-frame", default="map", help="tf のときの基準フレーム")
    ap.add_argument("--lidar-frame", default=None, help="tf のときの LiDAR フレーム（既定は点群の header.frame_id）")
    ap.add_argument("--stamp", choices=["header", "bag"], default="header",
                    help="フレームの時刻に点群の header.stamp と bag の記録時刻のどちらを使うか")
    ap.add_argument("--time-offset", type=float, default=0.0, help="フレームの時刻に足す補正 [s]（スキャン中央に合わせる等）")
    ap.add_argument("--step", type=int, default=1, help="何フレームごとに使うか")
    ap.add_argument("--max-frames", type=int, default=0, help="書き出す最大フレーム数（0 は全部）")
    ap.add_argument("--relative", action="store_true",
                    help="最初のフレームの位置姿勢を原点にする（地図座標が原点から遠いとき float32 の桁落ちを避ける）")
    return ap.parse_args()


def main():
    """
    機能: bag を読み、点群と位置姿勢を書き出す
    入力: なし（コマンドライン引数）
    出力: なし（ファイルを書き出し、要約を表示する）
    """
    args = parse_args()
    ply_dir = args.out / PLY_DIR_NAME
    ply_dir.mkdir(parents=True, exist_ok=True)
    tf_topics = {"/tf": False, "/tf_static": True}
    with AnyReader([args.bag]) as reader:
        # 1回目: 位置姿勢（PoseStamped または tf）を全部読む
        tf = TfTree()
        pose_t, pose_m = [], []
        want = set(tf_topics) | ({args.pose_topic} if args.pose_source == "pose" else set())
        for conn, _, raw in reader.messages(connections=[c for c in reader.connections if c.topic in want]):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic in tf_topics:
                tf.add(msg, tf_topics[conn.topic])
            else:
                pose_t.append(stamp_to_sec(msg.header.stamp))
                pose_m.append(tf_to_matrix(msg.pose.position, msg.pose.orientation))
        tf.finalize()
        if args.pose_source == "pose":
            if not pose_t:
                raise SystemExit(f"{args.pose_topic} にメッセージがありません")
            track = PoseTrack(pose_t, pose_m)
            T_body_lidar = parse_extrinsic(args.extrinsic)
            if args.extrinsic_tf:
                body, lidar = args.extrinsic_tf
                T_body_lidar = tf.lookup(body, lidar, tf.tracks[lidar].t[0] if lidar in tf.tracks else 0.0)
                print(f"外部パラメータ {body} → {lidar}:\n{np.round(T_body_lidar, 4)}")

        # 2回目: 点群を1フレームずつ書き出す
        conns = [c for c in reader.connections if c.topic == args.cloud_topic]
        if not conns:
            raise SystemExit(f"{args.cloud_topic} が bag にありません")
        lines, rows, skipped, T0_inv = [], [], 0, None
        for k, (conn, bag_ns, raw) in enumerate(reader.messages(connections=conns)):
            if k % args.step:
                continue
            msg = reader.deserialize(raw, conn.msgtype)
            t = (stamp_to_sec(msg.header.stamp) if args.stamp == "header" else bag_ns * 1e-9) + args.time_offset
            if args.pose_source == "pose":
                T = track.at(t)
                T = None if T is None else T @ T_body_lidar
            else:
                T = tf.lookup(args.map_frame, args.lidar_frame or msg.header.frame_id.lstrip("/"), t)
            if T is None:
                skipped += 1
                continue
            if args.relative:
                T0_inv = np.linalg.inv(T) if T0_inv is None else T0_inv
                T = T0_inv @ T
            xyz, inten, tt = cloud_to_arrays(msg)
            idx = len(lines)
            write_ply(ply_dir / f"{idx:0{NAME_DIGITS}d}.ply", xyz, inten, tt)
            lines.append(matrix_to_tum(t, T))
            rows.append([idx, f"{t:.9f}", bag_ns, len(xyz), tt is not None])
            if args.max_frames and len(lines) >= args.max_frames:
                break
    (args.out / POSE_FILE_NAME).write_text("\n".join(lines) + "\n")
    with open(args.out / FRAMES_CSV_NAME, "w", newline="") as f:
        csv.writer(f).writerows([["frame", "time_s", "bag_time_ns", "n_points", "has_point_time"]] + rows)
    print(f"{len(lines)} フレームを書き出しました（位置姿勢を補間できず捨てたフレーム: {skipped}）→ {args.out}")


if __name__ == "__main__":
    main()
