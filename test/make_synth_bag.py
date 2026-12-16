#!/usr/bin/env python3
"""
合成 ros2 bag 生成スクリプト
簡単な屋外シーン（地面・建物・柱）を VLP-16 風の LiDAR でレイキャストし、
点ごとの時刻 time を持つ sensor_msgs/msg/PointCloud2 を rosbag2(sqlite3) に書き出す。
PIN-SLAM の rosbag 読み込み経路（-d rosbag）をデモデータなしで試すためのもの。

使い方: python make_synth_bag.py <出力bagフォルダ> <正解メッシュ.ply>
"""
import sys
from pathlib import Path

import numpy as np
import open3d as o3d
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore

# ===================== パラメータ =====================
TOPIC = "/velodyne_points"          # 点群トピック名
FRAME_ID = "velodyne"               # センサ座標系名
N_BEAMS = 16                        # レーザ本数
V_FOV_DEG = (-15.0, 15.0)           # 垂直視野角 [deg]
N_COLS = 1800                       # 1回転あたりの水平分割数（0.2deg）
SCAN_HZ = 10.0                      # 回転周波数 [Hz]
N_FRAMES = 150                      # フレーム数
PATH_RADIUS_M = 12.0                # 走行円の半径 [m]
SPEED_MPS = 3.0                     # 走行速度 [m/s]
SENSOR_HEIGHT_M = 1.8               # センサ高さ [m]
RANGE_NOISE_M = 0.01                # 距離ノイズの標準偏差 [m]
MAX_RANGE_M = 100.0                 # 最大計測距離 [m]
GROUND_SIZE_M = 120.0               # 地面の一辺 [m]
# 建物: (中心x, 中心y, 幅x, 幅y, 高さ)
BUILDINGS = [
    (25.0, 0.0, 8.0, 20.0, 10.0),
    (-22.0, 10.0, 10.0, 8.0, 6.0),
    (0.0, -28.0, 30.0, 6.0, 8.0),
    (-5.0, 26.0, 6.0, 6.0, 15.0),
    (0.0, 0.0, 4.0, 4.0, 3.0),      # 円の中央の小屋
]
# 柱: (x, y, 半径, 高さ)
POLES = [(14.0, 8.0, 0.3, 5.0), (-10.0, -14.0, 0.3, 5.0), (8.0, -16.0, 0.5, 4.0)]
# 散在物（車・木・柱）の数と配置範囲（平坦な地面と大きな壁だけだと位置合わせが退化するため）
N_CARS = 60                         # 車に見立てた箱の数
CAR_SIZE_M = (4.2, 1.8, 1.5)        # 車の大きさ (長さ, 幅, 高さ)
N_TREES = 80                        # 木に見立てた円柱＋球の数
TREE_TRUNK_R_M = 0.25               # 幹の半径 [m]
TREE_H_RANGE_M = (3.0, 7.0)         # 木の高さの範囲 [m]
CLUTTER_RANGE_M = 50.0              # 散在物を置く範囲（原点からの最大距離） [m]
CLEAR_BAND_M = 3.0                  # 走行円の両側に空ける幅 [m]
POSE_TOPIC = "/current_pose"        # 位置姿勢トピック（PoseStamped, base_link の map 上の姿勢）
POSE_HZ = 20.0                      # 位置姿勢と /tf の周期 [Hz]（点群と時刻をずらして補間を試す）
POSE_PHASE_S = 0.013                # 位置姿勢の時刻のずれ [s]
MAP_FRAME = "map"                   # 地図座標系名
BODY_FRAME = "base_link"            # 車体座標系名（センサの真下の地面）
START_SEC = 1_700_000_000           # bag の開始時刻 [s]
RANDOM_SEED = 0                     # 乱数シード
# =====================================================


def random_clutter_xy(rng, n):
    """
    機能: 走行路を避けて散在物の xy 位置をランダムに決める
    入力: rng ... 乱数生成器, n ... 個数
    出力: (n,2) の xy 位置 [m]
    """
    out = []
    while len(out) < n:
        xy = rng.uniform(-CLUTTER_RANGE_M, CLUTTER_RANGE_M, 2)
        if abs(np.linalg.norm(xy) - PATH_RADIUS_M) > CLEAR_BAND_M and np.linalg.norm(xy) > 4.0:
            out.append(xy)
    return np.array(out)


def build_scene(rng):
    """
    機能: 地面・建物・柱・車・木を結合した正解メッシュを作る
    入力: rng ... 乱数生成器（散在物の配置に使う）
    出力: o3d.geometry.TriangleMesh
    """
    mesh = o3d.geometry.TriangleMesh.create_box(GROUND_SIZE_M, GROUND_SIZE_M, 0.1)
    mesh.translate((-GROUND_SIZE_M / 2, -GROUND_SIZE_M / 2, -0.1))
    for cx, cy, wx, wy, h in BUILDINGS:
        box = o3d.geometry.TriangleMesh.create_box(wx, wy, h)
        box.translate((cx - wx / 2, cy - wy / 2, 0.0))
        mesh += box
    for x, y, r, h in POLES:
        cyl = o3d.geometry.TriangleMesh.create_cylinder(r, h, resolution=24)
        cyl.translate((x, y, h / 2))
        mesh += cyl
    l, w, h = CAR_SIZE_M
    for x, y in random_clutter_xy(rng, N_CARS):
        car = o3d.geometry.TriangleMesh.create_box(l, w, h)
        car.translate((-l / 2, -w / 2, 0.0))
        car.rotate(o3d.geometry.get_rotation_matrix_from_xyz((0, 0, rng.uniform(0, np.pi))), center=(0, 0, 0))
        car.translate((x, y, 0.0))
        mesh += car
    for x, y in random_clutter_xy(rng, N_TREES):
        th = rng.uniform(*TREE_H_RANGE_M)
        trunk = o3d.geometry.TriangleMesh.create_cylinder(TREE_TRUNK_R_M, th, resolution=12)
        trunk.translate((x, y, th / 2))
        crown = o3d.geometry.TriangleMesh.create_sphere(th * 0.3, resolution=10)
        crown.translate((x, y, th))
        mesh += trunk + crown
    return mesh


def sensor_pose(t):
    """
    機能: 時刻 t における円軌道上のセンサ位置と方位角を返す
    入力: t ... 開始からの経過時間 [s]（スカラーまたは配列）
    出力: (位置 (...,3), ヨー角 (...)) 進行方向を向く
    """
    ang = SPEED_MPS * np.asarray(t) / PATH_RADIUS_M
    pos = np.stack([PATH_RADIUS_M * np.cos(ang), PATH_RADIUS_M * np.sin(ang),
                    np.full_like(ang, SENSOR_HEIGHT_M)], axis=-1)
    return pos, ang + np.pi / 2


def simulate_scan(scene, t0, rng):
    """
    機能: 1回転分のスキャンを、回転中の移動も含めてレイキャストで作る
    入力: scene ... o3d.t.geometry.RaycastingScene, t0 ... スキャン開始時刻 [s], rng ... 乱数生成器
    出力: 計測時刻ごとのセンサ座標系の点 (N,3) float32, 点ごとの相対時刻 (N,) float32, リング番号 (N,) uint16
    """
    period = 1.0 / SCAN_HZ
    col_t = np.arange(N_COLS) * period / N_COLS             # 各列の相対時刻
    pos, yaw = sensor_pose(t0 + col_t)                       # 各列でのセンサ姿勢（世界座標）
    az = 2 * np.pi * np.arange(N_COLS) / N_COLS              # センサに対する方位角
    el = np.deg2rad(np.linspace(*V_FOV_DEG, N_BEAMS))        # 仰角
    # 世界座標でのレイ方向 (列, 本数, 3)
    wa = (yaw + az)[:, None]
    d = np.stack([np.cos(el)[None] * np.cos(wa), np.cos(el)[None] * np.sin(wa),
                  np.broadcast_to(np.sin(el)[None], (N_COLS, N_BEAMS))], axis=-1)
    o = np.broadcast_to(pos[:, None, :], d.shape)  # 列ごとのレイ原点
    rays = np.concatenate([o, d], axis=-1).reshape(-1, 6).astype(np.float32)
    hit = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    valid = np.isfinite(hit) & (hit < MAX_RANGE_M)
    r = hit + rng.normal(0.0, RANGE_NOISE_M, hit.shape)
    pts_w = rays[:, :3] + rays[:, 3:] * r[:, None]
    # 各点をその計測時刻のセンサ座標系で表す（実機ドライバと同じく回転中の移動による歪みが残る＝deskew の試験になる）
    p_col = np.repeat(pos, N_BEAMS, axis=0)
    y_col = np.repeat(yaw, N_BEAMS)
    c, s = np.cos(y_col), np.sin(y_col)
    rel = pts_w - p_col
    pts_s = np.stack([c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1], rel[:, 2]], axis=-1)
    ts = np.repeat(col_t, N_BEAMS)
    ring = np.tile(np.arange(N_BEAMS), N_COLS)
    return pts_s[valid].astype(np.float32), ts[valid].astype(np.float32), ring[valid].astype(np.uint16)


def to_msg(ts_mod, pts, ts, ring, stamp_ns):
    """
    機能: 点群を velodyne_pointcloud と同じ配置の PointCloud2 にする
    入力: ts_mod ... 型ストア, pts (N,3), ts (N,), ring (N,), stamp_ns ... ヘッダ時刻 [ns]
    出力: sensor_msgs/msg/PointCloud2
    """
    m = ts_mod.types
    dtype = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "time"],
                      "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
                      "offsets": [0, 4, 8, 12, 16, 18], "itemsize": 22})
    arr = np.zeros(len(pts), dtype=dtype)
    arr["x"], arr["y"], arr["z"] = pts.T
    arr["intensity"], arr["ring"], arr["time"] = 100.0, ring, ts
    PF = m["sensor_msgs/msg/PointField"]
    fields = [PF(name=n, offset=o, datatype=dt, count=1) for n, o, dt in
              [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7), ("ring", 16, 4), ("time", 18, 7)]]
    hdr = m["std_msgs/msg/Header"](stamp=m["builtin_interfaces/msg/Time"](sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9),
                                   frame_id=FRAME_ID)
    return m["sensor_msgs/msg/PointCloud2"](header=hdr, height=1, width=len(pts), fields=fields, is_bigendian=False,
                                           point_step=22, row_step=22 * len(pts),
                                           data=np.frombuffer(arr.tobytes(), np.uint8), is_dense=True)


def header(ts_mod, stamp_ns, frame):
    """
    機能: std_msgs/Header を作る
    入力: ts_mod ... 型ストア, stamp_ns ... 時刻 [ns], frame ... フレーム名
    出力: std_msgs/msg/Header
    """
    m = ts_mod.types
    return m["std_msgs/msg/Header"](stamp=m["builtin_interfaces/msg/Time"](sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9),
                                    frame_id=frame)


def yaw_quat(ts_mod, yaw):
    """
    機能: ヨー角だけの四元数メッセージを作る
    入力: ts_mod ... 型ストア, yaw ... [rad]
    出力: geometry_msgs/msg/Quaternion
    """
    return ts_mod.types["geometry_msgs/msg/Quaternion"](x=0.0, y=0.0, z=float(np.sin(yaw / 2)), w=float(np.cos(yaw / 2)))


def pose_msg(ts_mod, stamp_ns, xyz, yaw):
    """
    機能: PoseStamped を作る
    入力: ts_mod ... 型ストア, stamp_ns ... 時刻 [ns], xyz ... 位置, yaw ... [rad]
    出力: geometry_msgs/msg/PoseStamped
    """
    m = ts_mod.types
    pose = m["geometry_msgs/msg/Pose"](position=m["geometry_msgs/msg/Point"](x=xyz[0], y=xyz[1], z=xyz[2]),
                                      orientation=yaw_quat(ts_mod, yaw))
    return m["geometry_msgs/msg/PoseStamped"](header=header(ts_mod, stamp_ns, MAP_FRAME), pose=pose)


def tf_msg(ts_mod, items):
    """
    機能: TFMessage を作る
    入力: ts_mod ... 型ストア, items ... [(時刻ns, 親, 子, xyz, yaw), ...]
    出力: tf2_msgs/msg/TFMessage
    """
    m = ts_mod.types
    trs = [m["geometry_msgs/msg/TransformStamped"](
        header=header(ts_mod, st, par), child_frame_id=ch,
        transform=m["geometry_msgs/msg/Transform"](translation=m["geometry_msgs/msg/Vector3"](x=xyz[0], y=xyz[1], z=xyz[2]),
                                                   rotation=yaw_quat(ts_mod, yaw)))
           for st, par, ch, xyz, yaw in items]
    return m["tf2_msgs/msg/TFMessage"](transforms=trs)


def main(bag_dir, gt_mesh_path):
    """
    機能: シーンを作り、全フレームをシミュレーションして bag と正解メッシュを保存する
    入力: bag_dir ... 出力 bag フォルダ, gt_mesh_path ... 正解メッシュの保存先
    出力: なし（ファイルを書き出す）
    """
    rng = np.random.default_rng(RANDOM_SEED)
    mesh = build_scene(rng)
    o3d.io.write_triangle_mesh(str(gt_mesh_path), mesh)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    ts_mod = get_typestore(Stores.ROS2_HUMBLE)
    msgtype = "sensor_msgs/msg/PointCloud2"
    with Writer(bag_dir) as writer:  # rosbags 0.9 系（PIN-SLAM が要求）の書式
        conn = writer.add_connection(TOPIC, msgtype, typestore=ts_mod)
        c_pose = writer.add_connection(POSE_TOPIC, "geometry_msgs/msg/PoseStamped", typestore=ts_mod)
        c_tf = writer.add_connection("/tf", "tf2_msgs/msg/TFMessage", typestore=ts_mod)
        c_tfs = writer.add_connection("/tf_static", "tf2_msgs/msg/TFMessage", typestore=ts_mod)
        t0_ns = START_SEC * 10**9
        writer.write(c_tfs, t0_ns, ts_mod.serialize_cdr(
            tf_msg(ts_mod, [(t0_ns, BODY_FRAME, FRAME_ID, (0.0, 0.0, SENSOR_HEIGHT_M), 0.0)]), "tf2_msgs/msg/TFMessage"))
        # 位置姿勢と /tf（base_link の map 上の姿勢）
        for tp in np.arange(POSE_PHASE_S, N_FRAMES / SCAN_HZ + 0.2, 1.0 / POSE_HZ):
            pos, yaw = sensor_pose(tp)
            stamp = t0_ns + int(tp * 1e9)
            xyz = (float(pos[0]), float(pos[1]), 0.0)
            writer.write(c_pose, stamp, ts_mod.serialize_cdr(pose_msg(ts_mod, stamp, xyz, float(yaw)), "geometry_msgs/msg/PoseStamped"))
            writer.write(c_tf, stamp, ts_mod.serialize_cdr(
                tf_msg(ts_mod, [(stamp, MAP_FRAME, BODY_FRAME, xyz, float(yaw))]), "tf2_msgs/msg/TFMessage"))
        for i in range(N_FRAMES):
            t0 = i / SCAN_HZ
            pts, ts, ring = simulate_scan(scene, t0, rng)
            stamp = t0_ns + int(t0 * 1e9)
            writer.write(conn, stamp, ts_mod.serialize_cdr(to_msg(ts_mod, pts, ts, ring, stamp), msgtype))
    print(f"{N_FRAMES} フレームを {bag_dir} に書き出しました（トピック {TOPIC}）")


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
