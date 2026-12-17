#!/usr/bin/env python3
"""
ros2 bag の事前確認スクリプト
トピック一覧と、点群トピックごとに PIN-SLAM に関わる項目（点ごとの時刻フィールド、NaN の有無、
1スキャンの点数、周期、header.stamp がスキャンのどこに当たるか）、tf のフレームのつながりを表示する。

使い方: python bag_info.py <bagフォルダ> [--samples N]
"""
import argparse
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader

from bag_to_pinslam import INTENSITY_FIELDS, POINTFIELD_DTYPES, TIME_FIELDS, stamp_to_sec

# ===================== パラメータ =====================
CLOUD_TYPE = "sensor_msgs/msg/PointCloud2"   # 点群の型名
TF_TOPICS = ["/tf", "/tf_static"]             # tf のトピック
TF_SAMPLE_MSGS = 200                          # tf のつながりを調べるために読むメッセージ数
# ====================================================


def raw_fields(msg, names):
    """
    機能: PointCloud2 から指定フィールドを元の型のまま取り出す
    入力: msg ... PointCloud2, names ... フィールド名のリスト
    出力: numpy 構造化配列
    """
    fields = {f.name: f for f in msg.fields}
    names = [n for n in names if n in fields]
    dtype = np.dtype({"names": names,
                      "formats": [("<" if not msg.is_bigendian else ">") + POINTFIELD_DTYPES[fields[n].datatype] for n in names],
                      "offsets": [fields[n].offset for n in names], "itemsize": msg.point_step})
    return np.frombuffer(np.asarray(msg.data, dtype=np.uint8).tobytes(), dtype=dtype, count=msg.width * msg.height)


def describe_cloud(reader, conn, n_samples):
    """
    機能: 点群トピックの先頭数スキャンを調べて表示する
    入力: reader ... AnyReader, conn ... 接続, n_samples ... 調べるスキャン数
    出力: なし（表示）
    """
    stamps, counts, nans = [], [], []
    for k, (c, _, raw) in enumerate(reader.messages(connections=[conn])):
        if k >= n_samples:
            break
        msg = reader.deserialize(raw, c.msgtype)
        if k == 0:
            print(f"    frame_id: {msg.header.frame_id}, 点の並び: height={msg.height} width={msg.width}, is_dense={msg.is_dense}")
            print("    フィールド: " + ", ".join(f"{f.name}({POINTFIELD_DTYPES.get(f.datatype, f.datatype)}@{f.offset})" for f in msg.fields))
            t_name = next((n for n in TIME_FIELDS if n in [f.name for f in msg.fields]), None)
            i_name = next((n for n in INTENSITY_FIELDS if n in [f.name for f in msg.fields]), None)
            print(f"    点ごとの時刻: {t_name or 'なし（deskew は点数から推測か無効）'} / 強度: {i_name or 'なし'}")
            if t_name:
                tt = raw_fields(msg, [t_name])[t_name].astype(np.float64)
                hs = stamp_to_sec(msg.header.stamp)
                span = tt.max() - tt.min()
                print(f"    時刻フィールドの範囲: {tt.min():.6f} 〜 {tt.max():.6f}（幅 {span * 1e3:.1f} ms）")
                if tt.min() > 1e8 or tt.min() < 0:
                    # 絶対時刻（秒）か、負の値を含む = header.stamp からの相対時刻（velodyne ドライバなど）
                    ref = hs if tt.min() > 1e8 else 0.0
                    pos = (ref - tt.min()) / span if span > 0 else float("nan")
                    kind = "絶対時刻" if tt.min() > 1e8 else "header.stamp からの相対時刻（負の値を含む）"
                    print(f"    時刻フィールドは{kind}。header.stamp はスキャン内の位置 {pos:.2f}（0=開始, 1=終了）"
                          f"→ 中央に合わせる TIME_OFFSET ≈ {(0.5 - pos) * span:+.3f} s"
                          "（位置姿勢がスキャンごとに同じ stamp で推定されたものなら 0 の方が合うことがある）")
                else:
                    print("    時刻フィールドは相対値。header.stamp がスキャンの開始か終了かはドライバの仕様で確認"
                          f"（開始なら TIME_OFFSET=+{span / 2:.3f}, 終了なら -{span / 2:.3f}）")
        xyz = raw_fields(msg, ["x", "y", "z"])
        nan = ~np.isfinite(np.stack([xyz["x"], xyz["y"], xyz["z"]], axis=1)).all(axis=1)
        stamps.append(stamp_to_sec(msg.header.stamp))
        counts.append(len(xyz))
        nans.append(int(nan.sum()))
    dt = np.diff(stamps)
    print(f"    先頭 {len(counts)} スキャン: 点数 平均 {np.mean(counts):.0f}, NaN 点 平均 {np.mean(nans):.0f}"
          + (f", 周期 平均 {dt.mean() * 1e3:.1f} ms" if len(dt) else ""))
    if np.sum(nans):
        print("    ※ NaN を含む: PIN-SLAM の rosbag 読み込みは NaN 点を消すが時刻は消さず、deskew で長さが合わず落ちうる。"
              "mapping_from_pose.sh（変換で両方消す）を使うか deskew を切る")


def describe_tf(reader):
    """
    機能: /tf と /tf_static に出てくる 親→子 の組を表示する
    入力: reader ... AnyReader
    出力: なし（表示）
    """
    pairs = {}
    conns = [c for c in reader.connections if c.topic in TF_TOPICS]
    for k, (c, _, raw) in enumerate(reader.messages(connections=conns)):
        if k >= TF_SAMPLE_MSGS:
            break
        for tr in reader.deserialize(raw, c.msgtype).transforms:
            pairs[(tr.header.frame_id, tr.child_frame_id)] = c.topic
    for (par, ch), topic in sorted(pairs.items()):
        print(f"    {par} → {ch}  ({topic})")


def main():
    """
    機能: bag の中身を調べて表示する
    入力: なし（コマンドライン引数）
    出力: なし
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--samples", type=int, default=20, help="点群トピックで調べる先頭スキャン数")
    args = ap.parse_args()
    with AnyReader([args.bag]) as reader:
        print(f"長さ {reader.duration * 1e-9:.1f} s, メッセージ {reader.message_count}")
        for topic, info in sorted(reader.topics.items()):
            print(f"  {topic}  [{info.msgtype}]  {info.msgcount} 件")
        for conn in reader.connections:
            if conn.msgtype == CLOUD_TYPE:
                print(f"\n点群 {conn.topic}:")
                describe_cloud(reader, conn, args.samples)
        if any(c.topic in TF_TOPICS for c in reader.connections):
            print("\ntf のつながり（先頭のメッセージから）:")
            describe_tf(reader)


if __name__ == "__main__":
    main()
