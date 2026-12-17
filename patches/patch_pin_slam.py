#!/usr/bin/env python3
"""
PIN-SLAM のソースに当てる修正（Dockerfile のビルド中に1回だけ実行する）

1. utils/point_cloud2.py: rosbag 読み込みで NaN の点を消すとき、点ごとの時刻も同じ行を消す
   元のままだと点と時刻の長さが合わなくなる。その後の間引き（slam_dataset.py の cur_point_ts_torch[idx]）は
   落ちずに通るので、NaN を含む点群（velodyne ドライバの organized cloud など）では時刻がずれたまま deskew される。

使い方: python patch_pin_slam.py <PIN-SLAM のフォルダ>
置き換える元の文字列が見つからなければ（PIN-SLAM 側が変わったら）止まる。
"""
import sys
from pathlib import Path

# ===================== パラメータ =====================
# (ファイル, 元の文字列, 置き換え後)
PATCHES = [
    ("utils/point_cloud2.py",
     """    points = points[~np.any(np.isnan(points), axis=1)]

    if t_field:
        timestamps = points_structured[t_field].astype(np.float64)
""",
     """    valid = ~np.any(np.isnan(points), axis=1)  # [patch_pin_slam] 時刻も同じ点を消す
    points = points[valid]

    if t_field:
        timestamps = points_structured[t_field].astype(np.float64)[valid]
"""),
]
# ====================================================


def main():
    """
    機能: PATCHES を順に当てる
    入力: なし（コマンドライン引数に PIN-SLAM のフォルダ）
    出力: なし（ファイルを書き換える）
    """
    root = Path(sys.argv[1])
    for rel, old, new in PATCHES:
        path = root / rel
        text = path.read_text()
        if text.count(old) != 1:
            raise SystemExit(f"{rel}: 置き換える箇所が {text.count(old)} 個（1 個のはず）。PIN-SLAM のコミットを確かめる")
        path.write_text(text.replace(old, new))
        print(f"patched {rel}")


if __name__ == "__main__":
    main()
