#!/bin/bash
# [コンテナ内] ros2 bag を直接読んで PIN-SLAM の SLAM モードで地図とメッシュを作る
# 使い方: scripts/slam_from_bag.sh            （設定は下のパラメータか環境変数で）
set -eu

# ===================== パラメータ（環境変数で上書き可） =====================
BAG="${BAG:-/data/bag}"                                  # ros2 bag のフォルダ
TOPIC="${TOPIC:-}"                                       # 点群トピック（空なら PointCloud2 が1本のときに自動選択）
CONFIG="${CONFIG:-/work/config/slam_outdoor.yaml}"       # 設定ファイル
OUT="${OUT:-/work/experiments}"                          # 結果の出力先
FLAGS="${FLAGS:--vsm}"                                   # -v ビューア, -s 地図保存, -m メッシュ保存（GPU が無ければ -c を足す）
RANGE="${RANGE:-}"                                       # 処理するフレーム範囲 "開始 終了 間隔"（空なら全部）
# ==========================================================================

RANGE_OPT=()
[ -n "${RANGE}" ] && RANGE_OPT=(--range ${RANGE})
cd "${PIN_SLAM_DIR}"
python pin_slam.py "${CONFIG}" rosbag ${TOPIC} -i "${BAG}" -o "${OUT}" -d ${FLAGS} "${RANGE_OPT[@]}"
