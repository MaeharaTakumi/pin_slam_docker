#!/bin/bash
# [コンテナ内] 保存済みの PIN 地図から解像度を変えてメッシュを作り直す（vis_pin_map.py）
# 使い方: scripts/remesh.sh <結果フォルダ> [解像度m] [mesh_min_nn]
# 注意: メッシュ保存の後にビューアが開く（画面がないと止まるので Ctrl+C で抜けてよい。メッシュは保存済み）
set -eu

# ===================== パラメータ =====================
RESULT="$1"                          # pin_slam.py の結果フォルダ（experiments/...）
RES_M="${2:-0.1}"                    # マーチングキューブの解像度 [m]
MIN_NN="${3:-8}"                     # 小さいほど穴が減るが推測の面が増える（6〜15）
CROP_PLY="${CROP_PLY:-neural_points.ply}"   # map/ 内の点群。範囲を切りたいときは切り抜いた ply を置いて指定
# ====================================================

OUT_NAME="mesh_$(python -c "print(int(round(${RES_M}*100)))")cm_nn${MIN_NN}.ply"
cd "${PIN_SLAM_DIR}"
python vis_pin_map.py "${RESULT}" -m "${RES_M}" -c "${CROP_PLY}" -o "${OUT_NAME}" -n "${MIN_NN}"
