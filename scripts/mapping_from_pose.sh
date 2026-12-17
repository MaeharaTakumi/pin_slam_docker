#!/bin/bash
# [コンテナ内] 既存の位置姿勢（/current_pose か /tf）で PIN-SLAM を地図化モードで回す
# 1) tools/bag_to_pinslam.py で点群 PLY と TUM 位置ファイルを作る  2) 位置推定なし・pgo なしで地図とメッシュを作る
# 使い方: scripts/mapping_from_pose.sh        （設定は下のパラメータか環境変数で）
set -eu

# ===================== パラメータ（環境変数で上書き可） =====================
BAG="${BAG:-/data/bag}"                                       # ros2 bag のフォルダ
CLOUD_TOPIC="${CLOUD_TOPIC:-/velodyne_points}"                # 点群トピック
POSE_SOURCE="${POSE_SOURCE:-pose}"                            # pose（PoseStamped）か tf
POSE_TOPIC="${POSE_TOPIC:-/current_pose}"                     # pose のときのトピック
EXTRINSIC_TF="${EXTRINSIC_TF:-}"                              # pose のとき: "base_link velodyne" のように指定すると /tf_static から外部パラメータを取る
EXTRINSIC="${EXTRINSIC:-}"                                    # pose のとき: "x y z qx qy qz qw" を直接指定（EXTRINSIC_TF と排他）
MAP_FRAME="${MAP_FRAME:-map}"                                 # tf のときの基準フレーム
LIDAR_FRAME="${LIDAR_FRAME:-}"                                # tf のときの LiDAR フレーム（空なら点群の frame_id）
TIME_OFFSET="${TIME_OFFSET:-0.0}"                             # 点群時刻の補正 [s]。PIN-SLAM はスキャン中央の位置を前提にするので、
                                                              # header.stamp がスキャン開始なら 1/(2*回転周波数)（10Hz なら 0.05）
CONVERTED="${CONVERTED:-/work/converted/${BAG_NAME:-bag}_${POSE_SOURCE}}"   # 変換結果の置き場所（BAG_NAME は run.sh が渡す bag フォルダ名）
CONFIG="${CONFIG:-/work/config/mapping_with_pose.yaml}"       # 地図化モードの設定ファイル（tracker 節なし）
OUT="${OUT:-/work/experiments}"                               # 結果の出力先
FLAGS="${FLAGS:--vsm}"                                        # GPU が無ければ -c を足す
EXTRA_CONVERT_ARGS="${EXTRA_CONVERT_ARGS:-}"                  # 変換スクリプトへの追加引数（例 --step 2 --relative）
RANGE="${RANGE:-}"                                            # 処理するフレーム範囲 "開始 終了 間隔"（空なら全部。変換は全部する）
# ==========================================================================

CONVERT_ARGS=(--cloud-topic "${CLOUD_TOPIC}" --pose-source "${POSE_SOURCE}" --time-offset "${TIME_OFFSET}")
if [ "${POSE_SOURCE}" = "pose" ]; then
    CONVERT_ARGS+=(--pose-topic "${POSE_TOPIC}")
    [ -n "${EXTRINSIC_TF}" ] && CONVERT_ARGS+=(--extrinsic-tf ${EXTRINSIC_TF})
    [ -n "${EXTRINSIC}" ] && CONVERT_ARGS+=(--extrinsic ${EXTRINSIC})
else
    CONVERT_ARGS+=(--map-frame "${MAP_FRAME}")
    [ -n "${LIDAR_FRAME}" ] && CONVERT_ARGS+=(--lidar-frame "${LIDAR_FRAME}")
fi

# 1) 変換（済んでいれば飛ばす。やり直すときは CONVERTED を消す）
if [ ! -f "${CONVERTED}/poses_tum.txt" ]; then
    python /work/tools/bag_to_pinslam.py "${BAG}" "${CONVERTED}" "${CONVERT_ARGS[@]}" ${EXTRA_CONVERT_ARGS}
fi

# 2) pose_path を書き込んだ実行用設定を作って地図化
RUN_CONFIG="${CONVERTED}/mapping_run.yaml"
sed "s#^\(\s*pose_path:\).*#\1 \"${CONVERTED}/poses_tum.txt\"#" "${CONFIG}" > "${RUN_CONFIG}"
RANGE_OPT=()
[ -n "${RANGE}" ] && RANGE_OPT=(--range ${RANGE})
cd "${PIN_SLAM_DIR}"
python pin_slam.py "${RUN_CONFIG}" -i "${CONVERTED}/pointclouds" -o "${OUT}" ${FLAGS} "${RANGE_OPT[@]}"
