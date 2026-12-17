#!/bin/bash
# PIN-SLAM のコンテナを起動する（GPU・X11 ビューア・bag の読み取り専用マウント付き）
# 使い方: ./run.sh            → コンテナ内の bash
#         ./run.sh <コマンド>  → そのコマンドを実行して終了（例: ./run.sh scripts/slam_from_bag.sh）
set -eu

# ===================== パラメータ =====================
IMAGE="pinslam_maehara:latest"                       # イメージ名
CONTAINER_NAME="${CONTAINER_NAME:-pin_slam}"         # コンテナ名（同時に複数動かすときは環境変数で変える）
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"          # このリポジトリ（Docker/pin_slam）の場所 → /work
# 入力 bag（ros2 bag のフォルダ）。読み取り専用で /data/bag に見せる。環境変数 BAG_DIR で上書き可
BAG_DIR="${BAG_DIR:-/home/student/Documents/Research/実験データ/点群地図作成YC/rosbag/02_YC3_6_outside_20261112}"
CONTAINER_BAG="/data/bag"                            # コンテナ内の bag の場所
CONTAINER_WORK="/work"                               # コンテナ内のリポジトリの場所（結果は /work/experiments）
# 比べる相手のメッシュ（nvblox など）のフォルダ。あれば読み取り専用で /ref に見せる。環境変数 REF_DIR で上書き可
REF_DIR="${REF_DIR:-/home/student/Documents/ply}"
CONTAINER_REF="/ref"
# ====================================================

if [ ! -e "${BAG_DIR}" ]; then
    echo "bag が見つかりません: ${BAG_DIR}" >&2
    exit 1
fi
mkdir -p "${SCRIPT_DIR}/experiments" "${SCRIPT_DIR}/converted"

# ビューア用に、自分のユーザーからの X 接続を許可する（コンテナは同じ UID で動かす）
if [ -n "${DISPLAY:-}" ]; then
    xhost +SI:localuser:"$(id -un)" > /dev/null
else
    echo "DISPLAY が空なのでビューア(-v)は使えません" >&2
fi

REF_OPT=()
[ -d "${REF_DIR}" ] && REF_OPT=(-v "${REF_DIR}":"${CONTAINER_REF}":ro)

TTY_OPT="-i"
[ -t 0 ] && TTY_OPT="-it"

# 結果ファイルが root 所有にならないよう、ホストと同じ UID/GID で動かす
docker run ${TTY_OPT} --rm --name "${CONTAINER_NAME}" \
    --gpus all --ipc host \
    --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -e BAG_NAME="$(basename "${BAG_DIR}")" \
    -e DISPLAY="${DISPLAY:-}" -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "${BAG_DIR}":"${CONTAINER_BAG}":ro "${REF_OPT[@]}" \
    -v "${SCRIPT_DIR}":"${CONTAINER_WORK}" \
    -w "${CONTAINER_WORK}" \
    "${IMAGE}" "${@:-bash}"
