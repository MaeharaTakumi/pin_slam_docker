#!/bin/bash
# PIN-SLAM の Docker イメージをビルドする
# 使い方: ./build.sh
set -eu

# ===================== パラメータ =====================
IMAGE="pinslam_maehara:latest"                       # イメージ名
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"          # このリポジトリの場所
# ====================================================

docker build -t "${IMAGE}" -f "${SCRIPT_DIR}/Dockerfile" "${SCRIPT_DIR}"
echo "ビルド完了: ${IMAGE}"
