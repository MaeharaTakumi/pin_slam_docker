# PIN-SLAM 軽量 Docker イメージ（GPU 用）
# 公式の cu117.Dockerfile（Ubuntu20.04 + OpenCV ソースビルド）は使わず、PyTorch 公式イメージに pip で入れるだけの構成。
# ROS 2 は入れない（ros2 bag は rosbags ライブラリで直接読む）。

# ===================== パラメータ =====================
# 土台: PyTorch 2.7.1 + CUDA 12.8（Ubuntu 22.04, Python 3.11）
#   PIN-SLAM README は torch 2.5.1 を挙げるが、2.5.1+cu124 は sm_90 までしか持たず RTX 50 系（sm_120）で
#   "no kernel image is available" になる（2026-12-17 RTX 5080 で確認）。sm_120 を含むのは 2.7.0+cu128 以降
ARG BASE_IMAGE=pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime
# PIN-SLAM の取得元と固定するコミット（2026-12 時点の main。クラウドでの試走に使ったもの）
ARG PIN_SLAM_REPO=https://github.com/PRBonn/PIN_SLAM.git
ARG PIN_SLAM_COMMIT=e2b7fbf328e5fac1d638e217d70a69cbe9f30a52
# PIN-SLAM の置き場所
ARG PIN_SLAM_DIR=/opt/PIN_SLAM
# requirements.txt に加えて入れるもの（試走で分かった版の制約）
#   rosbags<0.10    : utils/point_cloud2.py が rosbags.typesys.types を使う（0.10 以降で削除され ImportError）
#   matplotlib<3.9  : slam_dataset.py が cm.get_cmap を使う（3.9 で削除され結果保存の最後に落ちる）
ARG EXTRA_PIP="rosbags<0.10 matplotlib<3.9 scipy"
# ====================================================

FROM ${BASE_IMAGE}
ARG PIN_SLAM_REPO
ARG PIN_SLAM_COMMIT
ARG PIN_SLAM_DIR
ARG EXTRA_PIP

ENV DEBIAN_FRONTEND=noninteractive

# Open3D のビューア（-v）と OpenGL/X11 に要るライブラリ
RUN apt-get update && apt-get install -y --no-install-recommends \
        git libgl1 libegl1 libgomp1 libglib2.0-0 \
        libx11-6 libxext6 libxrender1 libxrandr2 libxinerama1 libxcursor1 libxi6 libxxf86vm1 libxkbcommon0 \
        libusb-1.0-0 libudev1 \
    && rm -rf /var/lib/apt/lists/*

# PIN-SLAM を固定コミットで取得し、依存を入れる（torch は土台のものをそのまま使う）
RUN git clone ${PIN_SLAM_REPO} ${PIN_SLAM_DIR} \
    && git -C ${PIN_SLAM_DIR} checkout ${PIN_SLAM_COMMIT} \
    && python -m pip install --no-cache-dir -r ${PIN_SLAM_DIR}/requirements.txt ${EXTRA_PIP} \
    && python -c "import torch, open3d, gtsam, pypose, rosbags; print('torch', torch.__version__, 'open3d', open3d.__version__)"

# PIN-SLAM のソースの修正（内容は patches/patch_pin_slam.py の説明）。元の文字列が見つからなければビルドが止まる
COPY patches/patch_pin_slam.py /tmp/patch_pin_slam.py
RUN python /tmp/patch_pin_slam.py ${PIN_SLAM_DIR} && rm /tmp/patch_pin_slam.py \
    && git config --system --add safe.directory ${PIN_SLAM_DIR}
# ↑ run.sh はホストと同じ UID で動かすので、root 所有の PIN-SLAM で git が dubious ownership を出し、
#   pin_slam.py の git rev-parse HEAD（結果フォルダに記録）が失敗する。それを許す

# 比較の図（tools/compare_ground.py）の日本語用フォント
RUN apt-get update && apt-get install -y --no-install-recommends fonts-noto-cjk \
    && rm -rf /var/lib/apt/lists/* && rm -rf /tmp/matplotlib

ENV PIN_SLAM_DIR=${PIN_SLAM_DIR} \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics \
    MPLCONFIGDIR=/tmp/matplotlib \
    WANDB_MODE=disabled

WORKDIR /work
CMD ["bash"]
