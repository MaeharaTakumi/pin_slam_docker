# pin_slam_docker

[PIN-SLAM](https://github.com/PRBonn/PIN_SLAM)（PRBonn）で ros2 bag から点群地図とメッシュを作るための軽量 Docker 一式。

- 土台は PyTorch 公式イメージ（torch 2.5.1 + CUDA 12.4、Ubuntu 22.04、Python 3.11）。公式の `cu117.Dockerfile`（Ubuntu 20.04 + OpenCV ソースビルド）は使わない
- ROS 2 は入れない。ros2 bag は `rosbags` ライブラリで直接読む
- ビューア（`-v`）用に X11 を、GPU 用に `--gpus all` を渡す
- 2通りの作り方を用意
  - **A. SLAM モード**: bag をそのまま読み、PIN-SLAM が位置推定とループ閉じ込みもする
  - **B. 地図化モード**: 既存の位置姿勢（`/current_pose` か `/tf` の map → LiDAR）を与え、PIN-SLAM は位置推定をせず地図化だけする

## 構成

| パス | 中身 |
|---|---|
| `Dockerfile` | イメージ定義（PIN-SLAM は固定コミットで取得） |
| `build.sh` | イメージ `pinslam_maehara:latest` をビルド |
| `run.sh` | コンテナ起動（GPU・X11・bag の読み取り専用マウント） |
| `config/slam_outdoor.yaml` | A 用の設定（公式 `run.yaml` ベース） |
| `config/mapping_with_pose.yaml` | B 用の設定（`tracker` 節なし → 位置推定なし、pgo なし） |
| `scripts/slam_from_bag.sh` | [コンテナ内] A を実行 |
| `scripts/mapping_from_pose.sh` | [コンテナ内] 変換してから B を実行 |
| `scripts/remesh.sh` | [コンテナ内] 保存した地図から解像度を変えてメッシュを作り直す |
| `tools/bag_info.py` | bag の事前確認（トピック、点ごとの時刻、NaN、tf のつながり） |
| `tools/bag_to_pinslam.py` | bag → 点群 PLY 連番 + TUM 位置ファイル（B の前処理） |
| `test/make_synth_bag.py`, `test/eval_synth.py` | 動作確認用の合成 bag 生成と評価 |

コンテナ内では、このリポジトリが `/work`、bag が `/data/bag`（読み取り専用）、PIN-SLAM が `/opt/PIN_SLAM` に見える。
結果は `experiments/`、B の変換結果は `converted/` に出る（どちらも git 管理外）。

## 前提

- NVIDIA ドライバ（CUDA 12.4 が動く版、目安 550 以降）と NVIDIA Container Toolkit
- ビューアを使うなら X11 のデスクトップ上で実行（`run.sh` が `xhost +SI:localuser:<自分>` を実行する）

## 使い方

```bash
# 置き場所（PC の Docker フォルダの下）
cd ~/Docker && git clone https://github.com/MaeharaTakumi/pin_slam_docker.git pin_slam && cd pin_slam

# ビルド（初回 10 分前後、イメージ約 13 GB）
./build.sh

# 0. bag の確認（点群トピック名、点ごとの時刻の有無、header.stamp の位置、tf のつながり）
./run.sh python tools/bag_info.py /data/bag
```

bag は `run.sh` の `BAG_DIR` が既定（`02_YC3_6_outside_20261112`）。別の bag は `BAG_DIR=/path/to/bag ./run.sh ...` で切り替える。
コンテナ内のスクリプトの設定は、各スクリプト上部のパラメータか、`./run.sh env 名前=値 ... scripts/...` で渡す。

### A. SLAM モード（bag をそのまま）

```bash
./run.sh env TOPIC=/velodyne_points scripts/slam_from_bag.sh
# 範囲を絞って試す: ./run.sh env TOPIC=/velodyne_points RANGE="0 300 1" scripts/slam_from_bag.sh
```

### B. 地図化モード（既存の位置姿勢を使う）

```bash
# /current_pose（base_link の姿勢）＋ /tf_static の base_link → velodyne を外部パラメータに使う
./run.sh env CLOUD_TOPIC=/velodyne_points POSE_SOURCE=pose POSE_TOPIC=/current_pose \
    EXTRINSIC_TF="base_link velodyne" TIME_OFFSET=0.05 scripts/mapping_from_pose.sh

# tf 付きの bag（YC3_6_outside_20261112_tf）なら map → velodyne の連鎖を tf から組む
BAG_DIR=/path/to/YC3_6_outside_20261112_tf ./run.sh env CLOUD_TOPIC=/velodyne_points POSE_SOURCE=tf \
    MAP_FRAME=map LIDAR_FRAME=velodyne TIME_OFFSET=0.05 scripts/mapping_from_pose.sh
```

- `/current_pose` が LiDAR そのものの姿勢なら `EXTRINSIC_TF` は空のまま（単位行列）。数値で渡すなら `EXTRINSIC="x y z qx qy qz qw"`
- `TIME_OFFSET`: PIN-SLAM の deskew はフレームの位置姿勢を**スキャン中央**の時刻のものとして扱う。点群の `header.stamp` がスキャン開始なら `+1/(2×回転周波数)`（10 Hz なら `0.05`）、終了なら `-0.05`。`bag_info.py` が目安を出す
- 地図座標が原点から遠い（数百 m 以上）ときは `EXTRA_CONVERT_ARGS="--relative"` で最初のフレームを原点にする（PIN-SLAM は float32 で計算する）
- 変換は1回だけ行い `converted/<bag名>_<pose|tf>/` に残る。やり直すときはそのフォルダを消す。点群 PLY は bag とほぼ同じ容量になる

### メッシュの作り直し

```bash
./run.sh scripts/remesh.sh experiments/<結果フォルダ> 0.1 8   # 解像度 0.1 m、mesh_min_nn 8
```

メッシュは `<結果フォルダ>/mesh/` に保存され、その後ビューアが開く（閉じれば終わる）。

## 出力

`experiments/<名前>_<日時>/`

- `mesh/mesh_XXcm.ply` … メッシュ（`-m`）
- `map/neural_points.ply`、`model/pin_map.pth` … PIN 地図（`-s`、再メッシュに使う）
- `slam_poses_tum.txt`、`odom_poses_tum.txt` … 推定軌跡（A のみ）

座標系: A は**最初のフレームの LiDAR 座標**が原点。B は与えた位置姿勢の座標（`map`、`--relative` なら最初のフレーム）なので、nvblox など map 座標の結果とそのまま重ねて比べられる。

## 確認したこと（2026-12-16、GPU なしのクラウド）

公式デモ（KITTI 抜粋）の配布元にクラウドから接続できなかったため、`test/make_synth_bag.py` で作った合成 ros2 bag（VLP-16 相当、10 Hz、150 フレーム、点ごとの time あり、地面・建物・車・木、`/current_pose`・`/tf`・`/tf_static` 付き）で確認した。

- このイメージがクラウドでビルドでき、コンテナ内（CPU、`-c`）で A・B とも最後まで通り、メッシュが出た
- A（SLAM）: 1フレーム約 1.2 秒（CPU 4 コア）。水平の位置誤差は約 0.1 m だが、150 フレームで高さが約 2.6 m ずれた（16 本の合成データで上下方向の拘束が弱いためと推測、未解明）
- B（地図化）: メッシュの頂点と正解面の距離は中央値 2 cm、90% で 0.2 m。`pose`（外部パラメータを tf_static から）・`tf`（連鎖）とも同じ位置姿勢になった
- `vis_pin_map.py` での再メッシュ（0.2 m）は保存まで動いた。保存後にビューアを開くため、画面がない環境ではそこで止まる

## 未確認（PC で確かめること）

- GPU（`--gpus all`）での実行、速度、`run.sh` の X11 受け渡しとビューア表示（クラウドには GPU と画面がない）
- 実際の bag（02_YC3_6_outside_20261112）のトピック名、点ごとの時刻のフィールド名と `header.stamp` の位置、`/current_pose` が base_link か LiDAR か
- 公式デモデータでの動作
- `--user` で動かしたときの書き込み権限（`experiments/`・`converted/` はホスト側で作ってから渡している）

## 試走で分かった注意点

- **rosbags は 0.10 未満**が必要（PIN-SLAM の `utils/point_cloud2.py` が 0.10 で消えた `rosbags.typesys.types` を使う）。Dockerfile で固定済み
- **matplotlib は 3.9 未満**が必要（`cm.get_cmap` が 3.9 で消え、結果保存の最後で落ちる）。Dockerfile で固定済み
- PIN-SLAM の rosbag 読み込みは NaN の点を消すが点ごとの時刻は消さないので、NaN を含む点群で deskew すると長さが合わず落ちうる。B の変換スクリプトは両方そろえて消す
- `-c`（CPU）では `vis_pin_map.py` が `.cuda()` を呼んで落ちる（GPU では問題なし）
- 平坦な地面と大きな壁だけの単純な場面では A の位置推定が進まなかった（合成データで確認）。実環境では起きにくいが、開けた場所で軌跡が縮むときは B を使う
