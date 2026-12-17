# pin_slam_docker

[PIN-SLAM](https://github.com/PRBonn/PIN_SLAM)（PRBonn）で ros2 bag から点群地図とメッシュを作るための軽量 Docker 一式。

- 土台は PyTorch 公式イメージ（torch 2.7.1 + CUDA 12.8、Ubuntu 22.04、Python 3.11）。公式の `cu117.Dockerfile`（Ubuntu 20.04 + OpenCV ソースビルド）は使わない
  - PIN-SLAM の README は torch 2.5.1 を挙げるが、2.5.1+cu124 は sm_90 までしか持たず、RTX 50 系（sm_120）では `no kernel image is available` で動かない（RTX 5080 で確認）
- ROS 2 は入れない。ros2 bag は `rosbags` ライブラリで直接読む
- ビューア（`-v`）用に X11 を、GPU 用に `--gpus all` を渡す
- 2通りの作り方を用意
  - **A. SLAM モード**: bag をそのまま読み、PIN-SLAM が位置推定とループ閉じ込みもする
  - **B. 地図化モード**: 既存の位置姿勢（`/current_pose` か `/tf` の map → LiDAR）を与え、PIN-SLAM は位置推定をせず地図化だけする

## 構成

| パス | 中身 |
|---|---|
| `Dockerfile` | イメージ定義（PIN-SLAM は固定コミットで取得し、`patches/` の修正を当てる） |
| `patches/patch_pin_slam.py` | PIN-SLAM の修正（rosbag 読み込みで NaN の点を消すとき点ごとの時刻も消す） |
| `build.sh` | イメージ `pinslam_maehara:latest` をビルド |
| `run.sh` | コンテナ起動（GPU・X11・bag と比較用メッシュの読み取り専用マウント） |
| `config/slam_outdoor.yaml` | A 用の設定（公式 `run.yaml` ベース） |
| `config/mapping_with_pose.yaml` | B 用の設定（`tracker` 節なし → 位置推定なし、pgo なし） |
| `scripts/slam_from_bag.sh` | [コンテナ内] A を実行 |
| `scripts/mapping_from_pose.sh` | [コンテナ内] 変換してから B を実行 |
| `scripts/remesh.sh` | [コンテナ内] 保存した地図から解像度を変えてメッシュを作り直す |
| `tools/bag_info.py` | bag の事前確認（トピック、点ごとの時刻、NaN、tf のつながり） |
| `tools/compare_pose_tf.py` | PoseStamped と tf の map → LiDAR を同じ時刻で比べる（同じ姿勢か、取付の差か） |
| `tools/pose_vs_icp.py` | PoseStamped の相対運動を点群どうしの ICP と比べ、どのフレーム（LiDAR か base_link か）の姿勢かを推定する |
| `tools/bag_to_pinslam.py` | bag → 点群 PLY 連番 + TUM 位置ファイル（B の前処理） |
| `tools/compare_ground.py` | メッシュを別の地図（nvblox など）の床面メッシュと比べる（ICP で位置合わせ、鉛直方向の高さの差、図） |
| `tools/compare_traj.py` | tf・PoseStamped・PIN-SLAM の SLAM の軌跡を重ねて比べる（図） |
| `test/make_synth_bag.py`, `test/eval_synth.py` | 動作確認用の合成 bag 生成と評価 |

コンテナ内では、このリポジトリが `/work`、bag が `/data/bag`（読み取り専用）、比較用のメッシュのフォルダ（`REF_DIR`、既定 `~/Documents/ply`）が `/ref`（読み取り専用）、PIN-SLAM が `/opt/PIN_SLAM` に見える。
結果は `experiments/`、B の変換結果は `converted/` に出る（どちらも git 管理外）。

## 前提

- NVIDIA ドライバ（CUDA 12.8 が動く版、目安 570 以降。595 で確認）と NVIDIA Container Toolkit
- ビューアを使うなら X11 のデスクトップ上で実行（`run.sh` が `xhost +SI:localuser:<自分>` を実行する）

## 使い方

```bash
# 置き場所（PC の Docker フォルダの下）
cd ~/Documents/Research/Docker && git clone git@github.com:MaeharaTakumi/pin_slam_docker.git pin_slam && cd pin_slam

# ビルド（イメージ約 10 GB。土台の取得を除けば数分）
./build.sh

# 0. bag の確認（点群トピック名、点ごとの時刻の有無、header.stamp の位置、tf のつながり）
./run.sh python tools/bag_info.py /data/bag
# PoseStamped がどのフレームの姿勢か（tf と比べる / 点群の ICP と比べる）
./run.sh python tools/compare_pose_tf.py /data/bag --pose-topic /current_pose
./run.sh python tools/pose_vs_icp.py /data/bag --pose-topic /current_pose --gap 20 --pairs 400
```

bag は `run.sh` の `BAG_DIR` が既定（`02_YC3_6_outside_20261112`）。別の bag は `BAG_DIR=/path/to/bag ./run.sh ...` で切り替える。
コンテナ内のスクリプトの設定は、各スクリプト上部のパラメータか、`./run.sh env 名前=値 ... scripts/...` で渡す。
同時に2つ以上動かすときは `CONTAINER_NAME=別の名前 ./run.sh ...`（既定 `pin_slam`）。

**`FLAGS` の `-v`（ビューア）を付けると、pin_slam.py は結果を保存した後も終わらない**（ビューアへ送り続ける `while True`。ウィンドウを閉じても止まらないので Ctrl+C）。
メッシュと地図は保存済みなので止めてよい。見ている人がいない長い実行は `FLAGS=-sm` にする。

### A. SLAM モード（bag をそのまま）

```bash
./run.sh env TOPIC=/velodyne_points FLAGS=-sm scripts/slam_from_bag.sh
# 範囲を絞って試す: ./run.sh env TOPIC=/velodyne_points RANGE="0 300 1" scripts/slam_from_bag.sh
```

### B. 地図化モード（既存の位置姿勢を使う）

02_YC3_6_outside_20261112 の場合（2026-12-17 に確かめた値）:

```bash
# /current_pose（= LiDAR の姿勢。外部パラメータなし）
./run.sh env CLOUD_TOPIC=/velodyne_points POSE_SOURCE=pose POSE_TOPIC=/current_pose TIME_OFFSET=0.0 FLAGS=-sm \
    scripts/mapping_from_pose.sh

# bag の /tf の map → velodyne（nvblox のメッシュと同じ位置姿勢）
./run.sh env CLOUD_TOPIC=/velodyne_points POSE_SOURCE=tf MAP_FRAME=map LIDAR_FRAME=velodyne TIME_OFFSET=0.0 FLAGS=-sm \
    scripts/mapping_from_pose.sh
```

ほかの bag で:

- PoseStamped が base_link など LiDAR 以外の姿勢なら、外部パラメータ（姿勢の基準 → LiDAR）を `EXTRINSIC_TF="base_link velodyne"`（bag の `/tf_static` から）か `EXTRINSIC="x y z qx qy qz qw"` で渡す。LiDAR の姿勢なら両方空（単位行列）。どちらかは `compare_pose_tf.py`・`pose_vs_icp.py` で確かめる
- `TIME_OFFSET`: PIN-SLAM の deskew はフレームの位置姿勢を**スキャン中央**の時刻のものとして扱う。位置姿勢を補間で引くとき、点群の `header.stamp` に足す値
  - 位置姿勢がスキャンごとに点群と同じ stamp で推定されたもの（02_YC3_6 の `/current_pose`・`/tf` は点群の stamp と全件一致）なら `0`
  - 時刻が別の位置姿勢（オドメトリなど）を補間するなら、`bag_info.py` が出す目安（header.stamp がスキャンの開始なら `+1/(2×回転周波数)`、終了なら `−1/(2×回転周波数)`）
- 地図座標が原点から遠い（数百 m 以上）ときは `EXTRA_CONVERT_ARGS="--relative"` で最初のフレームを原点にする（PIN-SLAM は float32 で計算する）
- 変換は1回だけ行い `converted/<bag名>_<pose|tf>/` に残る。やり直すときはそのフォルダを消す。点群 PLY は bag の 8 割ほどの容量（02_YC3_6 で 7.2 GB、変換 1 分弱）
- 範囲を絞るときは `RANGE="開始 終了 間隔"`（変換は全部する）

### メッシュの作り直し

```bash
./run.sh scripts/remesh.sh experiments/<結果フォルダ> 0.1 8   # 解像度 0.1 m、mesh_min_nn 8
```

メッシュは `<結果フォルダ>/mesh/` に保存され、その後ビューアが開く（閉じれば終わる）。

### nvblox など別の地図と比べる

```bash
# 床面: B（/tf）のように同じ座標系なら位置合わせなし
./run.sh python tools/compare_ground.py --mesh experiments/<結果>/mesh/mesh_12cm.ply \
    --ref /ref/02_YC3_6_outside_20261112_ground_simplified.ply --out experiments/<結果>/compare_nvblox_ground
# 座標系が違う（A、B の /current_pose）なら、相手の全体メッシュに ICP で合わせる（初期値は bag の /current_pose と /tf の最初の組）
./run.sh python tools/compare_ground.py --mesh experiments/<結果>/mesh/mesh_12cm.ply \
    --ref /ref/02_YC3_6_outside_20261112_ground_simplified.ply --align-to /ref/02_YC3_6_outside_20261112.ply \
    --init-from-bag /data/bag --out experiments/<結果>/compare_nvblox_ground
# 軌跡（基準は tf）
./run.sh python tools/compare_traj.py /data/bag --slam experiments/<A の結果>/slam_poses_tum.txt --out experiments/<A の結果>/compare_traj
```

`compare_ground.py` は床面の上に 0.25 m 間隔相当の点を取り、各点を通る鉛直線とメッシュの交点のうち床面に一番近いものとの高さの差 dz を測る（±0.5 m に無ければ「面なし」）。
`summary.json` と `ground_dz.png`（上から見た dz と分布）を出す。

## 出力

`experiments/<名前>_<日時>/`

- `mesh/mesh_XXcm.ply` … メッシュ（`-m`。解像度は設定の `mc_res_m` × 0.6 = 12 cm）
- `map/neural_points.ply`、`model/pin_map.pth` … PIN 地図（`-s`、再メッシュに使う）
- `slam_poses_tum.txt`、`odom_poses_tum.txt` … 推定軌跡（A のみ。rosbag 読み込みでは時刻の欄はフレーム番号 × 0.1 s）

座標系: A は**最初のフレームの LiDAR 座標**が原点。B は与えた位置姿勢の座標（`map`、`--relative` なら最初のフレーム）。
**02_YC3_6 では `/current_pose` と `/tf` の map は別の座標系**（下の「確認したこと」）。nvblox のメッシュ（`02_YC3_6_outside_20261112*.ply`）は `/tf` の座標系にあるので、そのまま重なるのは B（`/tf`）だけ。

## 確認したこと（2026-12-17、PC: RTX 5080・ドライバ 595）

### ビルド・起動・ビューア

- torch 2.5.1+cu124 の土台は RTX 5080 で `no kernel image is available`（対応は sm_50〜sm_90）。土台を torch 2.7.1+cu128（sm_120 を含む）に替えてビルドでき、コンテナ内で GPU の計算が通った
- `run.sh` の X11 受け渡しで Open3D のウィンドウも PIN-SLAM のビューア（`📍 PIN-SLAM Viewer`）も出て、神経点の地図が描かれた（画面ロック中だったため、ウィンドウの中身を取り込んで確認）
- ホストと同じ UID で動かすと、root 所有の `/opt/PIN_SLAM` で git が dubious ownership を出し、pin_slam.py の `git rev-parse HEAD` で落ちた → Dockerfile で `safe.directory`

### bag（02_YC3_6_outside_20261112、24 分 23 秒）

- `/velodyne_points` 29,020 個（VLP-16、20 Hz、912 × 16、frame `velodyne`）。点ごとの時刻 `time` は header.stamp からの相対で −49.1〜+1.3 ms（header.stamp はスキャンの終わり）。NaN の点が1スキャン平均 1,545 点
- `/current_pose` 28,855 個、`/tf`（map → velodyne だけ）29,020 個。`/tf_static` も base_link も無い。どちらの stamp も点群の stamp と全件一致
- 元の録画（2026-11-12、`YC3_6_outside_20261112`）は `/current_pose` と点群だけで、`/tf` は後から足されたもの（metadata の QoS が録画した他のトピックと違う）
- **`/current_pose` と `/tf` は別の推定値で、map の座標系も違う**: `/current_pose` は原点・姿勢 0 から始まり、`/tf` は (−13.7, 6.0, −0.4) m・yaw −173° から始まる。剛体で重ねても位置の差は中央値 0.56 m・最大 1.8 m、経路長は 926 m と 992 m
- **`/current_pose` は LiDAR（velodyne）の姿勢**:
  - `pose_vs_icp.py`（400 組、0.5 m ずつ離れた点群の ICP と比べる）で推定した取付（`/current_pose` のフレーム → LiDAR）は回転 roll 0.5°・pitch 0.6°・yaw −0.4°、水平 x −0.5 cm・y 0.0 cm（95% 区間 ±3〜6 cm）。進む向きも両方 +x
  - 上下のずれ（z）は、ほぼ yaw しか回らない走行では決まらない（95% 区間 −0.1〜+1.1 m）。代わりに、同じ日の地図 `点群地図作成YC/YC3_6_outside_20261112.pcd`（`/current_pose` と同じ座標系）に、各点群を `/current_pose` で（LiDAR の姿勢として）置いて ICP で合わせると、上下の補正は 0.01〜0.17 m だった。base_link の姿勢なら LiDAR の高さ（地面から約 1.3〜1.5 m）だけずれるはず
  - なので外部パラメータは不要（`EXTRINSIC_TF`・`EXTRINSIC` は空）
- 位置姿勢はどちらも1フレーム（0.05 s）ごとにがたつく: 位置の2階差分の標準偏差は `/tf` 約 30 mm・`/current_pose` 約 25 mm、1フレームの回転の変化の標準偏差は 0.2〜0.4°（速さの中央値 0.6 m/s、1フレームで約 3 cm 進む）
- PIN-SLAM の rosbag 読み込み（A）は NaN の点を消すが時刻は消さず、その後の間引き（`cur_point_ts_torch[idx]`）で**落ちずに点と時刻がずれたまま deskew される**（README の以前の「落ちうる」は誤り）。`patches/patch_pin_slam.py` で直した

### 実行（GPU、ビューアなし `-sm`）

| | 位置姿勢 | 時間 | 1フレーム | メッシュ（12 cm） | 神経点 |
|---|---|---|---|---|---|
| B | `/current_pose`（29,011 フレーム） | 42 分 ※ | 76 ms | 頂点 1,895 万・面 3,483 万（1.4 GB） | 109 万 |
| B | `/tf`（29,020 フレーム） | 33 分 ※ | 60 ms | 頂点 1,722 万・面 3,134 万（1.3 GB） | 100 万 |
| A | PIN-SLAM（29,020 フレーム、ループ閉じ込み 32 回） | 60 分 ※ | 116 ms | 頂点 2,229 万・面 4,170 万（1.6 GB） | 96 万 |

※ 他の実行と同時に走らせた時間: B `/current_pose` はほぼ全体が A の1回目と、B `/tf` は最初の 18 分が A の1回目と、A は後半が下の最大距離の試しと同時。GPU のメモリは PIN-SLAM 1つで約 1.5〜2.3 GB（ビューア付きは +0.45 GB）。
A の1回目は 20,898 フレーム（72%）で、外から `docker stop` されて止まった（同じ時に既存の nvblox コンテナも止まった。止めたのはこの作業のコマンドではない）。2回目が上の表。

### 軌跡（`compare_traj.py`、剛体で `/tf` に重ねた位置の差）

| 軌跡 | RMSE | 中央値 | 最大 | 経路長 |
|---|---|---|---|---|
| `/tf`（基準、nvblox と同じ） | − | − | − | 992 m |
| `/current_pose` | 0.74 m | 0.56 m | 1.83 m | 926 m |
| A SLAM（ループ閉じ込み後） | 0.74 m | 0.48 m | 1.78 m | 965 m |

`/current_pose` と A SLAM どうしは RMSE 0.62 m。どれもほかの2つと同じくらい離れていて、1つだけ外れているものは無い（真値が無いので、どれが正しいかは分からない）。
図: `experiments/slam_outdoor_2026-12-17_02-11-46/compare_traj/traj_compare.png`

### nvblox の床面（`~/Documents/ply/02_YC3_6_outside_20261112_ground_simplified.ply`）との比較

床面の上の 63,984 点で、鉛直線上の一番近い面との高さの差 dz（`compare_ground.py`）。

| 比べたメッシュ | 位置合わせ | 面あり | dz 中央値 | \|dz\| 中央値 | \|dz\| 90% | \|dz\| < 5 cm | 床の上の余分な面 |
|---|---|---|---|---|---|---|---|
| nvblox 全体メッシュ（床面の元。手順の確認） | なし | 98% | −0.2 cm | 0.6 cm | 2.4 cm | 97% | 2% |
| B `/tf`（nvblox と同じ位置姿勢） | なし | 93% | +0.3 cm | 7.7 cm | 24.2 cm | 35% | 3% |
| B `/current_pose` | ICP（剛体） | 85% | −2.2 cm | 12.3 cm | 34.7 cm | 23% | 7% |
| A SLAM | ICP（剛体） | 90% | −1.9 cm | 13.2 cm | 33.4 cm | 20% | 6% |

- B `/tf` の差は場所ごとのまとまりがなく、数 m ごとに ±10〜20 cm の細かい凸凹（PIN-SLAM の床が波打つ）。泡のような余分な面（観測の少ない所に SDF が作る閉じた面）は床の上 0.5 m 以内で 3% だけ
- 3つを並べた図: `experiments/check_compare/ground_dz_three.png`（それぞれの図は各結果の `compare_nvblox_ground/ground_dz.png`）
- この比較は「`/tf` で作った nvblox の地図と合うか」で、正しさ（真値との差）ではない。`/tf` と同じ位置姿勢の B `/tf` が一番合うのは当然で、残る差は PIN-SLAM の面の作り方による
- B `/current_pose` は、それに加えて場所ごとにまとまった上下のずれ（南と北東が低い）がある。`/current_pose` と `/tf` の軌跡の高さの差（走行中に ±0.5 m 動く）と同じ傾向で、軌跡の違いが剛体の位置合わせでは消えないため。同じ所を2回通った所で床が2枚になる所もある（y = −20 m の断面）
- A SLAM も同じく場所ごとにまとまったずれがある（南が低く、中ほど y = 80〜170 m と東の枝の先が高い）。並び方は B `/current_pose` と違う。SLAM の地図は最初の LiDAR の座標なので `/current_pose` と同じ初期値から ICP したが、合わせるのに傾き 6.2° が要った（`/current_pose` は 1.3°）。軌跡どうしを重ねた変換（`compare_traj.py`）でも同じ 6° が出たので、ICP の失敗ではない。全体を一番よく重ねる向きが、走行の初めの向きと 5° ほど違うということで、`/current_pose` と `/tf` の間ではこれが 1.3° なので、SLAM が走行中に上下の向きをずらした可能性が高い（どこでずれたかは未確認）
- **最大距離を縮めると床の差が減る**（`/tf`、フレーム 4000〜7000、3つの設定で共通の床面の 20,850 点）:

  | 設定 | \|dz\| 中央値 | \|dz\| 90% | \|dz\| < 5 cm |
  |---|---|---|---|
  | `mapping_with_pose.yaml` のまま（`max_range_m` 60、deskew あり） | 5.2 cm | 21.5 cm | 49% |
  | deskew なし | 5.2 cm | 22.3 cm | 49% |
  | `max_range_m` 25 | 3.3 cm | 11.4 cm | 66% |

  deskew は関係なく、遠くの点が床を悪くしている。位置姿勢の回転のがたつき（0.2〜0.4°）は 40 m 先の地面で 14〜28 cm の高さの差になるので、それが原因と考えている（未検証）。nvblox の TSDF は距離の2乗に反比例する重みで近い点を重く平均するので影響を受けにくいと考えている（重みは nvblox の dev_log 10 で GitHub の public のソースから読んだもの。入っている版と同じかは未確認）。全フレームを 25 m で回したメッシュはまだ作っていない

## 未確認

- 全フレームを `max_range_m` 25 m 前後で回したときの床の差と、遠くの建物などの欠け
- `mesh_min_nn`（`remesh.sh`）を変えたときの余分な面と穴
- `/tf`（後から足された推定値）と `/current_pose` のどちらが正しいか（真値が無い）
- 公式デモデータでの動作

## 試走で分かった注意点

- **rosbags は 0.10 未満**が必要（PIN-SLAM の `utils/point_cloud2.py` が 0.10 で消えた `rosbags.typesys.types` を使う）。Dockerfile で固定済み
- **matplotlib は 3.9 未満**が必要（`cm.get_cmap` が 3.9 で消え、結果保存の最後で落ちる）。Dockerfile で固定済み
- PIN-SLAM の rosbag 読み込みの NaN と時刻のずれは `patches/patch_pin_slam.py` で直した（B の変換スクリプトも両方そろえて消す）
- `-v` を付けると pin_slam.py は保存後も終わらない（上の「使い方」）
- Open3D 0.19 の旧 API の `registration_icp` は、このメッシュ（頂点 2,000 万前後、間引き後 500 万点）で segfault することがあった（1 スレッドでも起き、落ちる段は毎回違う。原因は未確認）。`compare_ground.py` は tensor 版の `o3d.t.pipelines.registration.icp` に替えた（2 回とも同じ結果で最後まで通り、途中の段の値も旧 API と同じ）
- `-c`（CPU）では `vis_pin_map.py` が `.cuda()` を呼んで落ちる（GPU では問題なし）
- 平坦な地面と大きな壁だけの単純な場面では A の位置推定が進まなかった（合成データ、2026-12-16）。実環境では起きにくいが、開けた場所で軌跡が縮むときは B を使う

## 確認したこと（2026-12-16、GPU なしのクラウド）

公式デモ（KITTI 抜粋）の配布元にクラウドから接続できなかったため、`test/make_synth_bag.py` で作った合成 ros2 bag（VLP-16 相当、10 Hz、150 フレーム、点ごとの time あり、地面・建物・車・木、`/current_pose`・`/tf`・`/tf_static` 付き）で確認した。

- このイメージがクラウドでビルドでき、コンテナ内（CPU、`-c`）で A・B とも最後まで通り、メッシュが出た
- A（SLAM）: 1フレーム約 1.2 秒（CPU 4 コア）。水平の位置誤差は約 0.1 m だが、150 フレームで高さが約 2.6 m ずれた（16 本の合成データで上下方向の拘束が弱いためと推測、未解明）
- B（地図化）: メッシュの頂点と正解面の距離は中央値 2 cm、90% で 0.2 m。`pose`（外部パラメータを tf_static から）・`tf`（連鎖）とも同じ位置姿勢になった
- `vis_pin_map.py` での再メッシュ（0.2 m）は保存まで動いた。保存後にビューアを開くため、画面がない環境ではそこで止まる
