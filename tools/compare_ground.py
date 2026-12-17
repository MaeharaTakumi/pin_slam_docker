#!/usr/bin/env python3
"""
PIN-SLAM のメッシュを、別の地図（nvblox など）の床面メッシュと比べるスクリプト

1. 位置合わせ（--align-to を付けたとき）: PIN-SLAM のメッシュを、床面メッシュと同じ座標系の全体メッシュに ICP（点と面、粗→細）で剛体で合わせる。
   初期値は --init（x y z qx qy qz qw）か --init-from-bag（bag の最初の PoseStamped と同じ時刻の tf map → LiDAR から
   T_tf @ inv(T_pose)。PIN-SLAM の結果が PoseStamped の座標系か、最初の LiDAR の座標系のとき使える）。
2. 床面の比較: 床面メッシュ（--ref）の上に GRID_M 間隔相当の点を取り、各点を通る鉛直線と PIN-SLAM のメッシュの交点のうち
   床面に一番近いものとの高さの差 dz = z_PIN − z_ref を求める（±MAX_DZ_M 以内に交点が無ければ「面なし」）。
   あわせて、床面の MAX_DZ_M 上から下ろした光線が最初に当たる面が、その一番近い面より EXTRA_ABOVE_M 以上高い点を
   「床の上に余分な面がある」として数える（PIN-SLAM は観測の少ない所に泡のような面を作ることがある）。
3. 出力（--out）: summary.json（統計・変換行列）、ground_dz.png（上から見た dz と分布）

使い方の例:
  python compare_ground.py --mesh experiments/<結果>/mesh/mesh_12cm.ply --ref /ref/ground_simplified.ply \
      --align-to /ref/nvblox_full.ply --init-from-bag /data/bag --out experiments/<結果>/compare_nvblox
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d
from rosbags.highlevel import AnyReader

from bag_to_pinslam import TfTree, parse_extrinsic, stamp_to_sec, tf_to_matrix

# ===================== パラメータ =====================
ICP_VOXEL_M = 0.2                       # ICP 用に頂点を間引く間隔 [m]
ICP_STAGES_M = [3.0, 1.5, 0.6, 0.3]     # ICP の対応点の最大距離を粗→細に [m]
ICP_ITER = 60                           # 各段の反復回数
GRID_M = 0.25                           # 床面の比べる点の間隔の目安 [m]
MAX_DZ_M = 0.5                          # 床面の上下この範囲に交点が無い点は「面なし」[m]
EXTRA_ABOVE_M = 0.05                    # 最初に当たる面が一番近い面よりこれ以上高ければ「床の上に余分な面」[m]
SEED = 0                                # 床面の点の取り方の乱数の種
DZ_CLIP_M = 0.2                         # 図の色の範囲 ±[m]
TF_TOPICS = {"/tf": False, "/tf_static": True}
# ====================================================


def init_from_bag(bag, pose_topic, map_frame, lidar_frame):
    """
    機能: bag の最初の PoseStamped と同じ時刻の tf（map → LiDAR）から、PoseStamped の座標系 → tf の座標系の変換を求める
    入力: bag ... bag のフォルダ, pose_topic, map_frame, lidar_frame ... 名前
    出力: (4,4) numpy 配列
    """
    tf, first = TfTree(), None
    with AnyReader([Path(bag)]) as reader:
        conns = [c for c in reader.connections if c.topic in TF_TOPICS or c.topic == pose_topic]
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic in TF_TOPICS:
                tf.add(msg, TF_TOPICS[conn.topic])
            elif first is None:
                first = (stamp_to_sec(msg.header.stamp), tf_to_matrix(msg.pose.position, msg.pose.orientation))
    tf.finalize()
    T_tf = tf.lookup(map_frame, lidar_frame, first[0])
    return T_tf @ np.linalg.inv(first[1])


def to_icp_cloud(mesh):
    """
    機能: メッシュの頂点を間引いて法線付きの点群にする
    入力: mesh ... open3d TriangleMesh
    出力: open3d PointCloud
    """
    pc = o3d.geometry.PointCloud(mesh.vertices).voxel_down_sample(ICP_VOXEL_M)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=ICP_VOXEL_M * 3, max_nn=30))
    return pc


def align(mesh, target_mesh, T0):
    """
    機能: mesh を target_mesh に ICP で合わせる（粗→細）
    入力: mesh, target_mesh ... TriangleMesh, T0 ... 初期値 (4,4)
    出力: (T (4,4), 段ごとの [対応距離, fitness, rmse] のリスト)
    """
    # 旧 API の registration_icp は Open3D 0.19 でこの大きさの点群だと segfault することがある（1 スレッドでも、段は毎回ちがう）ので tensor 版を使う
    src = o3d.t.geometry.PointCloud.from_legacy(to_icp_cloud(mesh))
    dst = o3d.t.geometry.PointCloud.from_legacy(to_icp_cloud(target_mesh))
    treg = o3d.t.pipelines.registration
    T, log = T0, []
    for d in ICP_STAGES_M:
        kernel = treg.robust_kernel.RobustKernel(treg.robust_kernel.RobustKernelMethod.TukeyLoss, d)
        res = treg.icp(src, dst, d, o3d.core.Tensor(T), treg.TransformationEstimationPointToPlane(kernel),
                       treg.ICPConvergenceCriteria(max_iteration=ICP_ITER))
        T = res.transformation.numpy()
        log.append([d, float(res.fitness), float(res.inlier_rmse)])
        print(f"  ICP 対応距離 {d:.2f} m: fitness {res.fitness:.3f}, rmse {res.inlier_rmse:.3f} m")
    return T, log


def ground_dz(mesh, ref):
    """
    機能: 床面 ref の上の点を通る鉛直線と mesh の交点から、床面に一番近い面との高さの差と、床の上の余分な面の有無を求める
    入力: mesh ... 比べるメッシュ（位置合わせ済み）, ref ... 床面メッシュ
    出力: (xyz (N,3) 床面の点, dz (N,) 面なしは NaN, extra (N,) bool 床の上に余分な面がある)
    """
    n = max(int(ref.get_surface_area() / GRID_M ** 2), 1000)
    o3d.utility.random.seed(SEED)                   # 同じ床面なら毎回同じ点で比べる
    pts = np.asarray(ref.sample_points_uniformly(number_of_points=n, use_triangle_normal=False).points)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    rays = np.zeros((len(pts), 6), dtype=np.float32)
    rays[:, :3] = pts + [0.0, 0.0, MAX_DZ_M]      # 床面の MAX_DZ_M 上から真下へ
    rays[:, 5] = -1.0
    hits = scene.list_intersections(o3d.core.Tensor(rays))
    splits, t_hit = hits["ray_splits"].numpy(), hits["t_hit"].numpy()
    dz = np.full(len(pts), np.nan)
    extra = np.zeros(len(pts), dtype=bool)
    for k in range(len(pts)):
        h = MAX_DZ_M - t_hit[splits[k]:splits[k + 1]]    # 交点の高さ − 床面の高さ（上から順）
        h = h[np.abs(h) <= MAX_DZ_M]
        if len(h):
            dz[k] = h[np.argmin(np.abs(h))]
            extra[k] = h.max() - dz[k] >= EXTRA_ABOVE_M
    return pts, dz, extra


def summarize(dz, extra):
    """
    機能: dz の統計を辞書にする
    入力: dz ... (N,) 面なしは NaN, extra ... (N,) 床の上に余分な面がある
    出力: dict
    """
    v = dz[np.isfinite(dz)]
    a = np.abs(v)
    return {
        "n_points": int(len(dz)), "coverage": float(len(v) / len(dz)), "frac_extra_surface_above": float(extra.mean()),
        "dz_median_m": float(np.median(v)), "dz_mean_m": float(v.mean()), "dz_std_m": float(v.std()),
        "dz_p5_m": float(np.percentile(v, 5)), "dz_p95_m": float(np.percentile(v, 95)),
        "abs_dz_median_m": float(np.median(a)), "abs_dz_p90_m": float(np.percentile(a, 90)),
        "frac_abs_dz_lt_0.05": float((a < 0.05).mean()), "frac_abs_dz_lt_0.10": float((a < 0.10).mean()),
    }


def plot(pts, dz, stats, title, path):
    """
    機能: 上から見た dz の図と分布を描く
    入力: pts, dz ... ground_dz の出力, stats ... summarize の出力, title ... 図の題, path ... 出力先
    出力: なし
    """
    ok = np.isfinite(dz)
    span = np.ptp(pts[:, :2], axis=0)
    map_w = float(np.clip(8.0 * span[0] / max(span[1], 1e-6), 3.0, 12.0))   # 地図の縦横比に合わせた幅 [inch]
    fig, (ax, ah) = plt.subplots(1, 2, figsize=(map_w + 6.0, 9), gridspec_kw={"width_ratios": [map_w + 1.5, 4.5]})
    ax.scatter(pts[~ok, 0], pts[~ok, 1], s=1, c="0.75", label=f"面なし（|dz| > {MAX_DZ_M} m） {1 - stats['coverage']:.0%}")
    sc = ax.scatter(pts[ok, 0], pts[ok, 1], s=1, c=dz[ok], cmap="coolwarm", vmin=-DZ_CLIP_M, vmax=DZ_CLIP_M)
    fig.colorbar(sc, ax=ax, shrink=0.6, label="dz = 比べるメッシュ − 床面 [m]")
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="upper left", markerscale=8)
    fig.suptitle(title)
    v = dz[ok]
    ah.hist(np.clip(v, -MAX_DZ_M, MAX_DZ_M), bins=100, range=(-MAX_DZ_M, MAX_DZ_M), color="0.4")
    ah.axvline(stats["dz_median_m"], color="r", lw=1)
    ah.set_xlabel("dz [m]（床面に一番近い面）")
    ah.set_ylabel("点の数")
    ah.set_title(f"中央値 {stats['dz_median_m'] * 100:+.1f} cm, |dz| 中央値 {stats['abs_dz_median_m'] * 100:.1f} cm\n"
                 f"|dz|<5cm {stats['frac_abs_dz_lt_0.05']:.0%}, <10cm {stats['frac_abs_dz_lt_0.10']:.0%}, 面あり {stats['coverage']:.0%}\n"
                 f"床の上 {MAX_DZ_M} m 以内に余分な面 {stats['frac_extra_surface_above']:.0%}")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    """
    機能: 位置合わせして床面を比べ、結果を書き出す
    入力: なし（コマンドライン引数）
    出力: なし
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mesh", required=True, type=Path, help="PIN-SLAM のメッシュ")
    ap.add_argument("--ref", required=True, type=Path, help="比べる床面メッシュ")
    ap.add_argument("--align-to", type=Path, help="位置合わせに使う、床面と同じ座標系の全体メッシュ（無ければ合わせない）")
    ap.add_argument("--init", type=float, nargs=7, metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"), help="位置合わせの初期値")
    ap.add_argument("--init-from-bag", type=Path, help="初期値を bag の PoseStamped と tf から求める")
    ap.add_argument("--pose-topic", default="/current_pose")
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--lidar-frame", default="velodyne")
    ap.add_argument("--title", default=None, help="図の題（既定はメッシュのパス）")
    ap.add_argument("--out", required=True, type=Path, help="出力フォルダ")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]

    mesh = o3d.io.read_triangle_mesh(str(args.mesh))
    ref = o3d.io.read_triangle_mesh(str(args.ref))
    print(f"メッシュ {args.mesh}: 頂点 {len(mesh.vertices)}, 面 {len(mesh.triangles)}")
    T0 = parse_extrinsic(args.init)
    if args.init_from_bag:
        T0 = init_from_bag(args.init_from_bag, args.pose_topic, args.map_frame, args.lidar_frame)
    T, icp_log = T0, []
    if args.align_to:
        print(f"位置合わせ → {args.align_to}")
        T, icp_log = align(mesh, o3d.io.read_triangle_mesh(str(args.align_to)), T0)
    mesh.transform(T)
    pts, dz, extra = ground_dz(mesh, ref)
    stats = summarize(dz, extra)
    stats.update({"mesh": str(args.mesh), "ref": str(args.ref), "align_to": str(args.align_to) if args.align_to else None,
                  "T_init": T0.tolist(), "T_final": T.tolist(), "icp": icp_log,
                  "params": {"GRID_M": GRID_M, "MAX_DZ_M": MAX_DZ_M, "EXTRA_ABOVE_M": EXTRA_ABOVE_M}})
    (args.out / "summary.json").write_text(json.dumps(stats, indent=2, ensure_ascii=False))
    np.save(args.out / "ground_dz.npy", np.column_stack([pts, dz, extra]))
    plot(pts, dz, stats, args.title or str(args.mesh), args.out / "ground_dz.png")
    print(json.dumps({k: v for k, v in stats.items() if not k.startswith("T_") and k != "icp"}, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
