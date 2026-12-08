#!/usr/bin/env python3
"""
1 本の rosbag 内で「再生出力」と「当時の出力(*_recorded)」の位置姿勢差を評価する。

launch_autoware.sh を TOPIC_TYPE=output で実行すると、record_replay_<日時>/ に
/localization/... (再生出力) と /localization/..._recorded (入力 bag の当時出力) が両方入る。
本スクリプトは再生出力を基準 (reference) とし、_recorded (target) を header.stamp で
補間して差分を計算する。差分は基準の姿勢で表した車両座標系 (縦/横/高さ) で出す。

Usage:
    python3 compare_replay_vs_recorded.py --bag <record_replay_dir> [--output_dir DIR]
        [--pairs REF_TOPIC:TARGET_TOPIC ...] [--max_gap 0.2]
"""

import argparse
import csv
import os
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions  # noqa: E402
from rosidl_runtime_py.utilities import get_message  # noqa: E402
from scipy.spatial.transform import Rotation, Slerp  # noqa: E402

DEFAULT_TOPICS = [
    "/localization/kinematic_state",
    "/localization/pose_estimator/pose_with_covariance",
    "/localization/pose_twist_fusion_filter/biased_pose_with_covariance",
]

COMPONENTS = [
    ("longitudinal", "m"),
    ("lateral", "m"),
    ("vertical", "m"),
    ("error_2d", "m"),
    ("error_3d", "m"),
    ("roll", "deg"),
    ("pitch", "deg"),
    ("yaw", "deg"),
]


def resolve_bag_dir(path: str) -> str:
    p = Path(path).expanduser()
    if p.is_file():
        return str(p.parent)
    return str(p)


def extract_pose(msg):
    """Odometry / PoseWithCovarianceStamped / PoseStamped から Pose を取り出す。"""
    pose = msg.pose
    if hasattr(pose, "pose"):
        pose = pose.pose
    return pose


def read_poses(bag_dir: str, topics):
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=bag_dir, storage_id=""),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {t for t in topics if t in type_map}
    msg_types = {t: get_message(type_map[t]) for t in wanted}
    data = {t: [] for t in wanted}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic not in wanted:
            continue
        msg = deserialize_message(raw, msg_types[topic])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = extract_pose(msg)
        p, q = pose.position, pose.orientation
        data[topic].append((stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    out = {}
    for t, rows in data.items():
        if not rows:
            continue
        arr = np.array(rows, dtype=float)
        arr = arr[np.argsort(arr[:, 0])]
        _, idx = np.unique(arr[:, 0], return_index=True)  # 同一 stamp を除去
        out[t] = arr[idx]
    return out, set(type_map)


def compute_diff(ref: np.ndarray, tgt: np.ndarray, max_gap: float):
    t_ref, t_tgt = ref[:, 0], tgt[:, 0]
    in_range = (t_ref >= t_tgt[0]) & (t_ref <= t_tgt[-1])
    # 補間に使う target の前後サンプル間隔が max_gap を超える時刻は除外
    idx = np.clip(np.searchsorted(t_tgt, t_ref), 1, len(t_tgt) - 1)
    gap = t_tgt[idx] - t_tgt[idx - 1]
    valid = in_range & (gap <= max_gap)
    ref = ref[valid]
    if len(ref) == 0:
        return None
    t = ref[:, 0]

    tgt_pos = np.column_stack([np.interp(t, t_tgt, tgt[:, k]) for k in (1, 2, 3)])
    tgt_rot = Slerp(t_tgt, Rotation.from_quat(tgt[:, 4:8]))(t)
    ref_pos = ref[:, 1:4]
    ref_rot = Rotation.from_quat(ref[:, 4:8])

    d_vehicle = ref_rot.inv().apply(tgt_pos - ref_pos)  # recorded - replay in replay's base_link
    rel_rot = ref_rot.inv() * tgt_rot
    rpy = np.degrees(rel_rot.as_euler("xyz"))

    return {
        "stamp": t,
        "time": t - t[0],
        "ref_xy": ref_pos[:, :2],
        "tgt_xy": tgt_pos[:, :2],
        "longitudinal": d_vehicle[:, 0],
        "lateral": d_vehicle[:, 1],
        "vertical": d_vehicle[:, 2],
        "error_2d": np.hypot(d_vehicle[:, 0], d_vehicle[:, 1]),
        "error_3d": np.linalg.norm(d_vehicle, axis=1),
        "roll": rpy[:, 0],
        "pitch": rpy[:, 1],
        "yaw": rpy[:, 2],
    }


def stats(v: np.ndarray):
    return {
        "mean": float(np.mean(v)),
        "std": float(np.std(v)),
        "rms": float(np.sqrt(np.mean(v**2))),
        "abs_max": float(np.max(np.abs(v))),
        "abs_p95": float(np.percentile(np.abs(v), 95)),
    }


def slug(topic: str) -> str:
    return topic.strip("/").replace("/", "__")


def plot_timeseries(d, ref_topic, tgt_topic, path):
    fig, axes = plt.subplots(4, 2, figsize=(15, 13), sharex=True)
    for ax, (name, unit) in zip(axes.flat, COMPONENTS):
        ax.plot(d["time"], d[name], lw=1.0)
        ax.axhline(0, color="gray", lw=0.6)
        s = stats(d[name])
        ax.set_title(f"{name}  (mean {s['mean']:.4f}, rms {s['rms']:.4f}, |max| {s['abs_max']:.4f} {unit})", fontsize=10)
        ax.set_ylabel(f"[{unit}]")
        ax.grid(True, alpha=0.4)
    for ax in axes[-1]:
        ax.set_xlabel("time from start [s]")
    fig.suptitle(
        f"recorded - replay (vehicle frame of replay)\nref: {ref_topic}\ntarget: {tgt_topic}", fontsize=11
    )
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# 小さい誤差を細かく区切る色の境界 [m](ずれ始めが色で見えるように)
ERROR_BINS = [0.0, 0.05, 0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 7.5, 10.0]


def find_onset(d, persist_th: float, onset_th: float):
    """ずれ始めの時刻を求める。

    persist_th 以上が最後まで続く最初の時刻を t_persist とし、
    それより前で error_2d <= onset_th だった最後の時刻を onset とする。
    """
    e = d["error_2d"]
    below = np.where(e < persist_th)[0]
    if len(below) == len(e):
        return None, None
    i_persist = below[-1] + 1 if len(below) else 0
    calm = np.where(e[:i_persist] <= onset_th)[0]
    i_onset = calm[-1] if len(calm) else 0
    return i_onset, i_persist


def plot_trajectory(d, ref_topic, path, persist_th=1.0, onset_th=0.1):
    from matplotlib.colors import BoundaryNorm

    e = d["error_2d"]
    bins = [b for b in ERROR_BINS if b < e.max()] + [next(b for b in ERROR_BINS if b >= e.max())]
    cmap = plt.get_cmap("viridis")
    norm = BoundaryNorm(bins, cmap.N)
    i_onset, i_persist = find_onset(d, persist_th, onset_th)

    def crossings(idx_from):
        """onset 以降で 2D 誤差が各しきい値を初めて超えた点。"""
        out = []
        for th in (0.5, 1, 2, 3, 4, 5):
            hit = np.where(e[idx_from:] >= th)[0]
            if len(hit):
                out.append((th, idx_from + hit[0]))
        return out

    def draw(ax, sl, time_step, label_crossings):
        ax.plot(d["ref_xy"][sl, 0], d["ref_xy"][sl, 1], color="0.6", lw=5, alpha=0.5, zorder=1,
                label="replay (reference)")
        sc = ax.scatter(d["tgt_xy"][sl, 0], d["tgt_xy"][sl, 1], c=e[sl], cmap=cmap, norm=norm, s=6,
                        zorder=2, label="recorded (color = 2D error)")
        # 経過時間の目盛り
        t = d["time"][sl]
        xy = d["ref_xy"][sl]
        for tk in np.arange(np.ceil(t[0] / time_step) * time_step, t[-1], time_step):
            k = np.searchsorted(t, tk)
            ax.plot(*xy[k], marker="o", ms=3, color="0.25", zorder=3)
            ax.annotate(f"{tk:.0f}s", xy[k], xytext=(6, -10), textcoords="offset points", fontsize=7, color="0.25")
        if i_onset is not None:
            ax.plot(*d["tgt_xy"][i_onset], marker="*", ms=18, color="red", mec="white", mew=1.2, zorder=5,
                    label=f"onset t={d['time'][i_onset]:.1f}s (last <= {onset_th} m)")
            if label_crossings:
                for n_c, (th, k) in enumerate(crossings(i_onset)):
                    ax.plot(*d["tgt_xy"][k], marker="D", ms=6, color="white", mec="black", zorder=4)
                    # 隣り合うラベルが重ならないよう、軌跡の上下に交互に置く
                    off = (-10, 22) if n_c % 2 == 0 else (6, -40)
                    ax.annotate(f">= {th:g} m\n{d['time'][k]:.1f}s", d["tgt_xy"][k], xytext=off,
                                textcoords="offset points", fontsize=8, zorder=6,
                                arrowprops=dict(arrowstyle="-", color="0.4", lw=0.7),
                                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="0.6", alpha=0.85))
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("map x [m]")
        ax.set_ylabel("map y [m]")
        ax.grid(True, alpha=0.3)
        return sc

    has_zoom = i_onset is not None
    fig, axes = plt.subplots(1, 2 if has_zoom else 1, figsize=(20 if has_zoom else 11, 9.5), squeeze=False)
    ax_all = axes[0, 0]
    sc = draw(ax_all, slice(None), 10, False)
    ax_all.plot(*d["ref_xy"][0], "go", ms=9, zorder=5, label="start")
    ax_all.plot(*d["ref_xy"][-1], "ks", ms=8, zorder=5, label="end")
    ax_all.set_title(f"XY trajectory (whole run, ticks every 10 s)\n{ref_topic}")
    ax_all.legend(loc="best", fontsize=8)

    if has_zoom:
        # ずれ始めの 10 s 前から最後までを拡大
        i0 = max(0, np.searchsorted(d["time"], d["time"][i_onset] - 10))
        ax_z = axes[0, 1]
        draw(ax_z, slice(i0, None), 5, True)
        zx, zy = d["tgt_xy"][i0:, 0], d["tgt_xy"][i0:, 1]
        zpad = 0.12 * max(np.ptp(zx), np.ptp(zy))
        ax_z.set_aspect("equal", adjustable="box")
        ax_z.set_xlim(zx.min() - zpad, zx.max() + zpad)
        ax_z.set_ylim(zy.min() - zpad, zy.max() + zpad)
        ax_z.set_title(f"zoom: from {d['time'][i0]:.0f}s to end (ticks every 5 s, diamonds = first time over threshold)")
        xy = d["ref_xy"][i0:]
        pad = 15
        ax_all.add_patch(plt.Rectangle((xy[:, 0].min() - pad, xy[:, 1].min() - pad),
                                       np.ptp(xy[:, 0]) + 2 * pad, np.ptp(xy[:, 1]) + 2 * pad,
                                       fill=False, ec="red", ls="--", lw=1.0, zorder=4))
    cb = fig.colorbar(sc, ax=axes.ravel().tolist(), ticks=bins, spacing="uniform", fraction=0.025, pad=0.02)
    cb.set_label("2D error [m] (recorded - replay)")
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    return i_onset, i_persist


def plot_overview(results, path):
    panels = [("error_2d", "2D error", "m"), ("longitudinal", "longitudinal", "m"),
              ("lateral", "lateral", "m"), ("vertical", "vertical", "m"), ("yaw", "yaw", "deg")]
    fig, axes = plt.subplots(len(panels), 1, figsize=(14, 3.2 * len(panels)), sharex=True)
    t0 = min(d["stamp"][0] for _, _, d in results)
    styles = ["-", "--", ":"]
    for i, (ref_topic, _, d) in enumerate(results):
        t = d["stamp"] - t0
        label = ref_topic.replace("/localization/", "")
        for ax, (key, _, _) in zip(axes, panels):
            ax.plot(t, d[key], lw=1.0, ls=styles[i % len(styles)], label=label)
    for ax, (_, name, unit) in zip(axes, panels):
        ax.axhline(0, color="gray", lw=0.6)
        ax.set_ylabel(f"{name} [{unit}]")
        ax.grid(True, alpha=0.4)
        ax.legend(fontsize=9)
    axes[-1].set_xlabel("time from start [s]")
    fig.suptitle("recorded - replay overview (reference = replay output)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag_pos", nargs="?", help="record_replay_* directory (or a file in it)")
    parser.add_argument("--bag", help="record_replay_* directory (or a file in it)")
    parser.add_argument("--output_dir", help="default: <bag>/recorded_diff_eval")
    parser.add_argument("--pairs", nargs="+", help="REF_TOPIC:TARGET_TOPIC (default: 3 localization outputs vs *_recorded)")
    parser.add_argument("--max_gap", type=float, default=0.2, help="max target sample gap for interpolation [s]")
    parser.add_argument("--persist_th", type=float, default=1.0,
                        help="onset 検出: この 2D 誤差 [m] 以上が最後まで続く区間を「ずれ」とみなす")
    parser.add_argument("--onset_th", type=float, default=0.1,
                        help="onset 検出: ずれる前で 2D 誤差がこの値 [m] 以下だった最後の時刻を onset とする")
    args = parser.parse_args()

    bag = args.bag or args.bag_pos
    if not bag:
        parser.error("--bag is required")
    bag_dir = resolve_bag_dir(bag)
    out_dir = Path(args.output_dir or os.path.join(bag_dir, "recorded_diff_eval"))
    out_dir.mkdir(parents=True, exist_ok=True)

    pairs = [tuple(p.split(":", 1)) for p in args.pairs] if args.pairs else [(t, t + "_recorded") for t in DEFAULT_TOPICS]
    topics = {t for p in pairs for t in p}
    print(f"Reading {bag_dir} ...")
    poses, available = read_poses(bag_dir, topics)

    results = []
    for ref_topic, tgt_topic in pairs:
        missing = [t for t in (ref_topic, tgt_topic) if t not in poses]
        if missing:
            print(f"[skip] {ref_topic}: missing/empty {missing}")
            continue
        d = compute_diff(poses[ref_topic], poses[tgt_topic], args.max_gap)
        if d is None:
            print(f"[skip] {ref_topic}: no overlapping samples")
            continue
        results.append((ref_topic, tgt_topic, d))

    if not results:
        print("No pairs evaluated.", file=sys.stderr)
        sys.exit(1)

    summary_rows = []
    for ref_topic, tgt_topic, d in results:
        s = slug(ref_topic)
        with open(out_dir / f"diff_{s}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["stamp", "time"] + [n for n, _ in COMPONENTS])
            for i in range(len(d["time"])):
                w.writerow([f"{d['stamp'][i]:.9f}", f"{d['time'][i]:.6f}"] + [f"{d[n][i]:.6f}" for n, _ in COMPONENTS])
        plot_timeseries(d, ref_topic, tgt_topic, out_dir / f"diff_timeseries_{s}.png")
        i_onset, i_persist = plot_trajectory(d, ref_topic, out_dir / f"trajectory_{s}.png",
                                             args.persist_th, args.onset_th)

        n = len(d["time"])
        print(f"\n== {ref_topic}  (ref) vs {tgt_topic}  n={n}, span={d['time'][-1]:.1f}s "
              f"[{d['stamp'][0]:.3f} - {d['stamp'][-1]:.3f}]")
        if i_onset is not None:
            print(f"  onset: t={d['time'][i_onset]:.2f}s (stamp {d['stamp'][i_onset]:.3f}, "
                  f"xy=({d['tgt_xy'][i_onset][0]:.1f}, {d['tgt_xy'][i_onset][1]:.1f})), "
                  f">= {args.persist_th} m from t={d['time'][i_persist]:.2f}s")
        print(f"  {'component':<13}{'mean':>10}{'std':>10}{'rms':>10}{'|max|':>10}{'|p95|':>10}")
        for name, unit in COMPONENTS:
            st = stats(d[name])
            print(f"  {name + '[' + unit + ']':<13}" + "".join(f"{st[k]:>10.4f}" for k in ("mean", "std", "rms", "abs_max", "abs_p95")))
            summary_rows.append([ref_topic, tgt_topic, name, unit, n] + [f"{st[k]:.6f}" for k in ("mean", "std", "rms", "abs_max", "abs_p95")])

    with open(out_dir / "summary.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ref_topic", "target_topic", "component", "unit", "n", "mean", "std", "rms", "abs_max", "abs_p95"])
        w.writerows(summary_rows)
    plot_overview(results, out_dir / "diff_overview.png")
    print(f"\nOutputs: {out_dir}")


if __name__ == "__main__":
    main()
