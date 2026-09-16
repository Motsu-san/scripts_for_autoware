#!/usr/bin/env python3
"""Measure the pose-differentiation bias that speed_scale_estimator used to carry.

`autoware_speed_scale_estimator` derives its Kalman filter observation from consecutive
localization poses. Reducing the displacement to its norm, as the node did before, makes that
observation biased: the norm is non-negative, so pose noise perpendicular to the travel direction
inflates it irrespective of sign,

    E[||dp||] ~= d + sigma_perp^2 / (2 d)

which is a systematic error the filter cannot average away. Projecting the displacement onto the
body longitudinal axis instead is linear in the position error and therefore unbiased.

This script quantifies how large that bias actually was on a given drive, which the theory alone
cannot tell: the NDT errors of two poses 0.3 s apart are substantially correlated, so the effective
per-pair noise is much smaller than the configured NDT standard deviation.

Run it on a rosbag containing the pose estimator output:

    python3 analyze_pose_velocity_bias.py <rosbag_dir> [--plot-dir out]

On a flat, straight segment the true dz is ~0, so the standard deviation of the observed dz is
directly the effective sigma_dz. Reported quantities:

  * effective sigma_dz, and sigma_perp derived from the full perpendicular residual
  * the empirical bias mean(||dp|| - dp.u), compared against the theoretical sigma_perp^2 / (2 d)
  * the same bias expressed as a percentage of the scale factor, which is what actually matters

See speed_scale_estimator_road_gradient_review.md for the analysis this supports.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import statistics
import sys


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Measure the pose-differentiation bias of speed_scale_estimator.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("bag", type=Path, help="rosbag2 directory (or .mcap/.db3 file)")
    parser.add_argument(
        "--topic",
        default="/localization/pose_estimator/pose",
        help="PoseStamped topic to differentiate",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.3,
        help="pose pair separation in seconds, i.e. the node's update_interval",
    )
    parser.add_argument(
        "--interval-tolerance",
        type=float,
        default=0.05,
        help="accepted deviation from --interval when forming pose pairs [s]",
    )
    parser.add_argument(
        "--min-speed",
        type=float,
        default=6.0,
        help="lower speed bound, mirroring the node's min_speed [m/s]",
    )
    parser.add_argument(
        "--max-speed",
        type=float,
        default=17.0,
        help="upper speed bound, mirroring the node's max_speed [m/s]",
    )
    parser.add_argument(
        "--plot-dir",
        type=Path,
        default=None,
        help="write histograms here (requires matplotlib); skipped if unset",
    )
    return parser.parse_args()


def read_poses(bag: Path, topic: str) -> list[tuple[float, tuple[float, float, float], tuple]]:
    """Return [(stamp_sec, position, quaternion)] for the requested topic, in recorded order."""
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:  # pragma: no cover - depends on the ROS environment
        sys.exit(f"error: this script needs a sourced ROS 2 environment ({exc})")

    storage_options = rosbag2_py.StorageOptions(uri=str(bag))
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in type_map:
        available = "\n  ".join(sorted(type_map))
        sys.exit(f"error: topic {topic} not in bag. Available topics:\n  {available}")
    msg_type = get_message(type_map[topic])

    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))

    poses = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, msg_type)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        position = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        orientation = (
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )
        poses.append((stamp, position, orientation))
    return poses


def body_x_axis(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """Body x-axis of a pose, mirroring body_x_axis() in the node's utils.cpp."""
    x, y, z, w = q
    return (
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + w * z),
        2.0 * (x * z - w * y),
    )


def averaged_axis(qa: tuple, qb: tuple) -> tuple[float, float, float] | None:
    """Normalized mean of two body x-axes, mirroring calc_pose_velocity()."""
    ax, ay, az = body_x_axis(qa)
    bx, by, bz = body_x_axis(qb)
    ux, uy, uz = ax + bx, ay + by, az + bz
    norm = math.sqrt(ux * ux + uy * uy + uz * uz)
    if norm < 1e-12:
        return None
    return (ux / norm, uy / norm, uz / norm)


def build_pairs(poses: list, args: argparse.Namespace) -> list[dict]:
    """Form pose pairs separated by ~--interval and compute both velocity definitions."""
    pairs = []
    head = 0
    for tail in range(len(poses)):
        stamp_b = poses[tail][0]
        # Advance head to the newest pose that is still at least --interval older than tail.
        while head < tail and stamp_b - poses[head][0] > args.interval:
            head += 1
        if head == 0 or head > tail:
            continue
        # poses[head - 1] is the last one at or beyond the interval; pick whichever end is closer.
        candidates = (head - 1, head)
        best = min(candidates, key=lambda i: abs(stamp_b - poses[i][0] - args.interval))
        dt = stamp_b - poses[best][0]
        if abs(dt - args.interval) > args.interval_tolerance or dt <= 0.0:
            continue

        _, pa, qa = poses[best]
        _, pb, qb = poses[tail]
        axis = averaged_axis(qa, qb)
        if axis is None:
            continue

        d = (pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2])
        norm = math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
        projection = d[0] * axis[0] + d[1] * axis[1] + d[2] * axis[2]

        v_projection = projection / dt
        if not args.min_speed <= v_projection <= args.max_speed:
            continue

        pairs.append(
            {
                "dt": dt,
                "dz": d[2],
                "norm": norm,
                "projection": projection,
                "v_norm": norm / dt,
                "v_projection": v_projection,
                # Residual perpendicular to the body axis; its spread is sigma_perp.
                "perpendicular": math.sqrt(max(0.0, norm * norm - projection * projection)),
            }
        )
    return pairs


def report(pairs: list[dict], args: argparse.Namespace) -> None:
    mean_d = statistics.fmean(p["projection"] for p in pairs)
    mean_dt = statistics.fmean(p["dt"] for p in pairs)
    mean_v = statistics.fmean(p["v_projection"] for p in pairs)

    # Ground truth: what the displacement norm actually over-reported on this data.
    bias = statistics.fmean(p["v_norm"] - p["v_projection"] for p in pairs)

    # On a flat, straight segment the true dz is ~0, so this is pure vertical noise. It is the one
    # axis that can be isolated this way, which is why it is worth reporting on its own.
    sigma_dz = statistics.stdev(p["dz"] for p in pairs)
    bias_from_dz = sigma_dz**2 / (2.0 * mean_d) / mean_dt

    # Total residual perpendicular to the body axis. Unlike sigma_dz this is NOT pure noise: real
    # path curvature and lateral drift land here too, so treat it as an upper bound on the noise.
    sigma_perp = statistics.fmean(p["perpendicular"] ** 2 for p in pairs) ** 0.5

    print(f"pose pairs analyzed          : {len(pairs)} (overlapping windows, so correlated)")
    print(f"speed band                   : [{args.min_speed}, {args.max_speed}] m/s")
    print(f"mean baseline d              : {mean_d:.3f} m over dt = {mean_dt:.3f} s")
    print(f"mean projected velocity      : {mean_v:.3f} m/s")
    print()
    print(f"observed bias (norm - proj)  : {bias:+.5f} m/s  = {bias / mean_v * 100:+.4f} %")
    print("  This is the systematic scale-factor error the displacement norm carried on this")
    print("  drive. It is one-sided by construction, so averaging more samples does not shrink it.")
    print("  Compare against the error being chased end to end (0.75 % in the Odaiba tunnel case)")
    print("  to judge whether it matters for the target application.")
    print()
    print(f"effective sigma_dz           : {sigma_dz:.4f} m")
    print("  Configured NDT sigma is 0.15 m per pose. A much smaller value here means the errors")
    print("  of two poses one interval apart are strongly correlated and largely cancel.")
    share = f"{bias_from_dz / bias * 100:.0f} % of the observed bias" if bias > 0.0 else "n/a"
    print(
        f"  vertical share of the bias : {bias_from_dz:+.5f} m/s  = "
        f"{bias_from_dz / mean_v * 100:+.4f} % ({share})"
    )
    print()
    print(f"total perpendicular residual : {sigma_perp:.4f} m (upper bound on the noise --")
    print("  real path curvature and lateral drift contribute to this, sigma_dz excepted)")


def plot(pairs: list[dict], plot_dir: Path) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("\nnote: matplotlib not available, skipping histograms")
        return

    plot_dir.mkdir(parents=True, exist_ok=True)

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    axes[0].hist([p["dz"] for p in pairs], bins=80)
    axes[0].set_xlabel("dz per pose pair [m]")
    axes[0].set_ylabel("count")
    axes[0].set_title("Vertical displacement (true value ~0 on flat segments)")

    axes[1].hist([(p["v_norm"] - p["v_projection"]) for p in pairs], bins=80)
    axes[1].set_xlabel("v_norm - v_projection [m/s]")
    axes[1].set_ylabel("count")
    axes[1].set_title("Bias removed by projecting (strictly non-negative)")

    fig.tight_layout()
    out = plot_dir / "pose_velocity_bias.png"
    fig.savefig(out, dpi=150)
    print(f"\nhistograms written to {out}")


def main() -> None:
    args = parse_args()
    if not args.bag.exists():
        sys.exit(f"error: {args.bag} does not exist")

    poses = read_poses(args.bag, args.topic)
    if len(poses) < 2:
        sys.exit(f"error: only {len(poses)} messages on {args.topic}, need at least 2")
    print(f"read {len(poses)} poses from {args.topic}")

    pairs = build_pairs(poses, args)
    if len(pairs) < 2:
        sys.exit(
            f"error: only {len(pairs)} usable pose pairs. Relax --interval-tolerance or the "
            "speed band, or check that the bag covers moving segments."
        )

    report(pairs, args)
    if args.plot_dir is not None:
        plot(pairs, args.plot_dir)


if __name__ == "__main__":
    main()
