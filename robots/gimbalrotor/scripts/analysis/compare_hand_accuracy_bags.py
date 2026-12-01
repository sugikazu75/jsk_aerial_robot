#!/usr/bin/env python3
"""Compare measured marker positions in bags. Edit RUNS below, then run this file.

No ROS master, CSV, URDF or robot connection is needed. Each native PointStamped
sample is evaluated once. No interpolation or automatic marker reassociation.
Outputs summary.json and comparison.png; all distances in the summary are mm.
"""

import argparse
import json
from pathlib import Path

import numpy as np


# One entry per experiment. Explicitly list replacement IDs after occlusion.
# These topics must refer to the SAME physical marker and must not overlap in time.
RUNS = [
    # dict(label="hover", bag="/absolute/path/hover.bag",
    #      point_topics=["/gimbalrotor/mocap_node/markers/id_123/point"]),
    # dict(label="perching", bag="/absolute/path/perching.bag",
    #      point_topics=["/gimbalrotor/mocap_node/markers/id_456/point"]),
]

# Optional per-run settings:
# ns="/gimbalrotor", frame_id="world", time_offset=0.0,
# marker_offset_world=[0, 0, 0] (m, marker position MINUS evaluated hand position).
# A constant world offset is valid only if its direction stays fixed.
# For OLD bags without hand_accuracy_test/sample, set windows explicitly:
# windows=[dict(start=30.0, end=35.0, index=0, rep=0, goal=[0.65, 0.0, 0.60])]
# start/end are seconds from bag start, [start, end); goal is world XYZ in m.
# time_offset is ADDED to point header stamps to align them to sample time.
# expected_point_rate=120.0 enables an observation coverage estimate.


def timestamp(msg, bag_time):
    stamp = getattr(getattr(msg, "header", None), "stamp", None)
    return stamp.to_sec() if stamp is not None and stamp.to_sec() > 0 else bag_time


def vector_stats(errors):
    errors = np.asarray(errors, float).reshape(-1, 3)
    if not len(errors):
        return dict(samples=0, rms=None, bias=None, std=None, mean_xyz=None)
    mean = errors.mean(axis=0)
    return dict(samples=len(errors), rms=float(np.sqrt(np.mean(np.sum(errors**2, axis=1)))),
                bias=float(np.linalg.norm(mean)),
                std=float(np.sqrt(np.mean(np.sum((errors - mean)**2, axis=1)))),
                mean_xyz=mean.tolist())


def finite_mean(values):
    values = np.asarray([np.nan if v is None else v for v in values], float)
    values = values[np.isfinite(values)]
    return float(values.mean()) if len(values) else None


def telemetry_stats(rows):
    """Keep the original controller diagnostics separate from external positions."""
    ratios = []
    for row in rows:
        current = []
        for key, value in row.items():
            if key.startswith("tau_limit_") and value is not None and value > 0:
                torque = row.get("tau_" + key[len("tau_limit_"):])
                if torque is not None:
                    current.append(abs(torque) / value)
        ratios.append(max(current) if current else np.nan)
    finite = np.asarray(ratios)[np.isfinite(ratios)]
    qp_ok = finite_mean([r.get("qp_ok") for r in rows])
    return dict(contact_fz_mean=finite_mean([r.get("contact_fz") for r in rows]),
                torque_ratio_max=float(max(finite)) if len(finite) else None,
                torque_saturated=float(np.mean(finite > 0.99)) if len(finite) else None,
                qp_failed=1 - qp_ok if qp_ok is not None else None)


def load_run(config):
    import rosbag

    ns = config.get("ns", "/gimbalrotor").rstrip("/")
    sample_topic = ns + "/hand_accuracy_test/sample"
    point_topics = config["point_topics"]
    if not point_topics:
        raise ValueError("point_topics must identify the hand marker")
    samples, points, thrust = [], [], []
    with rosbag.Bag(str(Path(config["bag"]).expanduser())) as bag:
        start = bag.get_start_time()
        for topic, msg, time in bag.read_messages(topics=list(point_topics) + [
                sample_topic, ns + "/four_axes/command"]):
            if topic == sample_topic:
                samples.append(json.loads(msg.data))
            elif topic in point_topics:
                if getattr(msg, "_type", "") != "geometry_msgs/PointStamped":
                    raise ValueError(f"{topic}: expected geometry_msgs/PointStamped")
                if msg.header.frame_id != config.get("frame_id", "world"):
                    raise ValueError(f"{topic}: unexpected frame {msg.header.frame_id!r}; "
                                     "transform points to the goal frame before evaluation")
                xyz = np.array([msg.point.x, msg.point.y, msg.point.z])
                if np.all(np.isfinite(xyz)):
                    points.append((timestamp(msg, time.to_sec()) + config.get("time_offset", 0), xyz, topic))
            else:
                thrust.append((timestamp(msg, time.to_sec()), float(np.sum(msg.base_thrust))))
    if not points:
        raise ValueError(f"{config['label']}: no finite points on {point_topics}")
    samples.sort(key=lambda row: row["t"])
    points.sort(key=lambda row: row[0])
    if config.get("windows"):
        windows = []
        for item in config["windows"]:
            window = dict(item, start=start + item["start"], end=start + item["end"])
            window.setdefault("rep", 0)
            windows.append(window)
    else:
        if not samples:
            raise ValueError(f"{config['label']}: no {sample_topic}; configure windows for this old bag")
        windows = measurement_windows(samples, config.get("max_sample_gap", 0.1))
    return evaluate(config, samples, points, windows, thrust)


def measurement_windows(samples, max_gap):
    """Only contiguous recorded MEASURE intervals; never bridge lost telemetry."""
    windows = []
    previous = None
    for row in samples:
        valid = row["phase"] == "measure" and row["rep"] >= 0
        goal = [row[k] for k in ("goal_x_world", "goal_y_world", "goal_z_world")]
        key = (row["rep"], row["index"], tuple(goal))
        if valid and previous is not None and key == previous["key"] and row["t"] - previous["t"] <= max_gap:
            windows[-1]["end"] = row["t"]
        elif valid:
            windows.append(dict(start=row["t"], end=row["t"], index=row["index"],
                                rep=row["rep"], goal=goal))
        previous = dict(key=key, t=row["t"]) if valid else None
    return windows


def evaluate(config, samples, points, windows, thrust):
    offset = np.asarray(config.get("marker_offset_world", [0, 0, 0]), float)
    if offset.shape != (3,) or not np.all(np.isfinite(offset)):
        raise ValueError("marker_offset_world must be a finite XYZ vector")
    windows = sorted(windows, key=lambda w: w["start"])
    for i, w in enumerate(windows):
        if w["end"] < w["start"] or len(w["goal"]) != 3 or not np.all(np.isfinite(w["goal"])):
            raise ValueError("invalid measurement window or goal")
        if i and windows[i-1]["end"] > w["start"]:
            raise ValueError("measurement windows overlap")
    groups = {}
    sample_times = np.array([row["t"] for row in samples])
    for w in windows:
        key = (w["index"], tuple(w["goal"]))
        group = groups.setdefault(key, dict(index=w["index"], goal=w["goal"], errors=[],
                                           times=[], thrust=[], fk_errors=[], ik_errors=[],
                                           tracking_errors=[], converged=[], rows=[], duration=0.0))
        group["duration"] += w["end"] - w["start"]
        selected = [(t, xyz - offset) for t, xyz, _ in points if w["start"] <= t < w["end"]]
        group["times"].extend(t for t, _ in selected)
        group["errors"].extend((xyz - w["goal"]) * 1000 for _, xyz in selected)
        # Causal, bounded alignment for the control-error decomposition only.
        # The primary external-position statistics above never require a match.
        for t, xyz in selected:
            at = np.searchsorted(sample_times, t, side="right") - 1
            if at >= 0 and 0 <= t - sample_times[at] <= config.get("max_sample_gap", 0.1):
                row = samples[at]
                predicted = [row.get(k) for k in ("ik_x_world", "ik_y_world", "ik_z_world")]
                if row["phase"] == "measure" and row["index"] == w["index"] and all(v is not None for v in predicted):
                    group["tracking_errors"].append((xyz - predicted) * 1000)
        group["thrust"].extend(v for t, v in thrust if w["start"] <= t < w["end"])
        for row in samples:
            if w["start"] <= row["t"] < w["end"]:
                group["rows"].append(row)
                xyz = [row.get(k) for k in ("meas_x", "meas_y", "meas_z_world")]
                if all(v is not None for v in xyz):
                    group["fk_errors"].append((np.asarray(xyz) - w["goal"]) * 1000)
                predicted = [row.get(k) for k in ("ik_x_world", "ik_y_world", "ik_z_world")]
                if all(v is not None for v in predicted):
                    group["ik_errors"].append((np.asarray(predicted) - w["goal"]) * 1000)
                group["converged"].append(row.get("target_converged"))
    if not groups:
        raise ValueError(f"{config['label']}: no MEASURE intervals")
    result = []
    all_errors = []
    for group in groups.values():
        times = sorted(group["times"])
        if len(times) != len(set(times)):
            raise ValueError("multiple marker samples at one timestamp; check point_topics for different markers")
        all_errors.extend(group["errors"])
        expected_rate = config.get("expected_point_rate")
        result.append(dict(index=group["index"], goal=group["goal"],
                           position=vector_stats(group["errors"]),
                           fk_position=vector_stats(group["fk_errors"]),
                           ik_position=vector_stats(group["ik_errors"]),
                           tracking_position=vector_stats(group["tracking_errors"]),
                           measure_seconds=group["duration"],
                           observed_hz=len(times) / group["duration"] if group["duration"] else 0,
                           coverage=(len(times) / (expected_rate * group["duration"]))
                           if expected_rate and group["duration"] else None,
                           thrust_mean=finite_mean(group["thrust"]),
                           thrust_std=float(np.std(group["thrust"])) if group["thrust"] else None,
                           fk_converged_fraction=finite_mean(group["converged"]),
                           controller=telemetry_stats(group["rows"])))
    return dict(label=config["label"], config=config, targets=result,
                all_position=vector_stats(all_errors), windows=windows)


def plot(runs, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(14, 4))
    for i, run in enumerate(runs):
        targets = run["targets"]
        x = np.arange(len(targets)) + (i - (len(runs)-1)/2) * 0.8/len(runs)
        width = 0.75 / len(runs)
        for ax, field in zip(axes[:2], ["rms", "std"]):
            ax.bar(x, [t["position"][field] if t["position"][field] is not None else np.nan
                       for t in targets], width, label=run["label"])
        axes[2].bar(x, [t["thrust_mean"] if t["thrust_mean"] is not None else np.nan for t in targets],
                    width, yerr=[t["thrust_std"] or 0 for t in targets], label=run["label"])
    for ax, title, unit in zip(axes, ["Marker position RMSE", "Marker position fluctuation", "Commanded thrust"],
                               ["mm", "mm", "N"]):
        ax.set(title=title, ylabel=unit, xlabel="Target index")
        ax.set_xticks(np.arange(len(runs[0]["targets"])))
        ax.set_xticklabels([t["index"] for t in runs[0]["targets"]])
        ax.grid(axis="y", alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("rosbag/hand_accuracy_comparison"))
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()
    if not RUNS:
        parser.error("edit RUNS at the top of this file: bag paths and point_topics")
    runs = [load_run(config) for config in RUNS]
    # Grouped bars must compare the same physical world targets in the same order.
    reference = [(t["index"], t["goal"]) for t in runs[0]["targets"]]
    for run in runs[1:]:
        if [t["index"] for t in run["targets"]] != [index for index, _ in reference]:
            raise ValueError("runs have different target indices/order")
        if not np.allclose([t["goal"] for t in run["targets"]], [goal for _, goal in reference], atol=1e-6, rtol=0):
            print(f"Note: {run['label']} has different world goals; inspect targets[].goal in summary.json")
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "summary.json").write_text(json.dumps(runs, indent=2, allow_nan=False) + "\n")
    for run in runs:
        print(run["label"], "3D position [mm]:", run["all_position"])
        for target in run["targets"]:
            print("  target", target["index"], target["position"],
                  "observed Hz:", target["observed_hz"], "thrust [N]:", target["thrust_mean"])
    if not args.no_plot:
        plot(runs, args.out / "comparison.png")
    print("Saved:", args.out)


if __name__ == "__main__":
    main()
