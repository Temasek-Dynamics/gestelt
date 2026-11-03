#!/usr/bin/env python3
"""
Combine several warp_data runs and report gate-crossing metrics (mean +/- std)
plus a combined XY plot of all trajectories.

Usage:
    python3 combine_gate_metrics.py                       # runs 1514, 1543 (minus last ep), 1610
    python3 combine_gate_metrics.py 1514 1543:-1 1610     # "run:-1" drops that run's last episode

Each episode is compared against:
  * position : the run's window_location (training_config.yaml), evaluated where the
               trajectory meets the gate plane x = window_x (extrapolated from the last
               sample before the plane using its world-frame velocity)
  * velocity : [target_traversal_speed, 0, 0] in the world frame
  * orientation : the gate angle, which is not recorded per episode. The policy tracks it
               closely, so the drone's roll at the crossing is snapped to the nearest of
               GATE_ANGLES_DEG and that is taken as the episode's gate angle.
"""

import os
import sys
import pickle
import numpy as np
import yaml
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation as ScipyR

from plotting_scripts import _rotate_vec_by_quat

WARP_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "warp_data")
DEFAULT_RUNS = ["1514", "1543:-1", "1610"]
GATE_ANGLES_DEG = np.array([20, 30, 40, 50, 60, 70])
GATE_W = 1.0  # gate width [m], matches plot_warp_data.py


def split_episodes(inner):
    episodes, current = [], []
    for i, p in enumerate(inner["position"]):
        if p is None:
            if current:
                episodes.append(current)
                current = []
        else:
            current.append(i)
    if current:
        episodes.append(current)
    return episodes


def load_run(spec):
    run, _, drop = spec.partition(":")
    run_dir = os.path.join(WARP_DIR, run)
    with open(os.path.join(run_dir, "data.pkl"), "rb") as f:
        inner = pickle.load(f)[0]
    with open(os.path.join(run_dir, "training_config.yaml")) as f:
        cfg = yaml.safe_load(f) or {}

    idx_eps = split_episodes(inner)
    if drop:
        idx_eps = idx_eps[:int(drop)]

    # Prefer the mocap pose (vision_position/rotation) when the run recorded it
    use_vision = "vision_position" in inner and not np.all(np.isnan(
        [v for v in inner["vision_position"] if v is not None]))
    pos_key, rot_key = ("vision_position", "vision_rotation") if use_vision else ("position", "rotation")
    # Prefer the Vicon twist (world frame) over the odom twist (body frame) when recorded
    use_vicon_vel = "vision_velocity" in inner and not np.all(np.isnan(
        [v for v in inner["vision_velocity"] if v is not None]))
    vel_key = "vision_velocity" if use_vicon_vel else "velocity"

    episodes = []
    for idx in idx_eps:
        episodes.append({
            "run": run,
            "position": np.array([inner[pos_key][i] for i in idx], dtype=float),
            "rotation": np.array([inner[rot_key][i] for i in idx], dtype=float),  # [x,y,z,w]
            "velocity": np.array([inner[vel_key][i] for i in idx], dtype=float),
            "velocity_world": use_vicon_vel,  # False -> body frame, rotated by attitude below
        })
    gate_center = np.asarray(cfg.get("window_location", [1.5, 0.0, 2.0]), dtype=float)
    target_speed = float(cfg.get("target_traversal_speed", 5.0))
    print(f"Run {run}: {len(episodes)} episodes"
          f"{' (dropped last ' + drop.lstrip('-') + ')' if drop else ''}"
          f" | gate {gate_center} | target speed {target_speed} m/s"
          f" | pose: {'vision_pose (mocap)' if use_vision else 'local_position (odom)'}"
          f" | vel: {'vicon twist' if use_vicon_vel else 'odom'}")
    return episodes, gate_center, target_speed


def crossing_metrics(ep, gate_center, target_speed):
    pos, att, vel_b = ep["position"], ep["rotation"], ep["velocity"]
    t = int(np.argmin(np.abs(pos[:, 0] - gate_center[0])))
    q = att[t]
    vel_w = vel_b[t] if ep["velocity_world"] else _rotate_vec_by_quat(vel_b[t], q)

    # Extrapolate to the gate plane x = gate_x (recording stops just before it)
    dt = (gate_center[0] - pos[t, 0]) / vel_w[0] if abs(vel_w[0]) > 1e-6 else 0.0
    pos_plane = pos[t] + vel_w * dt
    pos_err_vec = pos_plane - gate_center

    roll, pitch, yaw = ScipyR.from_quat(q).as_euler("xyz", degrees=True)
    gate_deg = float(GATE_ANGLES_DEG[np.argmin(np.abs(GATE_ANGLES_DEG - roll))])
    a = np.radians(gate_deg)
    gate_q = np.array([np.sin(a / 2), 0.0, 0.0, np.cos(a / 2)])  # rotation about world x
    ez = np.array([0.0, 0.0, 1.0])
    z_dot = np.dot(_rotate_vec_by_quat(ez, q), _rotate_vec_by_quat(ez, gate_q))

    target_vel = np.array([target_speed, 0.0, 0.0])
    return {
        "pos_err": float(np.linalg.norm(pos_err_vec[1:])),   # in the gate plane (y, z)
        "pos_err_y": float(pos_err_vec[1]),
        "pos_err_z": float(pos_err_vec[2]),
        "vel_err": float(np.linalg.norm(vel_w - target_vel)),
        "speed": float(np.linalg.norm(vel_w)),
        "vx": float(vel_w[0]),
        "vy": float(vel_w[1]),
        "vz": float(vel_w[2]),
        "gate_deg": gate_deg,
        "roll_err": float(roll - gate_deg),
        "pitch": float(pitch),
        "yaw": float(yaw),
        "tilt_err": float(np.degrees(np.arccos(np.clip(z_dot, -1.0, 1.0)))),
        "pos_plane": pos_plane,
    }


def mean_std(x):
    x = np.asarray(x, dtype=float)
    return f"{x.mean():7.3f} +/- {x.std():6.3f}"


def report(rows, title):
    print(f"\n{'=' * 66}\n  {title}  (N = {len(rows)} episodes, mean +/- std)\n{'-' * 66}")
    g = lambda k: [r[k] for r in rows]
    print(f"  Position error in gate plane [m] : {mean_std(g('pos_err'))}")
    print(f"      y offset [m]                 : {mean_std(g('pos_err_y'))}   (signed)")
    print(f"      z offset [m]                 : {mean_std(g('pos_err_z'))}   (signed)")
    print(f"      |y error| [m]                : {mean_std(np.abs(g('pos_err_y')))}")
    print(f"      |z error| [m]                : {mean_std(np.abs(g('pos_err_z')))}")
    print(f"  Velocity error vs [5,0,0] [m/s]  : {mean_std(g('vel_err'))}   (3D)")
    print(f"      speed |v| [m/s]              : {mean_std(g('speed'))}")
    print(f"      forward vx [m/s]             : {mean_std(g('vx'))}")
    print(f"      vy [m/s] (target 0)          : {mean_std(g('vy'))}   (signed)")
    print(f"      vz [m/s] (target 0)          : {mean_std(g('vz'))}   (signed)")
    print(f"      |vy| [m/s]                   : {mean_std(np.abs(g('vy')))}")
    print(f"      |vz| [m/s]                   : {mean_std(np.abs(g('vz')))}")
    print(f"  Roll error vs gate angle [deg]   : {mean_std(g('roll_err'))}   (signed)")
    print(f"      |roll error| [deg]           : {mean_std(np.abs(g('roll_err')))}")
    print(f"  Tilt error, body z vs gate z [deg]: {mean_std(g('tilt_err'))}")
    print(f"  Pitch at crossing [deg]          : {mean_std(g('pitch'))}")
    print(f"  Yaw at crossing [deg]            : {mean_std(g('yaw'))}")
    print('=' * 66)


def plot_xy(all_eps, gate_center, save_path):
    runs = list(dict.fromkeys(ep["run"] for ep in all_eps))
    colors = dict(zip(runs, plt.cm.tab10.colors))
    fig, ax = plt.subplots(figsize=(9, 5))
    for ep in all_eps:
        p = ep["position"]
        ax.plot(p[:, 0], p[:, 1], color=colors[ep["run"]], linewidth=1, alpha=0.7)
        ax.scatter(p[0, 0], p[0, 1], color=colors[ep["run"]], marker="o", s=12)
        ax.scatter(*ep["metrics"]["pos_plane"][:2], color=colors[ep["run"]], marker="x", s=25)
    for run in runs:
        n = sum(ep["run"] == run for ep in all_eps)
        ax.plot([], [], color=colors[run], label=f"run {run} ({n} eps)")
    ax.plot([gate_center[0]] * 2, [gate_center[1] - GATE_W / 2, gate_center[1] + GATE_W / 2],
            "k-", linewidth=3, label="gate")
    ax.scatter(*gate_center[:2], color="k", marker="+", s=80, zorder=5)
    ax.set_title(f"Combined trajectories, XY plane ({len(all_eps)} episodes)\n"
                 "o = start, x = gate-plane crossing")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_aspect("equal")
    ax.grid(True)
    ax.legend(loc="upper left", fontsize=8)
    plt.tight_layout()
    fig.savefig(save_path, dpi=150)
    print(f"\nSaved XY plot: {save_path}")
    return fig


if __name__ == "__main__":
    specs = sys.argv[1:] or DEFAULT_RUNS
    all_eps = []
    for spec in specs:
        episodes, gate_center, target_speed = load_run(spec)
        for ep in episodes:
            ep["metrics"] = crossing_metrics(ep, gate_center, target_speed)
        all_eps.extend(episodes)

    print(f"\n{'run':>5} {'ep':>3} {'gate':>5} {'roll':>6} {'pos_err':>8} {'vel_err':>8} {'speed':>6}")
    counters = {}
    for ep in all_eps:
        m = ep["metrics"]
        k = counters[ep["run"]] = counters.get(ep["run"], -1) + 1
        print(f"{ep['run']:>5} {k:>3} {m['gate_deg']:>5.0f} {m['gate_deg'] + m['roll_err']:>6.1f}"
              f" {m['pos_err']:>8.3f} {m['vel_err']:>8.3f} {m['speed']:>6.2f}")

    for run in dict.fromkeys(ep["run"] for ep in all_eps):
        report([ep["metrics"] for ep in all_eps if ep["run"] == run], f"Run {run}")
    report([ep["metrics"] for ep in all_eps], "COMBINED " + " + ".join(specs))

    out_name = "combined_xy_" + "_".join(s.partition(":")[0] for s in specs) + ".png"
    plot_xy(all_eps, gate_center, os.path.join(os.path.dirname(os.path.abspath(__file__)), out_name))
    if os.environ.get("DISPLAY"):
        plt.show()
