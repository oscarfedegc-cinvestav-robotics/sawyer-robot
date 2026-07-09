#!/usr/bin/env python3
"""
Send an optimized joint trajectory to Sawyer through the ZMQ client.

Expected inputs
---------------
Q_raw  : (N, 7) joint positions [rad]
Qd_raw : (N, 7) joint velocities [rad/s]
t_raw  : (N,)   time vector [s]

Notes
-----
- The server executes at 100 Hz.
- This script resamples the trajectory to dt = 0.01 s.
- Run this on the host, not inside the ROS container.
"""

import os
import threading
import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import zmq
from sawyer_robot import SawyerRobot

_LOG_T0 = time.time()


def _log(level: str, message: str) -> None:
    now = time.time()
    elapsed = now - _LOG_T0
    print(f"[{level}] [{now:12.6f}, {elapsed:12.6f}]: {message}")


def _log_info(message: str) -> None:
    _log("INFO", message)


def _log_warn(message: str) -> None:
    _log("WARN", message)


def _log_error(message: str) -> None:
    _log("ERROR", message)


def _fmt_scalar(value: float) -> str:
    return f"{float(value):12.6f}"


def _fmt_vector(values: np.ndarray | list[float]) -> str:
    arr = np.asarray(values, dtype=float).reshape(-1)
    return "[" + " ".join(f"{x:12.6f}" for x in arr) + "]"


def _log_vector(label: str, values: np.ndarray | list[float]) -> None:
    _log_info(f"{label:<28}: {_fmt_vector(values)}")


def _log_banner(title: str) -> None:
    line = "=" * 70
    print()
    print(line)
    print(f"  {title}")
    print(line)


def _log_kv(label: str, value: str) -> None:
    _log_info(f"{label:<28}: {value}")


def _flatten_metric_value(value) -> str:
    if isinstance(value, np.ndarray):
        if value.ndim == 0:
            return f"{float(value):12.6f}"
        return "[" + " ".join(f"{float(x):12.6f}" for x in value.reshape(-1)) + "]"

    if isinstance(value, (list, tuple)):
        return "[" + " ".join(f"{float(x):12.6f}" for x in value) + "]"

    if isinstance(value, (float, np.floating)):
        return f"{float(value):12.6f}"

    if isinstance(value, (int, np.integer)):
        return f"{int(value)}"

    return str(value)


def write_metrics_txt(
    path: Path,
    metrics: dict,
    *,
    extra: dict | None = None,
) -> None:
    lines = []
    lines.append("Metrics")
    lines.append("=" * 72)

    for key, value in metrics.items():
        lines.append(f"{key:<28}: {_flatten_metric_value(value)}")

    if extra:
        lines.append("")
        lines.append("Extra")
        lines.append("=" * 72)
        for key, value in extra.items():
            lines.append(f"{key:<28}: {_flatten_metric_value(value)}")

    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def resample_trajectory(
    t_raw: np.ndarray,
    Q_raw: np.ndarray,
    Qd_raw: np.ndarray,
    dt: float = 0.01,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Resample a raw trajectory to a fixed timestep 'dt'.

    Returns resampled time 't_new', positions 'Q', velocities 'Qd', and
    zero-initialized accelerations 'Qdd'.
    """

    t0 = float(t_raw[0])
    tf = float(t_raw[-1])

    n_steps = int(np.floor((tf - t0) / dt)) + 1
    t_new = t0 + dt * np.arange(n_steps, dtype=float)

    if t_new[-1] < tf:
        t_new = np.append(t_new, tf)

    Q = np.column_stack([np.interp(t_new, t_raw, Q_raw[:, j]) for j in range(7)])
    Qd = np.column_stack([np.interp(t_new, t_raw, Qd_raw[:, j]) for j in range(7)])
    Qdd = np.zeros_like(Q)

    return t_new, Q, Qd, Qdd


def load_trajectory_from_npz(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Load 't', 'Q', 'Qd' arrays from an '.npz' file and validate shapes.

    Raises 'ValueError' for shape mismatches or non-monotonic time vector.
    """

    data = np.load(path)

    t_raw = np.asarray(data["t"], dtype=float).reshape(-1)
    Q_raw = np.asarray(data["Q"], dtype=float)
    Qd_raw = np.asarray(data["Qd"], dtype=float)

    if Q_raw.ndim != 2 or Q_raw.shape[1] != 7:
        raise ValueError(f"Q must have shape (N, 7), got {Q_raw.shape}")
    if Qd_raw.shape != Q_raw.shape:
        raise ValueError(f"Qd must match Q shape, got Qd={Qd_raw.shape}, Q={Q_raw.shape}")
    if t_raw.shape[0] != Q_raw.shape[0]:
        raise ValueError(
            f"t length must match number of rows in Q, got len(t)={t_raw.shape[0]}, Q={Q_raw.shape}"
        )
    if not np.all(np.diff(t_raw) > 0.0):
        raise ValueError("Time vector must be strictly increasing.")

    return t_raw, Q_raw, Qd_raw


def save_trajectory_comparison_csv(
    path: Path,
    t_ref: np.ndarray,
    Q_ref: np.ndarray,
    Qd_ref: np.ndarray,
    Qdd_ref: np.ndarray,
    Q_meas_interp: np.ndarray | None = None,
    Qd_meas_interp: np.ndarray | None = None,
    Q_err: np.ndarray | None = None,
    Qd_err: np.ndarray | None = None,
) -> None:
    """Save a CSV summarizing reference, measured (interpolated) and error signals.

    Columns include time, q/dq/ddq reference, optional measured and error columns.
    """

    header = ["t_ref"]
    header += [f"q_ref_{i}" for i in range(7)]
    header += [f"dq_ref_{i}" for i in range(7)]
    header += [f"ddq_ref_{i}" for i in range(7)]

    if Q_meas_interp is not None:
        header += [f"q_meas_{i}" for i in range(7)]
    if Qd_meas_interp is not None:
        header += [f"dq_meas_{i}" for i in range(7)]
    if Q_err is not None:
        header += [f"q_err_{i}" for i in range(7)]
    if Qd_err is not None:
        header += [f"dq_err_{i}" for i in range(7)]

    columns = [t_ref]
    columns += [Q_ref[:, i] for i in range(7)]
    columns += [Qd_ref[:, i] for i in range(7)]
    columns += [Qdd_ref[:, i] for i in range(7)]

    if Q_meas_interp is not None:
        columns += [Q_meas_interp[:, i] for i in range(7)]
    if Qd_meas_interp is not None:
        columns += [Qd_meas_interp[:, i] for i in range(7)]
    if Q_err is not None:
        columns += [Q_err[:, i] for i in range(7)]
    if Qd_err is not None:
        columns += [Qd_err[:, i] for i in range(7)]

    data = np.column_stack(columns)
    np.savetxt(path, data, delimiter=",", header=",".join(header), comments="")


def plot_trajectory_comparison(
    t_ref: np.ndarray,
    Q_ref: np.ndarray,
    Qd_ref: np.ndarray,
    t_meas: np.ndarray,
    Q_meas: np.ndarray,
    Qd_meas: np.ndarray,
    joints: list[int] | None = None,
    save_path: Path | None = None,
    show: bool = True,
) -> None:
    """Plot reference vs measured joint trajectories and errors.

    Left column: positions.
    Right column: velocities.
    Last row: error norms for q and dq.
    """
    if Q_ref.ndim != 2 or Q_ref.shape[1] != 7:
        raise ValueError("Q_ref must be (N,7)")
    if Qd_ref.ndim != 2 or Qd_ref.shape[1] != 7:
        raise ValueError("Qd_ref must be (N,7)")
    if Q_meas.ndim != 2 or Q_meas.shape[1] != 7:
        raise ValueError("Q_meas must be (M,7)")
    if Qd_meas.ndim != 2 or Qd_meas.shape[1] != 7:
        raise ValueError("Qd_meas must be (M,7)")

    if joints is None:
        joints = list(range(7))

    t_ref = np.asarray(t_ref).reshape(-1)
    t_meas = np.asarray(t_meas).reshape(-1)

    if not np.all(np.diff(t_meas) > 0):
        idx = np.argsort(t_meas)
        t_meas = t_meas[idx]
        Q_meas = Q_meas[idx]
        Qd_meas = Qd_meas[idx]

    Q_meas_interp = np.column_stack([np.interp(t_ref, t_meas, Q_meas[:, j]) for j in range(7)])
    Qd_meas_interp = np.column_stack([np.interp(t_ref, t_meas, Qd_meas[:, j]) for j in range(7)])

    Q_err = Q_ref - Q_meas_interp
    Qd_err = Qd_ref - Qd_meas_interp

    q_rmse = np.sqrt(np.mean(Q_err**2, axis=0)) * 180.0 / np.pi
    dq_rmse = np.sqrt(np.mean(Qd_err**2, axis=0)) * 180.0 / np.pi

    fig, axes = plt.subplots(
        nrows=len(joints) + 1,
        ncols=2,
        figsize=(14, 2.6 * (len(joints) + 1)),
        sharex="col",
    )

    if len(joints) == 1:
        axes = np.asarray(axes).reshape(2, 2)

    for i, j in enumerate(joints):
        ax_q = axes[i, 0]
        ax_dq = axes[i, 1]

        if j == 0:
            ax_q.plot(t_ref, Q_ref[:, j], label="reference", color="C0")
            ax_q.plot(t_ref, Q_meas_interp[:, j], label="measured", color="C1", linestyle="--")
        else:
            ax_q.plot(t_ref, Q_ref[:, j], color="C0")
            ax_q.plot(t_ref, Q_meas_interp[:, j], color="C1", linestyle="--")

        ax_q.set_ylabel(f"$j_{j} (q)$ [rad]")
        ax_q.legend(loc="upper right")
        ax_q.grid(True)
        ax_q.set_title(f"Joint {j} position, RMSE={q_rmse[j]:.4f} deg")

        if j == 0:
            ax_dq.plot(t_ref, Qd_ref[:, j], label="reference", color="C0")
            ax_dq.plot(t_ref, Qd_meas_interp[:, j], label="measured", color="C1", linestyle="--")
        else:
            ax_dq.plot(t_ref, Qd_ref[:, j], color="C0")
        ax_dq.plot(t_ref, Qd_meas_interp[:, j], color="C1", linestyle="--")

        ax_dq.set_ylabel(rf"$j_{j} (\dot{{q}})$ [rad/s]")
        ax_dq.legend(loc="upper right")
        ax_dq.grid(True)
        ax_dq.set_title(f"Joint {j} velocity, RMSE={dq_rmse[j]:.4f} deg/s")

    q_err_norm = np.linalg.norm(Q_err, axis=1)
    dq_err_norm = np.linalg.norm(Qd_err, axis=1)

    ax_q_err = axes[-1, 0]
    ax_q_err.plot(t_ref, q_err_norm, color="k")
    ax_q_err.set_ylabel(r"$\|\Delta{\mathbf{q}}\|$ [deg]")
    ax_q_err.set_xlabel("time (s)")
    ax_q_err.grid(True)
    ax_q_err.set_title(
        f"Position error norm, max={q_err_norm.max():.4f}, "
        f"rms={np.sqrt(np.mean(q_err_norm**2)):.4f}"
    )

    ax_dq_err = axes[-1, 1]
    ax_dq_err.plot(t_ref, dq_err_norm, color="k")
    ax_dq_err.set_ylabel(r"$\|\Delta{\dot{\mathbf{q}}}\|$ [deg/s]")
    ax_dq_err.set_xlabel("time (s)")
    ax_dq_err.grid(True)
    ax_dq_err.set_title(
        f"Velocity error norm, max={dq_err_norm.max():.4f}, "
        f"rms={np.sqrt(np.mean(dq_err_norm**2)):.4f}"
    )

    fig.tight_layout()
    if save_path is not None:
        fig.savefig(str(save_path), dpi=200)
    if show:
        plt.show()


def _extract_state_sample(msg: dict) -> tuple[float, list[float] | None, list[float] | None]:
    """Extract timestamp, joint angles and joint velocities from a state msg.

    Returns (timestamp, joints_or_None, velocities_or_None).
    """

    ts = float(msg.get("timestamp", time.time()))

    robot_state = msg.get("robot", {})
    joints = None
    velocities = None

    if isinstance(robot_state, dict):
        joints = robot_state.get("joint_angles")
        velocities = robot_state.get("joint_velocities")

    if joints is None:
        joints = msg.get("joint_angles")
    if velocities is None:
        velocities = msg.get("joint_velocities")

    if joints is not None and len(joints) != 7:
        joints = None
    if velocities is not None and len(velocities) != 7:
        velocities = None

    return ts, joints, velocities


def _prepare_measured_signals(
    t_meas: np.ndarray,
    Q_meas: np.ndarray,
    Qd_meas: np.ndarray | None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Sort, deduplicate and align measured signals; compute velocities if absent.

    Returns cleaned (t_meas, Q_meas, Qd_meas) all aligned and zero-based time.
    """

    order = np.argsort(t_meas)
    t_meas = t_meas[order]
    Q_meas = Q_meas[order]

    if Qd_meas is not None:
        Qd_meas = Qd_meas[order]

    keep = np.ones(t_meas.shape[0], dtype=bool)
    keep[1:] = np.diff(t_meas) > 0.0

    t_meas = t_meas[keep]
    Q_meas = Q_meas[keep]

    if Qd_meas is not None:
        Qd_meas = Qd_meas[keep]

    t_meas = t_meas - t_meas[0]

    if Qd_meas is None:
        if t_meas.shape[0] >= 2:
            Qd_meas = np.gradient(Q_meas, t_meas, axis=0)
        else:
            Qd_meas = np.zeros_like(Q_meas)

    return t_meas, Q_meas, Qd_meas  # type: ignore


def keep_joints_mask(Q, Qd, keep_list_1based):
    keep_idx = keep_list_1based
    mask = np.zeros(7, dtype=bool)
    mask[keep_idx] = True

    Q_new = Q.copy()
    Qd_new = Qd.copy()
    Q_new[:, ~mask] = 0.0
    Qd_new[:, ~mask] = 0.0

    return Q_new, Qd_new


def run(model: str, task: str) -> None:
    """Load, resample, send trajectory to the robot, record and compare."""

    contact_opt_root = Path(os.environ["CONTACT_OPT_ROOT"]).expanduser().resolve()

    results_root = (contact_opt_root / "results" / model / task).resolve()

    files_dir = results_root / "files"
    figures_dir = results_root / "figures"

    files_dir.mkdir(parents=True, exist_ok=True)
    figures_dir.mkdir(parents=True, exist_ok=True)

    traj_path = files_dir / "raw_results.npz"

    meas_path = files_dir / "gazebo_results.npz"
    csv_path = files_dir / "gazebo_results.csv"
    png_path = figures_dir / "gazebo_results.png"
    txt_path = files_dir / "gazebo_metrics.txt"

    if not traj_path.exists():
        raise FileNotFoundError(
            f"Trajectory file not found: {traj_path}\n"
            "Expected arrays inside the .npz file: t, Q, Qd"
        )

    robot = SawyerRobot()

    t_raw, Q_raw, Qd_raw = load_trajectory_from_npz(traj_path)
    t, Q, Qd, Qdd = resample_trajectory(t_raw, Q_raw, Qd_raw, dt=0.01)
    t_ref = t - t[0]

    # Q, Qd = keep_joints_mask(Q, Qd, [5])

    _log_banner("Trajectory Execution Client")
    _log_kv("Trajectory file", str(traj_path))
    _log_kv("Final time [s]", _fmt_scalar(t_raw[-1]))
    _log_kv("Samples", f"{len(t):12d}")
    _log_kv("Time step [s]", _fmt_scalar(t[1] - t[0]))

    try:
        ping = robot.ping()
        _log_kv("Ping [ms]", _fmt_scalar(ping))

        try:
            _log_info("Moving to initial configuration...")
            _log_vector("Target q0", Q[0])

            robot.arm.move(
                joints=type(robot.arm.get_joints()).from_list(Q[0].tolist()),
                timeout=30.0,
            )

            current_after_move = robot.arm.get_joints().to_list()
            _log_vector("State after move", current_after_move)

            move_err = np.asarray(current_after_move, dtype=float) - Q[0]
            _log_vector("Move error", move_err)

            _log_info("Streaming trajectory...")

            host = getattr(robot._client, "host", "localhost")
            state_port = getattr(robot._client, "state_port", 5556)

            rec_times: list[float] = []
            rec_Q: list[list[float]] = []
            rec_Qd: list[list[float]] = []
            stop_event = threading.Event()

            def _recorder():
                ctx = zmq.Context()
                sub = ctx.socket(zmq.SUB)
                try:
                    sub.connect(f"tcp://{host}:{state_port}")
                    sub.setsockopt_string(zmq.SUBSCRIBE, "")
                    poller = zmq.Poller()
                    poller.register(sub, zmq.POLLIN)
                    _log_info(f"Recorder connected to tcp://{host}:{state_port}")

                    while not stop_event.is_set():
                        socks = dict(poller.poll(timeout=200))
                        if sub in socks and socks[sub] == zmq.POLLIN:
                            try:
                                msg = sub.recv_json(flags=0)
                            except Exception:
                                continue

                            ts, joints, velocities = _extract_state_sample(msg)  # type: ignore

                            if joints is not None:
                                rec_times.append(float(ts))
                                rec_Q.append([float(x) for x in joints])

                                if velocities is not None:
                                    rec_Qd.append([float(x) for x in velocities])
                finally:
                    try:
                        sub.close()
                        ctx.term()
                    except Exception:
                        pass

            recorder_thread = threading.Thread(target=_recorder, daemon=True)
            recorder_thread.start()

            ok = robot.arm.stream_trajectory(Q, Qd, Qdd)
            _log_kv("Trajectory execution", str(ok))

            stop_event.set()
            recorder_thread.join(timeout=5.0)

            if rec_times and rec_Q:
                t_meas = np.asarray(rec_times, dtype=float)
                Q_meas = np.asarray(rec_Q, dtype=float)

                if len(rec_Qd) == len(rec_Q):
                    Qd_meas_raw = np.asarray(rec_Qd, dtype=float)
                else:
                    Qd_meas_raw = None
                    _log_warn("Measured joint velocities unavailable. Estimating numerically.")

                t_meas, Q_meas, Qd_meas = _prepare_measured_signals(
                    t_meas=t_meas,
                    Q_meas=Q_meas,
                    Qd_meas=Qd_meas_raw,
                )

                Q_meas_interp = np.column_stack(
                    [np.interp(t_ref, t_meas, Q_meas[:, j]) for j in range(7)]
                )
                Qd_meas_interp = np.column_stack(
                    [np.interp(t_ref, t_meas, Qd_meas[:, j]) for j in range(7)]
                )

                Q_err = Q - Q_meas_interp
                Qd_err = Qd - Qd_meas_interp

                q_rmse = np.sqrt(np.mean(Q_err**2, axis=0))
                dq_rmse = np.sqrt(np.mean(Qd_err**2, axis=0))
                q_err_norm = np.linalg.norm(Q_err, axis=1)
                dq_err_norm = np.linalg.norm(Qd_err, axis=1)

                np.savez_compressed(
                    meas_path,
                    t_ref=t_ref,
                    Q_ref=Q,
                    Qd_ref=Qd,
                    Qdd_ref=Qdd,
                    t_meas=t_meas,
                    Q_meas=Q_meas,
                    Qd_meas=Qd_meas,
                    Q_meas_interp=Q_meas_interp,
                    Qd_meas_interp=Qd_meas_interp,
                    Q_err=Q_err,
                    Qd_err=Qd_err,
                    q_rmse=q_rmse,
                    dq_rmse=dq_rmse,
                    q_err_norm=q_err_norm,
                    dq_err_norm=dq_err_norm,
                )
                save_trajectory_comparison_csv(
                    path=csv_path,
                    t_ref=t_ref,
                    Q_ref=Q,
                    Qd_ref=Qd,
                    Qdd_ref=Qdd,
                    Q_meas_interp=Q_meas_interp,
                    Qd_meas_interp=Qd_meas_interp,
                    Q_err=Q_err,
                    Qd_err=Qd_err,
                )

                metrics_out = {
                    "q_rmse": q_rmse,
                    "dq_rmse": dq_rmse,
                    "max_q_err_norm": float(np.max(q_err_norm)),
                    "rms_q_err_norm": float(np.sqrt(np.mean(q_err_norm**2))),
                    "max_dq_err_norm": float(np.max(dq_err_norm)),
                    "rms_dq_err_norm": float(np.sqrt(np.mean(dq_err_norm**2))),
                }

                extra_out = {
                    "recorded_samples": int(len(t_meas)),
                    "reference_tf_s": float(t_ref[-1]),
                    "measurement_tf_s": float(t_meas[-1]),
                    "target_q0": Q[0],
                    "measured_q0": Q_meas_interp[0],
                    "target_qf": Q[-1],
                    "measured_qf": Q_meas_interp[-1],
                    "final_q_err": Q_err[-1],
                    "final_dq_err": Qd_err[-1],
                }

                write_metrics_txt(
                    txt_path,
                    metrics_out,
                    extra=extra_out,
                )

                current_after_move = robot.arm.get_joints().to_list()

                _log_banner("Execution Summary")
                _log_kv("NPZ results", str(meas_path))
                _log_kv("CSV results", str(csv_path))
                _log_kv("Plot results", str(png_path))
                _log_kv("TXT metrics", str(txt_path))
                _log_kv("Recorded samples", f"{len(t_meas):12d}")
                _log_kv("Measurement tf [s]", _fmt_scalar(t_meas[-1]))
                _log_vector("Target qf", Q[-1])
                _log_vector("Final q", current_after_move)
                _log_vector("Final q error", Q_err[-1])
                _log_vector("Final dq error", Qd_err[-1])
                _log_vector("q RMSE", q_rmse)
                _log_vector("dq RMSE", dq_rmse)
                _log_kv("max ||q_err||", _fmt_scalar(np.max(q_err_norm)))
                _log_kv("rms ||q_err||", _fmt_scalar(np.sqrt(np.mean(q_err_norm**2))))
                _log_kv("max ||dq_err||", _fmt_scalar(np.max(dq_err_norm)))
                _log_kv("rms ||dq_err||", _fmt_scalar(np.sqrt(np.mean(dq_err_norm**2))))

                try:
                    plot_trajectory_comparison(
                        t_ref,
                        Q,
                        Qd,
                        t_meas,
                        Q_meas,
                        Qd_meas,
                        save_path=png_path,
                    )
                except Exception as e:
                    _log_warn(f"Plotting failed: {e}")
            else:
                np.savez_compressed(
                    meas_path,
                    t_ref=t_ref,
                    Q_ref=Q,
                    Qd_ref=Qd,
                    Qdd_ref=Qdd,
                )
                save_trajectory_comparison_csv(
                    path=csv_path,
                    t_ref=t_ref,
                    Q_ref=Q,
                    Qd_ref=Qd,
                    Qdd_ref=Qdd,
                )
                _log_warn("No Gazebo state messages received. Saved reference only.")
                _log_kv("NPZ results", str(meas_path))
                _log_kv("CSV results", str(csv_path))

        except Exception as e:
            _log_error(f"Error during trajectory execution: {e}")
    finally:
        _log_banner("Finalization")
        robot.close()


if __name__ == "__main__":
    run(model="sawyer_circle_planar2dof", task="SYS_ORT_TASK_CEFS")
