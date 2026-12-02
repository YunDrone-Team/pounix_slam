#!/usr/bin/env python3
"""Validate and launch the selected ROS 2 odometry producer."""

import argparse
import fcntl
import os
from pathlib import Path
import subprocess
import sys

VARIABLE = "SUNRAY_ODOM_BACKEND"
DEFAULT_BACKEND = "pointlio"
LAUNCH_FILES = {
    "pointlio": ("point_lio", "drone3plot.launch.py"),
    "fastlio": ("fast_lio", "mapping.launch.py"),
}


def configured_backend(env_file=None):
    value = os.environ.get(VARIABLE)
    if value is None and env_file:
        try:
            text = Path(env_file).read_text(encoding="utf-8")
        except FileNotFoundError:
            text = ""
        for line in text.splitlines():
            key, delim, candidate = line.partition("=")
            if delim and key.strip() == VARIABLE:
                value = candidate.strip()
    if value is None:
        return DEFAULT_BACKEND
    if value not in LAUNCH_FILES:
        raise ValueError(
            f"{VARIABLE}={value!r}: expected one of {', '.join(sorted(LAUNCH_FILES))}"
        )
    return value


def running_backend(state_dir):
    """A stale file is not a running process; only the held lease is evidence."""
    try:
        with (Path(state_dir) / "producer.lock").open(encoding="ascii") as lease:
            try:
                fcntl.flock(lease, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                backend = lease.read(16).strip()
                return backend if backend in LAUNCH_FILES else None
            return None
    except (OSError, UnicodeError):
        return None


def launch_command(backend, fastlio_config=None, use_sim_time=None):
    package, launch = LAUNCH_FILES[backend]
    try:
        result = subprocess.run(["ros2", "pkg", "prefix", package], check=True,
                                capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError) as exc:
        raise ValueError(f"{backend}: ROS 2 package {package} is not available") from exc
    prefix = Path(result.stdout.strip())
    if not prefix.is_absolute() or not (prefix / "share" / package / "launch" / launch).is_file():
        raise ValueError(f"{backend}: ROS 2 launch entry {package}/{launch} is not installed")
    argv = ["ros2", "launch", package, launch]
    if backend == "fastlio":
        argv.extend(["rviz:=false", "start_livox_driver:=false"])
        if fastlio_config:
            argv.append(f"config_file:={fastlio_config}")
    if use_sim_time is not None:
        argv.append(f"use_sim_time:={use_sim_time}")
    return argv


def run(argv, backend, state_dir):
    state_dir.mkdir(parents=True, exist_ok=True)
    with (state_dir / "producer.lock").open("a+b") as lease:
        try:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError("an odometry producer already owns this runtime directory") from exc
        lease.seek(0)
        lease.truncate()
        lease.write((backend + "\n").encode("ascii"))
        lease.flush()
        os.set_inheritable(lease.fileno(), True)
        print(f"[sunray-odom] launching {backend}", flush=True)
        os.execvp(argv[0], argv)


def default_state_root():
    repo = os.getenv("DRONE3PLOT_STATE_ROOT") or os.getenv("SUNRAY_SLAM_ROOT")
    if repo:
        return Path(repo) / ".runtime"
    source = Path(__file__).resolve()
    if source.parent.name == "scripts":
        return source.parents[1] / ".runtime"
    return Path(os.getenv("XDG_STATE_HOME") or Path.home() / ".local" / "state") / "sunray_slam"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--selected", action="store_true", help="print the configured backend without ROS")
    mode.add_argument("--preflight", action="store_true")
    mode.add_argument("--check-restart", action="store_true")
    mode.add_argument("--require-running", action="store_true")
    parser.add_argument("--fastlio-config")
    parser.add_argument("--use-sim-time", choices=("true", "false"))
    args = parser.parse_args()
    root = default_state_root()
    state_dir = Path(os.getenv("SUNRAY_ODOM_RUNTIME_DIR") or root / "odometry")
    try:
        backend = configured_backend(os.getenv("SUNRAY_ODOM_ENV_FILE") or root / "odometry.env")
        if args.selected:
            print(backend)
            return 0
        if args.require_running:
            active = running_backend(state_dir)
            if active != backend:
                raise ValueError(f"requested {backend}, running {active or 'unverified'}; start the selected producer first")
            return 0
        argv = launch_command(backend, args.fastlio_config, args.use_sim_time)
        if args.preflight and running_backend(state_dir):
            raise ValueError("stop the current odometry producer before starting a new one")
        if args.check_restart:
            active = running_backend(state_dir)
            if active and active != backend:
                raise ValueError(f"running {active}; stop it before switching to {backend}")
        if not (args.preflight or args.check_restart):
            run(argv, backend, state_dir)
    except (OSError, ValueError) as exc:
        print(f"[sunray-odom] {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
