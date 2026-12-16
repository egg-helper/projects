"""Start the checkout's simulator bridge on the local ROS 2 installation."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys

import yaml

from openrua import config
from openrua.robot.sim.client import BridgeClient
from openrua.runner.bringup import resolve_robot_files, start_episode
from openrua.sandbox.workspace import seed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", choices=("drawer", "mobile"))
    parser.add_argument("--suite", help="OpenRUA benchmark task suite")
    parser.add_argument("--task-id", type=int, default=0)
    parser.add_argument("--seed", type=int, default=0, help="Episode seed or initial state index")
    args = parser.parse_args()
    if args.task_id < 0 or args.seed < 0:
        parser.error("--task-id and --seed must be nonnegative")

    materials = Path(os.environ["OPENRUA_MATERIALS"])
    run_dir = materials.parent
    run_dir.mkdir(parents=True, exist_ok=True)
    with (run_dir / "sim.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error(f"the {args.scene} simulator is already running")
        return run(args, materials)


def run(args, materials: Path) -> int:
    run_dir = materials.parent
    benchmark = "libero_pro" if args.scene == "drawer" else "robocasa365"
    composed = config.compose(None, bench=benchmark, home=run_dir.parent.parent / "config")
    cfg = composed.cfg
    suite = args.suite or composed.suite
    if suite not in cfg["task"]["suites"]:
        raise ValueError(f"unknown suite {suite!r} for {benchmark}")
    if args.scene == "mobile" and args.task_id != 0:
        raise ValueError("RoboCasa365 uses one task per suite. Use --suite to select it.")

    config.apply_suite_overrides(cfg, suite)
    config.normalize_arms(cfg)
    resolve_robot_files(cfg, run_dir)
    # The benchmark uses Jazzy in its container. Both bridges use the native Humble graph here.
    cfg["machine"]["backend"]["ros_distro"] = "humble"
    # Humble MoveIt reports world as the model frame of the floating Panda SRDF.
    cfg["machine"]["planning"]["planning_frame"] = "world"
    cfg_path = run_dir / "config.yaml"
    cfg_path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    seed(cfg, materials)

    bridge_log = run_dir / "bridge.log"
    moveit_log = run_dir / "moveit.log"
    task_path = run_dir / "task-info.json"
    task_path.unlink(missing_ok=True)
    moveit_log.write_text("")
    command = [
        sys.executable, "-m", "openrua.robot.sim.bridge.main",
        "--config", str(cfg_path), "--task-suite", suite, "--task-id", str(args.task_id),
        "--moveit-log", str(moveit_log),
    ]
    bridge_env = os.environ.copy()
    if args.scene == "mobile":
        # RoboCasa365 pins NumPy 2.2.5. The host's Humble cv_bridge tools use NumPy 1.x.
        packages = run_dir.parent.parent / "mobile-python"
        bridge_env["PYTHONPATH"] = str(packages) + os.pathsep + bridge_env["PYTHONPATH"]
    print(f"启动 {benchmark} / {suite} #{args.task_id} · 日志 {bridge_log}", flush=True)
    with bridge_log.open("w") as log, subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
        text=True, start_new_session=True, env=bridge_env,
    ) as proc:
        client = BridgeClient(proc, args.scene)
        try:
            client.wait_ready(timeout_s=300)
            task = start_episode(client, args.seed)
            if not task.get("ok"):
                raise RuntimeError(f"task_info failed: {task}")
            metadata = {"benchmark": benchmark, "suite": suite, "task_id": args.task_id,
                        "seed": args.seed, **task}
            task_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n")
            print(f"仿真已就绪 · ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']} · {task['language']}", flush=True)
            print(f"机器人文档 {materials} · Ctrl+C 关闭", flush=True)
            return proc.wait()
        except KeyboardInterrupt:
            return 0
        finally:
            stop(proc, client)


def stop(proc: subprocess.Popen, client: BridgeClient) -> None:
    try:
        if proc.poll() is None:
            client.rpc({"cmd": "shutdown"}, timeout_s=4)
            proc.wait(timeout=8)
    except (OSError, RuntimeError, subprocess.TimeoutExpired):
        pass
    # Stop any remaining MoveIt launch processes in this bridge's process group.
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        raise SystemExit(main())
    except (ValueError, RuntimeError, TimeoutError) as error:
        raise SystemExit(str(error)) from error
