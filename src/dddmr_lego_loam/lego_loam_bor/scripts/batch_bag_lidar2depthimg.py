#!/usr/bin/env python3
"""Batch-convert ROS 2 bag folders into projected labeled depth images for YOLO training.

Scans an input directory (default: /root/dddmr_dataset/lite3_collection) for ROS 2
bag folders (directories containing metadata.yaml), runs
`lego_loam_bor/lego_loam_bag_lidar2depthimg_node` headlessly with a per-bag YAML
config derived from `loam_bag_lidar2depthimg_config.yaml`, and saves each bag's
projected images and label JSONs into the corresponding relative subfolder under
`/root/dddmr_dataset/lite3_collection/labeled_dataset`.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import copy
import os
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml


DEFAULT_INPUT_DIR = Path("/root/dddmr_dataset/lite3_manual_collection")
DEFAULT_OUTPUT_DIR = Path("/root/dddmr_dataset/lite3_manual_collection/labeled_dataset")
DEFAULT_TF_ARGS = "0.0 0 1.69 0.0 1.5707 0 base_link dome_lidar"

_STOP_EVENT = threading.Event()


@dataclass
class JobResult:
    rel_path: Path
    status: str  # "ok", "skipped", "failed"
    png_count: int = 0
    json_count: int = 0
    elapsed: float = 0.0
    message: str = ""


def resolve_default_config() -> Path:
    """Resolve loam_bag_lidar2depthimg_config.yaml from the installed lego_loam_bor package."""
    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = Path(get_package_share_directory("lego_loam_bor"))
        candidate = share_dir / "config" / "loam_bag_lidar2depthimg_config.yaml"
        if candidate.is_file():
            return candidate
    except Exception:
        pass

    try:
        out = subprocess.check_output(
            ["ros2", "pkg", "prefix", "--share", "lego_loam_bor"],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        candidate = Path(out) / "config" / "loam_bag_lidar2depthimg_config.yaml"
        if candidate.is_file():
            return candidate
    except Exception:
        pass

    raise FileNotFoundError(
        "Could not locate lego_loam_bor/config/loam_bag_lidar2depthimg_config.yaml. "
        "Source your ROS 2 workspace first or pass --config /path/to/loam_bag_lidar2depthimg_config.yaml."
    )


def discover_bag_dirs(input_dir: Path, output_dir: Path) -> list[Path]:
    """Recursively find ROS 2 bag folders (containing metadata.yaml) under input_dir."""
    input_resolved = input_dir.resolve()
    output_resolved = output_dir.resolve()
    bag_dirs: list[Path] = []

    for root, dirnames, filenames in os.walk(input_resolved):
        root_path = Path(root)

        # Skip output_dir and hidden/staging directories.
        dirnames[:] = sorted(
            d
            for d in dirnames
            if not d.startswith(".") and (root_path / d).resolve() != output_resolved
        )

        if "metadata.yaml" in filenames:
            bag_dirs.append(root_path)
            dirnames[:] = []  # Do not descend inside a bag folder.

    return sorted(bag_dirs)


def detect_bag_format(bag_dir: Path, fallback: str) -> str:
    """Read storage_identifier from rosbag2 metadata.yaml, falling back if unavailable."""
    metadata_path = bag_dir / "metadata.yaml"
    try:
        with metadata_path.open("r", encoding="utf-8") as f:
            meta = yaml.safe_load(f) or {}
        info = meta.get("rosbag2_bagfile_information", {})
        storage_id = info.get("storage_identifier")
        if isinstance(storage_id, str) and storage_id.strip():
            return storage_id.strip()
    except Exception:
        pass
    return fallback


def is_already_converted(target_dir: Path) -> bool:
    """Return True if target_dir already exists and contains generated image outputs."""
    if not target_dir.is_dir():
        return False
    return any(target_dir.glob("*.png"))


def terminate_process(proc: subprocess.Popen[str] | None, timeout: float = 5.0) -> None:
    """Gracefully terminate a subprocess, escalating to SIGKILL if needed."""
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            proc.kill()
            proc.wait(timeout=2.0)
        except Exception:
            pass
    except Exception:
        pass


def start_static_tf(tf_args: list[str], env: dict[str, str]) -> subprocess.Popen[str]:
    """Start static_transform_publisher matching lego_loam_bag_lidar2depthimg.launch."""
    cmd = [
        "ros2",
        "run",
        "tf2_ros",
        "static_transform_publisher",
        *tf_args,
        "--ros-args",
        "-r",
        "__node:=sensor2baselink",
    ]
    return subprocess.Popen(
        cmd,
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        text=True,
    )


def convert_single_bag(
    bag_dir: Path,
    input_dir: Path,
    output_dir: Path,
    base_config: dict[str, Any],
    env_base: dict[str, str],
    bag_format_override: str | None,
    overwrite: bool,
    timeout_sec: float,
    verbose: bool,
    worker_tag: str,
) -> JobResult:
    """Run lego_loam_bag_lidar2depthimg_node on one bag and move output into output_dir."""
    rel_path = bag_dir.resolve().relative_to(input_dir.resolve())
    target_dir = output_dir / rel_path
    t0 = time.monotonic()

    if not overwrite and is_already_converted(target_dir):
        png_count = sum(1 for _ in target_dir.glob("*.png"))
        json_count = sum(1 for _ in target_dir.glob("*.json"))
        return JobResult(
            rel_path=rel_path,
            status="skipped",
            png_count=png_count,
            json_count=json_count,
            elapsed=time.monotonic() - t0,
            message="already converted",
        )

    staging_parent = output_dir / ".staging"
    staging_parent.mkdir(parents=True, exist_ok=True)
    staging_dir = Path(tempfile.mkdtemp(prefix=f"job_{worker_tag}_", dir=staging_parent))

    cfg = copy.deepcopy(base_config)
    bag_reader_params = cfg.setdefault("bag_reader", {}).setdefault("ros__parameters", {})
    bag_reader_params["bag_file_dir"] = str(bag_dir)
    default_fmt = str(bag_reader_params.get("bag_format", "mcap"))
    bag_reader_params["bag_format"] = (
        bag_format_override if bag_format_override else detect_bag_format(bag_dir, default_fmt)
    )

    tmp_yaml = staging_dir / "config.yaml"
    with tmp_yaml.open("w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, sort_keys=False)

    # lego_loam_bag_lidar2depthimg_node concatenates DDDMR_MAPPING_DIR + currentDateTime()
    # without inserting a path separator, so the trailing slash is required.
    node_output_root = staging_dir / "out"
    node_output_root.mkdir(parents=True, exist_ok=True)

    env = dict(env_base)
    env["DDDMR_MAPPING_DIR"] = str(node_output_root) + os.sep

    node_cmd = [
        "ros2",
        "run",
        "lego_loam_bor",
        "lego_loam_bag_lidar2depthimg_node",
        "--ros-args",
        "--params-file",
        str(tmp_yaml),
    ]
    unpause_cmd = [
        "ros2",
        "topic",
        "pub",
        "-r",
        "2",
        "/lego_loam_bag_pause",
        "std_msgs/msg/Bool",
        "{data: false}",
    ]

    node_proc: subprocess.Popen[str] | None = None
    unpause_proc: subprocess.Popen[str] | None = None
    output_lines: list[str] = []

    try:
        node_proc = subprocess.Popen(
            node_cmd,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        unpause_proc = subprocess.Popen(
            unpause_cmd,
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            text=True,
        )

        unpaused = threading.Event()

        def _drain_output() -> None:
            assert node_proc is not None and node_proc.stdout is not None
            for line in node_proc.stdout:
                output_lines.append(line)
                if verbose:
                    sys.stdout.write(f"[{rel_path}] {line}")
                    sys.stdout.flush()
                if (
                    not unpaused.is_set()
                    and (
                        "Processing Frame Number:" in line
                        or "Saved projected image:" in line
                        or "Saved annotation json:" in line
                    )
                ):
                    unpaused.set()

        reader_thread = threading.Thread(target=_drain_output, daemon=True)
        reader_thread.start()

        deadline = time.monotonic() + timeout_sec
        timed_out = False
        while node_proc.poll() is None:
            if _STOP_EVENT.is_set():
                terminate_process(node_proc)
                return JobResult(
                    rel_path=rel_path,
                    status="failed",
                    elapsed=time.monotonic() - t0,
                    message="interrupted",
                )
            if unpaused.is_set() and unpause_proc is not None and unpause_proc.poll() is None:
                terminate_process(unpause_proc, timeout=2.0)
            if time.monotonic() > deadline:
                timed_out = True
                terminate_process(node_proc)
                break
            time.sleep(0.1)

        terminate_process(unpause_proc, timeout=2.0)
        reader_thread.join(timeout=5.0)

        if timed_out:
            return JobResult(
                rel_path=rel_path,
                status="failed",
                elapsed=time.monotonic() - t0,
                message=f"timed out after {timeout_sec:.0f}s",
            )

        rc = node_proc.returncode
        if rc != 0:
            tail = "".join(output_lines[-15:]).strip()
            return JobResult(
                rel_path=rel_path,
                status="failed",
                elapsed=time.monotonic() - t0,
                message=f"node exited with code {rc}\n{tail}",
            )

        generated_dirs = [p for p in node_output_root.iterdir() if p.is_dir()]
        if not generated_dirs:
            return JobResult(
                rel_path=rel_path,
                status="failed",
                elapsed=time.monotonic() - t0,
                message="node finished but created no output directory",
            )

        generated_dir = generated_dirs[0]
        png_count = sum(1 for _ in generated_dir.glob("*.png"))
        json_count = sum(1 for _ in generated_dir.glob("*.json"))

        target_dir.parent.mkdir(parents=True, exist_ok=True)
        if target_dir.exists():
            shutil.rmtree(target_dir)
        shutil.move(str(generated_dir), str(target_dir))

        return JobResult(
            rel_path=rel_path,
            status="ok",
            png_count=png_count,
            json_count=json_count,
            elapsed=time.monotonic() - t0,
        )
    finally:
        terminate_process(unpause_proc, timeout=2.0)
        terminate_process(node_proc, timeout=5.0)
        shutil.rmtree(staging_dir, ignore_errors=True)


def run_worker(
    worker_idx: int,
    bags: list[Path],
    total_bags: int,
    progress_counter: list[int],
    progress_lock: threading.Lock,
    input_dir: Path,
    output_dir: Path,
    base_config: dict[str, Any],
    tf_args: list[str],
    domain_id: int | None,
    bag_format_override: str | None,
    overwrite: bool,
    timeout_sec: float,
    verbose: bool,
) -> list[JobResult]:
    """Process a slice of bags with a dedicated static_transform_publisher and ROS_DOMAIN_ID."""
    env = dict(os.environ)
    if domain_id is not None:
        env["ROS_DOMAIN_ID"] = str(domain_id)

    tf_proc: subprocess.Popen[str] | None = None
    results: list[JobResult] = []
    try:
        if tf_args:
            tf_proc = start_static_tf(tf_args, env)
            time.sleep(0.5)

        for bag_dir in bags:
            if _STOP_EVENT.is_set():
                break
            res = convert_single_bag(
                bag_dir=bag_dir,
                input_dir=input_dir,
                output_dir=output_dir,
                base_config=base_config,
                env_base=env,
                bag_format_override=bag_format_override,
                overwrite=overwrite,
                timeout_sec=timeout_sec,
                verbose=verbose,
                worker_tag=f"w{worker_idx}",
            )
            results.append(res)
            with progress_lock:
                progress_counter[0] += 1
                idx = progress_counter[0]
                if res.status == "ok":
                    print(
                        f"[{idx}/{total_bags}] OK      {res.rel_path} "
                        f"({res.png_count} png, {res.json_count} json, {res.elapsed:.1f}s)",
                        flush=True,
                    )
                elif res.status == "skipped":
                    print(
                        f"[{idx}/{total_bags}] SKIP    {res.rel_path} "
                        f"({res.png_count} png, {res.json_count} json)",
                        flush=True,
                    )
                else:
                    print(
                        f"[{idx}/{total_bags}] FAILED  {res.rel_path} "
                        f"({res.elapsed:.1f}s): {res.message}",
                        file=sys.stderr,
                        flush=True,
                    )
    finally:
        terminate_process(tf_proc, timeout=3.0)

    return results


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Batch-convert ROS 2 bag folders into projected labeled depth images "
            "using lego_loam_bag_lidar2depthimg_node."
        )
    )
    parser.add_argument(
        "--input-dir",
        type=Path,
        default=DEFAULT_INPUT_DIR,
        help=f"Root folder containing ROS 2 bag folders (default: {DEFAULT_INPUT_DIR})",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help=f"Root folder for relative projected image folders (default: {DEFAULT_OUTPUT_DIR})",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=None,
        help="Path to loam_bag_lidar2depthimg_config.yaml (auto-resolved from lego_loam_bor if omitted)",
    )
    parser.add_argument(
        "--bag-format",
        type=str,
        default=None,
        help="Override bag_format (e.g. mcap or sqlite3); by default auto-detected from metadata.yaml",
    )
    parser.add_argument(
        "--tf-args",
        type=str,
        default=DEFAULT_TF_ARGS,
        help=(
            "Arguments for static_transform_publisher matching lego_loam_bag_lidar2depthimg.launch "
            f'(default: "{DEFAULT_TF_ARGS}"). Pass empty string to disable.'
        ),
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=1,
        help="Number of parallel conversion workers, each with an isolated ROS_DOMAIN_ID (default: 1)",
    )
    parser.add_argument(
        "--base-domain-id",
        type=int,
        default=None,
        help="Base ROS_DOMAIN_ID for workers (default: inherit when --workers 1, else 40)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=600.0,
        help="Per-bag timeout in seconds (default: 600)",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Re-convert bags even if the relative output folder already contains .png files",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="List discovered bag folders and target output paths without running conversion",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Stream lego_loam_bag_lidar2depthimg_node stdout/stderr live",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if args.workers < 1:
        print("--workers must be >= 1", file=sys.stderr)
        return 2

    input_dir = args.input_dir.expanduser().resolve()
    output_dir = args.output_dir.expanduser().resolve()

    if not input_dir.is_dir():
        print(f"Input directory does not exist: {input_dir}", file=sys.stderr)
        return 1

    bag_dirs = discover_bag_dirs(input_dir, output_dir)
    if not bag_dirs:
        print(f"No ROS 2 bag folders (metadata.yaml) found under: {input_dir}")
        return 0

    print(f"Found {len(bag_dirs)} bag folder(s) under {input_dir}")
    print(f"Output root: {output_dir}")

    if args.dry_run:
        for bag_dir in bag_dirs:
            rel_path = bag_dir.relative_to(input_dir)
            target_dir = output_dir / rel_path
            status = "SKIP" if (not args.overwrite and is_already_converted(target_dir)) else "RUN "
            print(f"  [{status}] {bag_dir} -> {target_dir}")
        return 0

    config_path = args.config.expanduser().resolve() if args.config else resolve_default_config()
    if not config_path.is_file():
        print(f"Config file not found: {config_path}", file=sys.stderr)
        return 1

    with config_path.open("r", encoding="utf-8") as f:
        base_config = yaml.safe_load(f) or {}

    print(f"Using base config: {config_path}")
    output_dir.mkdir(parents=True, exist_ok=True)

    tf_args = shlex.split(args.tf_args) if args.tf_args.strip() else []

    def _handle_signal(signum: int, _frame: Any) -> None:
        print(f"\nReceived signal {signum}, stopping after terminating active jobs...", file=sys.stderr)
        _STOP_EVENT.set()

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    num_workers = min(args.workers, len(bag_dirs))
    shards: list[list[Path]] = [[] for _ in range(num_workers)]
    for i, bag_dir in enumerate(bag_dirs):
        shards[i % num_workers].append(bag_dir)

    if args.base_domain_id is not None:
        domain_ids: list[int | None] = [args.base_domain_id + i for i in range(num_workers)]
    elif num_workers > 1:
        domain_ids = [40 + i for i in range(num_workers)]
    else:
        domain_ids = [None]

    progress_counter = [0]
    progress_lock = threading.Lock()
    all_results: list[JobResult] = []
    t_start = time.monotonic()

    try:
        if num_workers == 1:
            all_results = run_worker(
                worker_idx=0,
                bags=shards[0],
                total_bags=len(bag_dirs),
                progress_counter=progress_counter,
                progress_lock=progress_lock,
                input_dir=input_dir,
                output_dir=output_dir,
                base_config=base_config,
                tf_args=tf_args,
                domain_id=domain_ids[0],
                bag_format_override=args.bag_format,
                overwrite=args.overwrite,
                timeout_sec=args.timeout,
                verbose=args.verbose,
            )
        else:
            with concurrent.futures.ThreadPoolExecutor(max_workers=num_workers) as pool:
                futures = [
                    pool.submit(
                        run_worker,
                        worker_idx,
                        shards[worker_idx],
                        len(bag_dirs),
                        progress_counter,
                        progress_lock,
                        input_dir,
                        output_dir,
                        base_config,
                        tf_args,
                        domain_ids[worker_idx],
                        args.bag_format,
                        args.overwrite,
                        args.timeout,
                        args.verbose,
                    )
                    for worker_idx in range(num_workers)
                ]
                for fut in concurrent.futures.as_completed(futures):
                    all_results.extend(fut.result())
    finally:
        staging_dir = output_dir / ".staging"
        if staging_dir.is_dir():
            try:
                staging_dir.rmdir()
            except OSError:
                pass

    ok_count = sum(1 for r in all_results if r.status == "ok")
    skip_count = sum(1 for r in all_results if r.status == "skipped")
    fail_count = sum(1 for r in all_results if r.status == "failed")
    total_png = sum(r.png_count for r in all_results)
    total_json = sum(r.json_count for r in all_results)
    total_elapsed = time.monotonic() - t_start

    print(
        f"\nDone in {total_elapsed:.1f}s: "
        f"{ok_count} converted, {skip_count} skipped, {fail_count} failed "
        f"({total_png} png, {total_json} json)."
    )
    return 1 if fail_count > 0 or _STOP_EVENT.is_set() else 0


if __name__ == "__main__":
    raise SystemExit(main())
