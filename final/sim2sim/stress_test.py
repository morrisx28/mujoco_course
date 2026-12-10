"""Final-exam sim2sim gate for an Open Duck Mini V2 policy.

    python final/sim2sim/stress_test.py --policy my.onnx                    # stress profile (the gate)
    python final/sim2sim/stress_test.py --policy my.onnx --profile nominal  # mjlab play mode, for comparison

Runs every segment below for ``--episodes`` seeds of ``--duration`` seconds, each with fresh
perturbation samples, and writes ``final/outputs/<policy>_<profile>.json``. Tracking uses the trunk
velocity in the yaw-aligned frame, averaged after the first 2 s of each surviving episode. An
episode fails when the trunk tilts more than 0.9 rad (the training termination).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

# name, (vx, vy, yaw), push, tracked: the backward case is survival-only (a known weak spot of the
# reference task, see the README) and the push case checks recovery, not tracking.
SEGMENTS = (
  ("stand", (0.0, 0.0, 0.0), False, True),
  ("forward", (0.1, 0.0, 0.0), False, True),
  ("left", (0.0, 0.1, 0.0), False, True),
  ("right", (0.0, -0.1, 0.0), False, True),
  ("yaw_left", (0.0, 0.0, 0.5), False, True),
  ("yaw_right", (0.0, 0.0, -0.5), False, True),
  ("forward_turn", (0.1, 0.0, 0.5), False, True),
  ("backward", (-0.1, 0.0, 0.0), False, False),
  ("push_stand", (0.0, 0.0, 0.0), True, False),
)
PUSH_INTERVAL_S = 5.0
PUSH_VELOCITY = 0.3

# Pass criteria. Tracking: on every axis the mean velocity of the surviving episodes must be
# within half of the test command (0.1 m/s, 0.5 rad/s) of the command: at least half the
# commanded speed in the right direction, and no more drift than that on the other axes.
MIN_SURVIVAL_TOTAL = 0.90
MIN_SURVIVAL_SEGMENT = 0.80
MAX_LIN_ERROR = 0.05  # m/s
MAX_YAW_ERROR = 0.25  # rad/s

FINAL_DIR = Path(__file__).resolve().parents[1]


def _episode(job: tuple) -> dict:
  policy_path, config_path, profile, seed, command, push, duration = job
  os.environ.setdefault("OMP_NUM_THREADS", "1")
  import openduck_sim2sim as sim
  from perturbations import load_profile

  config = sim.OpenDuckConfig.load(config_path)
  policy = sim.OnnxPolicy(policy_path)
  model = sim.build_model(config)
  perturbation = load_profile(config.raw, profile, config, seed=seed)
  cmd = np.array(command, np.float32)
  log = sim.run_episode(
    model, config, policy, lambda: cmd, duration, perturbation=perturbation,
    push_interval=PUSH_INTERVAL_S if push else None, push_velocity=PUSH_VELOCITY,
  )  # fmt: skip
  return {"seed": seed, "lag": perturbation.lag, **sim.summarize(log)}


def sha256(path: str) -> str:
  return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def config_sha256(raw_config: dict, profile: str) -> str:
  """Hash of the robot/control settings plus the profile used. Adding other profiles does not change it;
  editing the robot settings or the profile itself does."""
  used = {**raw_config, "profiles": {profile: raw_config["profiles"][profile]}}
  return hashlib.sha256(json.dumps(used, sort_keys=True).encode()).hexdigest()


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  parser.add_argument("--policy", required=True)
  parser.add_argument("--profile", default="stress")
  parser.add_argument("--episodes", type=int, default=10, help="seeds per segment")
  parser.add_argument("--duration", type=float, default=20.0, help="seconds per episode")
  parser.add_argument("--seed", type=int, default=0, help="base seed (keep 0 for the graded report)")
  parser.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) // 2))
  parser.add_argument("--config", default=str(Path(__file__).resolve().parent / "config" / "open_duck_mini_v2.yaml"))
  parser.add_argument("--output", help="report path (default final/outputs/<policy>_<profile>.json)")
  args = parser.parse_args()

  jobs, keys = [], []
  for s, (name, command, push, _) in enumerate(SEGMENTS):
    for i in range(args.episodes):
      seed = args.seed * 100_000 + s * 1_000 + i
      jobs.append((args.policy, args.config, args.profile, seed, command, push, args.duration))
      keys.append(name)
  print(f"{len(jobs)} episodes ({len(SEGMENTS)} segments x {args.episodes}) of {args.duration:.0f} s, "
        f"profile {args.profile}, {args.workers} workers")
  np.set_printoptions(suppress=True)
  with ProcessPoolExecutor(args.workers) as pool:
    results = list(pool.map(_episode, jobs))

  segments, failures, total_ok = {}, [], 0
  header = f"{'segment':13s} {'command':>18s} {'survive':>8s} {'mean vel (vx, vy, yaw)':>26s} {'|err| (vx, vy, yaw)':>24s} {'tilt':>6s}"
  print(header + "\n" + "-" * len(header))
  for name, command, push, tracked in SEGMENTS:
    eps = [r for r, k in zip(results, keys, strict=True) if k == name]
    alive = [e for e in eps if e["fell_at_s"] is None]
    survival = len(alive) / len(eps)
    total_ok += len(alive)
    entry = {"command": list(command), "push": push, "tracked": tracked, "survival": survival, "episodes": eps}
    line = f"{name:13s} {str(tuple(command)):>18s} {survival:8.2f}"
    if alive and "mean_velocity" in alive[0]:
      mean_vel = np.mean([e["mean_velocity"] for e in alive], axis=0) + 0.0  # no -0.0
      err = np.abs(mean_vel - np.array(command))
      entry["mean_velocity"] = mean_vel.round(4).tolist()
      entry["abs_error"] = err.round(4).tolist()
      line += f" {np.array2string(mean_vel, precision=3, sign=' '):>26s} {np.array2string(err, precision=3):>24s}"
      if tracked and (err[0] > MAX_LIN_ERROR or err[1] > MAX_LIN_ERROR or err[2] > MAX_YAW_ERROR):
        failures.append(f"{name}: tracking error {err.round(3).tolist()} above ({MAX_LIN_ERROR}, {MAX_LIN_ERROR}, {MAX_YAW_ERROR})")
    elif tracked:
      failures.append(f"{name}: no surviving episode to measure tracking")
    line += f" {max(e['max_tilt_deg'] for e in eps):5.1f}°"
    if survival < MIN_SURVIVAL_SEGMENT:
      failures.append(f"{name}: survival {survival:.2f} < {MIN_SURVIVAL_SEGMENT}")
    segments[name] = entry
    print(line)
  overall = total_ok / len(results)
  if overall < MIN_SURVIVAL_TOTAL:
    failures.append(f"overall survival {overall:.2f} < {MIN_SURVIVAL_TOTAL}")
  passed = not failures

  raw_config = yaml.safe_load(Path(args.config).read_text())
  report = {
    "policy": str(Path(args.policy).resolve()),
    "policy_sha256": sha256(args.policy),
    "profile": args.profile,
    "base_seed": args.seed,
    "episodes_per_segment": args.episodes,
    "duration_s": args.duration,
    "config_sha256": config_sha256(raw_config, args.profile),
    "profile_params": raw_config["profiles"][args.profile],
    "criteria": {
      "min_survival_total": MIN_SURVIVAL_TOTAL, "min_survival_segment": MIN_SURVIVAL_SEGMENT,
      "max_lin_error": MAX_LIN_ERROR, "max_yaw_error": MAX_YAW_ERROR,
    },  # fmt: skip
    "overall_survival": overall,
    "segments": segments,
    "failures": failures,
    "result": "PASS" if passed else "FAIL",
  }
  out = Path(args.output) if args.output else FINAL_DIR / "outputs" / f"{Path(args.policy).stem}_{args.profile}.json"
  out.parent.mkdir(parents=True, exist_ok=True)
  out.write_text(json.dumps(report, indent=2))
  print(f"\noverall survival {overall:.2f}")
  for f in failures:
    print("  FAIL:", f)
  print(f"RESULT: {report['result']}  (report -> {out})")


if __name__ == "__main__":
  main()
