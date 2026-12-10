# Final: Open Duck Mini V2 sim2sim gate before real-robot deployment

**Deliverables:** your ONNX policy, two gate reports, a video and a one-page analysis (100 points). [中文版說明](README_zh_TW.md)

You train an Open Duck Mini V2 walking policy in mjlab, with the same setup as
`pineapple_rl_mjlab` task `Mjlab-Velocity-Flat-OpenDuck-Mini-V2`. Before it may run on the real robot, it
must pass this **sim2sim gate**. The gate runs the exported ONNX policy in plain CPU MuJoCo, a different
simulator from the GPU MuJoCo Warp used in training, with no mjlab code involved. It is deliberately **harder
than training**:

* **Noisier observations**: twice the training noise, plus constant sensor biases, head-joint noise and
  occasional wrong foot-contact bits.
* **Randomized actuator output**: per-joint servo stiffness, damping, friction and torque limits, servo
  zero offsets, longer action delay and torque noise.

A real robot has all of these, and none of them is exactly what training randomized. A policy that only
works in mjlab play mode should be caught here, not on the robot.

## What is in this folder

| Path | What it is |
|---|---|
| `sim2sim/openduck_sim2sim.py` | The runtime: builds the 101-value observation from MuJoCo sensors, applies the 14 actions exactly like the mjlab task (per-sign 0.25 rad scale, 5.24 rad/s target slew, native position servos). Viewer with keyboard teleop, or headless with a fixed command. |
| `sim2sim/perturbations.py` | Observation noise and actuator randomization. |
| `sim2sim/stress_test.py` | **The gate.** Runs 9 test segments × 10 seeds and writes a PASS/FAIL report. |
| `sim2sim/config/open_duck_mini_v2.yaml` | Robot/control settings (copied from the training task; do not edit) and the perturbation profiles. |
| `robot/open_duck_mini_v2/` | The training MJCF with backlash joints, plus a floor (Apache-2.0, see `NOTICE.md`). |
| `tests/` | Unit tests of the runtime and the perturbations. |

With `--profile nominal` the runtime reproduces mjlab play mode **bit for bit**: we checked that joint
positions and motor targets match the original `pineapple_rl_mjlab` sim2sim harness exactly. A difference
you see between `nominal` and `stress` is therefore caused by the perturbations, not by a mismatch between
the simulators.

## Profiles

All values live in `config/open_duck_mini_v2.yaml`. "Training" means `open_duck_mini_v2/env_cfgs.py`.

| Perturbation | `nominal` (play mode) | `train` | **`stress` (the gate)** |
|---|---|---|---|
| Observation noise (uniform): gyro, accel, joint pos (hip/knee/ankle), joint vel | none | ×1: ±0.1, ±0.05, ±0.03/0.05/0.08 rad, ±2.5 rad/s | **×2** |
| Head joint position noise | none | none | ±0.02 rad |
| Constant bias per episode: gyro / accelerometer / joint encoders | none | none | ±0.02 rad/s / ±0.2 m/s² / ±0.02 rad |
| Foot-contact bit flipped | never | never | 2% of steps |
| Action delay per episode | 0 | 0–2 steps | **0–3 steps** (0–60 ms) |
| Servo stiffness Kp, joint damping, joint friction (each joint) | ×1 | ×[0.9, 1.1] | **×[0.8, 1.2]** |
| Servo torque limit (each joint) | ×1 | ×1 | ×[0.8, 1.0] |
| Servo zero offset (calibration error) | 0 | ±0.03 rad | ±0.03 rad |
| Torque noise on each joint (Gaussian, held per control step) | 0 | 0 | 3% of the torque limit |

## 1. Setup

Run everything from your `pineapple_rl_mjlab` checkout, so the sim2sim uses the same MuJoCo version as
training (it already has mujoco, onnxruntime, pyyaml and matplotlib):

```bash
cd pineapple_rl_mjlab
uv run python -m unittest discover -s /path/to/mujoco_course/final/tests -p 'test_*.py'
```

Alternatively `pip install -r final/requirements.txt` in any Python 3.10+ environment.

## 2. Train and export

Train with the course setup, `uv run train Mjlab-Velocity-Flat-OpenDuck-Mini-V2` (see the task's README in
`pineapple_rl_mjlab`). The runner exports an ONNX next to the checkpoints whenever it saves, at
`logs/rsl_rl/open_duck_mini_v2_tracking/<run>/<run>.onnx`. It always corresponds to the **last saved**
checkpoint. Its metadata (observation order, history and scales) is read by the sim2sim. A policy with
another observation layout is rejected with an error.

## 3. Run the gate

```bash
uv run python /path/to/mujoco_course/final/sim2sim/stress_test.py --policy <run>.onnx --profile nominal
uv run python /path/to/mujoco_course/final/sim2sim/stress_test.py --policy <run>.onnx              # stress = the gate
```

Each run is 90 episodes of 20 s, run in parallel. It took 15 s on a 20-thread desktop CPU; expect a few
minutes on a 4-core laptop. Reports are written to `final/outputs/<policy>_<profile>.json`.
Keep the default `--seed 0`, `--episodes 10` and `--duration 20` for the graded reports.

| Segment | Command (vx m/s, vy m/s, yaw rad/s) | Checked |
|---|---|---|
| stand | 0, 0, 0 | survival, drift |
| forward | 0.1, 0, 0 | survival, tracking |
| left / right | 0, ±0.1, 0 | survival, tracking |
| yaw_left / yaw_right | 0, 0, ±0.5 | survival, tracking |
| forward_turn | 0.1, 0, 0.5 | survival, tracking |
| backward | −0.1, 0, 0 | survival only (a known weak spot of this task) |
| push_stand | 0, 0, 0 with a 0.3 m/s push every 5 s | survival only |

An episode fails when the trunk tilts more than 0.9 rad (the training termination). Tracking is the mean
trunk velocity in the yaw-aligned frame after the first 2 s, averaged over the surviving episodes.

**PASS** requires all of the following:

* overall survival ≥ 90% and every segment ≥ 80%;
* in every tracked segment, the mean velocity on **every axis** within half of the test command of its
  command: |error| ≤ 0.05 m/s for vx and vy, ≤ 0.25 rad/s for yaw. That means at least half the
  commanded speed in the right direction, and no more drift than that on the other axes.

**Only a policy whose `stress` report says PASS may be deployed on the real robot.**

## 4. Debug and film

```bash
uv run python /path/to/mujoco_course/final/sim2sim/openduck_sim2sim.py --policy <run>.onnx --profile stress
```

This opens the MuJoCo viewer with keyboard teleop:

* **Viewer window:** arrows for forward/back and yaw, Page Up/Down for lateral, Enter to stop.
* **Terminal:** W/S, Q/E and A/D for the same axes, SPACE to stop, **B for a push**, and T/G, Y/H, J/L, U/O
  for the head (P makes it neutral).

Each command is printed in the terminal. To debug, use `--command 0.1,0,0 --headless --plot out.png` for
one fixed command and `--seed N` for another set of perturbation samples.

**Video:** use one continuous screen recording, at least 60 s long, of the viewer **and** the terminal
(the terminal shows the profile line and every command). Run it with `--profile stress`, in this order:

1. stand for 5 s;
2. forward;
3. left, then right;
4. turn left, then turn right;
5. forward + turn;
6. stop;
7. press B three times while standing.

## 5. Analysis (one page)

Compare your `nominal` and `stress` reports. Which segments got worse, and by how much? Which
perturbation hurts your policy most? Find out with your own profile in the YAML, e.g. only the delay, or
only the actuator scales, and run `stress_test.py --profile <yours>`. What would you change in training
because of this? If your first policy failed the gate, describe what you changed to make it pass.

## Grading (100 points)

| Item | Points |
|---|---:|
| `stress` report: survival (overall and per segment) | 40 |
| `stress` report: tracking in the tracked segments | 20 |
| Video: complete, continuous, stress profile, commands visible | 20 |
| Analysis: nominal vs stress comparison and an explained training change | 20 |

Hand in both report JSON files unchanged, together with the ONNX. The policy file named at the start of
the video must be that ONNX, and its SHA-256 must equal `policy_sha256` in the reports. We may re-run it
through the gate. Do not edit the `stress` profile in the YAML: each report records `config_sha256` and the
profile values it used, and a report made with a changed profile does not count. Put your own experiments in
new profiles instead.
