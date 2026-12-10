"""Open Duck Mini V2 sim2sim: run an mjlab-exported ONNX policy in plain CPU MuJoCo.

Final exam tool of the NTUT MuJoCo course. The runtime (observation, action scaling, motor-target
slew limit, native position servos) is extracted from the Open Duck path of
``pineapple_rl_mjlab/scripts/sim2sim/mujoco_rl.py``. With ``--profile nominal`` it reproduces
mjlab play mode. The other profiles add observation noise and actuator randomization from
``perturbations.py``, so the test is harder than training.

It depends only on mujoco, onnxruntime, numpy, pyyaml and matplotlib. It never imports mjlab.

    # keyboard teleop in the viewer, stress profile (what you film); B in the terminal pushes:
    python final/sim2sim/openduck_sim2sim.py --policy my.onnx --profile stress
    # fixed command without a viewer:
    python final/sim2sim/openduck_sim2sim.py --policy my.onnx --command 0.1,0,0 --headless
"""

from __future__ import annotations

import argparse
import select
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort
import yaml

from perturbations import Perturbation, load_profile

FINAL_DIR = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = Path(__file__).resolve().parent / "config" / "open_duck_mini_v2.yaml"
FALL_TILT_LIMIT = 0.9  # rad; training resets when the trunk tilts more than this
TELEOP_DURATION = 600.0


def parse_csv(value: str) -> np.ndarray:
  return np.array([float(x) for x in value.split(",") if x != ""], dtype=np.float32)


class OnnxPolicy:
  """onnxruntime wrapper for an mjlab-exported policy (normalization is inside the graph)."""

  def __init__(self, onnx_path: str | Path):
    self.path = str(onnx_path)
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1  # a 101 -> 14 MLP; threads only add overhead
    options.inter_op_num_threads = 1
    self.session = ort.InferenceSession(self.path, options, providers=["CPUExecutionProvider"])
    self.input_name = self.session.get_inputs()[0].name
    self.output_name = self.session.get_outputs()[0].name
    self.input_dim = int(self.session.get_inputs()[0].shape[-1])
    self.metadata = self.session.get_modelmeta().custom_metadata_map

  def __call__(self, obs: np.ndarray) -> np.ndarray:
    obs = np.asarray(obs, dtype=np.float32).reshape(1, -1)
    (action,) = self.session.run([self.output_name], {self.input_name: obs})
    return np.asarray(action, dtype=np.float32).squeeze(0)


@dataclass
class OpenDuckConfig:
  xml_path: Path
  simulation_dt: float
  control_decimation: int
  mujoco_options: dict
  base_body_name: str
  init_base_pos: np.ndarray
  leg_joints: tuple[str, ...]
  head_joints: tuple[str, ...]
  actuated_joints: tuple[str, ...]
  home: np.ndarray  # actuated order
  backlash_suffix: str
  action_scale: float
  motor_target_margin: float
  max_motor_velocity: float
  action_history_steps: int
  gait_period_steps: int
  foot_geoms: tuple[str, ...]
  floor_geom: str
  head_command: np.ndarray
  twist_ranges: np.ndarray  # (3, 2): vx, vy, yaw
  lin_step: float
  ang_step: float
  head_ranges: np.ndarray  # (4, 2)
  head_step: float
  raw: dict = field(repr=False, default_factory=dict)

  @property
  def control_dt(self) -> float:
    return self.simulation_dt * self.control_decimation

  @classmethod
  def load(cls, path: str | Path = DEFAULT_CONFIG) -> OpenDuckConfig:
    raw = yaml.safe_load(Path(path).read_text())
    duck = raw["open_duck"]
    actuated = tuple(duck["actuated_joints"])
    home = np.array(duck["home"], dtype=np.float32)
    if home.size != len(actuated):
      raise ValueError(f"home has {home.size} angles for {len(actuated)} joints")
    return cls(
      xml_path=(FINAL_DIR / raw["xml_path"]).resolve(),
      simulation_dt=raw["simulation_dt"],
      control_decimation=raw["control_decimation"],
      mujoco_options=raw.get("mujoco", {}),
      base_body_name=duck["base_body_name"],
      init_base_pos=np.array(duck["init_base_pos"], dtype=np.float64),
      leg_joints=tuple(duck["leg_joints"]),
      head_joints=tuple(duck["head_joints"]),
      actuated_joints=actuated,
      home=home,
      backlash_suffix=duck["backlash_suffix"],
      action_scale=float(duck["action_scale"]),
      motor_target_margin=float(duck["motor_target_margin"]),
      max_motor_velocity=float(duck["max_motor_velocity"]),
      action_history_steps=int(duck["action_history_steps"]),
      gait_period_steps=int(duck["gait_period_steps"]),
      foot_geoms=tuple(duck["foot_geoms"]),
      floor_geom=duck["floor_geom"],
      head_command=np.array(duck["head_command"], dtype=np.float32),
      twist_ranges=np.array(
        [raw["lin_vel_x_range"], raw["lin_vel_y_range"], raw["ang_vel_z_range"]], dtype=np.float32
      ),
      lin_step=float(raw.get("lin_step", 0.05)),
      ang_step=float(raw.get("ang_step", 0.25)),
      head_ranges=np.array(duck["head_ranges"], dtype=np.float32).reshape(4, 2),
      head_step=float(duck.get("head_step", 0.1)),
      raw=raw,
    )


def build_model(config: OpenDuckConfig) -> mujoco.MjModel:
  """Compile the scene and apply the training environment's MuJoCo options."""
  model = mujoco.MjModel.from_xml_path(str(config.xml_path))
  options = config.mujoco_options
  model.opt.timestep = config.simulation_dt
  model.opt.integrator = {
    "euler": mujoco.mjtIntegrator.mjINT_EULER,
    "implicitfast": mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
  }[options.get("integrator", "implicitfast")]
  model.opt.cone = {
    "pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL,
    "elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC,
  }[options.get("cone", "pyramidal")]
  model.opt.iterations = options.get("iterations", 10)
  model.opt.ls_iterations = options.get("ls_iterations", 5)
  model.opt.ccd_iterations = options.get("ccd_iterations", 50)
  model.opt.impratio = options.get("impratio", 1.0)
  # Training resets the spec to MuJoCo's defaults before applying these flags.
  model.opt.disableflags = 0
  for flag in options.get("disableflags", []):
    model.opt.disableflags |= getattr(mujoco.mjtDisableBit, f"mjDSBL_{flag.upper()}")
  return model


class OpenDuckRuntime:
  """Open Duck observation and motor-target state for one MuJoCo instance (play mode)."""

  TERM_NAMES = (
    "gyro",
    "accelerometer",
    "commands",
    "joint_pos",
    "joint_vel",
    "action_history",
    "motor_targets",
    "foot_contacts",
    "gait_phase",
  )

  def __init__(
    self,
    model: mujoco.MjModel,
    config: OpenDuckConfig,
    policy: OnnxPolicy,
    perturbation: Perturbation | None = None,
  ):
    self.model = model
    self.config = config
    self.perturbation = perturbation
    meta = policy.metadata
    if "observation_names" not in meta:
      raise ValueError(f"{policy.path} has no mjlab observation metadata; export it with mjlab")
    self.term_names = tuple(n for n in meta["observation_names"].split(",") if n)
    if set(self.term_names) - set(self.TERM_NAMES):
      raise ValueError(
        f"policy terms {self.term_names} are not all Open Duck terms {self.TERM_NAMES}; "
        "is this an Open Duck Mini V2 policy?"
      )
    count = len(self.term_names)
    self.term_history = [
      max(int(float(v)), 1) for v in meta["observation_terms_history_length"].split(",")
    ]
    self.term_scale = [float(v) for v in meta["observation_terms_scale"].split(",")]
    if len(self.term_history) != count or len(self.term_scale) != count:
      raise ValueError("observation metadata lengths disagree with observation_names")

    actuated = config.actuated_joints
    self.qpos_adr = np.array([model.joint(n).qposadr[0] for n in actuated])
    self.dof_adr = np.array([model.joint(n).dofadr[0] for n in actuated])
    self.leg_slots = np.array([actuated.index(n) for n in config.leg_joints])
    self.head_slots = np.array([actuated.index(n) for n in config.head_joints])
    self.backlash_qpos_adr = np.array(
      [model.joint(n + config.backlash_suffix).qposadr[0] for n in config.leg_joints]
    )
    joint_to_actuator = {
      mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, model.actuator_trnid[i, 0]): i
      for i in range(model.nu)
    }
    missing = [n for n in actuated if n not in joint_to_actuator]
    if missing:
      raise ValueError(f"no position actuator drives {missing}")
    self.actuator_ids = np.array([joint_to_actuator[n] for n in actuated])

    margin = config.motor_target_margin
    limits = []
    for name, act in zip(actuated, self.actuator_ids, strict=True):
      low, high = model.joint(name).range
      ctrl_low, ctrl_high = model.actuator_ctrlrange[act]
      limits.append([max(low, ctrl_low) + margin, min(high, ctrl_high) - margin])
    self.target_limits = np.array(limits, dtype=np.float32)
    self.max_target_delta = config.max_motor_velocity * config.control_dt

    self.foot_geom_ids = [model.geom(n).id for n in config.foot_geoms]
    self.floor_geom_id = model.geom(config.floor_geom).id
    self.base_body_id = model.body(config.base_body_name).id
    self.policy_input_dim = policy.input_dim
    self.lag = 0
    self.reset_state()

  def reset_state(self) -> None:
    n = len(self.config.actuated_joints)
    self.motor_targets = self.config.home.copy()
    self.history = np.zeros((self.config.action_history_steps, n), np.float32)
    self.delay_history = np.zeros((self.lag + 1, n), np.float32)
    self.phase_step = 0
    self.term_buffers: list[np.ndarray | None] = [None] * len(self.term_names)

  def reset(self, data: mujoco.MjData) -> None:
    """Play-mode reset: home pose at the spawn height, at rest."""
    mujoco.mj_resetData(self.model, data)
    data.qpos[:3] = self.config.init_base_pos
    data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
    data.qpos[self.qpos_adr] = self.config.home
    data.qpos[self.backlash_qpos_adr] = 0.0
    self.reset_state()
    self.apply(data)
    mujoco.mj_forward(self.model, data)

  def apply(self, data: mujoco.MjData) -> None:
    ctrl = self.motor_targets
    if self.perturbation is not None:
      ctrl = ctrl + self.perturbation.motor_offset  # servo calibration error
    data.ctrl[self.actuator_ids] = ctrl

  def act(self, action: np.ndarray, head_command: np.ndarray) -> None:
    """``DuckPositionAction.process_actions``: per-sign scale, optional delay, slew limit."""
    action = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
    if action.size != len(self.config.actuated_joints):
      raise ValueError(
        f"policy gave {action.size} actions, expected {len(self.config.actuated_joints)} "
        "(one per actuated joint, legs and head)"
      )
    self.history = np.roll(self.history, 1, axis=0)
    self.history[0] = action
    # Action delay (training samples 0-2 control steps per episode; play mode uses 0).
    self.delay_history = np.roll(self.delay_history, 1, axis=0)
    self.delay_history[0] = action
    delayed = self.delay_history[self.lag]
    low, high = self.target_limits[:, 0], self.target_limits[:, 1]
    center = self.config.home.copy()
    center[self.head_slots] = head_command
    center = np.clip(center, low, high)
    scale = self.config.action_scale
    desired = center + delayed * np.where(
      delayed >= 0, np.minimum(scale, high - center), np.minimum(scale, center - low)
    )
    desired = np.clip(desired, low, high)
    step = np.clip(desired - self.motor_targets, -self.max_target_delta, self.max_target_delta)
    self.motor_targets = (self.motor_targets + step).astype(np.float32)
    self.phase_step = (self.phase_step + 1) % self.config.gait_period_steps

  def _foot_contacts(self, data: mujoco.MjData) -> np.ndarray:
    found = np.zeros(len(self.foot_geom_ids), dtype=np.float32)
    for contact in data.contact[: data.ncon]:
      pair = (contact.geom1, contact.geom2)
      if self.floor_geom_id not in pair:
        continue
      for i, geom in enumerate(self.foot_geom_ids):
        if geom in pair:
          found[i] = 1.0
    return found

  def raw_terms(self, data: mujoco.MjData, twist: np.ndarray, head: np.ndarray) -> dict[str, np.ndarray]:
    joint_pos = data.qpos[self.qpos_adr].astype(np.float32)
    joint_pos[self.leg_slots] += data.qpos[self.backlash_qpos_adr]
    phase = self.phase_step * 2.0 * np.pi / self.config.gait_period_steps
    return {
      "gyro": data.sensor("gyro").data.astype(np.float32),
      "accelerometer": data.sensor("accelerometer").data.astype(np.float32),
      "commands": np.concatenate([twist, head]).astype(np.float32),
      "joint_pos": joint_pos - self.config.home,
      "joint_vel": data.qvel[self.dof_adr].astype(np.float32),
      "action_history": self.history.flatten(),
      "motor_targets": self.motor_targets.copy(),
      "foot_contacts": self._foot_contacts(data),
      "gait_phase": np.array([np.cos(phase), np.sin(phase)], dtype=np.float32),
    }

  def observe(self, data: mujoco.MjData, twist: np.ndarray, head: np.ndarray) -> np.ndarray:
    """Corrupt (noise before scale, as in mjlab), scale, append to history, flatten."""
    raw = self.raw_terms(data, twist, head)
    if self.perturbation is not None:
      raw = self.perturbation.corrupt(raw)
    parts = []
    for i, name in enumerate(self.term_names):
      value = raw[name] * self.term_scale[i]
      buffer = self.term_buffers[i]
      if buffer is None:  # mjlab backfills a fresh history with the first frame
        buffer = np.tile(value, (self.term_history[i], 1))
      else:
        buffer = np.roll(buffer, -1, axis=0)
        buffer[-1] = value
      self.term_buffers[i] = buffer
      parts.append(buffer.flatten())
    obs = np.concatenate(parts).astype(np.float32)
    if obs.size != self.policy_input_dim:
      raise ValueError(f"assembled {obs.size} observations, policy wants {self.policy_input_dim}")
    return obs


@dataclass
class EpisodeLog:
  time: list[float] = field(default_factory=list)
  cmd: list[np.ndarray] = field(default_factory=list)
  vel_heading: list[np.ndarray] = field(default_factory=list)  # (vx, vy, yaw rate), heading frame
  tilt: list[float] = field(default_factory=list)
  joint_pos: list[np.ndarray] = field(default_factory=list)
  motor_targets: list[np.ndarray] = field(default_factory=list)
  torque: list[np.ndarray] = field(default_factory=list)
  saturated: list[float] = field(default_factory=list)
  fell_at: float | None = None


def heading_velocity(data: mujoco.MjData) -> tuple[np.ndarray, float]:
  """Trunk (vx, vy) in the yaw-aligned frame, yaw rate, and tilt angle (rad)."""
  w, x, y, z = data.qpos[3:7]
  yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
  c, s = np.cos(yaw), np.sin(yaw)
  vx_w, vy_w = data.qvel[0], data.qvel[1]
  up_z = 1 - 2 * (x * x + y * y)
  # The free-joint angular velocity is in the body frame; its world z is R @ omega.
  omega_world_z = 2 * (x * z - w * y) * data.qvel[3] + 2 * (y * z + w * x) * data.qvel[4] + up_z * data.qvel[5]
  vel = np.array([c * vx_w + s * vy_w, -s * vx_w + c * vy_w, omega_world_z])
  return vel, float(np.arccos(np.clip(up_z, -1.0, 1.0)))


def run_episode(
  model: mujoco.MjModel,
  config: OpenDuckConfig,
  policy: OnnxPolicy,
  command_source,
  duration: float,
  perturbation: Perturbation | None = None,
  head_source=None,
  push_interval: float | None = None,
  push_velocity: float = 0.3,
  viewer: bool = False,
  key_callback=None,
  stop_on_fall: bool = True,
  push_request=None,
) -> EpisodeLog:
  """Run one episode; ``command_source()`` returns the twist, ``head_source()`` the head pose."""
  data = mujoco.MjData(model)
  if perturbation is not None:
    perturbation.reset(model)  # per-episode samples, written into this MjModel
  runtime = OpenDuckRuntime(model, config, policy, perturbation)
  if perturbation is not None:
    runtime.lag = perturbation.lag
  runtime.reset(data)
  log = EpisodeLog()
  forcerange = model.actuator_forcerange[runtime.actuator_ids, 1].copy()

  def head() -> np.ndarray:
    return config.head_command if head_source is None else np.asarray(head_source(), np.float32)

  h = head()
  runtime.act(policy(runtime.observe(data, np.asarray(command_source(), np.float32), h)), h)
  steps = int(round(duration / config.simulation_dt))
  push_every = None if not push_interval else int(round(push_interval / config.simulation_dt))
  handle = None
  if viewer:
    import mujoco.viewer as mj_viewer

    handle = mj_viewer.launch_passive(model, data, key_callback=key_callback)
  try:
    for counter in range(1, steps + 1):
      if handle is not None and not handle.is_running():
        break
      step_start = time.time()
      runtime.apply(data)
      if perturbation is not None:
        perturbation.apply_torque_noise(data, runtime.dof_adr, forcerange)
      requested = push_request is not None and counter % config.control_decimation == 0 and push_request()
      if requested or (push_every and counter % push_every == 0):
        angle = perturbation.rng.uniform(0, 2 * np.pi) if perturbation else 0.0
        data.qvel[0] += push_velocity * np.cos(angle)
        data.qvel[1] += push_velocity * np.sin(angle)
        if handle is not None:
          print(f"  push {push_velocity:.2f} m/s at t={counter * config.simulation_dt:.1f} s")
      mujoco.mj_step(model, data)
      mujoco.mj_forward(model, data)
      command = np.asarray(command_source(), dtype=np.float32)
      vel, tilt = heading_velocity(data)
      t = counter * config.simulation_dt
      if counter % config.control_decimation == 0:
        log.time.append(t)
        log.cmd.append(command.copy())
        log.vel_heading.append(vel)
        log.tilt.append(tilt)
        log.joint_pos.append(data.qpos[runtime.qpos_adr].copy())
        log.motor_targets.append(runtime.motor_targets.copy())
        torque = data.actuator_force[runtime.actuator_ids].copy()
        log.torque.append(torque)
        log.saturated.append(float(np.mean(np.abs(torque) >= 0.99 * forcerange)))
        h = head()
        runtime.act(policy(runtime.observe(data, command, h)), h)
      if log.fell_at is None and tilt > FALL_TILT_LIMIT:
        log.fell_at = t
        if handle is not None:
          print(f"  FELL at t={t:.1f} s (trunk tilt > {FALL_TILT_LIMIT} rad)")
        if stop_on_fall and handle is None:
          break
      if handle is not None:
        handle.cam.lookat[:] = data.xipos[runtime.base_body_id]
        handle.sync()
        remaining = model.opt.timestep - (time.time() - step_start)
        if remaining > 0:
          time.sleep(remaining)
  finally:
    if handle is not None:
      handle.close()
    if perturbation is not None:
      perturbation.restore(model)
  return log


# GLFW codes the MuJoCo viewer passes to key_callback (letters are viewer toggles).
_VIEWER_KEYS = {265: "up", 264: "down", 263: "left", 262: "right", 266: "page_up", 267: "page_down", 257: "enter"}


class Teleop:
  """Keyboard twist and head commands from the viewer window (arrows) or the terminal (letters)."""

  TWIST_KEYS = {
    "up": (0, 1), "w": (0, 1), "down": (0, -1), "s": (0, -1),
    "page_up": (1, 1), "q": (1, 1), "page_down": (1, -1), "e": (1, -1),
    "left": (2, 1), "a": (2, 1), "right": (2, -1), "d": (2, -1),
  }  # fmt: skip
  HEAD_KEYS = {"t": (0, 1), "g": (0, -1), "y": (1, 1), "h": (1, -1), "j": (2, 1), "l": (2, -1), "u": (3, 1), "o": (3, -1)}

  def __init__(self, config: OpenDuckConfig):
    self.twist = np.zeros(3, dtype=np.float32)
    self.head = config.head_command.astype(np.float32).copy()
    self.ranges = config.twist_ranges
    self.steps = np.array((config.lin_step, config.lin_step, config.ang_step), dtype=np.float32)
    self.head_ranges, self.head_step = config.head_ranges, config.head_step
    self.lock = threading.Lock()
    self.running = True
    self.push_pending = False
    self._fd = self._old = self._thread = None
    if sys.stdin.isatty():
      import termios
      import tty

      self._fd = sys.stdin.fileno()
      self._old = termios.tcgetattr(self._fd)
      tty.setcbreak(self._fd)
      self._thread = threading.Thread(target=self._terminal_loop, daemon=True)
      self._thread.start()
    print(
      "Teleop -- viewer window: arrows forward/back and yaw, Page Up/Down lateral, Enter stop.\n"
      "  terminal: W/S forward, Q/E lateral, A/D yaw, SPACE stop, B push; head T/G Y/H J/L U/O, P neutral."
    )

  def get_twist(self) -> np.ndarray:
    with self.lock:
      return self.twist.copy()

  def get_head(self) -> np.ndarray:
    with self.lock:
      return self.head.copy()

  def press(self, key: str) -> None:
    with self.lock:
      if key in self.TWIST_KEYS:
        i, sign = self.TWIST_KEYS[key]
        self.twist[i] = np.clip(self.twist[i] + sign * self.steps[i], *self.ranges[i])
      elif key in self.HEAD_KEYS:
        i, sign = self.HEAD_KEYS[key]
        self.head[i] = np.clip(self.head[i] + sign * self.head_step, *self.head_ranges[i])
      elif key in (" ", "enter"):
        self.twist[:] = 0.0
      elif key == "p":
        self.head[:] = 0.0
      elif key == "b":
        self.push_pending = True
        return
      else:
        return
      twist, head = self.twist.copy(), self.head.copy()
    print(f"twist vx {twist[0]:+.2f} vy {twist[1]:+.2f} yaw {twist[2]:+.2f} | head {np.round(head, 2)}", flush=True)

  def take_push(self) -> bool:
    with self.lock:
      pending, self.push_pending = self.push_pending, False
    return pending

  def viewer_key(self, keycode: int) -> None:
    if keycode in _VIEWER_KEYS:
      self.press(_VIEWER_KEYS[keycode])

  def _terminal_loop(self) -> None:
    while self.running:
      if select.select([sys.stdin], [], [], 0.05)[0]:
        char = sys.stdin.read(1)
        if char:
          self.press(char.lower())

  def close(self) -> None:
    self.running = False
    if self._thread is not None:
      import termios

      self._thread.join(timeout=0.2)
      termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)


def summarize(log: EpisodeLog, skip: float = 2.0) -> dict:
  """Mean/RMSE tracking after ``skip`` seconds, and safety numbers, for one episode."""
  t = np.array(log.time)
  keep = t >= skip
  vel, cmd = np.array(log.vel_heading), np.array(log.cmd)
  out = {
    "duration_s": float(t[-1]) if len(t) else 0.0,
    "fell_at_s": log.fell_at,
    "max_tilt_deg": float(np.degrees(max(log.tilt))) if log.tilt else 0.0,
    "saturation_fraction": float(np.mean(log.saturated)) if log.saturated else 0.0,
  }
  if keep.any():
    err = vel[keep] - cmd[keep]
    out["mean_velocity"] = vel[keep].mean(axis=0).round(4).tolist()
    out["mean_abs_error"] = np.abs(err.mean(axis=0)).round(4).tolist()
    out["rmse"] = np.sqrt((err**2).mean(axis=0)).round(4).tolist()
  return out


def plot_log(log: EpisodeLog, config: OpenDuckConfig, path: Path) -> None:
  import matplotlib.pyplot as plt

  t, vel, cmd = np.array(log.time), np.array(log.vel_heading), np.array(log.cmd)
  fig, axes = plt.subplots(2, 2, figsize=(14, 8))
  for ax, i, label in ((axes[0, 0], 0, "vx [m/s]"), (axes[0, 1], 2, "yaw rate [rad/s]")):
    ax.plot(t, vel[:, i], label="measured")
    ax.plot(t, cmd[:, i], "--", label="command")
    ax.set_title(label)
    ax.legend()
    ax.grid(True)
  for ax, side in ((axes[1, 0], "left"), (axes[1, 1], "right")):
    for name in ("hip_pitch", "knee", "ankle"):
      i = config.actuated_joints.index(f"{side}_{name}")
      ax.plot(t, [q[i] for q in log.joint_pos], label=f"{name}")
      ax.plot(t, [m[i] for m in log.motor_targets], "--", label=f"{name} target")
    ax.set_title(f"{side} leg")
    ax.legend(fontsize=7)
    ax.grid(True)
  fig.tight_layout()
  path.parent.mkdir(parents=True, exist_ok=True)
  fig.savefig(path, dpi=150)
  plt.close(fig)
  print(f"plot -> {path}")


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  parser.add_argument("--policy", required=True, help="ONNX exported by mjlab (logs/rsl_rl/.../*.onnx)")
  parser.add_argument("--profile", default="stress", help="nominal | train | stress (see the YAML)")
  parser.add_argument("--seed", type=int, default=0, help="seed of the perturbation samples")
  parser.add_argument("--config", default=str(DEFAULT_CONFIG))
  parser.add_argument("--command", help="fixed 'vx,vy,yaw' instead of keyboard teleop")
  parser.add_argument("--head", help="'neck_pitch,head_pitch,head_yaw,head_roll' head command")
  parser.add_argument("--headless", action="store_true", help="no viewer (needs --command)")
  parser.add_argument("--duration", type=float, help="seconds (default 20 with --command, 600 for teleop)")
  parser.add_argument("--push-interval", type=float, help="push the trunk every N seconds")
  parser.add_argument("--push-velocity", type=float, default=0.3, help="push size, m/s")
  parser.add_argument("--plot", help="save a tracking plot to this PNG path")
  args = parser.parse_args()
  if args.headless and args.command is None:
    raise SystemExit("--headless needs --command: teleop reads the keyboard.")

  config = OpenDuckConfig.load(args.config)
  if args.head is not None:
    config.head_command = parse_csv(args.head)
  policy = OnnxPolicy(args.policy)
  model = build_model(config)
  perturbation = load_profile(config.raw, args.profile, config, seed=args.seed)
  print(f"policy  {policy.path}\nprofile {args.profile} (seed {args.seed}): {perturbation.describe()}")
  duration = args.duration or (20.0 if args.command else TELEOP_DURATION)
  common = dict(
    perturbation=perturbation,
    push_interval=args.push_interval,
    push_velocity=args.push_velocity,
    viewer=not args.headless,
    stop_on_fall=False,
  )
  if args.command is not None:
    fixed = parse_csv(args.command)
    log = run_episode(model, config, policy, lambda: fixed, duration, **common)
    s = summarize(log)
    print(f"command {[round(float(v), 3) for v in fixed]}: {s}")
  else:
    teleop = Teleop(config)
    try:
      log = run_episode(
        model, config, policy, teleop.get_twist, duration,
        head_source=teleop.get_head, key_callback=teleop.viewer_key, push_request=teleop.take_push, **common,
      )  # fmt: skip
    finally:
      teleop.close()
  if args.plot:
    plot_log(log, config, Path(args.plot))


if __name__ == "__main__":
  main()
