"""Observation noise and actuator randomization for the Open Duck sim2sim test.

Every number comes from a profile in ``config/open_duck_mini_v2.yaml``. A profile with all values at
their defaults (``nominal``) changes nothing, so the runtime reproduces mjlab play mode exactly.

Per episode (``reset``):
  * action delay of ``lag`` control steps, drawn from ``action_delay_steps``;
  * per actuated joint: servo stiffness Kp, joint damping and joint friction loss scaled by a
    factor from ``kp_scale`` / ``damping_scale`` / ``frictionloss_scale``; torque limit scaled
    by ``forcerange_scale``; a constant servo zero offset in +-``motor_offset`` rad;
  * constant sensor biases: gyro, accelerometer, joint encoders.
Every control step:
  * uniform white noise on the observation, ``obs_noise_scale`` x the training noise, plus
    ``head_joint_noise`` on the head joints (training has none);
  * each foot-contact bit is flipped with probability ``contact_flip_prob``;
  * Gaussian torque noise with std ``torque_noise_std`` x the joint's torque limit.
The model arrays changed by ``reset`` are restored by ``restore``.
"""

from __future__ import annotations

from dataclasses import dataclass, fields

import mujoco
import numpy as np

Range = tuple[float, float]


@dataclass
class ProfileParams:
  obs_noise_scale: float = 0.0
  head_joint_noise: float = 0.0  # rad, uniform +-
  gyro_bias: float = 0.0  # rad/s, uniform +- per episode
  accel_bias: float = 0.0  # m/s^2, uniform +- per episode
  joint_pos_bias: float = 0.0  # rad, uniform +- per episode and joint
  contact_flip_prob: float = 0.0
  action_delay_steps: Range = (0, 0)  # inclusive, control steps
  kp_scale: Range = (1.0, 1.0)
  damping_scale: Range = (1.0, 1.0)
  frictionloss_scale: Range = (1.0, 1.0)
  forcerange_scale: Range = (1.0, 1.0)
  motor_offset: float = 0.0  # rad, uniform +- per episode and joint
  torque_noise_std: float = 0.0  # fraction of each joint's torque limit

  @classmethod
  def from_dict(cls, values: dict | None) -> ProfileParams:
    values = dict(values or {})
    names = {f.name for f in fields(cls)}
    unknown = set(values) - names
    if unknown:
      raise ValueError(f"unknown profile keys {sorted(unknown)}; valid keys: {sorted(names)}")
    for key in ("action_delay_steps", "kp_scale", "damping_scale", "frictionloss_scale", "forcerange_scale"):
      if key in values:
        values[key] = tuple(values[key])
    return cls(**values)


class Perturbation:
  def __init__(self, params: ProfileParams, config, training_noise: dict, seed: int = 0):
    self.params = params
    self.config = config
    self.rng = np.random.default_rng(seed)
    n = len(config.actuated_joints)
    joint_noise = training_noise["joint_pos"]
    base = np.array([_joint_noise(name, joint_noise) for name in config.actuated_joints], np.float32)
    head = np.array([name in config.head_joints for name in config.actuated_joints])
    self.joint_pos_noise = base * params.obs_noise_scale + head * params.head_joint_noise
    self.gyro_noise = training_noise["gyro"] * params.obs_noise_scale
    self.accel_noise = training_noise["accelerometer"] * params.obs_noise_scale
    self.joint_vel_noise = training_noise["joint_vel"] * params.obs_noise_scale
    self.lag = 0
    self.motor_offset = np.zeros(n, np.float32)
    self.gyro_bias = np.zeros(3, np.float32)
    self.accel_bias = np.zeros(3, np.float32)
    self.joint_bias = np.zeros(n, np.float32)
    self._backup: dict[str, np.ndarray] | None = None
    self._torque_noise = np.zeros(n)
    self._substep = 0

  # -- per episode ----------------------------------------------------------------------------
  def reset(self, model: mujoco.MjModel) -> None:
    p, rng, n = self.params, self.rng, len(self.config.actuated_joints)
    act_ids, dof_ids = self._ids(model)
    self.restore(model)
    self._backup = {
      "gainprm": model.actuator_gainprm[act_ids].copy(),
      "biasprm": model.actuator_biasprm[act_ids].copy(),
      "forcerange": model.actuator_forcerange[act_ids].copy(),
      "damping": model.dof_damping[dof_ids].copy(),
      "frictionloss": model.dof_frictionloss[dof_ids].copy(),
    }
    self._ids_cache = (act_ids, dof_ids)
    low, high = p.action_delay_steps
    self.lag = int(rng.integers(low, high + 1))
    kp = rng.uniform(*p.kp_scale, n)
    model.actuator_gainprm[act_ids, 0] *= kp
    model.actuator_biasprm[act_ids, 1] *= kp  # position servo: bias = -kp * q - kv * qdot
    model.actuator_forcerange[act_ids] *= rng.uniform(*p.forcerange_scale, n)[:, None]
    model.dof_damping[dof_ids] *= rng.uniform(*p.damping_scale, n)
    model.dof_frictionloss[dof_ids] *= rng.uniform(*p.frictionloss_scale, n)
    self.motor_offset = rng.uniform(-p.motor_offset, p.motor_offset, n).astype(np.float32)
    self.gyro_bias = rng.uniform(-p.gyro_bias, p.gyro_bias, 3).astype(np.float32)
    self.accel_bias = rng.uniform(-p.accel_bias, p.accel_bias, 3).astype(np.float32)
    self.joint_bias = rng.uniform(-p.joint_pos_bias, p.joint_pos_bias, n).astype(np.float32)
    self._substep = 0

  def restore(self, model: mujoco.MjModel) -> None:
    if self._backup is None:
      return
    act_ids, dof_ids = self._ids_cache
    model.actuator_gainprm[act_ids] = self._backup["gainprm"]
    model.actuator_biasprm[act_ids] = self._backup["biasprm"]
    model.actuator_forcerange[act_ids] = self._backup["forcerange"]
    model.dof_damping[dof_ids] = self._backup["damping"]
    model.dof_frictionloss[dof_ids] = self._backup["frictionloss"]
    self._backup = None

  # -- every step -----------------------------------------------------------------------------
  def corrupt(self, raw: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    """Add noise and bias to the raw (unscaled) observation terms, as mjlab does before scaling."""
    p, rng = self.params, self.rng
    if not self.active_obs:
      return raw
    out = dict(raw)
    out["gyro"] = raw["gyro"] + self.gyro_bias + _uniform(rng, self.gyro_noise, 3)
    out["accelerometer"] = raw["accelerometer"] + self.accel_bias + _uniform(rng, self.accel_noise, 3)
    out["joint_pos"] = raw["joint_pos"] + self.joint_bias + _uniform(rng, self.joint_pos_noise)
    out["joint_vel"] = raw["joint_vel"] + _uniform(rng, self.joint_vel_noise, raw["joint_vel"].size)
    if p.contact_flip_prob > 0:
      flip = rng.random(raw["foot_contacts"].size) < p.contact_flip_prob
      out["foot_contacts"] = np.where(flip, 1.0 - raw["foot_contacts"], raw["foot_contacts"]).astype(np.float32)
    return {k: np.asarray(v, dtype=np.float32) for k, v in out.items()}

  def apply_torque_noise(self, data: mujoco.MjData, dof_adr: np.ndarray, forcerange: np.ndarray) -> None:
    """Torque disturbance on the actuated joints, held for one control period."""
    if self.params.torque_noise_std <= 0:
      return
    if self._substep % self.config.control_decimation == 0:
      self._torque_noise = self.rng.normal(0.0, self.params.torque_noise_std * forcerange)
    self._substep += 1
    data.qfrc_applied[dof_adr] = self._torque_noise

  # -- helpers --------------------------------------------------------------------------------
  @property
  def active_obs(self) -> bool:
    p = self.params
    return any((p.obs_noise_scale, p.head_joint_noise, p.gyro_bias, p.accel_bias, p.joint_pos_bias, p.contact_flip_prob))

  def _ids(self, model: mujoco.MjModel) -> tuple[np.ndarray, np.ndarray]:
    joint_to_actuator = {
      mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, model.actuator_trnid[i, 0]): i for i in range(model.nu)
    }
    names = self.config.actuated_joints
    return (
      np.array([joint_to_actuator[n] for n in names]),
      np.array([model.joint(n).dofadr[0] for n in names]),
    )

  def describe(self) -> str:
    defaults = ProfileParams()
    changed = {f.name: getattr(self.params, f.name) for f in fields(ProfileParams)}
    changed = {k: v for k, v in changed.items() if v != getattr(defaults, k)}
    return ", ".join(f"{k}={v}" for k, v in changed.items()) or "none (mjlab play mode)"


def _joint_noise(name: str, table: dict[str, float]) -> float:
  for key, value in table.items():  # e.g. {"hip": 0.03, "knee": 0.05, "ankle": 0.08}
    if key in name:
      return float(value)
  return 0.0


def _uniform(rng: np.random.Generator, half_width, size=None) -> np.ndarray:
  half_width = np.asarray(half_width, dtype=np.float64)
  if size is None:
    size = half_width.shape
  if not np.any(half_width):
    return np.zeros(size, np.float32)
  return rng.uniform(-half_width, half_width, size).astype(np.float32)


def load_profile(raw_config: dict, name: str, config, seed: int = 0) -> Perturbation:
  profiles = raw_config.get("profiles", {})
  if name not in profiles:
    raise SystemExit(f"unknown profile {name!r}; choose from {sorted(profiles)}")
  return Perturbation(ProfileParams.from_dict(profiles[name]), config, raw_config["training_obs_noise"], seed)
