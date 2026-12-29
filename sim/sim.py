"""MuJoCo environment around the shared C controller.

Everything between the physics and the controller is modelled the way the
real hardware will see it:
  * IMU (MPU-6050/6500): gyro white noise + constant bias (uncalibrated drift),
    accelerometer noise + motor vibration, ~1 ms low-pass (DLPF), mounting error
    (in robot.xml), and linear acceleration leaking into the accelerometer.
  * Encoders: 1320 counts/rev, integer counts.
  * Motors: DC motor torque/speed line (robot.xml), duty scaled by battery
    voltage, per-motor strength and friction mismatch.
  * Control: 500 Hz, physics at 2 kHz.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from balance_ffi import Controller

XML_PATH = Path(__file__).resolve().parent / "robot.xml"
G = 9.81


@dataclass
class HardwareModel:
    battery_v: float = 11.4           # 3S pack, mid charge
    motor_gain: tuple = (1.0, 0.9)    # left/right torque factor (mismatch)
    motor_friction: tuple = (0.02, 0.03)  # N*m gearbox friction per wheel
    gyro_noise: float = 0.15          # deg/s rms per sample
    gyro_bias: float = 0.25           # deg/s on the pitch axis (= 15 deg/min drift)
    acc_noise: float = 0.01           # g rms
    acc_vibration: float = 0.08       # g rms at 100 % motor command
    imu_lpf_hz: float = 98.0          # MPU DLPF setting
    counts_per_rev: float = 1320.0
    com_offset_x: float = 0.002       # m, battery not perfectly centred
    extra_mass: float = 0.0           # kg added on the top floor
    seed: int = 0


@dataclass
class Log:
    rows: list = field(default_factory=list)
    cols = ("t", "mode", "pitch_true", "pitch_est", "pitch_acc", "theta_target",
            "x_true", "wx", "wy", "x_est", "x_home", "v_est", "v_target",
            "yaw_true", "heading_est", "u_l", "u_r")

    def array(self) -> dict[str, np.ndarray]:
        a = np.asarray(self.rows, dtype=float).reshape(-1, len(self.cols))
        return {c: a[:, i] for i, c in enumerate(self.cols)}


class BalancerSim:
    def __init__(self, hw: HardwareModel | None = None, xml_path: Path = XML_PATH, **ctrl_overrides):
        self.hw = hw or HardwareModel()
        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self._apply_hardware_model()
        self.data = mujoco.MjData(self.model)
        self.ctrl = Controller(counts_per_rev=self.hw.counts_per_rev, **ctrl_overrides)
        self.rng = np.random.default_rng(self.hw.seed)

        m = self.model
        self.n_sub = max(1, round(self.ctrl.params.dt / m.opt.timestep))
        self.chassis = m.body("chassis").id
        self.push_site = m.site("push").id
        self._s_gyro = m.sensor("gyro").adr[0]
        self._s_acc = m.sensor("accel").adr[0]
        self._s_enc_l = m.sensor("enc_l").adr[0]
        self._s_enc_r = m.sensor("enc_r").adr[0]
        self._act_l = m.actuator("motor_l").id
        self._act_r = m.actuator("motor_r").id
        self._jnt_l = m.joint("wheel_l").dofadr[0]
        self._jnt_r = m.joint("wheel_r").dofadr[0]

        self.log = Log()
        self.reset()

    # ------------------------------------------------------------------ setup
    def _apply_hardware_model(self) -> None:
        m, hw = self.model, self.hw
        b = m.body("chassis").id
        if hw.extra_mass or hw.com_offset_x:
            total = m.body_mass[b] + hw.extra_mass
            # extra mass sits on top of the battery (z ~0.16 m above the axle)
            com = (m.body_mass[b] * m.body_ipos[b] + hw.extra_mass * np.array([0, 0, 0.165])) / total
            com[0] += hw.com_offset_x
            m.body_mass[b] = total
            m.body_ipos[b] = com
        m.dof_frictionloss[m.joint("wheel_l").dofadr[0]] = hw.motor_friction[0]
        m.dof_frictionloss[m.joint("wheel_r").dofadr[0]] = hw.motor_friction[1]

    def mass_report(self) -> str:
        m = self.model
        total = float(np.sum(m.body_mass))
        b = self.chassis
        return (f"total mass {total * 1000:.0f} g, chassis {m.body_mass[b] * 1000:.0f} g, "
                f"chassis CoM {m.body_ipos[b][2] * 1000:.0f} mm above axle")

    def reset(self, pitch_deg: float = 2.0, arm: bool = True) -> None:
        mujoco.mj_resetData(self.model, self.data)
        q = np.zeros(4)
        mujoco.mju_euler2Quat(q, np.array([0.0, np.radians(pitch_deg), 0.0]), "xyz")
        self.data.qpos[3:7] = q
        mujoco.mj_forward(self.model, self.data)
        self.ctrl.reset()
        self.ctrl.inp.drive_v = 0.0
        self.ctrl.inp.drive_turn = 0.0
        self.ctrl.inp.arm = int(arm)
        self._gyro_f = None        # IMU low-pass state, primed on first sample
        self._acc_f = None
        self._push = None          # (force_world, t_end)
        self._hand = True          # a "hand" holds the robot upright until armed
        self._hand_pitch = np.radians(pitch_deg)
        self._path = 0.0           # true distance travelled along the robot's heading
        self.out = None
        # let the wheels settle on the floor (held by the hand) before the
        # controller sees its first IMU sample
        for _ in range(int(0.3 / self.model.opt.timestep)):
            self._external_forces()
            mujoco.mj_step(self.model, self.data)
        self.data.time = 0.0
        self.log = Log()

    # ------------------------------------------------------------- interface
    def push(self, force_n: float, duration: float = 0.1, direction_deg: float = 0.0) -> None:
        """Horizontal shove at the top of the body. direction 0 = forward (+x of robot)."""
        R = self.data.xmat[self.chassis].reshape(3, 3)
        fwd = R[:, 0].copy()
        fwd[2] = 0
        fwd /= np.linalg.norm(fwd) + 1e-9
        left = np.array([-fwd[1], fwd[0], 0])
        a = np.radians(direction_deg)
        f = force_n * (np.cos(a) * fwd + np.sin(a) * left)
        self._push = (f, self.data.time + duration)

    def set_drive(self, v: float, turn: float = 0.0) -> None:
        self.ctrl.inp.drive_v = v
        self.ctrl.inp.drive_turn = turn

    def arm(self) -> None:
        self.ctrl.inp.arm = 1
        self._hand = True
        self._hand_pitch = self.true_pitch()

    # ---------------------------------------------------------------- truths
    def true_pitch(self) -> float:
        R = self.data.xmat[self.chassis].reshape(3, 3)
        return float(-np.arcsin(np.clip(R[2, 0], -1, 1)))  # rad, + = leaning forward

    def true_yaw(self) -> float:
        R = self.data.xmat[self.chassis].reshape(3, 3)
        return float(np.arctan2(R[1, 0], R[0, 0]))

    # ------------------------------------------------------------------ step
    def _sensors(self) -> None:
        hw, d, inp = self.hw, self.data, self.ctrl.inp
        dt = self.ctrl.params.dt
        gyro = np.degrees(d.sensordata[self._s_gyro:self._s_gyro + 3])
        acc = d.sensordata[self._s_acc:self._s_acc + 3] / G
        # DLPF (first order)
        a = 1.0 - np.exp(-2 * np.pi * hw.imu_lpf_hz * dt)
        if self._acc_f is None:
            self._gyro_f, self._acc_f = gyro.copy(), acc.copy()
        self._gyro_f += a * (gyro - self._gyro_f)
        self._acc_f += a * (acc - self._acc_f)
        u = 0.0 if self.out is None else max(abs(self.out.motor_left), abs(self.out.motor_right)) / 100
        inp.gyro_pitch = self._gyro_f[1] + hw.gyro_bias + self.rng.normal(0, hw.gyro_noise)
        vib = hw.acc_noise + hw.acc_vibration * u
        inp.acc_fwd = self._acc_f[0] + self.rng.normal(0, vib)
        inp.acc_up = self._acc_f[2] + self.rng.normal(0, vib)
        cpr = hw.counts_per_rev / (2 * np.pi)
        inp.enc_left = int(np.floor(d.sensordata[self._s_enc_l] * cpr))
        inp.enc_right = int(np.floor(d.sensordata[self._s_enc_r] * cpr))

    def _external_forces(self) -> None:
        d, m = self.data, self.model
        d.qfrc_applied[:] = 0
        if self._push is not None:
            f, t_end = self._push
            if d.time < t_end:
                mujoco.mj_applyFT(m, d, f, np.zeros(3), d.site_xpos[self.push_site],
                                  self.chassis, d.qfrc_applied)
            else:
                self._push = None
        if self._hand:
            # spring-damper "hand" on pitch only; wheels and motors are free
            R = d.xmat[self.chassis].reshape(3, 3)
            w_body = d.qvel[3:6]  # free joint angular velocity, local frame
            tau = -15.0 * (self.true_pitch() - self._hand_pitch) - 0.3 * w_body[1]
            mujoco.mj_applyFT(m, d, np.zeros(3), R[:, 1] * tau, d.xipos[self.chassis],
                              self.chassis, d.qfrc_applied)

    def step(self) -> None:
        """One control period (2 ms): sensors -> C controller -> motors -> physics."""
        self._sensors()
        out = self.ctrl.step()
        self.out = out
        if out.mode == 2:
            self._hand = False
        vscale = self.hw.battery_v / 12.0
        self.data.ctrl[self._act_l] = out.motor_left / 100 * vscale * self.hw.motor_gain[0]
        self.data.ctrl[self._act_r] = out.motor_right / 100 * vscale * self.hw.motor_gain[1]
        for _ in range(self.n_sub):
            self._external_forces()
            mujoco.mj_step(self.model, self.data)
        d = self.data
        R = d.xmat[self.chassis].reshape(3, 3)
        fwd = np.array([R[0, 0], R[1, 0]])
        fwd /= np.linalg.norm(fwd) + 1e-9
        self._path += float(fwd @ d.qvel[0:2]) * self.ctrl.params.dt
        self.log.rows.append((
            d.time, out.mode, np.degrees(self.true_pitch()), out.pitch, out.pitch_acc,
            out.theta_target, self._path, d.qpos[0], d.qpos[1], out.x, out.x_home, out.v, out.v_target,
            np.degrees(self.true_yaw()), out.heading, out.motor_left, out.motor_right))

    def run(self, seconds: float) -> None:
        for _ in range(int(round(seconds / self.ctrl.params.dt))):
            self.step()
