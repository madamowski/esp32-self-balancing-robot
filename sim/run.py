"""Run the self-balancing robot simulation.

  python sim/run.py                 interactive 3D viewer (drive it with the keyboard)
  python sim/run.py test            scenario tests -> pass/fail + plots in sim/out/
  python sim/run.py robust          60 randomised robots (mass, motors, battery, IMU...)
  python sim/run.py test --set kp=40 kd=0.8     try other gains (any bal_params_t field)

Viewer keys:
  Up / Down      drive speed +/- 0.1 m/s        Left / Right   turn left / right
  Enter          stop driving (hold position)   PageUp/PageDown  shove forward / backward
  Home           re-arm after a fall            Ctrl + right-drag on the robot = push it with the mouse
"""
from __future__ import annotations

import argparse
import sys
import threading
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from balance_ffi import MODE_NAMES  # noqa: E402
from sim import BalancerSim, HardwareModel  # noqa: E402

OUT = Path(__file__).resolve().parent / "out"


# --------------------------------------------------------------------- helpers
def parse_overrides(items: list[str]) -> dict:
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k.strip()] = float(v)
    return out


def random_hardware(seed: int) -> HardwareModel:
    """A plausible spread of 'the robot you actually built'."""
    r = np.random.default_rng(1000 + seed)
    return HardwareModel(
        seed=seed,
        battery_v=r.uniform(10.2, 12.6),               # 3S from nearly flat to full
        motor_gain=tuple(r.uniform(0.8, 1.15, 2)),     # motor-to-motor spread
        motor_friction=tuple(r.uniform(0.01, 0.05, 2)),
        gyro_bias=r.uniform(-0.5, 0.5),                # uncalibrated gyro drift
        com_offset_x=r.uniform(-0.005, 0.005),         # battery off-centre
        extra_mass=r.uniform(0.0, 0.15),               # heavier battery / frame
        acc_vibration=r.uniform(0.03, 0.15),
    )


def time_back_home(L: dict, t0: float, x0: float, tol: float = 0.03) -> float:
    i = np.searchsorted(L["t"], t0)
    dx = np.abs(L["x_true"][i:] - x0)
    far = dx > tol
    if not far.any():
        return 0.0
    if far[-1]:
        return float("inf")
    return float(L["t"][i:][far][-1] - t0)


# ----------------------------------------------------------------------- plots
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
C1, C2, C3 = "#257de0", "#f47230", "#00b894"  # categorical slots 1-3


def plot_run(L: dict, title: str, path: Path, events: list[tuple[float, str]] = ()) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "axes.edgecolor": GRID})
    fig, axes = plt.subplots(4, 1, figsize=(9, 9), sharex=True, constrained_layout=True)
    t = L["t"]
    panels = [
        ("Pitch (deg, + = leaning forward)", [("true", L["pitch_true"], C1), ("estimated", L["pitch_est"], C2), ("target", L["theta_target"], C3)]),
        ("Distance travelled (m)", [("true", L["x_true"], C1), ("estimated", L["x_est"], C2), ("home", L["x_home"], C3)]),
        ("Speed (m/s)", [("estimated", L["v_est"], C2), ("target", L["v_target"], C3)]),
        ("Motor command (%)", [("left", L["u_l"], C1), ("right", L["u_r"], C2)]),
    ]
    for ax, (label, series) in zip(axes, panels):
        for name, y, c in series:
            ax.plot(t, y, color=c, lw=1.4, label=name)
        ax.set_title(label, loc="left", fontsize=9, color=INK)
        ax.grid(True, color=GRID, lw=0.6)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        ax.legend(loc="lower right", bbox_to_anchor=(1, 1.0), frameon=False, ncol=len(series), fontsize=8,
                  borderaxespad=0.1)
        for te, txt in events:
            ax.axvline(te, color=INK2, lw=0.8, ls=":")
    for te, txt in events:
        axes[0].annotate(txt, (te, 1), xycoords=("data", "axes fraction"), xytext=(3, -10),
                         textcoords="offset points", color=INK2, fontsize=8)
    fallen = np.where(L["mode"] == 3)[0]
    if fallen.size:
        axes[0].annotate("tilt cutoff: motors off", (t[fallen[0]], 0.5), xycoords=("data", "axes fraction"),
                         color=INK2, fontsize=8)
    axes[-1].set_xlabel("time (s)")
    fig.suptitle(title, x=0.01, ha="left", fontsize=11, color=INK)
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ------------------------------------------------------------------- scenarios
def scenario_stand(g):
    s = BalancerSim(HardwareModel(), **g)
    s.run(12)
    L = s.log.array()
    i = np.searchsorted(L["t"], 2.0)
    sd = float(np.std(L["pitch_true"][i:]))
    wander = float(np.ptp(L["x_true"][i:]))
    ok = not (L["mode"] == 3).any() and wander < 0.08
    return s, ok, f"pitch jitter {sd:.2f} deg rms, wanders {wander * 100:.1f} cm", []


def scenario_push(g, force=3.0):
    s = BalancerSim(HardwareModel(), **g)
    s.run(3)
    x0 = s._path
    s.push(force, 0.1)
    s.run(14)
    L = s.log.array()
    i = np.searchsorted(L["t"], 3.0)
    away = float(np.abs(L["x_true"][i:] - x0).max())
    tb = time_back_home(L, 3.0, x0)
    ok = not (L["mode"] == 3).any() and tb < 12
    return s, ok, f"{force:.0f} N x 0.1 s shove at the top: rolled {away * 100:.0f} cm, back within 3 cm after {tb:.1f} s", [(3.0, "push")]


def scenario_drive(g):
    s = BalancerSim(HardwareModel(), **g)
    s.run(2)
    s.set_drive(0.3, 0); s.run(3)
    s.set_drive(0.2, 60); s.run(1.5)    # 90 deg left turn while driving
    s.set_drive(0.3, 0); s.run(2)
    s.set_drive(0, 0); s.run(5)
    L = s.log.array()
    yaw_err = abs(L["yaw_true"][-1] - 90)
    ok = not (L["mode"] == 3).any() and yaw_err < 10
    return s, ok, (f"drove {L['x_true'][-1]:.2f} m with a 90 deg turn, "
                   f"final heading {L['yaw_true'][-1]:.0f} deg, peak speed {L['v_est'].max():.2f} m/s"), \
        [(2, "drive"), (5, "turn"), (6.5, ""), (8.5, "stop")]


def scenario_fall(g):
    s = BalancerSim(HardwareModel(), **g)
    s.run(2)
    s.push(15.0, 0.15)
    s.run(3)
    L = s.log.array()
    fell = (L["mode"] == 3).any()
    after = L["mode"] == 3
    motors_off = fell and np.all(L["u_l"][after] == 0) and np.all(L["u_r"][after] == 0)
    return s, bool(fell and motors_off), "hard shove knocks it over -> tilt cutoff switches motors off", [(2, "kick")]


def cmd_test(g):
    OUT.mkdir(exist_ok=True)
    print(BalancerSim(HardwareModel(), **g).mass_report())
    results = []
    for name, fn in [("stand", scenario_stand), ("push", scenario_push),
                     ("drive", scenario_drive), ("fall", scenario_fall)]:
        s, ok, msg, events = fn(g)
        plot_run(s.log.array(), f"{name}: {msg}", OUT / f"{name}.png", events)
        print(f"  [{'PASS' if ok else 'FAIL'}] {name:6s} {msg}")
        results.append(ok)
    print(f"plots in {OUT}")
    return 0 if all(results) else 1


def _robust_trial(args):
    seed, g = args
    s = BalancerSim(random_hardware(seed), **g)
    s.run(4)
    x0 = s._path
    F = (2.0 + 1.5 * (seed % 3) / 2) * (1 if seed % 2 else -1)   # 2.0 .. 3.5 N, both directions
    s.push(F, 0.1)
    s.run(16)
    L = s.log.array()
    fell = bool((L["mode"] == 3).any())
    final = float(np.mean(np.abs(L["x_true"][-1000:] - x0)))   # last 2 s
    return seed, fell, abs(F), time_back_home(L, 4.0, x0, tol=0.05), final


def cmd_robust(g, n=60):
    with Pool() as p:
        res = p.map(_robust_trial, [(i, g) for i in range(n)])
    falls = [r for r in res if r[1]]
    tb = np.array([r[3] for r in res if not r[1]])
    fin_off = np.array([r[4] for r in res if not r[1]])
    print(f"{n} randomised robots (battery 10.2-12.6 V, motor strength +/-15-20 %, +0-150 g, "
          f"CoM +/-5 mm, gyro bias +/-0.5 deg/s), each shoved 2-3.5 N x 0.1 s:")
    print(f"  fell: {len(falls)}/{n}" + (f"  (push sizes {sorted(set(round(r[2], 2) for r in falls))} N)" if falls else ""))
    if tb.size:
        fin = tb[np.isfinite(tb)]
        print(f"  back within 5 cm of the start: median {np.median(fin):.1f} s, worst {fin.max():.1f} s, "
              f"never: {int(np.sum(~np.isfinite(tb)))}")
        print(f"  final distance from the start: median {np.median(fin_off) * 100:.1f} cm, worst "
              f"{fin_off.max() * 100:.1f} cm  (wheel slip during the shove fools the encoders)")
    return 0


# ----------------------------------------------------------------- interactive
def cmd_view(g):
    import mujoco
    import mujoco.viewer

    sim = BalancerSim(HardwareModel(), **g)
    print(sim.mass_report())
    print(__doc__.split("Viewer keys:")[1])
    lock = threading.Lock()
    pending: list[int] = []
    cmd = {"v": 0.0, "turn": 0.0}

    def on_key(key: int) -> None:
        with lock:
            pending.append(key)

    with mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=on_key) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = sim.chassis
        viewer.cam.distance = 0.9
        viewer.cam.elevation = -15
        wall0, sim_t0, last_sync = time.perf_counter(), sim.data.time, 0.0
        while viewer.is_running():
            with lock:
                keys, pending[:] = list(pending), []
            for k in keys:
                if k == 265: cmd["v"] = min(cmd["v"] + 0.1, 0.35)           # up
                elif k == 264: cmd["v"] = max(cmd["v"] - 0.1, -0.35)        # down
                elif k == 263: cmd["turn"] = min(cmd["turn"] + 30, 75)      # left
                elif k == 262: cmd["turn"] = max(cmd["turn"] - 30, -75)     # right
                elif k == 257: cmd["v"], cmd["turn"] = 0.0, 0.0             # enter
                elif k == 266: sim.push(3.0, 0.1, 0)                         # page up
                elif k == 267: sim.push(3.0, 0.1, 180)                       # page down
                elif k == 268:                                               # home
                    with viewer.lock():
                        sim.reset()
                    wall0, sim_t0 = time.perf_counter(), sim.data.time
            sim.set_drive(cmd["v"], cmd["turn"])

            target = sim_t0 + (time.perf_counter() - wall0)
            with viewer.lock():
                if sim.data.time < sim_t0 - 1e-9:   # viewer's Backspace reset
                    sim.reset()
                    wall0, sim_t0 = time.perf_counter(), sim.data.time
                # mouse perturbation (Ctrl + right drag), held for this frame
                sim.data.xfrc_applied[:] = 0
                mujoco.mjv_applyPerturbForce(sim.model, sim.data, viewer.perturb)
                while sim.data.time < target:
                    sim.step()
                    sim.log.rows.clear()            # don't grow forever
            now = time.perf_counter()
            if now - last_sync > 1 / 60:
                o = sim.out
                if o is not None and hasattr(viewer, "set_texts"):
                    viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                      "mode\npitch\nspeed\ncommand\nmotors",
                                      f"{MODE_NAMES[o.mode]}\n{o.pitch:+.1f} deg\n{o.v:+.2f} m/s\n"
                                      f"{cmd['v']:+.1f} m/s, {cmd['turn']:+.0f} deg/s\n"
                                      f"L {o.motor_left:+.0f} %  R {o.motor_right:+.0f} %"))
                viewer.sync()
                last_sync = now
            time.sleep(0.001)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", nargs="?", default="view", choices=["view", "test", "robust"])
    ap.add_argument("--set", nargs="*", metavar="NAME=VALUE", help="override controller parameters")
    ap.add_argument("-n", type=int, default=60, help="robots for 'robust'")
    a = ap.parse_args()
    g = parse_overrides(a.set)
    if a.mode == "test":
        return cmd_test(g)
    if a.mode == "robust":
        return cmd_robust(g, a.n)
    return cmd_view(g)


if __name__ == "__main__":
    sys.exit(main())
