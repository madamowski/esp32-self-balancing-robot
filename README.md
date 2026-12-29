# ESP32 self-balancing robot: MuJoCo sim + minimal firmware

A two-wheel balancing robot modelled on the
[build-mode-ak ESP32 balancer](https://build-mode-ak.com/esp32-self-balancing-robot/),
stripped down to the minimum: an ESP32 DevKit, an IMU, two geared motors with encoders,
a motor driver and a battery. It has no screen, no buzzer and no Wi-Fi. The DevKit's
BOOT button arms it and its on-board LED shows the status.

**The controller is the same C code in the simulator and on the robot.** Change a gain or
the logic in `controller/balance.c` and both pick it up.

| folder | contents |
|---|---|
| [controller/](controller/README.md) | shared C controller: complementary filter + cascade PID + safety |
| [sim/](sim/README.md) | MuJoCo model, viewer, scenario tests and robustness sweep |
| [firmware/](firmware/README.md) | PlatformIO project: IMU, encoders, PWM, button, LED, serial console |
| [hardware/](hardware/README.md) | parts list, wiring and bring-up steps |

## Quick start

```bash
python -m venv .venv
.venv/Scripts/pip install -r requirements.txt    # .venv/bin/pip on Linux/macOS

.venv/Scripts/python sim/run.py                  # interactive viewer
.venv/Scripts/python sim/run.py test             # 4 scenarios, plots in sim/out/

cd firmware
../.venv/Scripts/pio run                         # build; add "-t upload" to flash
```

On Linux and macOS use `.venv/bin/` instead of `.venv/Scripts/`. On macOS the viewer has to be
started with `.venv/bin/mjpython sim/run.py`; the tests run with plain `python`.

## Next steps (not in v1)

- Wi-Fi or Bluetooth joystick: feed `driveV` / `driveTurn` in `main.cpp`.
- Gain scheduling by battery voltage: the sim already scales the motor torque by Vbat/12.
