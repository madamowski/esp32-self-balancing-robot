# ESP32 self-balancing robot: MuJoCo sim + minimal firmware

A two-wheel balancing robot modelled on the
[build-mode-ak ESP32 balancer](https://build-mode-ak.com/esp32-self-balancing-robot/),
stripped down to the minimum: an ESP32 DevKit, an IMU, two geared motors with encoders,
a motor driver and a battery. It has no screen, no buzzer and no Wi-Fi. The DevKit's
BOOT button arms it and its on-board LED shows the status.

**The controller is the same C code in the simulator and on the robot.**
`firmware/lib/balance/balance.c` is compiled into the ESP32 firmware, and the simulator
compiles that same file into a DLL and calls it every 2 ms. Change a gain or the logic
there and both pick it up.

```
firmware/
  lib/balance/balance.c,.h   controller: complementary filter + cascade PID + safety
  src/main.cpp               ESP32 hardware glue: IMU, encoders, PWM, button, LED, console
  src/config.h               pins and axis/direction flips  <- edit this for your wiring
sim/
  robot.xml                  MuJoCo model (1025 g, 67 mm wheels, JGB37-520 motor model)
  sim.py                     sensor/hardware realism: IMU noise+bias, quantised encoders,...
  run.py                     viewer / tests / robustness sweep
  balance_ffi.py             builds + loads the C controller
```

## 1. Simulator

```bash
python -m venv .venv
.venv/Scripts/pip install -r requirements.txt      # (bin/pip on Linux/macOS)

.venv/Scripts/python sim/run.py            # interactive viewer
.venv/Scripts/python sim/run.py test       # 4 scenarios, plots in sim/out/
.venv/Scripts/python sim/run.py robust     # 60 randomised robots, each shoved
.venv/Scripts/python sim/run.py test --set kp=35 kd=0.8   # try gains without editing C
```

Viewer keys: **Up/Down** change speed by ±0.1 m/s, **Left/Right** change the turn rate,
**Enter** stops, **PageUp/PageDown** give a 3 N shove forward/back, **Home** resets.
**Ctrl + right-drag** pushes the body with the mouse.

The sim is meant to be pessimistic about the real hardware:

- IMU: gyro noise and bias, motor vibration on the accelerometer, the 98 Hz DLPF, and an
  IMU board mounted about 1.4° crooked.
- Encoders: quantised to 1320 counts per wheel revolution.
- Motors: back-EMF, a 10% mismatch between the two motors, and gearbox friction.
- Chassis: the centre of mass 2 mm off the axle.
- Arming: a "hand" holds the robot upright until the controller arms, as yours will.

Current results:

| test | result |
|---|---|
| stand | 0.44° rms pitch jitter, wanders ±1–3 cm (gearbox friction limit cycle) |
| push (3 N × 0.1 s at the top) | rolls 39 cm, drives back home in ~5 s |
| drive | 0.3 m/s, 90° turn, stops; heading error 3° |
| fall | a 15 N shove knocks it over; the 25° tilt cutoff cuts the motors |
| robust (60 robots, random hardware, 2–3.5 N shoves) | 0 falls, final offset ≤ 4 cm |

The physical limit is about a 0.4 N·s shove at the top. Beyond that the motors are too
slow to catch the robot, whatever the gains.

If you build a robot with different mass, height or wheels, edit `sim/robot.xml` and run
`run.py test` again before you trust the gains.

## 2. Minimal hardware

| part | notes |
|---|---|
| ESP32 DevKit V1 (ESP32-WROOM-32, 30 or 38 pin) | uses the BOOT button (GPIO0) and the blue LED (GPIO2) |
| MPU-6050 (GY-521) or MPU-6500 breakout | I2C at 400 kHz |
| 2× JGB37-520 12 V **333 rpm** motor with Hall encoder | 30:1 gearbox, 11 PPR = 1320 counts/rev |
| 2× 65–67 mm wheels with 6 mm hubs | set `wheel_radius` if yours differ |
| Motor driver: **2× BTS7960** *or* **1× Cytron MDD3A** | see below |
| 3S 18650 pack (11.1 V) with BMS | 2000 mAh or more |
| Buck converter to 5 V (LM2596 or MP1584 mini) | powers the ESP32 through its 5V/VIN pin |
| Power switch, 5 A fuse | in the battery + lead |
| Optional: 100 k + 20 k resistors | battery voltage sense with a low-voltage cutoff |
| Chassis: 3–4 plates on standoffs, battery at the top | as in the sim: CoM about 66 mm above the axle |

**Which motor driver?**

- **BTS7960**: what the original build used. It has a big current margin and an enable
  pin, so the firmware's 10 ms watchdog can hard-disable the bridge. The modules are large.
- **Cytron MDD3A**: one small board for both motors, rated 3 A continuous and 5 A peak per
  motor, and it works at 3.3 V logic. It has no enable pin, so set `PIN_MOTOR_EN -1`; the
  watchdog then sets the PWM to 0 instead.
- **Not an L298N**: it drops about 2 V, which robs the motors of speed, and that speed is
  what catches a fall.
- **Not a TB6612**: 1.2 A is too little for these motors' stall current.

### Wiring (defaults in `firmware/src/config.h`)

| from | ESP32 pin |
|---|---|
| IMU SDA / SCL | 21 / 22 (VCC to **3.3 V**) |
| Left motor driver IN1 / IN2 (BTS7960 RPWM / LPWM, or MDD3A M1A / M1B) | 25 / 26 |
| Right motor driver IN1 / IN2 (BTS7960 RPWM / LPWM, or MDD3A M2A / M2B) | 27 / 13 |
| BTS7960 R_EN + L_EN of both boards | 17, with a 10 k pull-down to GND |
| BTS7960 logic VCC | 3.3 V (so it reads the 3.3 V inputs reliably); leave R_IS / L_IS unconnected |
| Left encoder A / B | 18 / 19 |
| Right encoder A / B | 23 / 4 |
| Encoder VCC / GND | **3.3 V** / GND (keeps the encoder outputs 3.3 V-safe) |
| Battery sense: pack+ → 100 k → pin → 20 k → GND | 32 |

Power path: battery → fuse → switch → driver motor supply (B+/B- or VIN), and → buck
converter → 5 V → ESP32 5V/VIN. **All grounds common.** Encoder motor leads M1/M2 go to the
driver outputs.

## 3. Firmware

```bash
cd firmware
../.venv/Scripts/pio run -t upload
../.venv/Scripts/pio device monitor        # 115200 baud, type "help"
```

On boot the firmware calibrates the gyro, so keep the robot still for 1 s (lying down is fine).

| LED | meaning |
|---|---|
| short blip every 1 s | idle |
| fast blink | arming: hold it upright |
| solid | balancing |
| double blink | fell over (tilt > 25°), motors off |
| frantic | IMU fault or low battery (power-cycle to clear) |

**Arm:** press BOOT (or type `arm`), then hold the robot within 5° of upright. After
0.2 s steady it takes over, and it holds its position from then on. Press BOOT again, or
type `stop`, to disarm.

Console commands: `drive 0.2` (m/s), `drive 0 45` (turn on the spot, °/s), `tele`
(50 Hz CSV), `get`, `set kp 35`, `save`, `reset`, `imu`, `motor L 25`, `cal`.

### Bring-up, in this order

Do steps 1–4 with the **wheels off the ground**.

1. **IMU check.** Run `imu` and tilt the robot forward (the way it should drive).
   `pitch` must go **positive**, and `gyro_pitch` must be positive while it moves forward.
   Upright, `pitch` should read about 0. If not, fix `IMU_*_AXIS` / `IMU_*_SIGN` in `config.h`.
2. **Motor directions.** Run `motor L 25` and then `motor R 25`. Each wheel must roll the
   robot **forward**. If one doesn't, flip `MOTOR_L_INVERT` / `MOTOR_R_INVERT`.
3. **Encoders.** The same commands print the encoder change. It must be **positive** (about
   +1300 for one wheel turn) on the wheel that spun, and about 0 on the other. If not, flip
   `ENC_*_INVERT`, or swap A and B.
4. **Balance point.** Find the angle where the robot balances by itself. Run `imu` and
   read `pitch` there. Then `set theta_trim <that>` (e.g. `set theta_trim 1.2`) and `save`.
5. **First balance.** Do it over carpet or a bed, holding the robot loosely by the top
   plate. Arm it and let go gently.
   - If it oscillates fast (buzzing): lower `kd`, or lower `kp` by about 20%.
   - If it is slow and sloppy, falling with big swings: raise `kp`.
   - If it drifts away and falls slowly: raise `kv`.
   - Check `theta_trim` again; a wrong trim shows up as steady creep.
6. `save` once you are happy.

### Changes from the article's controller

The structure is the same: an angle PID at 500 Hz, a speed PI at 100 Hz, a position P at
20 Hz and a heading loop. The differences come from tuning in the sim:

- `kv = 20`, `kvi = 10`: with the article's speed-loop gains the sim robot drifted away
  and fell slowly.
- `windup_hold_v = 0.2 m/s`: the article freezes the speed integral whenever the robot
  moves away from home faster than 0.01 m/s. With a slightly off-centre CoM, that
  deadlocks: the robot backs away forever. Now the integral freezes only above 0.2 m/s.
- The complementary filter uses τ = 0.2 s while not balancing, so the pitch estimate
  converges quickly when you pick the robot up to arm it. It uses τ = 2 s while balancing.
- The watchdog is the article's 10 ms rule. If the control loop misses 5 ticks, an
  independent timer pulls EN low and zeroes the PWM.

## Next steps (not in v1)

- Wi-Fi or Bluetooth joystick: feed `driveV` / `driveTurn` in `main.cpp`.
- Gain scheduling by battery voltage: the sim already scales the motor torque by Vbat/12.
