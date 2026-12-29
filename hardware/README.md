# Hardware

Parts, wiring and first bring-up of the real robot.

## Parts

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

## Wiring (defaults in `firmware/src/config.h`)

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

## Bring-up, in this order

The commands below are typed in the serial console, see [firmware](../firmware/README.md).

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

