# Firmware

PlatformIO project for the ESP32. Wiring and bring-up steps are in [hardware](../hardware/README.md).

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

