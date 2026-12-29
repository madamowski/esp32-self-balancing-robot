# Simulator

MuJoCo model of the robot, running the C controller from `../controller/`.
Run the commands from the project root.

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

