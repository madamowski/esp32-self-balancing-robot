# Controller

`balance.c` and `balance.h` are the only copy of the control code. The firmware builds them as a
PlatformIO library (`library.json`, linked from `firmware/platformio.ini`) and the simulator compiles
them into a shared library (`sim/balance_ffi.py`).

If you change a struct in `balance.h`, also update its mirror in `sim/balance_ffi.py`.

## Changes from the article's controller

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

