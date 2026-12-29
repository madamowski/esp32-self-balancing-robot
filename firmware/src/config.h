// Hardware configuration. Pin numbers are for an ESP32 DevKit (ESP32-WROOM-32,
// 30- or 38-pin "DOIT DevKit V1" style board). See hardware/README.md for wiring.
#pragma once

// ---- I2C IMU (MPU-6050 / MPU-6500 / MPU-9250 breakout) ---------------------
#define PIN_SDA 21
#define PIN_SCL 22
#define IMU_ADDR 0x68  // 0x69 if the AD0 pin is pulled high

// How the IMU board is mounted. Default: board lying flat, its X axis pointing
// forward (the way the robot drives), Z axis pointing up -> Y points left.
// Axis index: 0 = X, 1 = Y, 2 = Z.  Sign: +1 or -1.
// Check with the "imu" console command: leaning the robot forward must give
// pitch > 0 and gyro > 0 while you tilt it forward.
#define IMU_FWD_AXIS 0
#define IMU_FWD_SIGN (+1)
#define IMU_UP_AXIS 2
#define IMU_UP_SIGN (+1)
#define IMU_PITCH_GYRO_AXIS 1  // rotation about the robot's left/right axis
#define IMU_PITCH_GYRO_SIGN (+1)

// ---- Motor driver: two PWM inputs per motor ----------------------------------
// Works with 2x BTS7960 (RPWM/LPWM, R_EN+L_EN tied to PIN_MOTOR_EN) or a Cytron
// MDD3A (M1A/M1B, M2A/M2B; set PIN_MOTOR_EN to -1).
// Forward = PWM on IN1 with IN2 low (drive/brake, which is what the simulator models).
#define PIN_ML_IN1 25
#define PIN_ML_IN2 26
#define PIN_MR_IN1 27
#define PIN_MR_IN2 13
#define PIN_MOTOR_EN 17  // -1 if your driver has no enable pin. Add a 10k pull-down.
#define PWM_FREQ 20000   // Hz, above hearing
#define PWM_BITS 10
// The two motors face opposite ways; flip one so that +% rolls BOTH wheels forward.
// Check with the console: "motor L 25" and "motor R 25".
#define MOTOR_L_INVERT 0
#define MOTOR_R_INVERT 1

// ---- Wheel encoders (JGB37-520 hall encoders, power them from 3.3 V) --------
// Must be GPIO < 32 (fast register read in the interrupt).
#define PIN_ENC_L_A 18
#define PIN_ENC_L_B 19
#define PIN_ENC_R_A 23
#define PIN_ENC_R_B 4
// Counts must INCREASE when the wheel rolls forward; flip if not.
#define ENC_L_INVERT 0
#define ENC_R_INVERT 1

// ---- User interface (both already on the DevKit) -----------------------------
#define PIN_BUTTON 0  // BOOT button: press to arm / disarm
#define PIN_LED 2     // on-board blue LED (DOIT boards). -1 if none.

// ---- Optional battery sense: 100k from pack+ to pin, 20k from pin to GND ----
#define PIN_VBAT 32         // -1 to disable
#define VBAT_DIVIDER 6.0f   // (100k + 20k) / 20k
#define VBAT_CUTOFF 9.6f    // V, 3.2 V/cell for a 3S pack
