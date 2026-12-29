// ESP32 self-balancing robot - minimal firmware.
//
// The control law lives in ../controller/balance.c, the same file the MuJoCo
// simulator runs. This file only does hardware: IMU, encoders, PWM, button,
// LED, battery, a safety watchdog and a serial console.
//
// Serial console (115200 baud), type "help".

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_timer.h>
#include <soc/gpio_reg.h>

#include "balance.h"
#include "config.h"

static_assert(PIN_ENC_L_A < 32 && PIN_ENC_L_B < 32 && PIN_ENC_R_A < 32 && PIN_ENC_R_B < 32,
              "encoder pins must be GPIO0..31");

// ============================================================ shared state
static bal_params_t params;
static bal_state_t state;
static bal_output_t out;               // written by control task
static portMUX_TYPE outMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool reqArm = false, reqDisarm = false;
static volatile float driveV = 0, driveTurn = 0;
static volatile int testMotor = -1;    // 0 = left, 1 = right
static volatile float testDuty = 0;
static volatile uint32_t testUntil = 0;
static volatile uint32_t ctrlHeartbeat = 0;
static volatile bool imuFault = false;
static volatile bool lowBattery = false;
static float gyroBias[3] = {0, 0, 0};
static float imuRaw[6];                // ax ay az (g), gx gy gz (deg/s), for the console
static TaskHandle_t ctrlTask = nullptr;
static Preferences prefs;

// ============================================================ PWM
static void pwmAttach(int pin, int channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
    ledcSetup(channel, PWM_FREQ, PWM_BITS);
    ledcAttachPin(pin, channel);
#endif
}
static void pwmWrite(int pin, int channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(channel, duty);
#endif
}

static const int MOTOR_PINS[2][2] = {{PIN_ML_IN1, PIN_ML_IN2}, {PIN_MR_IN1, PIN_MR_IN2}};
static const bool MOTOR_INV[2] = {MOTOR_L_INVERT, MOTOR_R_INVERT};

// percent -100..100, + = forward. Drive/brake: PWM on one input, other input low.
static void setMotor(int m, float pct) {
    if (MOTOR_INV[m]) pct = -pct;
    pct = constrain(pct, -100.0f, 100.0f);
    uint32_t duty = (uint32_t)(fabsf(pct) * ((1 << PWM_BITS) - 1) / 100.0f + 0.5f);
    int ch = m * 2;
    if (pct >= 0) {
        pwmWrite(MOTOR_PINS[m][1], ch + 1, 0);
        pwmWrite(MOTOR_PINS[m][0], ch, duty);
    } else {
        pwmWrite(MOTOR_PINS[m][0], ch, 0);
        pwmWrite(MOTOR_PINS[m][1], ch + 1, duty);
    }
}

static void motorsEnable(bool on) {
    if (PIN_MOTOR_EN >= 0) digitalWrite(PIN_MOTOR_EN, on ? HIGH : LOW);
}

static void motorsOff() {
    motorsEnable(false);
    setMotor(0, 0);
    setMotor(1, 0);
}

// ============================================================ encoders (x4 quadrature)
static volatile int32_t encCount[2] = {0, 0};
static volatile uint8_t encPrev[2] = {0, 0};
static const int8_t QDEC[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

static inline uint8_t IRAM_ATTR readAB(int a, int b) {
    uint32_t in = REG_READ(GPIO_IN_REG);
    return (uint8_t)((((in >> a) & 1) << 1) | ((in >> b) & 1));
}
static void IRAM_ATTR isrEncL() {
    uint8_t s = readAB(PIN_ENC_L_A, PIN_ENC_L_B);
    encCount[0] += QDEC[(encPrev[0] << 2) | s];
    encPrev[0] = s;
}
static void IRAM_ATTR isrEncR() {
    uint8_t s = readAB(PIN_ENC_R_A, PIN_ENC_R_B);
    encCount[1] += QDEC[(encPrev[1] << 2) | s];
    encPrev[1] = s;
}
static int32_t encoder(int m) {
    int32_t c = encCount[m];  // aligned 32-bit read is atomic
    bool inv = (m == 0) ? ENC_L_INVERT : ENC_R_INVERT;
    return inv ? -c : c;
}

// ============================================================ IMU
static bool imuWrite(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}
static int imuWhoAmI() {
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x75);
    if (Wire.endTransmission(false) != 0) return -1;
    if (Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)1) != 1) return -1;
    return Wire.read();
}
static bool imuInit() {
    int who = imuWhoAmI();
    Serial.printf("IMU WHO_AM_I = 0x%02X ", who);
    if (who < 0) {
        Serial.println("(no answer - check wiring / address)");
        return false;
    }
    Serial.println(who == 0x68 ? "(MPU-6050)" : who == 0x70 ? "(MPU-6500)" : who == 0x71 ? "(MPU-9250)"
                   : who == 0x73 ? "(MPU-9255)" : "(unknown, trying anyway)");
    bool ok = imuWrite(0x6B, 0x80);  // reset
    delay(100);
    ok &= imuWrite(0x6B, 0x01);      // clock = gyro PLL
    ok &= imuWrite(0x19, 0x00);      // sample rate = 1 kHz
    ok &= imuWrite(0x1A, 0x02);      // DLPF ~95 Hz
    ok &= imuWrite(0x1B, 0x08);      // gyro +/-500 deg/s -> 65.5 LSB/(deg/s)
    ok &= imuWrite(0x1C, 0x08);      // accel +/-4 g -> 8192 LSB/g
    if (who != 0x68) ok &= imuWrite(0x1D, 0x02);  // MPU-6500 family: accel DLPF ~99 Hz
    return ok;
}
// ax ay az in g, gx gy gz in deg/s (bias-corrected)
static bool imuRead(float v[6]) {
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)14) != 14) return false;
    int16_t r[7];
    for (int i = 0; i < 7; i++) r[i] = (int16_t)((Wire.read() << 8) | Wire.read());
    for (int i = 0; i < 3; i++) v[i] = r[i] / 8192.0f;
    for (int i = 0; i < 3; i++) v[3 + i] = r[4 + i] / 65.5f - gyroBias[i];
    return true;
}
// Average the gyro while the robot is still (lying down or held steady).
static bool calibrateGyro() {
    float sum[3] = {0, 0, 0}, sq = 0, v[6];
    float saved[3] = {gyroBias[0], gyroBias[1], gyroBias[2]};
    gyroBias[0] = gyroBias[1] = gyroBias[2] = 0;
    const int N = 500;
    for (int i = 0; i < N; i++) {
        if (!imuRead(v)) break;
        for (int k = 0; k < 3; k++) sum[k] += v[3 + k];
        sq += v[3 + IMU_PITCH_GYRO_AXIS] * v[3 + IMU_PITCH_GYRO_AXIS];
        delay(2);
    }
    float mean = sum[IMU_PITCH_GYRO_AXIS] / N;
    float sd = sqrtf(fmaxf(sq / N - mean * mean, 0));
    if (sd > 1.0f) {  // it moved
        memcpy(gyroBias, saved, sizeof(saved));
        Serial.printf("gyro calibration skipped: robot moved (sd %.2f deg/s)\n", sd);
        return false;
    }
    for (int k = 0; k < 3; k++) gyroBias[k] = sum[k] / N;
    Serial.printf("gyro bias %.2f %.2f %.2f deg/s\n", gyroBias[0], gyroBias[1], gyroBias[2]);
    return true;
}

// ============================================================ control task (500 Hz)
static void tick500Hz(void *) {
    // runs in the esp_timer task: wake the control task + watchdog
    if (ctrlTask) xTaskNotifyGive(ctrlTask);
    static uint32_t lastBeat = 0, stale = 0;
    uint32_t b = ctrlHeartbeat;
    stale = (b == lastBeat) ? stale + 1 : 0;
    lastBeat = b;
    if (stale >= 5) motorsOff();  // no control step for 10 ms -> cut the motors
}

static void controlTask(void *) {
    bal_input_t in;
    memset(&in, 0, sizeof(in));
    float v[6];
    int faults = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (!imuRead(v)) {
            if (++faults >= 3) {
                imuFault = true;
                bal_init(&state);  // drop to IDLE
                motorsOff();
            }
            ctrlHeartbeat = ctrlHeartbeat + 1;
            continue;
        }
        faults = 0;
        memcpy(imuRaw, v, sizeof(imuRaw));

        in.acc_fwd = IMU_FWD_SIGN * v[IMU_FWD_AXIS];
        in.acc_up = IMU_UP_SIGN * v[IMU_UP_AXIS];
        in.gyro_pitch = IMU_PITCH_GYRO_SIGN * v[3 + IMU_PITCH_GYRO_AXIS];
        in.enc_left = encoder(0);
        in.enc_right = encoder(1);
        in.drive_v = driveV;
        in.drive_turn = driveTurn;
        in.arm = reqArm && !imuFault && !lowBattery;
        in.disarm = reqDisarm || lowBattery || imuFault;
        reqArm = false;
        reqDisarm = false;

        bal_output_t o;
        bal_step(&state, &params, &in, &o);

        if (o.mode == BAL_MODE_BALANCE) {
            motorsEnable(true);
            setMotor(0, o.motor_left);
            setMotor(1, o.motor_right);
        } else if (testMotor >= 0 && (int32_t)(millis() - testUntil) < 0) {
            motorsEnable(true);
            setMotor(testMotor, testDuty);
            setMotor(1 - testMotor, 0);
        } else {
            testMotor = -1;
            motorsOff();
        }

        portENTER_CRITICAL(&outMux);
        out = o;
        portEXIT_CRITICAL(&outMux);
        ctrlHeartbeat = ctrlHeartbeat + 1;
    }
}

// ============================================================ parameters (console + flash)
#define PARAM_LIST(X)                                                                      \
    X(kp) X(ki) X(kd) X(angle_i_max) X(theta_trim) X(theta_max) X(u_max) X(kv) X(kvi)       \
    X(speed_i_max) X(speed_window) X(windup_hold_v) X(kx) X(hold_v_max) X(kh) X(steer_max) \
    X(drive_v_max) X(drive_accel) X(turn_rate_max) X(filter_tau) X(wheel_radius)           \
    X(track_width) X(counts_per_rev) X(arm_angle) X(arm_time) X(tilt_cutoff)

struct ParamEntry { const char *name; float *ptr; };
#define PARAM_ENTRY(n) {#n, &params.n},
static const ParamEntry PARAMS[] = {PARAM_LIST(PARAM_ENTRY)};
static const int NPARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);

static void loadParams() {
    bal_default_params(&params);
    prefs.begin("balance", true);
    if (prefs.getBytesLength("params") == sizeof(params)) {
        prefs.getBytes("params", &params, sizeof(params));
        Serial.println("parameters loaded from flash (\"reset\" restores defaults)");
    }
    prefs.end();
}
static void saveParams() {
    prefs.begin("balance", false);
    prefs.putBytes("params", &params, sizeof(params));
    prefs.end();
}

// ============================================================ battery, LED, button
static float vbat = 0;

static void updateBattery() {
    if (PIN_VBAT < 0) return;
    static uint32_t lowSince = 0;
    float v = analogReadMilliVolts(PIN_VBAT) / 1000.0f * VBAT_DIVIDER;
    vbat = (vbat == 0) ? v : vbat + 0.05f * (v - vbat);
    bool connected = vbat > 5.0f;  // on USB only: no pack, nothing to protect
    if (connected && vbat < VBAT_CUTOFF) {
        if (!lowSince) lowSince = millis();
        if (millis() - lowSince > 2000) lowBattery = true;
    } else {
        lowSince = 0;
    }
}

static void updateLed(int mode) {
    if (PIN_LED < 0) return;
    uint32_t t = millis();
    bool on;
    if (imuFault || lowBattery) on = (t / 50) % 2;           // frantic: fault
    else if (mode == BAL_MODE_BALANCE) on = true;            // solid: balancing
    else if (mode == BAL_MODE_ARMING) on = (t / 100) % 2;    // fast: hold it upright
    else if (mode == BAL_MODE_FALLEN) on = (t % 1000) < 100 || ((t % 1000) > 200 && (t % 1000) < 300);
    else on = (t % 1000) < 100;                              // short blip: idle
    digitalWrite(PIN_LED, on);
}

static void pollButton(int mode) {
    static bool last = true;
    static uint32_t lastChange = 0;
    bool now = digitalRead(PIN_BUTTON);
    if (now != last && millis() - lastChange > 50) {
        lastChange = millis();
        last = now;
        if (!now) {  // pressed
            if (mode == BAL_MODE_BALANCE || mode == BAL_MODE_ARMING) reqDisarm = true;
            else reqArm = true;
        }
    }
}

// ============================================================ console
static bool telemetry = false;

static void help() {
    Serial.println(
        "commands:\n"
        "  arm | stop            arm (then hold upright) / disarm. BOOT button does the same\n"
        "  drive <m/s> [deg/s]   drive, e.g. 'drive 0.2' or 'drive 0 45'; 'drive 0' holds position\n"
        "  imu                   show IMU + encoders for 5 s (check the axis mapping)\n"
        "  motor L|R <pct>       spin one motor for 1 s while disarmed (check directions)\n"
        "  cal                   re-calibrate the gyro (keep the robot still)\n"
        "  tele                  toggle 50 Hz CSV telemetry\n"
        "  get                   list parameters\n"
        "  set <name> <value>    change a parameter live, e.g. 'set kp 35'\n"
        "  save | reset          store parameters in flash / restore defaults");
}

static void handleLine(char *line) {
    char *cmd = strtok(line, " \t");
    if (!cmd) return;
    char *a1 = strtok(nullptr, " \t");
    char *a2 = strtok(nullptr, " \t");
    if (!strcmp(cmd, "help")) help();
    else if (!strcmp(cmd, "arm")) { reqArm = true; Serial.println("arming: hold it upright"); }
    else if (!strcmp(cmd, "stop")) { reqDisarm = true; driveV = 0; driveTurn = 0; }
    else if (!strcmp(cmd, "drive")) {
        driveV = a1 ? atof(a1) : 0;
        driveTurn = a2 ? atof(a2) : 0;
    } else if (!strcmp(cmd, "tele")) {
        telemetry = !telemetry;
        if (telemetry) Serial.println("ms,mode,pitch,pitch_acc,theta_target,x,x_home,v,v_target,heading,u_l,u_r,vbat");
    } else if (!strcmp(cmd, "imu")) {
        for (int i = 0; i < 25; i++) {
            bal_output_t o;
            portENTER_CRITICAL(&outMux); o = out; portEXIT_CRITICAL(&outMux);
            Serial.printf("pitch %+6.1f (acc %+6.1f)  gyro_pitch %+7.1f  acc fwd %+5.2f up %+5.2f  enc L %6ld R %6ld\n",
                          o.pitch, o.pitch_acc, IMU_PITCH_GYRO_SIGN * imuRaw[3 + IMU_PITCH_GYRO_AXIS],
                          IMU_FWD_SIGN * imuRaw[IMU_FWD_AXIS], IMU_UP_SIGN * imuRaw[IMU_UP_AXIS],
                          (long)encoder(0), (long)encoder(1));
            delay(200);
        }
    } else if (!strcmp(cmd, "motor") && a1 && a2) {
        if (out.mode == BAL_MODE_BALANCE) { Serial.println("disarm first"); return; }
        int32_t e0[2] = {encoder(0), encoder(1)};
        testDuty = constrain(atof(a2), -60.0f, 60.0f);
        testUntil = millis() + 1000;
        testMotor = (a1[0] == 'L' || a1[0] == 'l') ? 0 : 1;
        delay(1100);
        Serial.printf("encoder change: L %+ld  R %+ld  (the spun wheel should roll FORWARD and count UP for +%%)\n",
                      (long)(encoder(0) - e0[0]), (long)(encoder(1) - e0[1]));
    } else if (!strcmp(cmd, "cal")) {
        if (out.mode == BAL_MODE_BALANCE) { Serial.println("disarm first"); return; }
        calibrateGyro();
    } else if (!strcmp(cmd, "get")) {
        for (int i = 0; i < NPARAMS; i++) Serial.printf("  %-15s %g\n", PARAMS[i].name, *PARAMS[i].ptr);
    } else if (!strcmp(cmd, "set") && a1 && a2) {
        for (int i = 0; i < NPARAMS; i++)
            if (!strcmp(a1, PARAMS[i].name)) {
                *PARAMS[i].ptr = atof(a2);
                Serial.printf("%s = %g\n", a1, *PARAMS[i].ptr);
                return;
            }
        Serial.println("unknown parameter (try 'get')");
    } else if (!strcmp(cmd, "save")) { saveParams(); Serial.println("saved"); }
    else if (!strcmp(cmd, "reset")) {
        if (out.mode == BAL_MODE_BALANCE) { Serial.println("disarm first"); return; }
        bal_default_params(&params);
        prefs.begin("balance", false); prefs.remove("params"); prefs.end();
        Serial.println("defaults restored");
    } else Serial.println("? (type help)");
}

static void pollSerial() {
    static char buf[80];
    static int n = 0;
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\r' || c == '\n') {
            if (n) { buf[n] = 0; handleLine(buf); n = 0; }
        } else if (n < (int)sizeof(buf) - 1) {
            buf[n++] = c;
        }
    }
}

// ============================================================ setup / loop
void setup() {
    if (PIN_MOTOR_EN >= 0) { pinMode(PIN_MOTOR_EN, OUTPUT); digitalWrite(PIN_MOTOR_EN, LOW); }
    for (int m = 0; m < 2; m++)
        for (int k = 0; k < 2; k++) {
            pwmAttach(MOTOR_PINS[m][k], m * 2 + k);
            pwmWrite(MOTOR_PINS[m][k], m * 2 + k, 0);
        }
    Serial.begin(115200);
    delay(200);
    Serial.println("\nESP32 balancing robot");
    if (PIN_LED >= 0) pinMode(PIN_LED, OUTPUT);
    pinMode(PIN_BUTTON, INPUT_PULLUP);

    const int encPins[4] = {PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B};
    for (int p : encPins) pinMode(p, INPUT_PULLUP);
    encPrev[0] = readAB(PIN_ENC_L_A, PIN_ENC_L_B);
    encPrev[1] = readAB(PIN_ENC_R_A, PIN_ENC_R_B);
    attachInterrupt(PIN_ENC_L_A, isrEncL, CHANGE);
    attachInterrupt(PIN_ENC_L_B, isrEncL, CHANGE);
    attachInterrupt(PIN_ENC_R_A, isrEncR, CHANGE);
    attachInterrupt(PIN_ENC_R_B, isrEncR, CHANGE);

    if (PIN_VBAT >= 0) analogSetPinAttenuation(PIN_VBAT, ADC_11db);

    loadParams();
    Wire.begin(PIN_SDA, PIN_SCL, 400000);
    if (!imuInit()) imuFault = true;
    else calibrateGyro();

    bal_init(&state);
    xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, configMAX_PRIORITIES - 2, &ctrlTask, 1);
    esp_timer_create_args_t targs = {};
    targs.callback = tick500Hz;
    targs.name = "tick500";
    esp_timer_handle_t timer;
    esp_timer_create(&targs, &timer);
    esp_timer_start_periodic(timer, (uint64_t)(params.dt * 1e6f));

    help();
    Serial.println(imuFault ? "IMU FAULT - motors disabled" : "ready: press BOOT (or type 'arm') and hold the robot upright");
}

void loop() {
    bal_output_t o;
    portENTER_CRITICAL(&outMux);
    o = out;
    portEXIT_CRITICAL(&outMux);

    pollSerial();
    pollButton(o.mode);
    updateBattery();
    updateLed(o.mode);

    static int lastMode = -1;
    if (o.mode != lastMode) {
        static const char *names[] = {"IDLE", "ARMING", "BALANCE", "FALLEN"};
        if (o.mode >= 0 && o.mode <= 3) Serial.printf("[mode] %s\n", names[o.mode]);
        if (o.mode == BAL_MODE_IDLE || o.mode == BAL_MODE_FALLEN) { driveV = 0; driveTurn = 0; }
        lastMode = o.mode;
    }
    if (lowBattery) {
        static bool told = false;
        if (!told) { Serial.printf("LOW BATTERY %.2f V - disarmed\n", vbat); told = true; }
    }
    if (telemetry) {
        static uint32_t next = 0;
        if ((int32_t)(millis() - next) >= 0) {
            next = millis() + 20;
            Serial.printf("%lu,%d,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.1f,%.0f,%.0f,%.2f\n", (unsigned long)millis(),
                          (int)o.mode, o.pitch, o.pitch_acc, o.theta_target, o.x, o.x_home, o.v, o.v_target,
                          o.heading, o.motor_left, o.motor_right, vbat);
        }
    }
    delay(5);
}
