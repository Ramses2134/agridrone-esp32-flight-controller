/*
  AgriDrone flight controller v2
  ESP32 DevKit + MPU6050 + 4x brushless motors/ESCs (quad-X) + Bluetooth control
  Agricultural add-ons: soil moisture sensor, DHT11, water pump

  Saleh Mohee Hassan & Amr Mohamed Adel - Universite Francaise d'Egypte, 2024-2025

  What changed from v1 (see README):
    - fixed 250 Hz control loop on core 1, Bluetooth/sensors/telemetry on core 0 (FreeRTOS task)
    - gyro converted to deg/s before sensor fusion (v1 mixed rad/s with degrees)
    - cascaded control: angle loop -> rate PID for roll and pitch, plus a yaw-rate PID
    - non-blocking Bluetooth parser (v1 readStringUntil could block the loop for up to 1 s)
    - arming checks, crash detection, controlled failsafe descent, optional battery monitor
    - live PID tuning over Bluetooth, level calibration stored in flash

  SAFETY: test with the PROPELLERS REMOVED first and follow the checks in the README.
*/

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <ESP32Servo.h>
#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
  #error Bluetooth is not enabled for this board
#endif

// ---------------- Feature switches ----------------
#define AGRI_FEATURES   1   // soil moisture sensor, DHT11 and water pump
#define BATTERY_MONITOR 0   // set to 1 only after wiring a voltage divider to BATTERY_PIN

#if AGRI_FEATURES
  #include <DHT.h>
#endif

// ---------------- Pins (change to match your wiring) ----------------
#define ESC1_PIN    18   // M1 front left  (CCW)
#define ESC2_PIN    19   // M2 front right (CW)
#define ESC3_PIN    27   // M3 rear left   (CW)
#define ESC4_PIN    14   // M4 rear right  (CCW)
#define LED_PIN      2
#define SOIL_PIN    34   // analog in (ADC1)
#define DHT_PIN      4
#define PUMP_PIN    23   // pump MOSFET / relay
#define BATTERY_PIN 35   // analog in (ADC1) through a divider

// ---------------- Timing ----------------
const uint32_t LOOP_HZ       = 250;
const uint32_t LOOP_US       = 1000000UL / LOOP_HZ;
const int      ESC_HZ        = 250;    // ESC refresh rate; most multirotor ESCs accept up to 400-490 Hz
const uint32_t FAILSAFE_MS   = 500;    // no command for this long -> failsafe descent
const uint32_t TELEMETRY_MS  = 200;
const uint32_t SENSOR_MS     = 2000;

// ---------------- Throttle (microseconds) ----------------
const int   ESC_MIN             = 1000;
const int   ESC_MAX             = 2000;
const int   MOTOR_IDLE          = 1100;  // motors start spinning at ~1100 us (bench test)
const int   THROTTLE_MAX        = 1800;  // pilot cap: headroom for stabilisation, limits peak battery current
const int   PID_ACTIVE_THROTTLE = 1200;  // below this the drone is on the ground: integrators held at zero
const int   HOVER_THROTTLE_EST  = 1500;  // estimate from the design calculations (measure and update)
const float FAILSAFE_DESCENT_US_PER_S = 60.0f;

// ---------------- Limits ----------------
const float MAX_ANGLE_DEG    = 15.0f;
const float MAX_YAW_RATE_DPS = 90.0f;
const float ARM_MAX_TILT_DEG = 10.0f;
const float CRASH_ANGLE_DEG  = 60.0f;

// ---------------- Filters ----------------
const float COMP_ALPHA = 0.996f;  // complementary filter, time constant ~1 s at 250 Hz
const float GYRO_LPF   = 0.3f;    // weight of the newest gyro sample for the rate loop

// ---------------- Battery (3S LiPo) ----------------
const float BATT_DIVIDER = 4.0f;   // (R1 + R2) / R2, e.g. 30k / 10k
const float BATT_WARN_V  = 10.5f;  // 3.5 V per cell under load
const float BATT_LAND_V  = 9.9f;   // 3.3 V per cell: forced landing

// ---------------- Agriculture ----------------
const int      SOIL_RAW_DRY    = 3200;  // ADC reading in dry soil  (calibrate)
const int      SOIL_RAW_WET    = 1300;  // ADC reading in wet soil  (calibrate)
const float    SOIL_DRY_PCT    = 35.0f; // AUTO mode waters below this moisture
const uint32_t PUMP_MAX_RUN_MS = 10000;
const uint32_t PUMP_REST_MS    = 20000;

// ---------------- PID gains: starting values, tune with TUNE commands ----------------
struct PidGains { float kp, ki, kd, iLimit, outLimit; };
PidGains rollG  = {1.0f, 8.0f, 0.06f, 150.0f, 300.0f};   // output in us, input in deg/s
PidGains pitchG = {1.0f, 8.0f, 0.06f, 150.0f, 300.0f};
PidGains yawG   = {3.0f, 4.0f, 0.00f, 100.0f, 200.0f};
volatile float angleP = 4.5f;  // deg/s of rate set-point per degree of angle error

struct PidState { float integral = 0.0f; float prevMeas = 0.0f; };
PidState rollS, pitchS, yawS;

// ---------------- Objects ----------------
Servo esc[4];
Adafruit_MPU6050 mpu;
BluetoothSerial SerialBT;
Preferences prefs;
#if AGRI_FEATURES
DHT dht(DHT_PIN, DHT11);
#endif

// ---------------- Shared state (core 0 <-> core 1) ----------------
volatile float    cmdThrottle = ESC_MIN, cmdRoll = 0, cmdPitch = 0, cmdYawRate = 0;
volatile uint32_t lastCmdMs = 0;
volatile bool     reqArm = false, reqDisarm = false, reqCalibrate = false;
volatile bool     armed = false, failsafe = false, imuOk = false, calibrated = false;
volatile bool     battLow = false, battCritical = false;
volatile int      eventCode = 0;        // flight core -> comms core messages
volatile float    tRoll = 0, tPitch = 0, tYawRate = 0, tThrottle = ESC_MIN;
volatile int      tMotor[4] = {ESC_MIN, ESC_MIN, ESC_MIN, ESC_MIN};
volatile uint32_t loopOverruns = 0;
volatile float    battVolts = 0;

enum Event { EV_NONE, EV_ARMED, EV_DISARMED, EV_ARM_REJECT_THROTTLE, EV_ARM_REJECT_TILT,
             EV_ARM_REJECT_IMU, EV_ARM_REJECT_BATT, EV_FAILSAFE, EV_CRASH, EV_CAL_OK, EV_CAL_FAIL };

// ---------------- Flight-core state ----------------
float gyroOff[3] = {0, 0, 0};   // rad/s
float accOff[2]  = {0, 0};      // deg (level trim)
float roll = 0, pitch = 0;      // deg
float rate[3] = {0, 0, 0};      // filtered deg/s
float fsThrottle = ESC_MIN;

// ---------------- Helpers ----------------
static float mapf(float x, float inMin, float inMax, float outMin, float outMax) {
  return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

static void resetPid() {
  rollS = PidState(); pitchS = PidState(); yawS = PidState();
  rollS.prevMeas = rate[0]; pitchS.prevMeas = rate[1]; yawS.prevMeas = rate[2];
}

// Rate PID with derivative on measurement (no derivative kick) and clamped integral
static float pidUpdate(const PidGains &g, PidState &s, float setpoint, float meas, float dt, bool integrate) {
  float err = setpoint - meas;
  if (integrate) s.integral = constrain(s.integral + g.ki * err * dt, -g.iLimit, g.iLimit);
  else           s.integral = 0.0f;
  float deriv = -(meas - s.prevMeas) / dt;
  s.prevMeas = meas;
  return constrain(g.kp * err + s.integral + g.kd * deriv, -g.outLimit, g.outLimit);
}

static void writeMotors(const int m[4]) {
  for (int i = 0; i < 4; i++) { esc[i].writeMicroseconds(m[i]); tMotor[i] = m[i]; }
}

static void motorsOff() {
  const int off[4] = {ESC_MIN, ESC_MIN, ESC_MIN, ESC_MIN};
  writeMotors(off);
}

static void accelAngles(const sensors_event_t &a, float &r, float &p) {
  const float R2D = 57.29578f;
  float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
  r = atan2f(ay, az) * R2D;
  p = atan2f(-ax, sqrtf(ay * ay + az * az)) * R2D;
}

// Gyro offsets every boot (must be still); level trim only when saveLevel is true (must be level)
static bool calibrateImu(bool saveLevel) {
  const int N = 500;
  double gs[3] = {0, 0, 0}, rs = 0, ps = 0;
  float gmin[3] = {1e9f, 1e9f, 1e9f}, gmax[3] = {-1e9f, -1e9f, -1e9f};
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, t;
    if (!mpu.getEvent(&a, &g, &t)) return false;
    float v[3] = {g.gyro.x, g.gyro.y, g.gyro.z};
    for (int k = 0; k < 3; k++) { gs[k] += v[k]; gmin[k] = min(gmin[k], v[k]); gmax[k] = max(gmax[k], v[k]); }
    float r, p; accelAngles(a, r, p); rs += r; ps += p;
    delay(2);
  }
  for (int k = 0; k < 3; k++) if (gmax[k] - gmin[k] > 0.05f) return false;  // drone moved
  for (int k = 0; k < 3; k++) gyroOff[k] = gs[k] / N;
  if (saveLevel) {
    accOff[0] = rs / N; accOff[1] = ps / N;
    prefs.putFloat("accR", accOff[0]);
    prefs.putFloat("accP", accOff[1]);
  }
  roll = rs / N - accOff[0];
  pitch = ps / N - accOff[1];
  resetPid();
  return true;
}

static bool readImu(float dt) {
  sensors_event_t a, g, t;
  if (!mpu.getEvent(&a, &g, &t)) return false;
  const float R2D = 57.29578f;
  float gx = (g.gyro.x - gyroOff[0]) * R2D;   // deg/s
  float gy = (g.gyro.y - gyroOff[1]) * R2D;
  float gz = (g.gyro.z - gyroOff[2]) * R2D;
  float ar, ap; accelAngles(a, ar, ap);
  ar -= accOff[0]; ap -= accOff[1];
  roll  = COMP_ALPHA * (roll  + gx * dt) + (1.0f - COMP_ALPHA) * ar;
  pitch = COMP_ALPHA * (pitch + gy * dt) + (1.0f - COMP_ALPHA) * ap;
  rate[0] += GYRO_LPF * (gx - rate[0]);
  rate[1] += GYRO_LPF * (gy - rate[1]);
  rate[2] += GYRO_LPF * (gz - rate[2]);
  return true;
}

static void disarm(int ev) {
  armed = false; failsafe = false;
  motorsOff();
  eventCode = ev;
}

// ================= Flight control (core 1, Arduino loop) =================
static void flightStep(float dt) {
  // Requests from the comms core
  if (reqCalibrate) {
    reqCalibrate = false;
    if (!armed && imuOk) {
      bool ok = calibrateImu(true);
      if (ok) calibrated = true;
      eventCode = ok ? EV_CAL_OK : EV_CAL_FAIL;
    }
    return;
  }
  if (reqDisarm) { reqDisarm = false; if (armed) disarm(EV_DISARMED); }

  bool imuRead = imuOk && readImu(dt);
  if (!imuRead && armed) { disarm(EV_ARM_REJECT_IMU); return; }

  if (reqArm) {
    reqArm = false;
    if (!armed) {
      if (!imuOk || !calibrated)                                        eventCode = EV_ARM_REJECT_IMU;
      else if (cmdThrottle > MOTOR_IDLE + 50)                           eventCode = EV_ARM_REJECT_THROTTLE;
      else if (fabsf(roll) > ARM_MAX_TILT_DEG || fabsf(pitch) > ARM_MAX_TILT_DEG) eventCode = EV_ARM_REJECT_TILT;
      else if (battCritical)                                            eventCode = EV_ARM_REJECT_BATT;
      else { resetPid(); failsafe = false; armed = true; eventCode = EV_ARMED; }
    }
  }

  tRoll = roll; tPitch = pitch; tYawRate = rate[2];

  if (!armed) { motorsOff(); tThrottle = ESC_MIN; return; }

  // Crash detection
  if (fabsf(roll) > CRASH_ANGLE_DEG || fabsf(pitch) > CRASH_ANGLE_DEG) { disarm(EV_CRASH); return; }

  // Pilot commands or failsafe
  float throttle = cmdThrottle, tgtRoll = cmdRoll, tgtPitch = cmdPitch, tgtYaw = cmdYawRate;
  bool linkLost = (millis() - lastCmdMs) > FAILSAFE_MS;
  if ((linkLost || battCritical) && !failsafe) { failsafe = true; fsThrottle = min((float)throttle, (float)HOVER_THROTTLE_EST); eventCode = EV_FAILSAFE; }
  if (!linkLost && !battCritical) failsafe = false;
  if (failsafe) {
    fsThrottle -= FAILSAFE_DESCENT_US_PER_S * dt;
    if (fsThrottle <= MOTOR_IDLE + 20) { disarm(EV_DISARMED); return; }
    throttle = fsThrottle; tgtRoll = 0; tgtPitch = 0; tgtYaw = 0;
  }
  throttle = constrain(throttle, (float)MOTOR_IDLE, (float)THROTTLE_MAX);
  tThrottle = throttle;

  // Cascaded control: angle error -> rate set-point -> rate PID
  bool flying = throttle > PID_ACTIVE_THROTTLE;
  float rollRateSp  = constrain(angleP * (tgtRoll  - roll),  -200.0f, 200.0f);
  float pitchRateSp = constrain(angleP * (tgtPitch - pitch), -200.0f, 200.0f);
  float rOut = pidUpdate(rollG,  rollS,  rollRateSp,  rate[0], dt, flying);
  float pOut = pidUpdate(pitchG, pitchS, pitchRateSp, rate[1], dt, flying);
  float yOut = pidUpdate(yawG,   yawS,   tgtYaw,      rate[2], dt, flying);

  // Quad-X mixing (roll/pitch signs as in the flight-tested v1)
  float m[4];
  m[0] = throttle - pOut + rOut - yOut;  // M1 front left  CCW
  m[1] = throttle - pOut - rOut + yOut;  // M2 front right CW
  m[2] = throttle + pOut + rOut + yOut;  // M3 rear left   CW
  m[3] = throttle + pOut - rOut - yOut;  // M4 rear right  CCW

  // Desaturation: keep the attitude correction when one motor hits the top
  float maxM = max(max(m[0], m[1]), max(m[2], m[3]));
  if (maxM > ESC_MAX) for (int i = 0; i < 4; i++) m[i] -= (maxM - ESC_MAX);

  int out[4];
  for (int i = 0; i < 4; i++) out[i] = (int)constrain(m[i], (float)MOTOR_IDLE, (float)ESC_MAX);
  writeMotors(out);
}

void loop() {
  static uint32_t last = micros();
  uint32_t now = micros();
  uint32_t elapsed = now - last;
  if (elapsed < LOOP_US) return;
  if (elapsed > LOOP_US + LOOP_US / 2) loopOverruns++;
  last = now;
  float dt = min(elapsed * 1e-6f, 0.02f);
  flightStep(dt);
}

// ================= Communication, sensors, pump (core 0, FreeRTOS task) =================
static bool  pumpOn = false;
static int   pumpMode = 0;            // 0 off, 1 manual on, 2 auto
static uint32_t pumpStartMs = 0, pumpStopMs = 0;
static float soilPct = NAN, airTemp = NAN, airHum = NAN;

static void setPump(bool on) {
#if AGRI_FEATURES
  if (on && !pumpOn) pumpStartMs = millis();
  if (!on && pumpOn) pumpStopMs = millis();
  pumpOn = on;
  digitalWrite(PUMP_PIN, on ? HIGH : LOW);
#endif
}

static void setGain(const char *key, float v) {
  if      (!strcmp(key, "RP_P")) { rollG.kp = pitchG.kp = v; }
  else if (!strcmp(key, "RP_I")) { rollG.ki = pitchG.ki = v; }
  else if (!strcmp(key, "RP_D")) { rollG.kd = pitchG.kd = v; }
  else if (!strcmp(key, "Y_P"))  { yawG.kp = v; }
  else if (!strcmp(key, "Y_I"))  { yawG.ki = v; }
  else if (!strcmp(key, "Y_D"))  { yawG.kd = v; }
  else if (!strcmp(key, "ANGLE_P")) { angleP = v; }
  else { SerialBT.println("ERROR:Unknown gain"); return; }
  SerialBT.printf("OK:%s=%.4f\n", key, v);
}

static void handleCommand(char *s) {
  lastCmdMs = millis();
  if (!strcmp(s, "ARM"))            reqArm = true;
  else if (!strcmp(s, "DISARM"))    reqDisarm = true;
  else if (!strcmp(s, "CALIBRATE")) { if (armed) SerialBT.println("ERROR:Cannot calibrate while armed"); else reqCalibrate = true; }
  else if (!strncmp(s, "THROTTLE:", 9)) {
    cmdThrottle = constrain(atof(s + 9), (float)ESC_MIN, (float)THROTTLE_MAX);
  }
  else if (!strncmp(s, "JOYSTICK:", 9)) {
    // JOYSTICK:Lx,Ly,Rx,Ry  each -100..100. Ly = throttle (inverted), Lx = yaw, Rx = roll, Ry = pitch
    float lx, ly, rx, ry;
    if (sscanf(s + 9, "%f,%f,%f,%f", &lx, &ly, &rx, &ry) == 4) {
      lx = constrain(lx, -100.0f, 100.0f); ly = constrain(ly, -100.0f, 100.0f);
      rx = constrain(rx, -100.0f, 100.0f); ry = constrain(ry, -100.0f, 100.0f);
      cmdThrottle = mapf(ly, 100, -100, ESC_MIN, THROTTLE_MAX);
      cmdRoll     = mapf(rx, -100, 100, -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
      cmdPitch    = mapf(ry, -100, 100, -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
      cmdYawRate  = (fabsf(lx) < 5.0f) ? 0.0f : mapf(lx, -100, 100, -MAX_YAW_RATE_DPS, MAX_YAW_RATE_DPS);
    }
  }
  else if (!strncmp(s, "TUNE:", 5)) {
    // TUNE:RP_P=1.0   keys: RP_P RP_I RP_D Y_P Y_I Y_D ANGLE_P   (only while disarmed)
    if (armed) { SerialBT.println("ERROR:Disarm before tuning"); return; }
    char *eq = strchr(s + 5, '=');
    if (!eq) { SerialBT.println("ERROR:Use TUNE:KEY=value"); return; }
    *eq = 0;
    setGain(s + 5, atof(eq + 1));
  }
  else if (!strcmp(s, "PUMP:ON"))   { pumpMode = 1; setPump(true); }
  else if (!strcmp(s, "PUMP:OFF"))  { pumpMode = 0; setPump(false); }
  else if (!strcmp(s, "PUMP:AUTO")) { pumpMode = 2; }
  else if (!strcmp(s, "STATUS")) {
    SerialBT.printf("GAINS:RP=%.3f,%.3f,%.4f Y=%.3f,%.3f ANGLE_P=%.2f\n",
                    rollG.kp, rollG.ki, rollG.kd, yawG.kp, yawG.ki, (float)angleP);
  }
}

static void reportEvent(int ev) {
  switch (ev) {
    case EV_ARMED:               SerialBT.println("STATUS:ARMED"); break;
    case EV_DISARMED:            SerialBT.println("STATUS:DISARMED"); break;
    case EV_ARM_REJECT_THROTTLE: SerialBT.println("ERROR:Arm refused - lower the throttle"); break;
    case EV_ARM_REJECT_TILT:     SerialBT.println("ERROR:Arm refused - drone not level"); break;
    case EV_ARM_REJECT_IMU:      SerialBT.println("ERROR:IMU not ready - check MPU6050 / CALIBRATE"); break;
    case EV_ARM_REJECT_BATT:     SerialBT.println("ERROR:Battery too low"); break;
    case EV_FAILSAFE:            SerialBT.println("WARNING:Failsafe - descending"); break;
    case EV_CRASH:               SerialBT.println("STATUS:DISARMED - crash detected"); break;
    case EV_CAL_OK:              SerialBT.println("STATUS:Calibration done"); break;
    case EV_CAL_FAIL:            SerialBT.println("ERROR:Calibration failed - keep the drone still and level"); break;
    default: break;
  }
}

static void readSensors() {
#if AGRI_FEATURES
  long raw = 0;
  for (int i = 0; i < 8; i++) raw += analogRead(SOIL_PIN);
  raw /= 8;
  soilPct = constrain(mapf(raw, SOIL_RAW_DRY, SOIL_RAW_WET, 0, 100), 0.0f, 100.0f);
  float t = dht.readTemperature(), h = dht.readHumidity();
  if (!isnan(t)) airTemp = t;
  if (!isnan(h)) airHum = h;
#endif
#if BATTERY_MONITOR
  float v = analogReadMilliVolts(BATTERY_PIN) / 1000.0f * BATT_DIVIDER;
  battVolts = (battVolts == 0) ? v : battVolts * 0.8f + v * 0.2f;
  battLow = battVolts < BATT_WARN_V;
  battCritical = battVolts < BATT_LAND_V;
#endif
}

static void updatePump() {
#if AGRI_FEATURES
  uint32_t now = millis();
  if (pumpOn && now - pumpStartMs > PUMP_MAX_RUN_MS) { setPump(false); if (pumpMode == 1) pumpMode = 0; }
  if (pumpMode == 2 && !pumpOn && !isnan(soilPct) && soilPct < SOIL_DRY_PCT && now - pumpStopMs > PUMP_REST_MS) setPump(true);
  if (pumpMode == 2 && pumpOn && soilPct >= SOIL_DRY_PCT + 5.0f) setPump(false);
#endif
}

static void commsTask(void *) {
  char line[96];
  size_t len = 0;
  uint32_t lastTelem = 0, lastSensor = 0, lastDebug = 0;
  for (;;) {
    // Non-blocking line reader
    while (SerialBT.available()) {
      char c = (char)SerialBT.read();
      if (c == '\n' || c == '\r') {
        if (len) { line[len] = 0; handleCommand(line); len = 0; }
      } else if (len < sizeof(line) - 1) {
        line[len++] = c;
      } else {
        len = 0;  // line too long, drop it
      }
    }

    int ev = eventCode;
    if (ev != EV_NONE) { eventCode = EV_NONE; reportEvent(ev); }

    uint32_t now = millis();
    if (now - lastTelem >= TELEMETRY_MS) {   // same format as v1 so the phone app keeps working
      lastTelem = now;
      SerialBT.printf("TELEMETRY:%.2f,%.2f,%d,%d,%d,%d\n", (float)tRoll, (float)tPitch,
                      tMotor[0], tMotor[1], tMotor[2], tMotor[3]);
    }
    if (now - lastSensor >= SENSOR_MS) {
      lastSensor = now;
      readSensors();
      updatePump();
      SerialBT.printf("SENSORS:soil=%.0f,temp=%.1f,hum=%.0f,pump=%d,batt=%.2f\n",
                      soilPct, airTemp, airHum, pumpOn ? 1 : 0, (float)battVolts);
      SerialBT.printf("STATE:armed=%d,failsafe=%d,throttle=%.0f,overruns=%lu\n",
                      armed ? 1 : 0, failsafe ? 1 : 0, (float)tThrottle, (unsigned long)loopOverruns);
    }
    updatePump();

    // Status LED: fast blink armed, slow blink disarmed, solid on IMU error
    if (!imuOk)      digitalWrite(LED_PIN, HIGH);
    else if (armed)  digitalWrite(LED_PIN, (now % 250) < 125);
    else             digitalWrite(LED_PIN, (now % 2000) < 1000);

    if (now - lastDebug >= 1000) {
      lastDebug = now;
      Serial.printf("roll %.1f pitch %.1f yawRate %.1f thr %.0f armed %d overruns %lu\n",
                    (float)tRoll, (float)tPitch, (float)tYawRate, (float)tThrottle, armed ? 1 : 0,
                    (unsigned long)loopOverruns);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ================= Setup =================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
#if AGRI_FEATURES
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);
  dht.begin();
#endif

  // ESCs first, so they get a valid low signal straight away
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  const int escPins[4] = {ESC1_PIN, ESC2_PIN, ESC3_PIN, ESC4_PIN};
  for (int i = 0; i < 4; i++) {
    esc[i].setPeriodHertz(ESC_HZ);
    esc[i].attach(escPins[i], ESC_MIN, ESC_MAX);
  }
  motorsOff();

  prefs.begin("agridrone", false);
  accOff[0] = prefs.getFloat("accR", 0.0f);
  accOff[1] = prefs.getFloat("accP", 0.0f);

  Wire.begin();
  Wire.setClock(400000);
  imuOk = mpu.begin();
  if (imuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
    Serial.println("MPU6050 OK - keep the drone still for gyro calibration");
    for (int attempt = 0; attempt < 5 && !calibrated; attempt++) {
      calibrated = calibrateImu(false);
      if (!calibrated) delay(500);
    }
    Serial.println(calibrated ? "Gyro calibrated" : "Gyro calibration failed - send CALIBRATE");
  } else {
    Serial.println("MPU6050 not found - flight disabled");
  }

  SerialBT.begin("ESP32_Drone");
  xTaskCreatePinnedToCore(commsTask, "comms", 6144, nullptr, 1, nullptr, 0);
  Serial.println("System ready - DISARMED");
}
