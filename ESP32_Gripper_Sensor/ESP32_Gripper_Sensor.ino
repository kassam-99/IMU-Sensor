// ESP32_Gripper_Sensor
// Combined Pose (Madgwick AHRS) + Guard (collision / free-fall / sudden tilt)
// for an MPU6050 mounted on top of a 6-DoF arm's gripper.
//
// Mounting convention: sensor Z-axis aligned with the gripper approach vector
// (out the fingers). The zero-pose button below corrects any mounting error.
//
// Pins:
//   I2C:          SDA=21  SCL=22
//   Zero button:  GPIO0  (BOOT button on most dev boards; short press = zero,
//                         long press >2s = clear guard latches)
//   E-stop out:   GPIO25 (HIGH when any guard latch is active -> wire to arm
//                         controller E-stop input)
//
// Output: JSON-line packet over UDP (WiFi) and USB Serial at STREAM_HZ.
// Receiver: udp_listener.py in this folder (run on the UDP_DEST host).
//
// Board: ESP32 dev board.
// Libraries: Adafruit MPU6050, Adafruit Unified Sensor (Library Manager);
//            Wire, WiFi, WiFiUdp and Preferences ship with the ESP32 core.
// Serial: 115200 baud.

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>

// ---------- User config ----------
const char*    WIFI_SSID = "YOUR_SSID";
const char*    WIFI_PASS = "YOUR_PASS";
const char*    UDP_DEST  = "192.168.1.100";  // receiver IP
const uint16_t UDP_PORT  = 5555;

const int PIN_ZERO_BTN = 0;
const int PIN_ESTOP    = 25;
const int PIN_SDA      = 21;
const int PIN_SCL      = 22;

const float SAMPLE_HZ = 200.0;
const float STREAM_HZ = 100.0;
const float BETA      = 0.1;    // Madgwick gain

// Guard thresholds
const float    COLLISION_G_DELTA = 2.0;   // |a|/g deviation from 1g
const float    COLLISION_MIN_DPS = 100.0; // must coincide with rotation
const float    FREEFALL_G        = 0.3;   // |a|/g below this -> freefall
const uint32_t FREEFALL_MS       = 50;
const float    TILT_RATE_DPS     = 400.0;
// ---------------------------------

Adafruit_MPU6050 mpu;
WiFiUDP udp;
Preferences prefs;

// Madgwick quaternion state (sensor frame)
float q0 = 1, q1 = 0, q2 = 0, q3 = 0;

// Zero-pose offset quaternion (applied as z * q)
float z0 = 1, z1 = 0, z2 = 0, z3 = 0;

// Loop timing
unsigned long lastSampleUs = 0;
unsigned long lastStreamMs = 0;

// Guard state
bool     collisionLatch = false;
bool     tiltLatch      = false;
bool     freefallActive = false;
uint32_t freefallStart  = 0;

// --- Madgwick 6-DoF (IMU) update, dt in seconds ---
void madgwickIMU(float gx, float gy, float gz,
                 float ax, float ay, float az, float dt) {
  float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
  float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
  float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

  if (!(ax == 0 && ay == 0 && az == 0)) {
    float n = 1.0f / sqrtf(ax*ax + ay*ay + az*az);
    ax *= n; ay *= n; az *= n;

    float _2q0 = 2*q0, _2q1 = 2*q1, _2q2 = 2*q2, _2q3 = 2*q3;
    float _4q0 = 4*q0, _4q1 = 4*q1, _4q2 = 4*q2;
    float _8q1 = 8*q1, _8q2 = 8*q2;
    float q0q0 = q0*q0, q1q1 = q1*q1, q2q2 = q2*q2, q3q3 = q3*q3;

    float s0 = _4q0*q2q2 + _2q2*ax + _4q0*q1q1 - _2q1*ay;
    float s1 = _4q1*q3q3 - _2q3*ax + 4*q0q0*q1 - _2q0*ay - _4q1 + _8q1*q1q1 + _8q1*q2q2 + _4q1*az;
    float s2 = 4*q0q0*q2 + _2q0*ax + _4q2*q3q3 - _2q3*ay - _4q2 + _8q2*q1q1 + _8q2*q2q2 + _4q2*az;
    float s3 = 4*q1q1*q3 - _2q1*ax + 4*q2q2*q3 - _2q2*ay;
    float sn = 1.0f / sqrtf(s0*s0 + s1*s1 + s2*s2 + s3*s3);
    s0 *= sn; s1 *= sn; s2 *= sn; s3 *= sn;

    qDot0 -= BETA * s0;
    qDot1 -= BETA * s1;
    qDot2 -= BETA * s2;
    qDot3 -= BETA * s3;
  }

  q0 += qDot0 * dt;
  q1 += qDot1 * dt;
  q2 += qDot2 * dt;
  q3 += qDot3 * dt;

  float n = 1.0f / sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
  q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

void qMul(float a0, float a1, float a2, float a3,
          float b0, float b1, float b2, float b3,
          float &r0, float &r1, float &r2, float &r3) {
  r0 = a0*b0 - a1*b1 - a2*b2 - a3*b3;
  r1 = a0*b1 + a1*b0 + a2*b3 - a3*b2;
  r2 = a0*b2 - a1*b3 + a2*b0 + a3*b1;
  r3 = a0*b3 + a1*b2 - a2*b1 + a3*b0;
}

void qToRPY(float w, float x, float y, float z,
            float &roll, float &pitch, float &yaw) {
  roll  = atan2f(2*(w*x + y*z), 1 - 2*(x*x + y*y)) * RAD_TO_DEG;
  float sp = 2*(w*y - z*x);
  if (sp >  1) sp =  1;
  if (sp < -1) sp = -1;
  pitch = asinf(sp) * RAD_TO_DEG;
  yaw   = atan2f(2*(w*z + x*y), 1 - 2*(y*y + z*z)) * RAD_TO_DEG;
}

void captureZeroPose() {
  // store inverse of current quaternion (conjugate for unit q)
  z0 =  q0; z1 = -q1; z2 = -q2; z3 = -q3;
  prefs.putFloat("z0", z0); prefs.putFloat("z1", z1);
  prefs.putFloat("z2", z2); prefs.putFloat("z3", z3);
  Serial.println("# zero pose captured");
}

void clearLatches() {
  collisionLatch = false;
  tiltLatch = false;
  Serial.println("# guard latches cleared");
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_ZERO_BTN, INPUT_PULLUP);
  pinMode(PIN_ESTOP, OUTPUT);
  digitalWrite(PIN_ESTOP, LOW);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  if (!mpu.begin()) {
    Serial.println("MPU6050 not found"); while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

  prefs.begin("gripper", false);
  z0 = prefs.getFloat("z0", 1.0);
  z1 = prefs.getFloat("z1", 0.0);
  z2 = prefs.getFloat("z2", 0.0);
  z3 = prefs.getFloat("z3", 0.0);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);   // rejoin automatically after an AP drop
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("# wifi");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(250); Serial.print('.');
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(" "); Serial.println(WiFi.localIP());
  } else {
    Serial.println(" offline (serial-only)");
  }

  lastSampleUs = micros();
  lastStreamMs = millis();
}

void handleButton() {
  static bool     held = false;
  static uint32_t pressStart = 0;

  if (digitalRead(PIN_ZERO_BTN) == LOW) {
    if (!held) { held = true; pressStart = millis(); }
    if (held && millis() - pressStart > 2000) {
      clearLatches();
      while (digitalRead(PIN_ZERO_BTN) == LOW) delay(10);
      held = false;
      // The wait above blocks; reset the sample clock so the next Madgwick
      // dt doesn't span the gap (no gyro data was sampled during it).
      lastSampleUs = micros();
    }
  } else if (held) {
    uint32_t dur = millis() - pressStart;
    if (dur >= 30 && dur < 1500) captureZeroPose();
    held = false;
  }
}

void loop() {
  handleButton();

  unsigned long nowUs = micros();
  float dt = (nowUs - lastSampleUs) * 1e-6f;
  if (dt < 1.0f / SAMPLE_HZ) return;
  lastSampleUs = nowUs;

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  madgwickIMU(g.gyro.x, g.gyro.y, g.gyro.z,
              a.acceleration.x, a.acceleration.y, a.acceleration.z, dt);

  // Apply zero-pose offset
  float c0, c1, c2, c3;
  qMul(z0, z1, z2, z3, q0, q1, q2, q3, c0, c1, c2, c3);

  // Guard detectors
  float aMag = sqrtf(a.acceleration.x*a.acceleration.x +
                     a.acceleration.y*a.acceleration.y +
                     a.acceleration.z*a.acceleration.z);
  float gNorm = aMag / 9.81f;
  float wDps  = sqrtf(g.gyro.x*g.gyro.x +
                      g.gyro.y*g.gyro.y +
                      g.gyro.z*g.gyro.z) * RAD_TO_DEG;

  bool collision = (fabsf(gNorm - 1.0f) > COLLISION_G_DELTA) && (wDps > COLLISION_MIN_DPS);
  bool tilt      = wDps > TILT_RATE_DPS;

  if (gNorm < FREEFALL_G) {
    if (!freefallActive) { freefallStart = millis(); freefallActive = true; }
  } else {
    freefallActive = false;
  }
  bool freefall = freefallActive && (millis() - freefallStart > FREEFALL_MS);

  if (collision) collisionLatch = true;
  if (tilt)      tiltLatch      = true;

  bool estop = collisionLatch || freefall || tiltLatch;
  digitalWrite(PIN_ESTOP, estop ? HIGH : LOW);

  // Stream at STREAM_HZ
  uint32_t nowMs = millis();
  if (nowMs - lastStreamMs >= (uint32_t)(1000.0f / STREAM_HZ)) {
    lastStreamMs = nowMs;

    float roll, pitch, yaw;
    qToRPY(c0, c1, c2, c3, roll, pitch, yaw);

    char buf[320];
    int n = snprintf(buf, sizeof(buf),
      "{\"t\":%lu,\"q\":[%.4f,%.4f,%.4f,%.4f],"
      "\"rpy\":[%.2f,%.2f,%.2f],\"a_g\":%.3f,\"w_dps\":%.1f,"
      "\"coll\":%d,\"ff\":%d,\"tilt\":%d,\"estop\":%d}",
      (unsigned long)nowMs, c0, c1, c2, c3,
      roll, pitch, yaw, gNorm, wDps,
      collisionLatch ? 1 : 0, freefall ? 1 : 0,
      tiltLatch ? 1 : 0, estop ? 1 : 0);

    if (WiFi.status() == WL_CONNECTED && n > 0) {
      udp.beginPacket(UDP_DEST, UDP_PORT);
      udp.write((const uint8_t*)buf, n);
      udp.endPacket();
    }
    Serial.println(buf);
  }
}
