// ESP32_Gripper_Teach
// Teach-by-demonstration for a gripper-mounted MPU6050.
// Hold the BOOT button while physically moving the arm -> record orientation
// trajectory (quaternion + raw IMU) to SPIFFS at 100 Hz. Release to stop.
// Send 'p' over serial to replay the trajectory as CSV (paced in real time).
// Send 'x' to clear the stored trajectory. Send 'i' to print file info.
//
// Pins:
//   I2C:           SDA=21  SCL=22
//   Record button: GPIO0 (BOOT)
//
// Board: ESP32 dev board (SPIFFS partition required -- default scheme is fine).
// Libraries: Adafruit MPU6050, Adafruit Unified Sensor (Library Manager);
//            Wire, SPIFFS and FS ship with the ESP32 core.
// Serial: 115200 baud.

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <SPIFFS.h>
#include <FS.h>

const int PIN_BTN = 0;
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const float SAMPLE_HZ  = 200.0;
const float RECORD_HZ  = 100.0;
const float BETA       = 0.1;
const uint32_t MAX_RECORD_MS = 30000;   // 30 s cap
const char*  TRAJ_PATH = "/traj.csv";

Adafruit_MPU6050 mpu;

float q0 = 1, q1 = 0, q2 = 0, q3 = 0;

enum Mode { IDLE, RECORDING, PLAYING };
Mode mode = IDLE;

File     recFile;
uint32_t recStartMs  = 0;
uint32_t lastRecMs   = 0;
unsigned long lastSampleUs = 0;

void madgwickIMU(float gx, float gy, float gz,
                 float ax, float ay, float az, float dt) {
  float qDot0 = 0.5f * (-q1*gx - q2*gy - q3*gz);
  float qDot1 = 0.5f * ( q0*gx + q2*gz - q3*gy);
  float qDot2 = 0.5f * ( q0*gy - q1*gz + q3*gx);
  float qDot3 = 0.5f * ( q0*gz + q1*gy - q2*gx);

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

    qDot0 -= BETA * s0; qDot1 -= BETA * s1;
    qDot2 -= BETA * s2; qDot3 -= BETA * s3;
  }

  q0 += qDot0 * dt; q1 += qDot1 * dt;
  q2 += qDot2 * dt; q3 += qDot3 * dt;

  float n = 1.0f / sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
  q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

void startRecording() {
  if (SPIFFS.exists(TRAJ_PATH)) SPIFFS.remove(TRAJ_PATH);
  recFile = SPIFFS.open(TRAJ_PATH, FILE_WRITE);
  if (!recFile) { Serial.println("# SPIFFS open failed"); return; }
  recFile.println("t_ms,qw,qx,qy,qz,ax,ay,az,gx,gy,gz");
  recStartMs = millis();
  lastRecMs  = 0;
  mode = RECORDING;
  Serial.println("# REC START");
}

void stopRecording() {
  if (recFile) { recFile.flush(); recFile.close(); }
  mode = IDLE;
  File f = SPIFFS.open(TRAJ_PATH, FILE_READ);
  size_t sz = f ? f.size() : 0;
  if (f) f.close();
  Serial.printf("# REC STOP (%u bytes)\n", (unsigned)sz);
}

void playback() {
  File f = SPIFFS.open(TRAJ_PATH, FILE_READ);
  if (!f) { Serial.println("# no trajectory"); return; }
  mode = PLAYING;
  Serial.println("# PLAY BEGIN");
  Serial.println(f.readStringUntil('\n'));  // header

  String first = f.readStringUntil('\n');
  if (first.length() < 3) { Serial.println("# empty"); f.close(); mode = IDLE; return; }
  long firstT = first.substring(0, first.indexOf(',')).toInt();
  Serial.println(first);
  uint32_t playStart = millis();

  while (f.available()) {
    String line = f.readStringUntil('\n');
    if (line.length() < 3) continue;
    long t = line.substring(0, line.indexOf(',')).toInt();
    uint32_t target = (uint32_t)(t - firstT);
    while ((int32_t)(millis() - playStart) < (int32_t)target) delay(1);
    Serial.println(line);
  }
  f.close();
  Serial.println("# PLAY END");
  mode = IDLE;
}

void fileInfo() {
  if (!SPIFFS.exists(TRAJ_PATH)) { Serial.println("# no trajectory"); return; }
  File f = SPIFFS.open(TRAJ_PATH, FILE_READ);
  Serial.printf("# %s: %u bytes\n", TRAJ_PATH, (unsigned)f.size());
  f.close();
}

void setup() {
  Serial.begin(115200);
  delay(200);
  pinMode(PIN_BTN, INPUT_PULLUP);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  if (!mpu.begin()) { Serial.println("MPU6050 not found"); while (1) delay(10); }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

  if (!SPIFFS.begin(true)) { Serial.println("SPIFFS mount failed"); while (1) delay(10); }

  Serial.println("# commands: hold BOOT = record | 'p' play | 'x' clear | 'i' info");
  lastSampleUs = micros();
}

void loop() {
  // Button: edge-triggered start/stop recording
  static bool lastBtn = HIGH;
  bool btn = digitalRead(PIN_BTN);
  if (btn == LOW && lastBtn == HIGH && mode == IDLE) startRecording();
  if (btn == HIGH && lastBtn == LOW && mode == RECORDING) stopRecording();
  lastBtn = btn;

  // Serial commands
  if (Serial.available() && mode == IDLE) {
    char c = Serial.read();
    if      (c == 'p') {
      playback();
      // playback() blocks for the whole trajectory; reset the sample clock so
      // the next Madgwick dt doesn't span that gap (no gyro data was sampled
      // during it, and integrating over it would corrupt the quaternion).
      lastSampleUs = micros();
    }
    else if (c == 'x') { SPIFFS.remove(TRAJ_PATH); Serial.println("# cleared"); }
    else if (c == 'i') fileInfo();
  }

  // Sample at SAMPLE_HZ regardless of mode so q is current on record start
  unsigned long nowUs = micros();
  float dt = (nowUs - lastSampleUs) * 1e-6f;
  if (dt < 1.0f / SAMPLE_HZ) return;
  lastSampleUs = nowUs;

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  madgwickIMU(g.gyro.x, g.gyro.y, g.gyro.z,
              a.acceleration.x, a.acceleration.y, a.acceleration.z, dt);

  if (mode != RECORDING) return;

  uint32_t elapsed = millis() - recStartMs;
  if (elapsed > MAX_RECORD_MS) {
    Serial.println("# max record duration reached");
    stopRecording();
    return;
  }

  if (elapsed - lastRecMs >= (uint32_t)(1000.0f / RECORD_HZ)) {
    lastRecMs = elapsed;
    recFile.printf("%lu,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f\n",
                   (unsigned long)elapsed,
                   q0, q1, q2, q3,
                   a.acceleration.x, a.acceleration.y, a.acceleration.z,
                   g.gyro.x, g.gyro.y, g.gyro.z);
  }
}
