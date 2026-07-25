// ESP32_Gripper_Payload
// Detects whether the gripper is holding a payload by comparing the gravity
// vector measured at the same pose before vs. after a grasp attempt.
//
// Workflow:
//   1. Move the arm to the grasp pose with an empty gripper, send 'b' to
//      capture the baseline accel vector (averaged over a window).
//   2. Execute the grasp, return to the same commanded pose, send 'c' to
//      compare -> reports the vector delta and a detected/not-detected result.
//   3. Optional: 't <value>' sets the detection threshold in m/s^2.
//      Baseline is persisted in NVS so it survives reboots.
//
// Pins: I2C SDA=21 / SCL=22.
// Board: ESP32 dev board.
// Libraries: Adafruit MPU6050, Adafruit Unified Sensor (Library Manager);
//            Wire and Preferences ship with the ESP32 core.
// Serial: 115200 baud.

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <Preferences.h>

const int   PIN_SDA            = 21;
const int   PIN_SCL            = 22;
const int   WINDOW_SAMPLES     = 200;   // 2 s @ 100 Hz
const int   WINDOW_DELAY_MS    = 10;
const float DEFAULT_THRESHOLD  = 0.30f; // m/s^2 vector delta

Adafruit_MPU6050 mpu;
Preferences prefs;

float baselineX = 0, baselineY = 0, baselineZ = 0;
bool  baselineSet = false;
float threshold = DEFAULT_THRESHOLD;

float captureWindow(float &mx, float &my, float &mz) {
  double sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sx += a.acceleration.x;
    sy += a.acceleration.y;
    sz += a.acceleration.z;
    delay(WINDOW_DELAY_MS);
  }
  mx = sx / WINDOW_SAMPLES;
  my = sy / WINDOW_SAMPLES;
  mz = sz / WINDOW_SAMPLES;
  return sqrtf(mx*mx + my*my + mz*mz);
}

void saveBaseline() {
  prefs.putFloat("bx", baselineX);
  prefs.putFloat("by", baselineY);
  prefs.putFloat("bz", baselineZ);
  prefs.putBool("set", true);
}

String readLine() {
  // Wait (briefly) for a full line: at 115200 baud the characters of a
  // command like "t 0.35" trickle in with gaps, so draining only what is
  // already buffered would truncate multi-character commands.
  String s;
  uint32_t start = millis();
  while (millis() - start < 100) {
    if (!Serial.available()) { delay(1); continue; }
    char c = Serial.read();
    if (c == '\n' || c == '\r') break;
    s += c;
  }
  return s;
}

void handleBaseline() {
  Serial.println("# capturing baseline, hold still...");
  float mx, my, mz;
  float mag = captureWindow(mx, my, mz);
  baselineX = mx; baselineY = my; baselineZ = mz;
  baselineSet = true;
  saveBaseline();
  Serial.printf("# baseline: (%.3f, %.3f, %.3f)  |a|=%.3f m/s^2\n",
                mx, my, mz, mag);
}

void handleCheck() {
  if (!baselineSet) { Serial.println("# no baseline (send 'b' first)"); return; }
  Serial.println("# capturing current, hold still...");
  float mx, my, mz;
  float mag = captureWindow(mx, my, mz);
  float dx = mx - baselineX, dy = my - baselineY, dz = mz - baselineZ;
  float delta = sqrtf(dx*dx + dy*dy + dz*dz);
  Serial.printf("# current:  (%.3f, %.3f, %.3f)  |a|=%.3f\n", mx, my, mz, mag);
  Serial.printf("# delta=(%.3f, %.3f, %.3f)  |delta|=%.3f m/s^2\n",
                dx, dy, dz, delta);
  Serial.printf("# payload %s (threshold=%.2f)\n",
                delta > threshold ? "DETECTED" : "not detected", threshold);
}

void handleThreshold(const String &line) {
  float v = line.substring(1).toFloat();
  if (v <= 0) { Serial.println("# bad threshold"); return; }
  threshold = v;
  prefs.putFloat("thr", threshold);
  Serial.printf("# threshold = %.3f\n", threshold);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  if (!mpu.begin()) { Serial.println("MPU6050 not found"); while (1) delay(10); }
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  prefs.begin("payload", false);
  baselineX   = prefs.getFloat("bx", 0);
  baselineY   = prefs.getFloat("by", 0);
  baselineZ   = prefs.getFloat("bz", 0);
  baselineSet = prefs.getBool("set", false);
  threshold   = prefs.getFloat("thr", DEFAULT_THRESHOLD);

  Serial.println("# commands: 'b' baseline | 'c' check | 't <val>' threshold");
  if (baselineSet) {
    Serial.printf("# loaded baseline: (%.3f, %.3f, %.3f)\n",
                  baselineX, baselineY, baselineZ);
  }
  Serial.printf("# threshold = %.3f m/s^2\n", threshold);
}

void loop() {
  if (!Serial.available()) return;
  String line = readLine();
  if (line.length() == 0) return;
  char cmd = line.charAt(0);
  if      (cmd == 'b') handleBaseline();
  else if (cmd == 'c') handleCheck();
  else if (cmd == 't') handleThreshold(line);
  else Serial.println("# unknown command");
}
