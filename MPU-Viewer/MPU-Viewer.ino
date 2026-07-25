// MPU-Viewer
// MPU6050 viewer with EEPROM-persisted calibration, moving-average filter,
// and complementary-filter roll/pitch estimation.
// NOTE: calibration assumes the sensor is mounted Z-axis up and held still during setup.
// Re-mounting in a different orientation requires clearing EEPROM (see EEPROM_CALIB_FLAG).
//
// Board:     AVR boards with built-in EEPROM (Uno/Nano). The raw EEPROM API is
//            used without EEPROM.begin(), so ESP32/ESP8266 need porting first.
// Wiring:    MPU6050 VCC->3.3V, GND->GND, SDA->A4, SCL->A5, AD0->GND (addr 0x68)
// Libraries: Adafruit MPU6050, Adafruit Unified Sensor (Library Manager);
//            Wire and EEPROM ship with the core.
// Serial:    115200 baud

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <EEPROM.h>

Adafruit_MPU6050 mpu;

// Calibration offsets
float accelOffsetX = 0, accelOffsetY = 0, accelOffsetZ = 0;
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
bool isCalibrated = false;

// Complementary filter
float roll = 0, pitch = 0;
const float alpha = 0.98;

// Moving average filter
const int WINDOW_SIZE = 5;
float accelXBuffer[WINDOW_SIZE], accelYBuffer[WINDOW_SIZE], accelZBuffer[WINDOW_SIZE];
float gyroXBuffer[WINDOW_SIZE],  gyroYBuffer[WINDOW_SIZE],  gyroZBuffer[WINDOW_SIZE];
unsigned int bufferIndex = 0;

// EEPROM layout
#define EEPROM_CALIB_FLAG 0
#define EEPROM_ACCEL_X 4
#define EEPROM_ACCEL_Y 8
#define EEPROM_ACCEL_Z 12
#define EEPROM_GYRO_X 16
#define EEPROM_GYRO_Y 20
#define EEPROM_GYRO_Z 24

void loadCalibration() {
  if (EEPROM.read(EEPROM_CALIB_FLAG) == 1) {
    EEPROM.get(EEPROM_ACCEL_X, accelOffsetX);
    EEPROM.get(EEPROM_ACCEL_Y, accelOffsetY);
    EEPROM.get(EEPROM_ACCEL_Z, accelOffsetZ);
    EEPROM.get(EEPROM_GYRO_X,  gyroOffsetX);
    EEPROM.get(EEPROM_GYRO_Y,  gyroOffsetY);
    EEPROM.get(EEPROM_GYRO_Z,  gyroOffsetZ);
    isCalibrated = true;
    Serial.println("Loaded calibration from EEPROM");
  }
}

void saveCalibration() {
  EEPROM.write(EEPROM_CALIB_FLAG, 1);
  EEPROM.put(EEPROM_ACCEL_X, accelOffsetX);
  EEPROM.put(EEPROM_ACCEL_Y, accelOffsetY);
  EEPROM.put(EEPROM_ACCEL_Z, accelOffsetZ);
  EEPROM.put(EEPROM_GYRO_X,  gyroOffsetX);
  EEPROM.put(EEPROM_GYRO_Y,  gyroOffsetY);
  EEPROM.put(EEPROM_GYRO_Z,  gyroOffsetZ);
  Serial.println("Saved calibration to EEPROM");
}

void calibrateIMU() {
  const int numSamples = 1000;
  float accelXSum = 0, accelYSum = 0, accelZSum = 0;
  float gyroXSum = 0,  gyroYSum = 0,  gyroZSum = 0;

  Serial.println("Calibrating IMU... Keep sensor stationary, Z-axis up.");
  for (int i = 0; i < numSamples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    accelXSum += a.acceleration.x;
    accelYSum += a.acceleration.y;
    accelZSum += a.acceleration.z - 9.8;  // assumes Z-up mounting
    gyroXSum  += g.gyro.x;
    gyroYSum  += g.gyro.y;
    gyroZSum  += g.gyro.z;
    delay(2);
  }

  accelOffsetX = accelXSum / numSamples;
  accelOffsetY = accelYSum / numSamples;
  accelOffsetZ = accelZSum / numSamples;
  gyroOffsetX  = gyroXSum  / numSamples;
  gyroOffsetY  = gyroYSum  / numSamples;
  gyroOffsetZ  = gyroZSum  / numSamples;

  saveCalibration();
  isCalibrated = true;

  Serial.println("Calibration complete!");
  Serial.print("Accel Offsets (X, Y, Z): ");
  Serial.print(accelOffsetX, 2); Serial.print(", ");
  Serial.print(accelOffsetY, 2); Serial.print(", ");
  Serial.print(accelOffsetZ, 2); Serial.println(" m/s^2");
  Serial.print("Gyro Offsets (X, Y, Z): ");
  Serial.print(gyroOffsetX, 2); Serial.print(", ");
  Serial.print(gyroOffsetY, 2); Serial.print(", ");
  Serial.print(gyroOffsetZ, 2); Serial.println(" rad/s");
}

void recalibrateGyroBias() {
  // Gyro bias is orientation-independent, so it is safe to recompute from a
  // stillness test regardless of how the sensor is mounted. Accel offsets are
  // deliberately left untouched here: they encode the Z-up assumption from
  // calibrateIMU() and must not be re-derived from stillness alone (a device
  // sitting still in a non-Z-up pose would otherwise be forced toward az=9.8,
  // corrupting roll/pitch). Full accel recalibration stays an explicit,
  // Z-up setup-time action.
  const int numSamples = 1000;
  float gyroXSum = 0, gyroYSum = 0, gyroZSum = 0;

  Serial.println("Recalibrating gyro bias... Keep sensor stationary.");
  for (int i = 0; i < numSamples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    gyroXSum += g.gyro.x;
    gyroYSum += g.gyro.y;
    gyroZSum += g.gyro.z;
    delay(2);
  }

  gyroOffsetX = gyroXSum / numSamples;
  gyroOffsetY = gyroYSum / numSamples;
  gyroOffsetZ = gyroZSum / numSamples;

  saveCalibration();

  Serial.println("Gyro recalibration complete!");
  Serial.print("Gyro Offsets (X, Y, Z): ");
  Serial.print(gyroOffsetX, 2); Serial.print(", ");
  Serial.print(gyroOffsetY, 2); Serial.print(", ");
  Serial.print(gyroOffsetZ, 2); Serial.println(" rad/s");
}

float movingAverage(float* buffer, float newValue) {
  buffer[bufferIndex % WINDOW_SIZE] = newValue;
  float sum = 0;
  for (int i = 0; i < WINDOW_SIZE; i++) {
    sum += buffer[i];
  }
  return sum / WINDOW_SIZE;
}

bool checkCalibrationNeeded() {
  const int checkSamples = 50;
  float accelXSum = 0, accelYSum = 0, accelZSum = 0;
  float accelXSumSq = 0, accelYSumSq = 0, accelZSumSq = 0;

  for (int i = 0; i < checkSamples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    accelXSum += a.acceleration.x;
    accelYSum += a.acceleration.y;
    accelZSum += a.acceleration.z;
    accelXSumSq += a.acceleration.x * a.acceleration.x;
    accelYSumSq += a.acceleration.y * a.acceleration.y;
    accelZSumSq += a.acceleration.z * a.acceleration.z;
    delay(2);
  }

  float varianceX = (accelXSumSq / checkSamples) - pow(accelXSum / checkSamples, 2);
  float varianceY = (accelYSumSq / checkSamples) - pow(accelYSum / checkSamples, 2);
  float varianceZ = (accelZSumSq / checkSamples) - pow(accelZSum / checkSamples, 2);

  const float varianceThreshold = 0.01;
  return (varianceX < varianceThreshold && varianceY < varianceThreshold && varianceZ < varianceThreshold);
}

void primeBuffers() {
  // Fill moving-average buffers with first real calibrated reading so the
  // first WINDOW_SIZE loop iterations aren't biased toward zero.
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float ax = a.acceleration.x - accelOffsetX;
  float ay = a.acceleration.y - accelOffsetY;
  float az = a.acceleration.z - accelOffsetZ;
  float gx = g.gyro.x - gyroOffsetX;
  float gy = g.gyro.y - gyroOffsetY;
  float gz = g.gyro.z - gyroOffsetZ;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    accelXBuffer[i] = ax;
    accelYBuffer[i] = ay;
    accelZBuffer[i] = az;
    gyroXBuffer[i]  = gx;
    gyroYBuffer[i]  = gy;
    gyroZBuffer[i]  = gz;
  }
}

void setup(void) {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("Adafruit MPU6050 Advanced Demo!");

  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) delay(10);
  }
  Serial.println("MPU6050 Found!");

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  loadCalibration();
  if (!isCalibrated) {
    calibrateIMU();
  }

  primeBuffers();

  Serial.println("Setup complete!");
}

void loop() {
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();
  float dt = (lastUpdate > 0) ? (now - lastUpdate) / 1000.0 : 0;
  lastUpdate = now;

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  if (isnan(a.acceleration.x) || isnan(a.acceleration.y) || isnan(a.acceleration.z) ||
      isnan(g.gyro.x) || isnan(g.gyro.y) || isnan(g.gyro.z) ||
      isnan(temp.temperature)) {
    Serial.println("Error: Invalid sensor data");
    delay(100);
    return;
  }

  float accelX = a.acceleration.x - accelOffsetX;
  float accelY = a.acceleration.y - accelOffsetY;
  float accelZ = a.acceleration.z - accelOffsetZ;
  float gyroX  = g.gyro.x - gyroOffsetX;
  float gyroY  = g.gyro.y - gyroOffsetY;
  float gyroZ  = g.gyro.z - gyroOffsetZ;

  accelX = movingAverage(accelXBuffer, accelX);
  accelY = movingAverage(accelYBuffer, accelY);
  accelZ = movingAverage(accelZBuffer, accelZ);
  gyroX  = movingAverage(gyroXBuffer, gyroX);
  gyroY  = movingAverage(gyroYBuffer, gyroY);
  gyroZ  = movingAverage(gyroZBuffer, gyroZ);
  bufferIndex = (bufferIndex + 1) % WINDOW_SIZE;

  // Complementary filter for orientation
  float accelRoll  = atan2(accelY, accelZ) * RAD_TO_DEG;
  float accelPitch = atan2(-accelX, sqrt(accelY * accelY + accelZ * accelZ)) * RAD_TO_DEG;
  roll  = alpha * (roll  + gyroX * dt * RAD_TO_DEG) + (1 - alpha) * accelRoll;
  pitch = alpha * (pitch + gyroY * dt * RAD_TO_DEG) + (1 - alpha) * accelPitch;

  // Periodic gyro-bias recalibration while stationary (every 5 minutes).
  // Only gyro bias is refreshed here; accel offsets are orientation-dependent
  // (Z-up) and are never recomputed from a stillness test, since "stationary"
  // does not imply "Z-up". Re-deriving accel offsets here would corrupt
  // roll/pitch whenever the device rests in any non-Z-up orientation.
  static unsigned long lastCalibrationCheck = 0;
  if (now - lastCalibrationCheck > 300000) {
    if (checkCalibrationNeeded()) {
      Serial.println("Sensor appears stationary. Recalibrating gyro bias...");
      recalibrateGyroBias();
      primeBuffers();
    }
    // The check/recalibration above blocks for a while; reset the filter
    // clock so the next dt doesn't include that gap (no gyro data was
    // sampled during it, so integrating over it would corrupt roll/pitch).
    lastUpdate = millis();
    lastCalibrationCheck = now;
  }

  Serial.print("Acceleration X: ");
  Serial.print(accelX, 2);
  Serial.print(", Y: ");
  Serial.print(accelY, 2);
  Serial.print(", Z: ");
  Serial.print(accelZ, 2);
  Serial.println();

  Serial.print("Rotation X: ");
  Serial.print(gyroX, 2);
  Serial.print(", Y: ");
  Serial.print(gyroY, 2);
  Serial.print(", Z: ");
  Serial.print(gyroZ, 2);
  Serial.println(" rad/s");

  Serial.print("Rotation X: ");
  Serial.print(gyroX * RAD_TO_DEG, 2);
  Serial.print(", Y: ");
  Serial.print(gyroY * RAD_TO_DEG, 2);
  Serial.print(", Z: ");
  Serial.print(gyroZ * RAD_TO_DEG, 2);
  Serial.println(" deg/s");

  Serial.print("Estimated Roll: ");
  Serial.print(roll, 2);
  Serial.println(" deg");

  Serial.print("Estimated Pitch: ");
  Serial.print(pitch, 2);
  Serial.println(" deg");

  Serial.print("Temperature: ");
  Serial.print(temp.temperature, 2);
  Serial.println(" C");

  Serial.println("---");
  delay(200);
}
