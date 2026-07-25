// DistanceSense
// Experimental dead-reckoning demo: integrates X-axis acceleration into
// velocity and travelled distance (cm), using startup bias calibration, a
// dead zone, velocity decay and stillness detection to fight drift.
// Double-integrating a consumer IMU drifts quickly -- treat this as a
// teaching demo, not odometry. Keep the sensor completely still during the
// startup calibration.
//
// Board:     Any Arduino-compatible board with I2C
//            (Uno/Nano: SDA=A4 SCL=A5; ESP32: SDA=21 SCL=22 by default)
// Wiring:    MPU6050 VCC->3.3V, GND->GND, SDA->SDA, SCL->SCL, AD0->GND (addr 0x68)
// Libraries: Adafruit MPU6050, Adafruit Unified Sensor (Library Manager)
// Serial:    115200 baud

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

Adafruit_MPU6050 mpu;

// Motion tracking state
float velocity = 0.0;
float sessionDistance = 0.0;
float totalDistance = 0.0;
float accelBiasX = 0.0;

unsigned long lastTime = 0;

// Tuning constants
const float ACCEL_THRESHOLD = 100.0;     // Dead zone in cm/s^2
const float MAX_ACCEL = 300.0;           // Clamp extreme values (cm/s^2)
const float STILL_THRESHOLD = 0.5;       // Variance limit for stillness at calibration
const int   CALIBRATION_SAMPLES = 100;
const float VELOCITY_DECAY = 0.98;       // Reduces slow drift
const float STOP_THRESHOLD = 0.05;       // Velocity cutoff (cm/s)
const int   STILL_COUNT_REQUIRED = 3;

int stillCounter = 0;

void calibrateSensor() {
  Serial.println("Calibrating MPU6050...");
  float sum = 0.0, sumSq = 0.0;

  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sum += a.acceleration.x;
    sumSq += a.acceleration.x * a.acceleration.x;
    delay(10);
  }

  accelBiasX = sum / CALIBRATION_SAMPLES;
  float variance = (sumSq / CALIBRATION_SAMPLES) - (accelBiasX * accelBiasX);

  Serial.print("Bias: "); Serial.println(accelBiasX, 4);
  Serial.print("Variance: "); Serial.println(variance, 4);

  if (variance > STILL_THRESHOLD) {
    Serial.println("Calibration failed. Please ensure the sensor is still.");
    while (1);
  } else {
    Serial.println("Calibration successful.");
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial);

  if (!mpu.begin()) {
    Serial.println("MPU6050 not found! Check wiring.");
    while (1);
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_5_HZ);

  delay(1000);
  calibrateSensor();

  lastTime = millis();
}

void loop() {
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  lastTime = currentTime;

  // Convert to cm/s^2 and remove bias
  float accelX = (a.acceleration.x - accelBiasX) * 100.0;

  // Clamp to physical limits, then apply dead zone
  if (accelX >  MAX_ACCEL) accelX =  MAX_ACCEL;
  if (accelX < -MAX_ACCEL) accelX = -MAX_ACCEL;
  if (abs(accelX) < ACCEL_THRESHOLD) accelX = 0.0;

  // Detect stillness over consecutive quiet samples
  if (accelX == 0.0) {
    stillCounter++;
  } else {
    stillCounter = 0;
  }

  if (stillCounter >= STILL_COUNT_REQUIRED) {
    velocity = 0.0;
  } else {
    velocity += accelX * dt;
    velocity *= VELOCITY_DECAY;
    if (abs(velocity) < STOP_THRESHOLD) {
      velocity = 0.0;
    }
  }

  if (velocity != 0.0) {
    sessionDistance += (velocity * dt);
    totalDistance += abs(velocity * dt);

    Serial.print("AccelX (cm/s^2): ");
    Serial.print(accelX, 2);
    Serial.print("\tVelocity (cm/s): ");
    Serial.print(velocity, 2);
    Serial.print("\tSessionDist (cm): ");
    Serial.print(sessionDistance, 2);
    Serial.print("\tTotalDist (cm): ");
    Serial.println(totalDistance, 2);
  }

  delay(100);  // 10 Hz sampling
}
