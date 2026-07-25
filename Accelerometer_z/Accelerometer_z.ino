// Accelerometer_z
// Streams the MPU6050 Z-axis acceleration (m/s^2) to the serial monitor.
// With the sensor flat and still, expect roughly +9.8 m/s^2 (gravity).
//
// Board:     Any Arduino-compatible board with I2C
//            (Uno/Nano: SDA=A4 SCL=A5; ESP32: SDA=21 SCL=22 by default)
// Wiring:    MPU6050 VCC->3.3V, GND->GND, SDA->SDA, SCL->SCL, AD0->GND (addr 0x68)
// Libraries: Adafruit MPU6050, Adafruit Unified Sensor (Library Manager)
// Serial:    115200 baud

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

const unsigned long SAMPLE_DELAY_MS = 700;  // ms between readings

Adafruit_MPU6050 mpu;

void setup(void) {
  Serial.begin(115200);
  while (!Serial)
    delay(10);

  Serial.println("Adafruit MPU6050 test!");

  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) {
      delay(10);
    }
  }
  Serial.println("MPU6050 Found!");

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  Serial.print("Accelerometer range set to: ");
  switch (mpu.getAccelerometerRange()) {
  case MPU6050_RANGE_2_G:  Serial.println("+-2G"); break;
  case MPU6050_RANGE_4_G:  Serial.println("+-4G"); break;
  case MPU6050_RANGE_8_G:  Serial.println("+-8G"); break;
  case MPU6050_RANGE_16_G: Serial.println("+-16G"); break;
  }

  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  Serial.print("Gyro range set to: ");
  switch (mpu.getGyroRange()) {
  case MPU6050_RANGE_250_DEG:  Serial.println("+- 250 deg/s"); break;
  case MPU6050_RANGE_500_DEG:  Serial.println("+- 500 deg/s"); break;
  case MPU6050_RANGE_1000_DEG: Serial.println("+- 1000 deg/s"); break;
  case MPU6050_RANGE_2000_DEG: Serial.println("+- 2000 deg/s"); break;
  }

  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.print("Filter bandwidth set to: ");
  switch (mpu.getFilterBandwidth()) {
  case MPU6050_BAND_260_HZ: Serial.println("260 Hz"); break;
  case MPU6050_BAND_184_HZ: Serial.println("184 Hz"); break;
  case MPU6050_BAND_94_HZ:  Serial.println("94 Hz"); break;
  case MPU6050_BAND_44_HZ:  Serial.println("44 Hz"); break;
  case MPU6050_BAND_21_HZ:  Serial.println("21 Hz"); break;
  case MPU6050_BAND_10_HZ:  Serial.println("10 Hz"); break;
  case MPU6050_BAND_5_HZ:   Serial.println("5 Hz"); break;
  }

  Serial.println("");
  delay(100);
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  if (isnan(a.acceleration.z)) {
    Serial.println("Error: Invalid sensor data");
    delay(SAMPLE_DELAY_MS);
    return;
  }

  Serial.print("Accel Z: ");
  Serial.print(a.acceleration.z, 2);
  Serial.println(" m/s^2");

  Serial.println("---");
  delay(SAMPLE_DELAY_MS);
}
