// RotationSense
// Streams all three MPU6050 gyroscope axes (rad/s and deg/s) at ~10 Hz.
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
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  Serial.println("");
  delay(100);
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  Serial.print("Rotation X: ");
  Serial.print(g.gyro.x);
  Serial.print(", Y: ");
  Serial.print(g.gyro.y);
  Serial.print(", Z: ");
  Serial.print(g.gyro.z);
  Serial.println(" rad/s");

  Serial.print("Rotation X: ");
  Serial.print(g.gyro.x * RAD_TO_DEG);
  Serial.print(" deg/s, Y: ");
  Serial.print(g.gyro.y * RAD_TO_DEG);
  Serial.print(" deg/s, Z: ");
  Serial.print(g.gyro.z * RAD_TO_DEG);
  Serial.println(" deg/s");

  Serial.println("");
  delay(100);
}
