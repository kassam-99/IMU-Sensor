// Rotation_y
// Streams the MPU6050 Y-axis rotation rate (rad/s and deg/s) to the serial monitor.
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
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  Serial.println("");
  delay(100);
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  if (isnan(g.gyro.y)) {
    Serial.println("Error: Invalid sensor data");
    delay(SAMPLE_DELAY_MS);
    return;
  }

  Serial.print("Rot Y: ");
  Serial.print(g.gyro.y, 3);
  Serial.print(" rad/s (");
  Serial.print(g.gyro.y * RAD_TO_DEG, 2);
  Serial.println(" deg/s)");

  Serial.println("---");
  delay(SAMPLE_DELAY_MS);
}
