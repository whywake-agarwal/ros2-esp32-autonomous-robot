#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>

MPU6050 mpu(Wire);

void setup() {
  Wire.begin(21, 22);   // SDA=21, SCL=22
  Serial.begin(115200);
  delay(2000);

  byte status = mpu.begin();
  Serial.print("MPU6050 status: ");
  Serial.println(status);
  if (status != 0) {
    Serial.println("ERROR: Check wiring!");
    while (1);
  }

  Serial.println("Keep robot FLAT and STILL — calibrating...");
  delay(1000);

  mpu.calcOffsets(true, true);   // true = calibrate gyro, true = calibrate accel

  Serial.println("\n===== CALIBRATION COMPLETE =====");
  Serial.println("Copy these into your main.cpp:\n");
  Serial.print("const float ACCEL_OFFSET_X = "); Serial.print(mpu.getAccXoffset(), 4); Serial.println("f;");
  Serial.print("const float ACCEL_OFFSET_Y = "); Serial.print(mpu.getAccYoffset(), 4); Serial.println("f;");
  Serial.print("const float ACCEL_OFFSET_Z = "); Serial.print(mpu.getAccZoffset(), 4); Serial.println("f;");
  Serial.print("const float GYRO_OFFSET_X  = "); Serial.print(mpu.getGyroXoffset(), 4); Serial.println("f * DEG2RAD;");
  Serial.print("const float GYRO_OFFSET_Y  = "); Serial.print(mpu.getGyroYoffset(), 4); Serial.println("f * DEG2RAD;");
  Serial.print("const float GYRO_OFFSET_Z  = "); Serial.print(mpu.getGyroZoffset(), 4); Serial.println("f * DEG2RAD;");
}

void loop() {}