#include <Arduino.h>
#include "LSM6DS3.h"
#include "Wire.h"

//Create a instance of class LSM6DS3
LSM6DS3 myIMU(I2C_MODE, 0x6A);    //I2C device address 0x6A

void setup() {
    Serial.begin(115200);
    delay(3000);                  //gives you time to open the Serial Monitor

    if (myIMU.begin() != 0) {
        Serial.println("Device error");
    } else {
        Serial.println("Device OK!");
    }
}

void loop() {
    //Accelerometer (g)
    Serial.print("Accel X: ");
    Serial.print(myIMU.readFloatAccelX(), 2);
    Serial.print("  Y: ");
    Serial.print(myIMU.readFloatAccelY(), 2);
    Serial.print("  Z: ");
    Serial.print(myIMU.readFloatAccelZ(), 2);

    //Gyroscope (deg/s)
    Serial.print("   Gyro X: ");
    Serial.print(myIMU.readFloatGyroX(), 1);
    Serial.print("  Y: ");
    Serial.print(myIMU.readFloatGyroY(), 1);
    Serial.print("  Z: ");
    Serial.println(myIMU.readFloatGyroZ(), 1);

    delay(200);
}