// Minimal driver for the XIAO nRF52840 Sense on-board LSM6DS3TR-C.
// The IMU is on the board's second I2C bus (Wire1) and is powered from a GPIO.
// (The Seeed LSM6DS3 library only selects Wire1 on the mbed core, so we talk
// to the chip directly; it's only a handful of registers.)
#include <Arduino.h>
#include <Wire.h>
#include "imu.h"

namespace {
constexpr uint8_t ADDR      = 0x6A;
constexpr uint8_t WHO_AM_I  = 0x0F;   // reads 0x6A
constexpr uint8_t CTRL1_XL  = 0x10;
constexpr uint8_t CTRL2_G   = 0x11;
constexpr uint8_t CTRL3_C   = 0x12;
constexpr uint8_t OUTX_L_G  = 0x20 + 2; // 0x22: gyro X..Z then accel X..Z

bool writeReg(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(ADDR);
  Wire1.write(reg);
  Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire1.beginTransmission(ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom(ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire1.read();
  return true;
}
}  // namespace

bool imuBegin() {
  // IMU supply pin; use high-drive so it can source the IMU's current.
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  NRF_P1->PIN_CNF[8] = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
                       (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos) |
                       (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos) |
                       (GPIO_PIN_CNF_DRIVE_H0H1 << GPIO_PIN_CNF_DRIVE_Pos);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  delay(20);                                   // IMU boot time

  Wire1.begin();
  Wire1.setClock(400000);

  uint8_t id = 0;
  if (!readRegs(WHO_AM_I, &id, 1) || id != 0x6A) return false;

  return writeReg(CTRL3_C, 0x44) &&   // BDU=1 (no torn reads), IF_INC=1 (burst)
         writeReg(CTRL1_XL, 0x4C) &&  // accel 104 Hz ODR, +/-8 g
         writeReg(CTRL2_G,  0x4C);    // gyro  104 Hz ODR, +/-2000 dps
}

bool imuRead(ImuSample &s) {
  uint8_t b[12];
  if (!readRegs(OUTX_L_G, b, sizeof b)) return false;
  s.gx = (int16_t)(b[1]  << 8 | b[0]);
  s.gy = (int16_t)(b[3]  << 8 | b[2]);
  s.gz = (int16_t)(b[5]  << 8 | b[4]);
  s.ax = (int16_t)(b[7]  << 8 | b[6]);
  s.ay = (int16_t)(b[9]  << 8 | b[8]);
  s.az = (int16_t)(b[11] << 8 | b[10]);
  return true;
}
