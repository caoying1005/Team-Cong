#include "hardware.h"
#include "config.h"
#include <Arduino.h>
#include <Wire.h>

namespace {
volatile int32_t encL = 0, encR = 0;
uint32_t t_sample = 0, t_beep = 0;
const uint8_t grayPins[GRAY_COUNT] = {
  PIN_GRAY_1, PIN_GRAY_2, PIN_GRAY_3, PIN_GRAY_4, PIN_GRAY_5
};

#if HARDWARE_ENABLED
void IRAM_ATTR isrL() {
  bool a = digitalRead(PIN_ENC_L_A);
  bool b = digitalRead(PIN_ENC_L_B);
  encL += (a == b) ? 1 : -1;
}
void IRAM_ATTR isrR() {
  bool a = digitalRead(PIN_ENC_R_A);
  bool b = digitalRead(PIN_ENC_R_B);
  encR += (a == b) ? 1 : -1;
}
#endif
}

#if HARDWARE_ENABLED
void hardwareInit() {
  pinMode(PIN_MOTOR_STBY, OUTPUT);
  digitalWrite(PIN_MOTOR_STBY, LOW);      // 上电默认刹车/待机
  for (uint8_t p : {PIN_MOTOR_L_PWM, PIN_MOTOR_R_PWM,
                    PIN_MOTOR_L_DIR, PIN_MOTOR_R_DIR}) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  ledcAttach(PIN_MOTOR_L_PWM, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcAttach(PIN_MOTOR_R_PWM, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcWrite(PIN_MOTOR_L_PWM, 0);
  ledcWrite(PIN_MOTOR_R_PWM, 0);

  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrR, CHANGE);

  analogReadResolution(12);
  for (uint8_t p : grayPins) pinMode(p, INPUT);
  pinMode(PIN_BATTERY_ADC, INPUT);
  pinMode(PIN_LED_EXT, OUTPUT);
  digitalWrite(PIN_LED_EXT, LOW);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_BUTTON_CAL, INPUT_PULLUP);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(0x6B);                       // PWR_MGMT_1
  Wire.write(0x00);                       // 唤醒
  Wire.endTransmission();
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(0x1C);                       // ACCEL_CONFIG
  Wire.write(0x00);                       // ±2g
  Wire.endTransmission();
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(0x1B);                       // GYRO_CONFIG
  Wire.write(0x08);                       // ±500 dps
  Wire.endTransmission();
  Serial.println("[HW] drivers initialized; motor STBY=LOW");
}

void motorSet(int left, int right) {
  left = constrain(left, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);
  right = constrain(right, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);
  if (left == 0 && right == 0) {
    motorStop();
    return;
  }
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  digitalWrite(PIN_MOTOR_L_DIR, left >= 0);
  digitalWrite(PIN_MOTOR_R_DIR, right >= 0);
  ledcWrite(PIN_MOTOR_L_PWM, abs(left));
  ledcWrite(PIN_MOTOR_R_PWM, abs(right));
}

void motorStop() {
  digitalWrite(PIN_MOTOR_STBY, LOW);
  ledcWrite(PIN_MOTOR_L_PWM, 0);
  ledcWrite(PIN_MOTOR_R_PWM, 0);
  digitalWrite(PIN_MOTOR_L_DIR, LOW);
  digitalWrite(PIN_MOTOR_R_DIR, LOW);
}

int32_t encoderLeft() { return encL; }
int32_t encoderRight() { return encR; }

bool readGray(GrayReading &out) {
  uint32_t sum = 0;
  int32_t weighted = 0;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) {
    out.raw[i] = analogRead(grayPins[i]);
    sum += out.raw[i];
    weighted += (int32_t)out.raw[i] * (2 * (int)i - (GRAY_COUNT - 1));
  }
  out.error = sum > 0 ? (int16_t)((int64_t)weighted * 1000 / (sum * (GRAY_COUNT - 1))) : 0;
  // 临时阈值仅用于观察，W2 三色标定后替换，不能作为最终压线判据。
  out.blackDetected = false;
  for (uint8_t i = 0; i < GRAY_COUNT; ++i)
    if (out.raw[i] < 700) out.blackDetected = true;
  return true;
}

uint16_t readBatteryMv() {
  return (uint16_t)((uint32_t)analogRead(PIN_BATTERY_ADC) * 3300 / 4095);
}

bool readImu(ImuReading &out) {
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) { out.ok = false; return false; }
  if (Wire.requestFrom((uint8_t)IMU_I2C_ADDR, (uint8_t)14) != 14) {
    out.ok = false; return false;
  }
  auto s16 = []() { return (int16_t)((uint16_t)Wire.read() << 8 | Wire.read()); };
  out.accelX = s16(); out.accelY = s16(); out.accelZ = s16();
  out.temperature = s16();
  out.gyroX = s16(); out.gyroY = s16(); out.gyroZ = s16();
  out.ok = true;
  return true;
}
#else
void hardwareInit() { Serial.println("[HW] disabled (HARDWARE_ENABLED=0)"); }
void motorSet(int, int) {}
void motorStop() {}
int32_t encoderLeft() { return 0; }
int32_t encoderRight() { return 0; }
bool readGray(GrayReading &) { return false; }
bool readImu(ImuReading &) { return false; }
uint16_t readBatteryMv() { return 0; }
#endif

void hardwareBeep(uint16_t ms) {
#if HARDWARE_ENABLED
  digitalWrite(PIN_BUZZER, HIGH);
  t_beep = millis() + ms;
#else
  (void)ms;
#endif
}

void hardwareUpdate() {
#if HARDWARE_ENABLED
  if (t_beep && (int32_t)(millis() - t_beep) >= 0) {
    digitalWrite(PIN_BUZZER, LOW);
    t_beep = 0;
  }
#endif
  if (millis() - t_sample < 100) return;
  t_sample = millis();
  printHardwareSnapshot();
}

void printHardwareSnapshot() {
#if HARDWARE_ENABLED
  GrayReading gray;
  ImuReading imu;
  readGray(gray);
  readImu(imu);
  Serial.print("[GRAY]");
  for (uint8_t i = 0; i < GRAY_COUNT; ++i) {
    Serial.print(' '); Serial.print(gray.raw[i]);
  }
  Serial.print(" | err="); Serial.print(gray.error);
  Serial.print(" | encL="); Serial.print(encoderLeft());
  Serial.print(" encR="); Serial.print(encoderRight());
  Serial.print(" | bat="); Serial.print(readBatteryMv()); Serial.print("mV");
  Serial.print(" | imu="); Serial.print(imu.ok ? "OK" : "FAIL");
  if (imu.ok) {
    Serial.print(" gyroZ="); Serial.print(imu.gyroZ);
    Serial.print(" temp="); Serial.print(imu.temperature / 340.0f + 36.53f, 1);
  }
  Serial.println();
#endif
}
