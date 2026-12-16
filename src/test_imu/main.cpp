#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_PCF8574.h>
#include "../common/pins.h"

#define LCD_PERIOD_MS 150UL
#define SERIAL_PERIOD_MS 250UL
#define RATE_PERIOD_MS 100UL
#define RATE_THRESH 5.0f

LiquidCrystal_PCF8574 lcd(LCD_ADDR);

static uint8_t imuRxBuf[4096];

float gz = 0.0f;
float rollD = 0.0f, pitchD = 0.0f, yawD = 0.0f;
bool yawValid = false;
uint32_t totalPkts = 0;

float yawRate = 0.0f;
float lastYaw = 0.0f;
uint32_t lastRateMs = 0;

static inline int16_t cb(uint8_t lo, uint8_t hi) {
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

float wrap360(float a) {
  while (a < 0.0f) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

const char *compassName(float h) {
  static const char *names[] = {"U", "TL", "T", "TG", "S", "BD", "B", "BL"};
  int i = (int)((h + 22.5f) / 45.0f) % 8;
  return names[i];
}

void handlePacket(const uint8_t *p) {
  if (p[1] == 0x61) {
    gz = cb(p[12], p[13]) / 32768.0f * 2000.0f;
    rollD = cb(p[14], p[15]) / 32768.0f * 180.0f;
    pitchD = cb(p[16], p[17]) / 32768.0f * 180.0f;
    yawD = cb(p[18], p[19]) / 32768.0f * 180.0f;
    yawValid = true;
    totalPkts++;
    return;
  }

  uint8_t s = 0;
  for (uint8_t i = 0; i < 10; i++) s += p[i];
  if (s != p[10]) return;

  int16_t r0 = cb(p[2], p[3]);
  int16_t r1 = cb(p[4], p[5]);
  int16_t r2 = cb(p[6], p[7]);
  switch (p[1]) {
    case 0x52:
      gz = r2 / 32768.0f * 2000.0f;
      break;
    case 0x53:
      rollD = r0 / 32768.0f * 180.0f;
      pitchD = r1 / 32768.0f * 180.0f;
      yawD = r2 / 32768.0f * 180.0f;
      yawValid = true;
      totalPkts++;
      break;
    default:
      break;
  }
}

void readIMU() {
  static uint8_t pk[20];
  static uint8_t idx = 0, len = 0;
  while (IMU_SERIAL.available() > 0) {
    uint8_t b = (uint8_t)IMU_SERIAL.read();
    if (idx == 0) {
      if (b == 0x55) pk[idx++] = b;
      continue;
    }
    if (idx == 1) {
      if (b == 0x61) len = 20;
      else if (b >= 0x50 && b <= 0x5A) len = 11;
      else {
        idx = (b == 0x55) ? 1 : 0;
        continue;
      }
    }
    pk[idx++] = b;
    if (idx == len) {
      idx = 0;
      handlePacket(pk);
    }
  }
}

void printLine(uint8_t row, const char *text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void updateRate() {
  uint32_t now = millis();
  if (now - lastRateMs < RATE_PERIOD_MS) return;
  float dt = (now - lastRateMs) * 1e-3f;
  lastRateMs = now;
  float d = wrap180(yawD - lastYaw);
  lastYaw = yawD;
  yawRate += 0.3f * ((d / dt) - yawRate);
}

void updateLCD() {
  char l[32];

  if (!yawValid) {
    printLine(0, "IMU belum ada");
    snprintf(l, sizeof(l), "Paket: %lu", (unsigned long)totalPkts);
    printLine(1, l);
    printLine(2, "Cek daya & baud");
    snprintf(l, sizeof(l), "Baud: %lu", (unsigned long)IMU_BAUD);
    printLine(3, l);
    return;
  }

  float hPlus = wrap360(yawD);
  float hMinus = wrap360(-yawD);

  snprintf(l, sizeof(l), "Yaw %+8.2f", yawD);
  printLine(0, l);

  snprintf(l, sizeof(l), "H+ %5.1f H- %5.1f", hPlus, hMinus);
  printLine(1, l);

  snprintf(l, sizeof(l), "%-2s Rt%+4.0f Gz%+4.0f", compassName(hPlus), yawRate, gz);
  printLine(2, l);

  if (fabsf(yawRate) < RATE_THRESH) printLine(3, "Putar searah jarum");
  else if (yawRate * gz > 0.0f) printLine(3, "GZ OK searah yaw");
  else printLine(3, "GZ BALIK -> GYRO -1");
}

void printSerial() {
  Serial.print("yaw=");
  Serial.print(yawD, 2);
  Serial.print(" H+=");
  Serial.print(wrap360(yawD), 1);
  Serial.print(" H-=");
  Serial.print(wrap360(-yawD), 1);
  Serial.print(" rate=");
  Serial.print(yawRate, 1);
  Serial.print(" gz=");
  Serial.print(gz, 1);
  Serial.print(" roll=");
  Serial.print(rollD, 1);
  Serial.print(" pitch=");
  Serial.print(pitchD, 1);
  Serial.print(" pkts=");
  Serial.println(totalPkts);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  Wire2.setSDA(LCD_SDA);
  Wire2.setSCL(LCD_SCL);
  Wire2.begin();
  Wire2.setClock(400000);
  lcd.begin(20, 4, Wire2);
  lcd.setBacklight(255);
  lcd.clear();
  printLine(0, "Tes heading HWT906");
  printLine(1, "Menunggu data...");

  pinMode(HWT_EN_PIN, OUTPUT);
  digitalWrite(HWT_EN_PIN, HIGH);
  delay(200);

  IMU_SERIAL.addMemoryForRead(imuRxBuf, sizeof(imuRxBuf));
  IMU_SERIAL.begin(IMU_BAUD);
  lastRateMs = millis();
}

void loop() {
  static uint32_t lastLcdMs = 0;
  static uint32_t lastSerMs = 0;

  readIMU();
  updateRate();

  if (millis() - lastLcdMs >= LCD_PERIOD_MS) {
    lastLcdMs = millis();
    updateLCD();
  }

  if (millis() - lastSerMs >= SERIAL_PERIOD_MS) {
    lastSerMs = millis();
    printSerial();
  }
}