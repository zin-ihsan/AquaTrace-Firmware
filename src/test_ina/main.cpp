#include <Wire.h>
#include <LiquidCrystal_PCF8574.h>
#include "common/pins.h"

const float SHUNT_OHM = 0.1;

#define REG_CONFIG   0x00
#define REG_SHUNT    0x01
#define REG_BUS      0x02
#define REG_MANUF    0xFE
#define REG_DIE      0xFF

LiquidCrystal_PCF8574 lcd(LCD_ADDR);
uint8_t inaAddr = INA226_ADDR;

void printLine(uint8_t row, const char *text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

bool bacaReg(uint8_t reg, uint16_t &val) {
  Wire1.beginTransmission(inaAddr);
  Wire1.write(reg);
  if (Wire1.endTransmission() != 0) return false;
  if (Wire1.requestFrom((uint8_t)inaAddr, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire1.read();
  uint8_t lo = Wire1.read();
  val = ((uint16_t)hi << 8) | lo;
  return true;
}

uint8_t scanI2C() {
  uint8_t first = 0;
  uint8_t count = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire1.beginTransmission(a);
    if (Wire1.endTransmission() == 0) {
      Serial.printf("Ketemu: 0x%02X\n", a);
      count++;
      if (first == 0 && a >= 0x40 && a <= 0x4F) first = a;
    }
  }
  if (count == 0) Serial.println("Scan: tidak ada device di Wire1");
  return first;
}

void setup() {
  Serial.begin(115200);

  Wire2.setSDA(LCD_SDA);
  Wire2.setSCL(LCD_SCL);
  Wire2.begin();
  lcd.begin(20, 4, Wire2);
  lcd.setBacklight(255);
  lcd.clear();
  printLine(0, "== CEK INA226 ==");
  printLine(1, "Scan I2C Wire1...");

  Wire1.setSDA(INA_SDA);
  Wire1.setSCL(INA_SCL);
  Wire1.begin();
  delay(500);

  uint8_t found = scanI2C();
  char line[21];
  if (found) {
    inaAddr = found;
    snprintf(line, sizeof(line), "Scan: ketemu 0x%02X", found);
  } else {
    snprintf(line, sizeof(line), "Scan: kosong");
  }
  printLine(1, line);
  delay(1000);

  uint16_t manuf = 0, die = 0;
  bool ok1 = bacaReg(REG_MANUF, manuf);
  bool ok2 = bacaReg(REG_DIE, die);
  (void)ok2;

  lcd.clear();
  printLine(0, "== CEK INA226 ==");

  if (ok1 && manuf == 0x5449) {
    printLine(1, "INA226: ID OK");
    snprintf(line, sizeof(line), "Manuf:%04X Die:%04X", manuf, die);
    printLine(2, line);
    snprintf(line, sizeof(line), "Alamat: 0x%02X", inaAddr);
    printLine(3, line);
    Serial.printf("INA226 OK | Addr: 0x%02X | Manuf: 0x%04X | Die: 0x%04X\n", inaAddr, manuf, die);
  } else if (ok1) {
    printLine(1, "ID TIDAK COCOK");
    snprintf(line, sizeof(line), "Manuf: 0x%04X", manuf);
    printLine(2, line);
    printLine(3, "Bukan INA226?");
    Serial.printf("ID tidak cocok: 0x%04X\n", manuf);
  } else {
    printLine(1, "INA TIDAK ADA");
    printLine(2, "Cek SDA/SCL/daya");
    snprintf(line, sizeof(line), "Alamat: 0x%02X", inaAddr);
    printLine(3, line);
    Serial.println("INA226 tidak terdeteksi di Wire1");
  }
  delay(3000);
  lcd.clear();
}

void loop() {
  uint16_t rawBus = 0, rawShunt = 0;
  bool okBus   = bacaReg(REG_BUS, rawBus);
  bool okShunt = bacaReg(REG_SHUNT, rawShunt);

  printLine(0, "== CEK INA226 ==");

  if (!okBus || !okShunt) {
    printLine(1, "BACA GAGAL");
    printLine(2, "Cek wiring I2C");
    printLine(3, "");
    Serial.println("Baca INA226 gagal");
    delay(1000);
    return;
  }

  float busV    = rawBus * 0.00125f;
  float shuntV  = (int16_t)rawShunt * 0.0000025f;
  float arus_mA = (shuntV / SHUNT_OHM) * 1000.0f;
  float daya_W  = busV * (arus_mA / 1000.0f);

  char line[21];
  snprintf(line, sizeof(line), "Bus  : %.3f V", busV);
  printLine(1, line);
  snprintf(line, sizeof(line), "Arus : %.1f mA", arus_mA);
  printLine(2, line);
  snprintf(line, sizeof(line), "Daya : %.3f W", daya_W);
  printLine(3, line);

  Serial.printf("Bus: %.3f V | Shunt: %.3f mV | Arus: %.1f mA | Daya: %.3f W\n",
                busV, shuntV * 1000.0f, arus_mA, daya_W);

  delay(500);
}