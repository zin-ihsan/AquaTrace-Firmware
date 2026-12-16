#include <Arduino.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <LiquidCrystal_PCF8574.h>
#include <math.h>
#include "common/pins.h"

#define DEG2RAD_D 0.017453292519943295
#define R_EARTH 6371000.0

#define N_SAMPLES 300
#define SAMPLE_MS 1000UL
#define LCD_PERIOD_MS 500UL
#define LCD_PAGE_MS 3000UL

TinyGPSPlus gps;
LiquidCrystal_PCF8574 lcd(LCD_ADDR);

static char gpsRx[1024];

static double sLat[N_SAMPLES];
static double sLon[N_SAMPLES];
static float sDist[N_SAMPLES];
static float sSort[N_SAMPLES];

enum State { WAIT_FIX, COLLECT, DONE };
State state = WAIT_FIX;

uint32_t bootMs = 0;
uint32_t ttffMs = 0;
bool gotFix = false;
uint32_t lastSampleMs = 0;
uint32_t lastLcdMs = 0;
uint16_t nS = 0;

double sumSat = 0, sumHdop = 0;
float minHdop = 99.0f, maxHdop = 0.0f;

double meanLat = 0, meanLon = 0;
float meanD = 0, stdD = 0, maxD = 0, cep50 = 0;
float avgSat = 0, avgHdop = 0;

double haversine(double lat1, double lon1, double lat2, double lon2) {
  double p1 = lat1 * DEG2RAD_D;
  double p2 = lat2 * DEG2RAD_D;
  double dp = p2 - p1;
  double dl = (lon2 - lon1) * DEG2RAD_D;
  double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return 2.0 * R_EARTH * asin(sqrt(a));
}

void printLine(uint8_t row, const char *text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void sortFloat(float *a, uint16_t n) {
  for (uint16_t i = 1; i < n; i++) {
    float k = a[i];
    int j = (int)i - 1;
    while (j >= 0 && a[j] > k) {
      a[j + 1] = a[j];
      j--;
    }
    a[j + 1] = k;
  }
}

void computeResult() {
  double sl = 0, so = 0;
  for (uint16_t i = 0; i < nS; i++) {
    sl += sLat[i];
    so += sLon[i];
  }
  meanLat = sl / nS;
  meanLon = so / nS;

  double sd = 0;
  maxD = 0;
  for (uint16_t i = 0; i < nS; i++) {
    sDist[i] = (float)haversine(sLat[i], sLon[i], meanLat, meanLon);
    sSort[i] = sDist[i];
    sd += sDist[i];
    if (sDist[i] > maxD) maxD = sDist[i];
  }
  meanD = (float)(sd / nS);

  double v = 0;
  for (uint16_t i = 0; i < nS; i++) {
    double d = sDist[i] - meanD;
    v += d * d;
  }
  stdD = (nS > 1) ? sqrtf((float)(v / (nS - 1))) : 0.0f;

  sortFloat(sSort, nS);
  cep50 = (nS % 2) ? sSort[nS / 2] : 0.5f * (sSort[nS / 2 - 1] + sSort[nS / 2]);

  avgSat = (float)(sumSat / nS);
  avgHdop = (float)(sumHdop / nS);
}

void printResultSerial() {
  Serial.println("no,lat,lon,dist_m");
  for (uint16_t i = 0; i < nS; i++) {
    Serial.print(i + 1);
    Serial.print(",");
    Serial.print(sLat[i], 7);
    Serial.print(",");
    Serial.print(sLon[i], 7);
    Serial.print(",");
    Serial.println(sDist[i], 3);
  }
  Serial.println("=== HASIL PRESISI STATIS ===");
  Serial.print("N          : "); Serial.println(nS);
  Serial.print("Mean lat   : "); Serial.println(meanLat, 8);
  Serial.print("Mean lon   : "); Serial.println(meanLon, 8);
  Serial.print("Mean dist  : "); Serial.print(meanD, 3); Serial.println(" m");
  Serial.print("Std dev    : "); Serial.print(stdD, 3); Serial.println(" m");
  Serial.print("Max        : "); Serial.print(maxD, 3); Serial.println(" m");
  Serial.print("CEP50      : "); Serial.print(cep50, 3); Serial.println(" m");
  Serial.print("TTFF       : "); Serial.print(ttffMs / 1000.0f, 1); Serial.println(" s");
  Serial.print("Avg sats   : "); Serial.println(avgSat, 1);
  Serial.print("Avg HDOP   : "); Serial.println(avgHdop, 2);
  Serial.print("HDOP min/max: ");
  Serial.print(minHdop, 2);
  Serial.print(" / ");
  Serial.println(maxHdop, 2);
  Serial.println(maxD <= 2.5f ? "Max <= 2.5 m : LOLOS" : "Max > 2.5 m : TIDAK LOLOS");
}

void restartTest() {
  state = WAIT_FIX;
  nS = 0;
  sumSat = 0;
  sumHdop = 0;
  minHdop = 99.0f;
  maxHdop = 0.0f;
  meanD = stdD = maxD = cep50 = 0;
  lastSampleMs = 0;
  Serial.println("Restart pengujian (TTFF tetap dari boot)");
}

void updateLCD() {
  char l[32];
  unsigned sats = gps.satellites.isValid() ? (unsigned)gps.satellites.value() : 0;
  float hd = gps.hdop.isValid() ? (float)gps.hdop.hdop() : 0.0f;

  if (state == WAIT_FIX) {
    printLine(0, "Cari fix GPS...");
    snprintf(l, sizeof(l), "Sat:%u HDOP:%.2f", sats, hd);
    printLine(1, l);
    snprintf(l, sizeof(l), "t:%lus", (unsigned long)((millis() - bootMs) / 1000UL));
    printLine(2, l);
    printLine(3, "");
    return;
  }

  if (state == COLLECT) {
    if (nS >= 2) computeResult();
    snprintf(l, sizeof(l), "N:%u/%u S%u H%.2f", nS, N_SAMPLES, sats, hd);
    printLine(0, l);
    snprintf(l, sizeof(l), "Std:%.2f Max:%.2fm", stdD, maxD);
    printLine(1, l);
    snprintf(l, sizeof(l), "CEP50:%.2f Avg:%.2f", cep50, meanD);
    printLine(2, l);
    snprintf(l, sizeof(l), "TTFF:%.1fs", ttffMs / 1000.0f);
    printLine(3, l);
    return;
  }

  if ((millis() / LCD_PAGE_MS) % 2 == 0) {
    snprintf(l, sizeof(l), "STATIS N=%u", nS);
    printLine(0, l);
    snprintf(l, sizeof(l), "Std:%.2f Max:%.2fm", stdD, maxD);
    printLine(1, l);
    snprintf(l, sizeof(l), "CEP50:%.2f Avg:%.2f", cep50, meanD);
    printLine(2, l);
    snprintf(l, sizeof(l), "Sat:%.1f HDOP:%.2f", avgSat, avgHdop);
    printLine(3, l);
  } else {
    printLine(0, "Rata-rata koordinat");
    snprintf(l, sizeof(l), "Lat %.7f", meanLat);
    printLine(1, l);
    snprintf(l, sizeof(l), "Lon %.7f", meanLon);
    printLine(2, l);
    snprintf(l, sizeof(l), "TTFF:%.1fs %s", ttffMs / 1000.0f, maxD <= 2.5f ? "OK" : "NG");
    printLine(3, l);
  }
}

void gpsTask() {
  while (GPS_SERIAL.available() > 0) gps.encode((char)GPS_SERIAL.read());

  bool valid = gps.location.isValid() && gps.location.age() < 1500;

  if (!gotFix && valid) {
    gotFix = true;
    ttffMs = millis() - bootMs;
    Serial.print("TTFF: ");
    Serial.print(ttffMs / 1000.0f, 1);
    Serial.println(" s");
  }

  if (state == WAIT_FIX && valid) {
    state = COLLECT;
    lastSampleMs = millis() - SAMPLE_MS;
    Serial.println("Mulai sampling");
  }

  if (state != COLLECT) return;

  if (millis() - lastSampleMs >= SAMPLE_MS && valid) {
    lastSampleMs = millis();
    float hd = gps.hdop.isValid() ? (float)gps.hdop.hdop() : 0.0f;
    unsigned sats = gps.satellites.isValid() ? (unsigned)gps.satellites.value() : 0;

    sLat[nS] = gps.location.lat();
    sLon[nS] = gps.location.lng();
    sumSat += sats;
    sumHdop += hd;
    if (hd < minHdop) minHdop = hd;
    if (hd > maxHdop) maxHdop = hd;
    nS++;

    Serial.print(nS);
    Serial.print("/");
    Serial.print(N_SAMPLES);
    Serial.print(" lat=");
    Serial.print(sLat[nS - 1], 7);
    Serial.print(" lon=");
    Serial.print(sLon[nS - 1], 7);
    Serial.print(" sat=");
    Serial.print(sats);
    Serial.print(" hdop=");
    Serial.println(hd, 2);

    if (nS >= N_SAMPLES) {
      computeResult();
      printResultSerial();
      state = DONE;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  bootMs = millis();

  Wire2.setSDA(LCD_SDA);
  Wire2.setSCL(LCD_SCL);
  Wire2.begin();
  Wire2.setClock(400000);
  lcd.begin(20, 4, Wire2);
  lcd.setBacklight(255);
  lcd.clear();
  printLine(0, "Tes GPS statis");
  printLine(1, "Diamkan perangkat");

  GPS_SERIAL.addMemoryForRead(gpsRx, sizeof(gpsRx));
  GPS_SERIAL.begin(GPS_BAUD);
  Serial.println("Kirim 'r' untuk restart pengujian");
}

void loop() {
  gpsTask();

  if (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'r' || c == 'R') restartTest();
  }

  if (millis() - lastLcdMs >= LCD_PERIOD_MS) {
    lastLcdMs = millis();
    updateLCD();
  }
}