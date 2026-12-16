// =====================================================================
//  CEK pH (EZO via UART PH_SERIAL = Serial1: RX1=pin 0, TX1=pin 1) + LCD 20x4
//  Kalibrasi 3 titik (7.00 -> 4.00 -> 10.00) SEKALI UPLOAD, disimpan DI DALAM EZO.
// =====================================================================
//
//  CARA KALIBRASI:
//   1. Celup probe di buffer pH 7.00 SEBELUM upload. Siapkan buffer 4.00
//      dan 10.00 di dekatnya.
//   2. Set KALIBRASI_SAAT_BOOT = 1, lalu UPLOAD (USB tetap tertancap).
//   3. Alur otomatis:
//        - baca live 3 menit di buffer 7.00  -> Cal,mid,7.00
//        - LCD "GANTI KE pH 4.00" + hitung mundur (bilas, pindah buffer)
//        - baca live 3 menit di buffer 4.00  -> Cal,low,4.00
//        - LCD "GANTI KE pH 10.00" + hitung mundur
//        - baca live 3 menit di buffer 10.00 -> Cal,high,10.00
//        - cek "Cal,?" -> layar akhir "SELESAI: OK" atau "GAGAL" tertahan
//   4. WAJIB: ubah KALIBRASI_SAAT_BOOT = 0, lalu UPLOAD LAGI.
//
//  JANGAN cabut daya saat LCD menampilkan "JANGAN CABUT DAYA!".
//
//  PEMAKAIAN NORMAL (flag 0): pH tampil di LCD. Perintah dari Serial
//  Monitor (9600) diteruskan ke EZO, misal "Cal,?".
//
//  WIRING: TX EZO -> pin 0 | RX EZO -> pin 1 | GND sama
// =====================================================================

#include <Wire.h>
#include <LiquidCrystal_PCF8574.h>
#include "common/pins.h"

// ---------------------- PENGATURAN YANG SERING DIUBAH -----------------
#define KALIBRASI_SAAT_BOOT 0            // 1 = kalibrasi saat nyala | 0 = normal
const float PH_MID  = 7.00;
const float PH_LOW  = 4.00;
const float PH_HIGH = 10.00;
const unsigned long WAKTU_STABIL_S = 180; // detik baca live sebelum Cal dikirim (3 menit)
const unsigned long GANTI_BUFFER_S = 15;  // detik jeda untuk bilas + ganti buffer
// ----------------------------------------------------------------------

LiquidCrystal_PCF8574 lcd(LCD_ADDR);

String inputstring = "";
String sensorstring = "";
bool input_string_complete = false;
bool sensor_string_complete = false;

char phText[16] = "--";
unsigned long lastPhAt = 0;
unsigned long previousMillis = 0;
const long interval = 1000;

void printLine(uint8_t row, const char *text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

bool apakahAngka(const String &s) {
  return s.length() > 0 && (isdigit(s[0]) || s[0] == '-');
}

// Baca data EZO non-blocking. Bacaan angka masuk phText, baris lain
// (*OK, *ER, ?CAL,x) disimpan ke 'balasan'.
void layaniEZO(String &balasan) {
  while (PH_SERIAL.available()) {
    char c = (char)PH_SERIAL.read();
    if (c == '\r') {
      if (apakahAngka(sensorstring)) {
        sensorstring.toCharArray(phText, sizeof(phText));
        lastPhAt = millis();
      } else if (sensorstring.length() > 0) {
        balasan = sensorstring;
      }
      sensorstring = "";
    } else if (c != '\n') {
      sensorstring += c;
    }
  }
}

// Kirim perintah, tunggu balasan *... atau ?... (maks 3 detik)
bool kirimCmd(const char *cmd, String &resp) {
  while (PH_SERIAL.available()) PH_SERIAL.read();
  sensorstring = "";
  PH_SERIAL.print(cmd);
  PH_SERIAL.print('\r');
  Serial.printf("KIRIM: %s\n", cmd);

  resp = "";
  unsigned long t = millis();
  while (millis() - t < 3000) {
    layaniEZO(resp);
    if (resp.length() > 0) {
      Serial.printf("BALAS: %s\n", resp.c_str());
      return true;
    }
  }
  resp = "(timeout)";
  Serial.println("BALAS: timeout");
  return false;
}

// Jeda ganti buffer: hitung mundur, pH live tetap tampil
void jedaGantiBuffer(float phBerikut) {
  char line[21];
  String dummy;

  lcd.clear();
  snprintf(line, sizeof(line), "GANTI KE pH %.2f", phBerikut);
  printLine(0, line);
  printLine(1, "Bilas probe dulu");

  unsigned long start = millis();
  while (millis() - start < GANTI_BUFFER_S * 1000UL) {
    layaniEZO(dummy);
    unsigned long sisa = GANTI_BUFFER_S - (millis() - start) / 1000;
    snprintf(line, sizeof(line), "pH live: %s", (millis() - lastPhAt < 3000) ? phText : "--");
    printLine(2, line);
    snprintf(line, sizeof(line), "Ganti: %lu dtk", sisa);
    printLine(3, line);
    delay(200);
  }
}

// Satu tahap kalibrasi: baca live + hitung mundur + kirim Cal
bool tahapKalibrasi(const char *judul, const char *cmd, float nilai, const char *nomor) {
  char line[21];
  String dummy;

  lcd.clear();
  snprintf(line, sizeof(line), "KALIBRASI %s", nomor);
  printLine(0, line);
  snprintf(line, sizeof(line), "Celup di pH %.2f", nilai);
  printLine(1, line);

  unsigned long start = millis();
  while (millis() - start < WAKTU_STABIL_S * 1000UL) {
    layaniEZO(dummy);
    unsigned long sisa = WAKTU_STABIL_S - (millis() - start) / 1000;
    snprintf(line, sizeof(line), "pH live: %s", (millis() - lastPhAt < 3000) ? phText : "--");
    printLine(2, line);
    snprintf(line, sizeof(line), "Tunggu: %lu:%02lu", sisa / 60, sisa % 60);
    printLine(3, line);
    delay(200);
  }

  printLine(2, "MENGIRIM CAL...");
  printLine(3, "JANGAN CABUT DAYA!");
  String resp;
  kirimCmd(cmd, resp);
  bool ok = (resp == "*OK");

  snprintf(line, sizeof(line), "%s: %s", judul, ok ? "OK" : "GAGAL");
  printLine(2, line);
  printLine(3, resp.c_str());
  delay(2000);
  return ok;
}

void setup() {
  Serial.begin(9600);
  PH_SERIAL.begin(PH_BAUD);
  inputstring.reserve(30);
  sensorstring.reserve(30);

  Wire2.setSDA(LCD_SDA);
  Wire2.setSCL(LCD_SCL);
  Wire2.begin();
  lcd.begin(20, 4, Wire2);
  lcd.setBacklight(255);
  lcd.clear();
  printLine(0, "== CEK pH ==");
  delay(1000);

#if KALIBRASI_SAAT_BOOT
  // --- MODE KALIBRASI: 7 -> 4 -> 10 sekali upload ---
  printLine(1, "Probe di buffer 7.00");
  printLine(2, "Urutan: 7, 4, 10");
  printLine(3, "Mulai 5 detik...");
  delay(5000);

  char buf[24];

  snprintf(buf, sizeof(buf), "Cal,mid,%.2f", PH_MID);
  bool okMid = tahapKalibrasi("Mid 7.00", buf, PH_MID, "1/3");

  jedaGantiBuffer(PH_LOW);
  snprintf(buf, sizeof(buf), "Cal,low,%.2f", PH_LOW);
  bool okLow = tahapKalibrasi("Low 4.00", buf, PH_LOW, "2/3");

  jedaGantiBuffer(PH_HIGH);
  snprintf(buf, sizeof(buf), "Cal,high,%.2f", PH_HIGH);
  bool okHigh = tahapKalibrasi("High 10.00", buf, PH_HIGH, "3/3");

  // verifikasi: tanya EZO berapa titik yang tersimpan
  lcd.clear();
  printLine(0, "VERIFIKASI...");
  printLine(3, "JANGAN CABUT DAYA!");
  String resp;
  kirimCmd("Cal,?", resp);
  bool okTitik = (resp == "?CAL,3");

  bool semuaOk = okMid && okLow && okHigh && okTitik;

  // hasil akhir TAHAN di layar
  lcd.clear();
  printLine(0, semuaOk ? "*** SELESAI: OK ***" : "*** KALIBRASI GAGAL ***");
  char line[21];
  snprintf(line, sizeof(line), "M:%s L:%s H:%s", okMid ? "ok" : "X",
           okLow ? "ok" : "X", okHigh ? "ok" : "X");
  printLine(1, line);
  snprintf(line, sizeof(line), "Cal,? : %s", resp.c_str());
  printLine(2, line);
  printLine(3, semuaOk ? "Set flag 0, upload" : "Ulangi dari awal");
  while (true) { delay(1000); }
#else
  // --- MODE NORMAL ---
  printLine(1, "Menunggu pH...");
  Serial.println("Sistem Siap. EZO di PH_SERIAL. Ketik 'Cal,?' untuk cek kalibrasi.");
#endif
}

void loop() {
  // perintah dari Serial Monitor diteruskan ke EZO
  while (Serial.available()) {
    char inchar = (char)Serial.read();
    if (inchar == '\r' || inchar == '\n') {
      if (inputstring.length() > 0) input_string_complete = true;
    } else {
      inputstring += inchar;
    }
  }

  if (input_string_complete) {
    Serial.print("Mengirim perintah ke EZO: ");
    Serial.println(inputstring);
    PH_SERIAL.print(inputstring);
    PH_SERIAL.print('\r');
    inputstring = "";
    input_string_complete = false;
  }

  // baca data EZO
  while (PH_SERIAL.available()) {
    char inchar = (char)PH_SERIAL.read();
    if (inchar == '\r') {
      sensor_string_complete = true;
    } else if (inchar != '\n') {
      sensorstring += inchar;
    }
    if (sensor_string_complete) break;
  }

  if (sensor_string_complete) {
    Serial.print("Data EZO: ");
    Serial.println(sensorstring);
    if (apakahAngka(sensorstring)) {
      sensorstring.toCharArray(phText, sizeof(phText));
      lastPhAt = millis();
    }
    sensorstring = "";
    sensor_string_complete = false;
  }

  // update LCD tiap 1 detik
  unsigned long now = millis();
  if (now - previousMillis >= interval) {
    previousMillis = now;
    bool phOk = (lastPhAt != 0) && (now - lastPhAt < 3000);

    char line[21];
    printLine(0, "== CEK pH ==");
    snprintf(line, sizeof(line), "pH: %s", phOk ? phText : "--");
    printLine(1, line);
    printLine(2, "");
    printLine(3, phOk ? "Status: OK" : "pH: tunggu data...");
  }
}