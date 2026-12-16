// =====================================================================
//  CEK SUHU (ANALOG, TEMP_PIN 23 / A9) + LCD 20x4 + KALIBRASI EEPROM
//  Rumus (ikut referensi): offset = SUHU_TARGET - mentah
//                          suhu   = mentah + offset
// =====================================================================
//
//  CARA KALIBRASI:
//   1. Taruh sensor di suhu yang PASTI (termometer referensi),
//      tunggu sensor seimbang dulu.
//   2. Isi SUHU_TARGET sesuai suhu asli itu.
//   3. Set KALIBRASI_SAAT_BOOT = 1, lalu UPLOAD.
//      -> Offset disimpan ke EEPROM, lalu DIBACA ULANG dan ditampilkan.
//      -> LCD baris 4 menampilkan "SIMPAN OK" atau "SIMPAN GAGAL!".
//   4. WAJIB: ubah KALIBRASI_SAAT_BOOT = 0, lalu UPLOAD LAGI.
//
//  PEMAKAIAN NORMAL (flag 0):
//   - Offset dibaca dari EEPROM alamat 104, magic di alamat 100.
//   - LCD saat boot menampilkan magic + offset mentah dari EEPROM.
//     Bandingkan dengan angka "baca ulang" saat kalibrasi:
//     harus SAMA persis.
// =====================================================================

#include <Wire.h>
#include <EEPROM.h>
#include <LiquidCrystal_PCF8574.h>
#include "common/pins.h"

// ---------------------- PENGATURAN YANG SERING DIUBAH -----------------
#define KALIBRASI_SAAT_BOOT 1            // 1 = kalibrasi saat nyala | 0 = normal
const float SUHU_TARGET = 28.2;          // suhu asli (°C) saat kalibrasi
const unsigned long WAKTU_STABIL_MS = 5000;
const unsigned long WAKTU_RATA2_MS  = 15000;
// ----------------------------------------------------------------------

const int EEPROM_MAGIC_ADDR  = 100;
const int EEPROM_OFFSET_ADDR = 104;
const uint32_t MAGIC = 0xCAFE1234;

const float V_REF   = 3.3;
const float ADC_RES = 4095.0;

LiquidCrystal_PCF8574 lcd(LCD_ADDR);
float offsetSuhu = 0.0;
bool sudahKalibrasi = false;

void printLine(uint8_t row, const char *text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

float hitungSuhuMentah() {
  long sumAdc = 0;
  for (int i = 0; i < 20; i++) {
    sumAdc += analogRead(TEMP_PIN);      // pin 23 / A9
    delayMicroseconds(500);
  }
  float voltage = (sumAdc / 20.0 / ADC_RES) * V_REF;
  return (voltage / 3.0) * 320.0 - 100.0;
}

float rataRataMentah(unsigned long durasiMs) {
  unsigned long start = millis();
  double total = 0;
  long n = 0;
  while (millis() - start < durasiMs) {
    total += hitungSuhuMentah();
    n++;
    delay(50);
  }
  return (float)(total / n);
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  Wire2.setSDA(LCD_SDA);
  Wire2.setSCL(LCD_SCL);
  Wire2.begin();
  lcd.begin(20, 4, Wire2);
  lcd.setBacklight(255);
  lcd.clear();
  printLine(0, "== CEK SUHU ==");

  char line[21];

#if KALIBRASI_SAAT_BOOT
  // --- MODE KALIBRASI ---
  printLine(1, "Kalibrasi...");
  printLine(2, "Tunggu stabil...");
  delay(WAKTU_STABIL_MS);

  printLine(2, "Rata-rata 15 detik..");
  float rata = rataRataMentah(WAKTU_RATA2_MS);
  float offsetBaru = SUHU_TARGET - rata;       // target - mentah (ikut referensi)

  // tulis (pola sama seperti Tes 1)
  EEPROM.put(EEPROM_OFFSET_ADDR, offsetBaru);
  EEPROM.put(EEPROM_MAGIC_ADDR, MAGIC);

  // baca ulang dari EEPROM
  float cek = 0;
  uint32_t cekM = 0;
  EEPROM.get(EEPROM_OFFSET_ADDR, cek);
  EEPROM.get(EEPROM_MAGIC_ADDR, cekM);

  offsetSuhu = cek;                            // pakai hasil baca ulang
  sudahKalibrasi = (cekM == MAGIC);

  Serial.printf("Target: %.2f | Rata mentah: %.2f | Offset hitung: %.4f | Baca ulang: %.4f | Magic: 0x%08lX\n",
                SUHU_TARGET, rata, offsetBaru, cek, (unsigned long)cekM);

  printLine(0, "KALIBRASI SELESAI");
  snprintf(line, sizeof(line), "Hitung: %.2f", offsetBaru);
  printLine(1, line);
  snprintf(line, sizeof(line), "Baca  : %.2f", cek);
  printLine(2, line);
  bool ok = (cekM == MAGIC) && (cek == offsetBaru);
  printLine(3, ok ? "SIMPAN OK. Flag->0!" : "SIMPAN GAGAL!");
  delay(5000);
#else
  // --- MODE NORMAL: baca EEPROM (pola sama seperti Tes 2) ---
  uint32_t magic = 0;
  float v = 0;
  EEPROM.get(EEPROM_MAGIC_ADDR, magic);
  EEPROM.get(EEPROM_OFFSET_ADDR, v);

  if (magic == MAGIC && !isnan(v)) {
    offsetSuhu = v;
    sudahKalibrasi = true;
  } else {
    offsetSuhu = 0.0;
    sudahKalibrasi = false;
  }

  Serial.printf("NORMAL -> magic: 0x%08lX | offset EEPROM: %.4f\n", (unsigned long)magic, v);

  printLine(0, "BACA EEPROM");
  snprintf(line, sizeof(line), "Magic : %08lX", (unsigned long)magic);
  printLine(1, line);
  snprintf(line, sizeof(line), "Offset: %.2f", v);
  printLine(2, line);
  printLine(3, sudahKalibrasi ? "EEPROM VALID" : "BELUM KALIBRASI");
  delay(3000);
#endif

  lcd.clear();
}

void loop() {
  float mentah = hitungSuhuMentah();
  float suhu   = mentah + offsetSuhu;    // suhu final = mentah + offset (ikut referensi)

  char line[21];
  printLine(0, "== CEK SUHU ==");

  snprintf(line, sizeof(line), "Suhu: %.2f %cC", suhu, (char)223);
  printLine(1, line);

  snprintf(line, sizeof(line), "Mentah: %.2f", mentah);
  printLine(2, line);

  snprintf(line, sizeof(line), "Offset: %.2f%s", offsetSuhu, sudahKalibrasi ? "" : " (!)");
  printLine(3, line);

  Serial.printf("Suhu: %.2f C | Mentah: %.2f | Offset: %.2f\n", suhu, mentah, offsetSuhu);

  delay(1000);
}