#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <TinyGPSPlus.h>
#include <LiquidCrystal_PCF8574.h>
#include <math.h>
#include "common/pins.h"
#include "common/sampling_core.h"

#define TINY_GSM_MODEM_SIM7600
#define TINY_GSM_RX_BUFFER 1024
#define SerialAT GSM_SERIAL
#include <TinyGsmClient.h>
#include <PubSubClient.h>

#define DEG2RAD_D 0.017453292519943295
#define G_MS2 9.80665f
#define WGS84_A 6378137.0
#define WGS84_E2 0.00669437999014
#define R_EARTH 6371000.0

#define CALIB_MS 3000UL
// [GPS-CMD] GPS_CORR_MS dihapus, diganti variabel gpsCorrMs (bisa diubah dari web)
#define GPS_CORR_AGE_MS 400UL
#define GPS_MAX_AGE_MS 1500UL
#define GPS_MAX_HDOP 2.5
#define GPS_MIN_SATS 6
#define USE_GPS_SPEED 1

#define DEADBAND_G 0.01f            // [FIX] dari 0.03 (noise diam p90 ~0.01 g)
#define ACC_LPF 0.3f
#define STILL_WIN 10
#define STILL_ACC_STD 0.02f
#define STILL_GYR_MEAN 3.0f
#define STILL_EXIT_MULT 1.5f
#define BIAS_TRACK 0.02f
#define GYRO_BIAS_TRACK 0.02f
#define HEADING_K 0.02f
#define HEADING_SIGN -1.0f
#define VMAX 5.0f

// [PATCH] Pemasangan IMU HWT906 (diverifikasi dari board):
//   +X = belakang kapal, +Y = kanan kapal (= "depan IMU", acuan yaw 0 saat menghadap utara), +Z = atas.
//   Depan kapal = -X.
//   heading_IMU   = HEADING_SIGN * yaw         (arah +Y, searah jarum jam dari utara)
//   heading_kapal = heading_IMU - 90 deg       (+Y 90 deg searah jarum jam dari depan kapal)
// HEADING_OFFSET lama (-87) dihapus; diganti HDG_C0 (geometri pemasangan, 90 deg).
#define HDG_C0 90.0f

// [PATCH] Koreksi gangguan kompas, harmonik 1 terhadap heading_IMU.
// Fit dari log pub_20261127_112114.csv (419 titik, kecepatan GPS > 0.5 m/s, sats >= 6, HDOP <= 2.5).
// Ini koreksi SEMENTARA: berlaku hanya untuk pemasangan, kabel, thruster dan kalibrasi kompas yang
// sama dengan log itu. Kalau ada yang berubah, fit ulang dari run lingkaran >= 2 putaran.
// [HM-CMD] HDG_HARMONIC (compile-time) diganti variabel runtime hdgHarm, diubah via "hm=0/1".
//          hm=0 hanya memakai offset pemasangan (hdgC0).
// [HC-CMD] HDG_C0/C1/C2 jadi nilai default; koefisien aktif = hdgC0/hdgC1/hdgC2, bisa diganti via "hc=".
#define HDG_HARM_DEFAULT 1          // default saat boot: 1 = pakai harmonic
#define HDG_C1 -4.8f
#define HDG_C2 51.9f

// [HF-CMD] kalibrasi heading harmonic online (fit least squares: course GPS vs heading IMU)
#define HF_MIN_SPEED 0.5f       // m/s, course GPS dipercaya di atas ini
#define HF_MAX_GZ 15.0f         // deg/s, abaikan saat belok tajam
#define HF_MIN_N 100            // minimal sampel
#define HF_MIN_SECT 6           // minimal sektor 45 deg terisi (dari 8)
#define HF_SECT_MIN_N 5         // sampel per sektor agar dianggap terisi
#define HF_STABLE_DEG 0.5f      // koefisien dianggap stabil kalau berubah < ini
#define HF_STABLE_N 3           // jumlah pengecekan stabil berturut-turut
#define HF_MIN_TURN 720.0f      // total putaran heading minimal (deg), 720 = 2 putaran
#define HF_AUTOSTOP 1           // 1 = berhenti otomatis saat SIAP

// [FIX] veto ZUPT + koreksi kecepatan dari GPS
#define GPS_MOVE_MPS 0.3f           // GPS di atas ini = bergerak, ZUPT dilarang
#define GPS_VEL_K 0.5f              // bobot koreksi v DR tiap update GPS

// ---- permodelan arus (residual GPS - DR tanpa arus)
#define CUR_Q 0.03f
#define CUR_SIGMA 1.0f
// [PATCH] dari 0.3. Arus fisik terukur ~0.02 m/s (drift pusat lingkaran, log 27 Nov dan report 6);
// batas 0.3 membuat estimator menempel di batas dan menyerap error heading.
#define CUR_MAX 0.05f

#define LCD_PERIOD_MS 500UL
#define LCD_PAGE_MS 3000UL
#define LCD_PAGES 3
#define MQTT_PERIOD_MS 1000UL
#define MQTT_RETRY_MS 3000UL
#define MQTT_SEND_RAW 0

#define RAW_DIV 20
#define RAW_CHUNK 1000
#define RAW_BATCH_MS 1000UL

// ---- adaptive sampler (posisi + kecepatan dari sumber terpilih)
#define SAMPLE_DISTANCE 5.0f    // dx (m), default saat boot; bisa diubah dari web lewat "dx=<m>"
#define WINDOW_HALF 2.5f        // db (m), harus < dx/2
#define EPS_V 0.02f             // (m/s)^2
#define V_STILL 0.30f           // m/s
#define STILL_N 3
#define DT_MAX 1.5f             // s
#define SAMPLER_PERIOD_MS 1000UL
#define ROW_CAP 3000            // 3000 x 28 B = 84 KB, ~50 menit @1 Hz

// [POS] sumber posisi untuk adaptive sampler (+ field lat/lon di MQTT)
#define POS_GPS     0   // GPS asli (tanpa IMU/DR, subsistem sampling berdiri sendiri)
#define POS_DR_GPS  1   // DR + koreksi GPS tiap interval koreksi (default 15 s)
#define POS_DR_PURE 2   // DR murni (IMU saja, setelah titik awal)
#define POS_SOURCE  POS_DR_GPS   // default saat boot, ubah di sini

// ---- sensor
#define PH_STALE_MS 3000UL
#define TEMP_PERIOD_MS 1000UL
#define PH_TEMP_COMP 1
#define PH_COMP_PERIOD_MS 30000UL
#define EEPROM_MAGIC_ADDR 100
#define EEPROM_OFFSET_ADDR 104
#define TEMP_MAGIC 0xCAFE1234UL

const char apn[] = "indosatgprs";
const char broker[] = "broker.hivemq.com";
const int port = 1883;
const char topicPub[] = "adzin/teensy7600/x7k2q/pub";
const char topicRaw[] = "adzin/teensy7600/x7k2q/raw";
const char topicSamp[] = "adzin/teensy7600/x7k2q/samp";
const char topicSub[] = "adzin/teensy7600/x7k2q/sub";
const char sessionId[] = "s1";
const char deviceId[] = "usv-teensy";

TinyGsm modem(SerialAT);
TinyGsmClient gsmClient(modem);
PubSubClient mqtt(gsmClient);

TinyGPSPlus gps;
LiquidCrystal_PCF8574 lcd(LCD_ADDR);

asamp::AdaptiveSampler sampler;
asamp::Config samplerCfg;   // [POS] global supaya bisa dipakai ulang saat reset
DMAMEM static asamp::Row rowBuf[ROW_CAP];

static char gpsRx[4096];    // [FIX] dari 1024: loop macet ~0.6 s = ~2.3 KB NMEA
static char imuRx[16384];   // [FIX] dari 4096: 0.6 s x ~20 KB/s = ~12 KB
static char gsmRx[4096];
static char phRx[256];

static char rawBuf[16384];
static size_t rawLen = 0;
static uint32_t rawCnt = 0;
uint32_t lastRawMs = 0;

struct DR {
  bool init = false;
  double lat = 0.0;
  double lon = 0.0;
  float v = 0.0f;
};

DR drPure;
DR drGps;

float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float rollD = 0, pitchD = 0, yawD = 0;
bool haveAcc = false, haveGyro = false;

bool calibrated = false;
uint32_t calibStartMs = 0;
double sumAx = 0, sumAy = 0, sumAz = 0, sumGz = 0;
uint32_t calibN = 0;
float biasX = 0.0f;
float gzBias = 0.0f;

float heading = 0.0f;
bool headingInit = false;
bool hdgHarm = HDG_HARM_DEFAULT;   // [HM-CMD] heading harmonic aktif (diubah via "hm=0/1")

// [HC-CMD] koefisien aktif (default dari define, diganti via "hc=<c0>,<c1>,<c2>")
float hdgC0 = HDG_C0, hdgC1 = HDG_C1, hdgC2 = HDG_C2;

// [HF-CMD] state fit harmonic
bool hfOn = false;
uint32_t hfN = 0;
double hfSc = 0, hfSs = 0, hfScc = 0, hfScs = 0, hfSss = 0;
double hfSe = 0, hfSec = 0, hfSes = 0, hfSee = 0, hfSeeCur = 0;
uint16_t hfSect[8] = {0};
float hfC0 = NAN, hfC1 = NAN, hfC2 = NAN;
float hfRmsRaw = NAN, hfRmsFit = NAN, hfRmsCur = NAN;
float hfLastH = NAN;
double hfTurn = 0.0;            // akumulasi |perubahan heading| (deg)
float hfPrev[3] = {NAN, NAN, NAN};
uint8_t hfStable = 0;
bool hfReady = false;
float gpsCrs = 0.0f;            // course GPS di-cache di readGPS()
uint32_t gpsCrsMs = 0;
bool gpsCrsNew = false;

float aFilt = 0.0f;

float amagBuf[STILL_WIN];
float gmagBuf[STILL_WIN];
uint8_t winIdx = 0;
uint8_t winCnt = 0;
bool still = false;

float dtEst = 0.0f;
uint32_t lastCorrMs = 0;
uint32_t gpsCorrMs = 15000UL;   // [GPS-CMD] interval koreksi GPS (ms), default boot 15 s, diubah via "gps=<detik>"
float sampleDx = SAMPLE_DISTANCE;   // [DX-CMD] dx aktif (m), default boot 5 m, diubah via "dx=<meter>"
uint32_t lastStatusMs = 0;
uint32_t lastLcdMs = 0;
float lastV = 0.0f;

// [GPS-CMD] pesan sementara di LCD (menimpa rotasi halaman)
uint32_t lcdMsgUntil = 0;
char lcdMsg1[21], lcdMsg2[21];

void lcdNotice(const char *a, const char *b, uint32_t ms = 3000UL) {
  snprintf(lcdMsg1, sizeof(lcdMsg1), "%s", a);
  snprintf(lcdMsg2, sizeof(lcdMsg2), "%s", b);
  lcdMsgUntil = millis() + ms;
  lastLcdMs = 0;   // paksa redraw di loop berikutnya
}

// ---- state estimasi arus
float curN = 0.0f;
float curE = 0.0f;
float curP = 1.0f;
bool curInit = false;
double fixLat = 0.0;
double fixLon = 0.0;
uint32_t fixMs = 0;
double dispN = 0.0, dispE = 0.0;   // perpindahan DR tanpa arus sejak fix terakhir (m)

// [FIX] kecepatan GPS di-cache di readGPS(), karena TinyGPS++ mereset
// flag isUpdated() begitu mps() dibaca (rawAdd/getPos juga membacanya).
float gpsSpdMps = 0.0f;
uint32_t gpsSpdMs = 0;
bool gpsSpdNew = false;

bool gsmUp = false;
bool gprsOk = false;
int csq = 0;
uint32_t lastPub = 0;
uint32_t lastCheck = 0;
uint32_t lastMqttTry = 0;
uint32_t sentOk = 0;
uint32_t sentFail = 0;
uint32_t rawSentOk = 0;
uint32_t pktCnt = 0;

// ---- pH / suhu
float phValue = NAN;
uint32_t lastPhMs = 0;
char ezoLine[32];
uint8_t ezoLen = 0;
float tempOffset = 0.0f;
bool tempCalibrated = false;
float tempValue = NAN;
uint32_t lastTempMs = 0;
uint32_t lastPhCompMs = 0;

// ---- sampler
uint32_t lastSamplerMs = 0;
asamp::SampleResult lastSample{};
bool haveSample = false;
uint32_t sampSentOk = 0;

#define QCAP 8
#define QLEN 420
static char qBuf[QCAP][QLEN];
static uint8_t qHead = 0, qTail = 0, qCount = 0;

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

// [PATCH] Heading depan kapal (searah jarum jam dari utara) dari yaw IMU.
// yaw positif = berlawanan jarum jam, jadi heading_IMU = HEADING_SIGN * yaw (-1).
float boatHeading() {
  float h = wrap360(HEADING_SIGN * yawD);   // arah +Y IMU
  float c = hdgC0;                          // [HC-CMD] geometri pemasangan (+ selisih dari fit)
  if (hdgHarm) {                            // [HM-CMD] dari #if HDG_HARMONIC
    float th = h * (float)DEG2RAD_D;
    c += hdgC1 * cosf(th) + hdgC2 * sinf(th);
  }
  return wrap360(h - c);
}

double haversine(double lat1, double lon1, double lat2, double lon2) {
  double p1 = lat1 * DEG2RAD_D;
  double p2 = lat2 * DEG2RAD_D;
  double dp = p2 - p1;
  double dl = (lon2 - lon1) * DEG2RAD_D;
  double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return 2.0 * R_EARTH * asin(sqrt(a));
}

void divisors(double latDeg, double &Ds, double &Dd) {
  double r = latDeg * DEG2RAD_D;
  double s = sin(r);
  double den = 1.0 - WGS84_E2 * s * s;
  double RM = WGS84_A * (1.0 - WGS84_E2) / pow(den, 1.5);
  double RN = WGS84_A / sqrt(den);
  Ds = (2.0 * PI * RM) / 360.0;
  Dd = (2.0 * PI * RN * cos(r)) / 360.0;
}

bool gpsGood() {
  return gps.location.isValid() &&
         gps.location.age() < GPS_MAX_AGE_MS &&
         gps.satellites.isValid() &&
         gps.satellites.value() >= GPS_MIN_SATS &&
         gps.hdop.isValid() &&
         gps.hdop.hdop() <= GPS_MAX_HDOP;
}

// ======================= [POS] SUMBER POSISI =========================
uint8_t posSource = POS_SOURCE;

struct Pos {
  bool ok = false;
  double lat = 0.0, lon = 0.0;
  float v = 0.0f;
};

Pos getPos() {
  Pos p;
  if (posSource == POS_GPS) {
    // tidak butuh kalibrasi IMU / DR
    if (!gpsGood()) return p;
    p.ok = true;
    p.lat = gps.location.lat();
    p.lon = gps.location.lng();
    bool sOk = gps.speed.isValid() && gps.speed.age() < GPS_MAX_AGE_MS;
    p.v = sOk ? (float)gps.speed.mps() : 0.0f;
    if (p.v < 0.3f) p.v = 0.0f;
    if (p.v > VMAX) p.v = VMAX;
  } else {
    if (!calibrated || !drPure.init) return p;
    const DR &d = (posSource == POS_DR_PURE) ? drPure : drGps;
    p.ok = true;
    p.lat = d.lat;
    p.lon = d.lon;
    p.v = d.v;
  }
  return p;
}

const char *posName() {
  return posSource == POS_GPS ? "gps" : (posSource == POS_DR_GPS ? "dr" : "drp");
}

void setPosSource(uint8_t m) {
  if (m > POS_DR_PURE || m == posSource) return;
  posSource = m;
  // sumber berganti -> jarak S lama tidak valid, mulai sesi sampling baru
  sampler.begin(rowBuf, ROW_CAP, samplerCfg);
  qHead = qTail = qCount = 0;
  haveSample = false;
  Serial.print("POS_SOURCE -> ");
  Serial.println(posName());
}

void readCmd() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c >= '0' && c <= '2') setPosSource(c - '0');
  }
}
// =====================================================================

void gravityComp(float &axc, float &ayc, float &azc) {
  float r = rollD * (float)DEG2RAD_D;
  float p = pitchD * (float)DEG2RAD_D;
  axc = ax + sinf(p);
  ayc = ay + sinf(r) * cosf(p);
  azc = az - cosf(r) * cosf(p);
}

bool phFresh() {
  return lastPhMs != 0 && (millis() - lastPhMs) < PH_STALE_MS;
}

const char *fmtF(char *b, size_t n, float v, int w, int d) {
  if (isnan(v)) snprintf(b, n, "%*s", w, "--");
  else snprintf(b, n, "%*.*f", w, d, (double)v);
  return b;
}

void printLine(uint8_t row, const char *text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void tampilBoot(const char *a, const char *b = "") {
  printLine(0, "AQUA TRACE START"); 
  printLine(1, a);
  printLine(2, b);
  printLine(3, "");
}

void lcdPageDR() {
  char l[32];
  bool g = gps.location.isValid();

  if (g) snprintf(l, sizeof(l), "G %.5f %.5f", gps.location.lat(), gps.location.lng());
  else   snprintf(l, sizeof(l), "G no fix");
  printLine(0, l);

  if (drPure.init) {
    snprintf(l, sizeof(l), "D %.5f %.5f", drGps.lat, drGps.lon);
    printLine(1, l);
    snprintf(l, sizeof(l), "P %.5f %.5f", drPure.lat, drPure.lon);
    printLine(2, l);
  } else {
    printLine(1, "D belum aktif");
    printLine(2, "P belum aktif");
  }

  unsigned sats = gps.satellites.isValid() ? (unsigned)gps.satellites.value() : 0;
  if (drPure.init && g) {
    double la = gps.location.lat(), lo = gps.location.lng();
    snprintf(l, sizeof(l), "eD%.1f eP%.1f S%u",
             haversine(la, lo, drGps.lat, drGps.lon),
             haversine(la, lo, drPure.lat, drPure.lon), sats);
  } else {
    snprintf(l, sizeof(l), "S%u hdg%.0f", sats, heading);
  }
  printLine(3, l);
}

void lcdPageGSM() {
  char l[32];
  if (!gsmUp) {
    printLine(0, "GSM: OFFLINE");
    printLine(1, "Data tidak terkirim");
    printLine(2, "");
    printLine(3, "");
    return;
  }
  snprintf(l, sizeof(l), "MQTT:%s CSQ:%d", mqtt.connected() ? "OK " : "PUTUS", csq);
  printLine(0, l);
  printLine(1, gprsOk ? "GPRS: OK" : "GPRS: PUTUS");
  snprintf(l, sizeof(l), "Kirim:%lu Gagal:%lu", (unsigned long)sentOk, (unsigned long)sentFail);
  printLine(2, l);
  snprintf(l, sizeof(l), "Raw OK:%lu buf:%u", (unsigned long)rawSentOk, (unsigned)(rawLen / 1024));
  printLine(3, l);
}

void lcdPageSampling() {
  char l[32], a[12], b[12];
  snprintf(l, sizeof(l), "%s S%.1f nx%.1f", posName(), (double)sampler.distance(), (double)sampler.toNext());
  printLine(0, l);
  float ph = phFresh() ? phValue : NAN;
  snprintf(l, sizeof(l), "pH%s T%s", fmtF(a, sizeof a, ph, 5, 2), fmtF(b, sizeof b, tempValue, 5, 1));
  printLine(1, l);
  if (haveSample)
    snprintf(l, sizeof(l), "#%lu %s n%u", (unsigned long)lastSample.k, lastSample.high ? "HIGH" : "LOW", lastSample.n);
  else
    snprintf(l, sizeof(l), "blm ada sampel");
  printLine(2, l);
  snprintf(l, sizeof(l), "Q%u samp:%lu %s", qCount, (unsigned long)sampSentOk, tempCalibrated ? "cal" : "!cal");
  printLine(3, l);
}

void updateLCD() {
  // [GPS-CMD] pesan command web menimpa rotasi halaman selama beberapa detik
  if ((int32_t)(lcdMsgUntil - millis()) > 0) {
    printLine(0, "== COMMAND WEB ==");
    printLine(1, lcdMsg1);
    printLine(2, lcdMsg2);
    printLine(3, "");
    return;
  }
  uint8_t page = (millis() / LCD_PAGE_MS) % LCD_PAGES;
  if (page == 0) lcdPageDR();
  else if (page == 1) lcdPageGSM();
  else lcdPageSampling();
}

// Gerak kapal terhadap air. accN/accE (opsional) mengakumulasi perpindahan (m)
// untuk estimasi arus.
void stepDR(DR &d, float a, bool isStill, float dt, float hdgDeg,
            double *accN = nullptr, double *accE = nullptr) {
  d.v += a * dt;
  if (d.v < 0.0f) d.v = 0.0f;
  if (d.v > VMAX) d.v = VMAX;
  if (isStill) d.v = 0.0f;

  double s = (double)d.v * (double)dt;
  double Ds, Dd;
  divisors(d.lat, Ds, Dd);
  double h = hdgDeg * DEG2RAD_D;
  double dn = s * cos(h), de = s * sin(h);
  d.lat += dn / Ds;
  d.lon += de / Dd;
  if (accN) { *accN += dn; *accE += de; }
}

// Drift arus ditambahkan di atas gerak kapal (tidak menimpa v)
void stepCurrent(DR &d, float dt) {
  double Ds, Dd;
  divisors(d.lat, Ds, Dd);
  d.lat += (double)curN * (double)dt / Ds;
  d.lon += (double)curE * (double)dt / Dd;
}

// Arus = (perpindahan GPS - perpindahan DR tanpa arus) / Tk
void updateCurrent(double nLat, double nLon, uint32_t nMs) {
  float Tk = (float)(nMs - fixMs) * 1e-3f;
  if (Tk >= 1.0f) {
    double Ds, Dd;
    divisors(nLat, Ds, Dd);
    float zN = (float)(((nLat - fixLat) * Ds - dispN) / Tk);
    float zE = (float)(((nLon - fixLon) * Dd - dispE) / Tk);
    curP += CUR_Q * CUR_Q * Tk;
    float R = 2.0f * CUR_SIGMA * CUR_SIGMA / (Tk * Tk);
    float K = curInit ? curP / (curP + R) : 1.0f;
    curInit = true;
    curN += K * (zN - curN);
    curE += K * (zE - curE);
    curP *= (1.0f - K);
    curN = constrain(curN, -CUR_MAX, CUR_MAX);
    curE = constrain(curE, -CUR_MAX, CUR_MAX);
  }
  fixLat = nLat;
  fixLon = nLon;
  fixMs = nMs;
  dispN = dispE = 0.0;
}

// GPS speed = over-ground, kurangi proyeksi arus ke heading -> speed terhadap air
float waterSpeed(float vg) {
  float h = heading * (float)DEG2RAD_D;
  float vw = vg - (curN * cosf(h) + curE * sinf(h));
  return vw < 0.0f ? 0.0f : vw;
}

void updateStill(float amag, float gmag) {
  amagBuf[winIdx] = amag;
  gmagBuf[winIdx] = gmag;
  winIdx = (winIdx + 1) % STILL_WIN;
  if (winCnt < STILL_WIN) winCnt++;
  if (winCnt < STILL_WIN) {
    still = false;
    return;
  }
  float ma = 0, mg = 0;
  for (uint8_t i = 0; i < STILL_WIN; i++) {
    ma += amagBuf[i];
    mg += gmagBuf[i];
  }
  ma /= STILL_WIN;
  mg /= STILL_WIN;
  float var = 0;
  for (uint8_t i = 0; i < STILL_WIN; i++) {
    float d = amagBuf[i] - ma;
    var += d * d;
  }
  float sd = sqrtf(var / STILL_WIN);

  float k = still ? STILL_EXIT_MULT : 1.0f;
  still = (sd < STILL_ACC_STD * k) && (mg < STILL_GYR_MEAN * k);
}

void rawAdd(bool gpsOk) {
  if (++rawCnt % RAW_DIV) return;
  if (rawLen > sizeof(rawBuf) - 200) return;
  double glat = gpsOk ? gps.location.lat() : 0.0;
  double glon = gpsOk ? gps.location.lng() : 0.0;
  float gspd = (gpsOk && gps.speed.isValid()) ? (float)gps.speed.mps() : 0.0f;
  float ph = phFresh() ? phValue : NAN;
  int n = snprintf(rawBuf + rawLen, sizeof(rawBuf) - rawLen,
    "%lu,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.1f,%d,%d,%.7f,%.7f,%.2f,%.3f,%.2f\n",
    (unsigned long)millis(), ax, ay, az, gx, gy, gz, rollD, pitchD, yawD,
    heading, still ? 1 : 0, gpsOk ? 1 : 0, glat, glon, gspd,
    (double)ph, (double)tempValue);
  if (n > 0 && (size_t)n < sizeof(rawBuf) - rawLen) rawLen += n;
}

// ======================= [HF-CMD] FIT HARMONIC =======================
static double det3(const double m[3][3]) {
  return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
       - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
       + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

void hfReset() {
  hfN = 0;
  hfSc = hfSs = hfScc = hfScs = hfSss = hfSe = hfSec = hfSes = hfSee = hfSeeCur = 0.0;
  memset(hfSect, 0, sizeof(hfSect));
  hfC0 = hfC1 = hfC2 = NAN;
  hfRmsRaw = hfRmsFit = hfRmsCur = NAN;
  hfLastH = NAN;
  hfTurn = 0.0;
  hfPrev[0] = hfPrev[1] = hfPrev[2] = NAN;
  hfStable = 0;
  hfReady = false;
}

uint8_t hfCov() {
  uint8_t k = 0;
  for (uint8_t i = 0; i < 8; i++) if (hfSect[i] >= HF_SECT_MIN_N) k++;
  return k;
}

void hfSolve() {
  if (hfN < 10) return;
  double n = (double)hfN;
  double A[3][3] = {{n, hfSc, hfSs}, {hfSc, hfScc, hfScs}, {hfSs, hfScs, hfSss}};
  double b[3] = {hfSe, hfSec, hfSes};
  double d = det3(A);
  if (fabs(d) < 1e-6) return;   // sudut belum bervariasi
  double x[3];
  for (int k = 0; k < 3; k++) {
    double M[3][3];
    memcpy(M, A, sizeof(M));
    for (int r = 0; r < 3; r++) M[r][k] = b[r];
    x[k] = det3(M) / d;
  }
  double ss = hfSee - (x[0] * b[0] + x[1] * b[1] + x[2] * b[2]);
  if (ss < 0.0) ss = 0.0;
  hfC0 = (float)x[0];
  hfC1 = (float)x[1];
  hfC2 = (float)x[2];
  hfRmsRaw = (float)sqrt(hfSee / n);      // tanpa harmonic (hanya C0 = 90)
  hfRmsCur = (float)sqrt(hfSeeCur / n);   // dengan HDG_C1/C2 default (konstanta lama)
  hfRmsFit = (float)sqrt(ss / n);         // dengan hasil fit
}

// h = heading_IMU (deg), crs = course GPS (deg)
void hfAdd(float h, float crs) {
  float e = wrap180(h - HDG_C0 - crs);    // = c0 + C1 cos h + C2 sin h
  double th = (double)h * DEG2RAD_D;
  double c = cos(th), s = sin(th);
  double ec = (double)e - ((double)HDG_C1 * c + (double)HDG_C2 * s);
  hfN++;
  hfSc += c;   hfSs += s;
  hfScc += c * c;  hfScs += c * s;  hfSss += s * s;
  hfSe += e;   hfSec += e * c;  hfSes += e * s;
  hfSee += (double)e * e;
  hfSeeCur += ec * ec;
  uint8_t k = (uint8_t)(h / 45.0f);
  if (k > 7) k = 7;
  if (hfSect[k] < 65535) hfSect[k]++;
  hfSolve();

  // total putaran
  if (!isnan(hfLastH)) hfTurn += fabsf(wrap180(h - hfLastH));
  hfLastH = h;

  // cek kestabilan koefisien tiap 20 sampel
  if (hfN % 20 == 0 && !isnan(hfC1)) {
    if (!isnan(hfPrev[0])) {
      float dd = fabsf(hfC0 - hfPrev[0]);
      float d1 = fabsf(hfC1 - hfPrev[1]);
      float d2 = fabsf(hfC2 - hfPrev[2]);
      if (d1 > dd) dd = d1;
      if (d2 > dd) dd = d2;
      hfStable = (dd < HF_STABLE_DEG) ? (uint8_t)(hfStable + 1) : 0;
    }
    hfPrev[0] = hfC0;
    hfPrev[1] = hfC1;
    hfPrev[2] = hfC2;
  }

  // penanda SIAP
  if (!hfReady && hfN >= HF_MIN_N && hfCov() >= HF_MIN_SECT &&
      hfTurn >= HF_MIN_TURN && hfStable >= HF_STABLE_N) {
    hfReady = true;
    lcdNotice("Fit harmonic", "SIAP: boleh stop", 8000UL);
    Serial.println("HF SIAP: syarat terpenuhi");
#if HF_AUTOSTOP
    hfOn = false;
#endif
  }
}
// =====================================================================

void processSample() {
  static uint32_t estStartUs = 0;
  static uint32_t estN = 0;
  uint32_t nowUs = micros();
  if (estStartUs == 0) {
    estStartUs = nowUs;
    return;
  }
  estN++;
  uint32_t el = nowUs - estStartUs;
  if (el >= 2000000UL) {
    dtEst = (float)el * 1e-6f / (float)estN;
    estStartUs = nowUs;
    estN = 0;
  }
  if (dtEst == 0.0f) return;
  float dt = dtEst;

  float axc, ayc, azc;
  gravityComp(axc, ayc, azc);

  float amag = sqrtf(ax * ax + ay * ay + az * az);
  float gmag = sqrtf(gx * gx + gy * gy + gz * gz);
  bool gOk = gpsGood();

  if (!calibrated) {
    if (calibStartMs == 0) calibStartMs = millis();
    sumAx += axc;
    sumAy += ayc;
    sumAz += azc;
    sumGz += gz;
    calibN++;
    if (millis() - calibStartMs >= CALIB_MS && calibN > 0) {
      biasX = (float)(sumAx / calibN);
      gzBias = (float)(sumGz / calibN);
      heading = boatHeading();          // [PATCH] dari HEADING_SIGN * yawD + HEADING_OFFSET
      headingInit = true;
      calibrated = true;
      Serial.print("Kalibrasi selesai, biasX=");
      Serial.print(biasX, 5);
      Serial.print(" biasY=");
      Serial.print((float)(sumAy / calibN), 4);
      Serial.print(" biasZ=");
      Serial.print((float)(sumAz / calibN), 4);
      Serial.print(" gzBias=");
      Serial.print(gzBias, 4);
      Serial.print(" dt=");
      Serial.println(dtEst, 5);
      Serial.println("Cek: biasX/Y/Z harus ~0. Kalau ~2 berarti tanda gravitasi sumbu itu kebalik.");
    }
    rawAdd(gOk);
    return;
  }

  heading += HEADING_SIGN * (gz - gzBias) * dt;
  heading = wrap360(heading);
  float err = wrap180(boatHeading() - heading);   // [PATCH] dari wrap360(HEADING_SIGN * yawD + HEADING_OFFSET)
  heading = wrap360(heading + HEADING_K * err);

  updateStill(amag, gmag);

  // [FIX] veto ZUPT: GPS bilang bergerak -> jangan dianggap diam
  if (gOk && (millis() - gpsSpdMs) < GPS_MAX_AGE_MS && gpsSpdMps > GPS_MOVE_MPS) {
    still = false;
  }

  // [HF-CMD] kumpulkan sampel fit: course GPS vs heading IMU
  if (gpsCrsNew) {
    gpsCrsNew = false;
    if (hfOn && gOk && (millis() - gpsCrsMs) < 500UL &&
        (millis() - gpsSpdMs) < GPS_MAX_AGE_MS && gpsSpdMps > HF_MIN_SPEED &&
        fabsf(gz - gzBias) < HF_MAX_GZ) {
      hfAdd(wrap360(HEADING_SIGN * yawD), gpsCrs);
    }
  }

  if (still) {
    biasX += BIAS_TRACK * (axc - biasX);
    gzBias += GYRO_BIAS_TRACK * (gz - gzBias);
  }

  // [PATCH] Depan kapal = -X IMU (+X ke belakang), jadi percepatan maju = -(axc - biasX).
  // Verifikasi: angkat haluan ~10 deg -> axc harus ~ -0.17 g sebelum kompensasi, ~0 sesudahnya.
  float aG = -(axc - biasX);
  aFilt += ACC_LPF * (aG - aFilt);
  float aUse = aFilt;
  if (fabsf(aUse) < DEADBAND_G) aUse = 0.0f;
  float a = aUse * G_MS2;

  if (!drPure.init && gOk) {
    drPure.lat = gps.location.lat();
    drPure.lon = gps.location.lng();
    drPure.v = 0.0f;
    drPure.init = true;
    drGps = drPure;
    lastCorrMs = millis();
    fixLat = drPure.lat;
    fixLon = drPure.lon;
    fixMs = millis() - gps.location.age();
    curN = 0.0f;
    curE = 0.0f;
    curP = 1.0f;
    curInit = false;
    dispN = dispE = 0.0;
    Serial.println("DR aktif");
  }

  if (drPure.init) {
    stepDR(drPure, a, still, dt, heading);
    stepDR(drGps, a, still, dt, heading, &dispN, &dispE);
    stepCurrent(drGps, dt);

    // [FIX] koreksi kecepatan drGps tiap update GPS (drPure tetap murni)
    if (gpsSpdNew) {
      gpsSpdNew = false;
      if (gOk && (millis() - gpsSpdMs) < 500UL) {
        float vg = gpsSpdMps;
        if (vg < 0.3f) vg = 0.0f;
        if (vg > VMAX) vg = VMAX;
        drGps.v += GPS_VEL_K * (waterSpeed(vg) - drGps.v);
      }
    }

    if (gOk &&
        gps.location.age() <= GPS_CORR_AGE_MS &&
        (millis() - lastCorrMs) >= gpsCorrMs) {   // [GPS-CMD] dari GPS_CORR_MS
      // updateCurrent harus dipanggil SEBELUM drGps.lat/lon di-reset
      updateCurrent(gps.location.lat(), gps.location.lng(), millis() - gps.location.age());
      drGps.lat = gps.location.lat();
      drGps.lon = gps.location.lng();
#if USE_GPS_SPEED
      if (gps.speed.isValid()) {
        float vg = (float)gps.speed.mps();
        if (vg < 0.3f) vg = 0.0f;
        if (vg > VMAX) vg = VMAX;
        drGps.v = waterSpeed(vg);
      }
#endif
      lastCorrMs = millis();
    }
    lastV = drGps.v;
  }

  rawAdd(gOk);

  if (millis() - lastStatusMs >= 1000UL) {
    lastStatusMs = millis();
    Serial.print("hdg=");
    Serial.print(heading, 1);
    Serial.print(" v=");
    Serial.print(lastV, 2);
    Serial.print(" a=");
    Serial.print(a, 3);
    Serial.print(" still=");
    Serial.print(still ? 1 : 0);
    Serial.print(" sats=");
    Serial.print(gps.satellites.isValid() ? gps.satellites.value() : 0);
    if (drPure.init && gOk) {
      double glat = gps.location.lat();
      double glon = gps.location.lng();
      Serial.print(" errPure=");
      Serial.print(haversine(glat, glon, drPure.lat, drPure.lon), 1);
      Serial.print(" errGPS=");
      Serial.print(haversine(glat, glon, drGps.lat, drGps.lon), 1);
    }
    Serial.print(" cur=");
    Serial.print(curN, 3);
    Serial.print(",");
    Serial.print(curE, 3);
    Serial.print(" S=");
    Serial.print(sampler.distance(), 1);
    Serial.print(" pH=");
    Serial.print(phFresh() ? phValue : NAN, 2);
    Serial.print(" T=");
    Serial.print(tempValue, 1);
    Serial.print(" mqtt=");
    Serial.print(gsmUp ? (mqtt.connected() ? "OK" : "PUTUS") : "OFF");
    Serial.print(" rawbuf=");
    Serial.print(rawLen);
    Serial.println();
  }
}

static inline int16_t cb(uint8_t lo, uint8_t hi) {
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

void handlePacket(const uint8_t *p) {
  if (++pktCnt % 50 == 0) {
    Serial.print("pkt=");
    Serial.println(pktCnt);
  }

  if (p[1] == 0x61) {
    ax = cb(p[2], p[3]) / 32768.0f * 16.0f;
    ay = cb(p[4], p[5]) / 32768.0f * 16.0f;
    az = cb(p[6], p[7]) / 32768.0f * 16.0f;
    gx = cb(p[8], p[9]) / 32768.0f * 2000.0f;
    gy = cb(p[10], p[11]) / 32768.0f * 2000.0f;
    gz = cb(p[12], p[13]) / 32768.0f * 2000.0f;
    rollD  = cb(p[14], p[15]) / 32768.0f * 180.0f;
    pitchD = cb(p[16], p[17]) / 32768.0f * 180.0f;
    yawD   = cb(p[18], p[19]) / 32768.0f * 180.0f;
    haveAcc = haveGyro = true;
    processSample();
    return;
  }

  uint8_t s = 0;
  for (uint8_t i = 0; i < 10; i++) s += p[i];
  if (s != p[10]) return;

  int16_t r0 = cb(p[2], p[3]);
  int16_t r1 = cb(p[4], p[5]);
  int16_t r2 = cb(p[6], p[7]);
  switch (p[1]) {
    case 0x51:
      ax = r0 / 32768.0f * 16.0f;
      ay = r1 / 32768.0f * 16.0f;
      az = r2 / 32768.0f * 16.0f;
      haveAcc = true;
      break;
    case 0x52:
      gx = r0 / 32768.0f * 2000.0f;
      gy = r1 / 32768.0f * 2000.0f;
      gz = r2 / 32768.0f * 2000.0f;
      haveGyro = true;
      break;
    case 0x53:
      rollD  = r0 / 32768.0f * 180.0f;
      pitchD = r1 / 32768.0f * 180.0f;
      yawD   = r2 / 32768.0f * 180.0f;
      if (haveAcc && haveGyro) processSample();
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

void readGPS() {
  while (GPS_SERIAL.available() > 0) gps.encode((char)GPS_SERIAL.read());
  // [FIX] tangkap kecepatan baru sebelum ada yang membaca mps() dan mereset flag
  if (gps.speed.isUpdated()) {
    gpsSpdMps = (float)gps.speed.mps();
    gpsSpdMs = millis();
    gpsSpdNew = true;
  }
  // [HF-CMD] cache course GPS (flag isUpdated direset saat deg() dibaca)
  if (gps.course.isUpdated() && gps.course.isValid()) {
    gpsCrs = (float)gps.course.deg();
    gpsCrsMs = millis();
    gpsCrsNew = true;
  }
}

// ======================= pH (EZO) & SUHU =============================
void ezoSend(const char *cmd) {
  PH_SERIAL.print(cmd);
  PH_SERIAL.print('\r');
  Serial.print("EZO <- ");
  Serial.println(cmd);
}

void pollPh() {
  while (PH_SERIAL.available() > 0) {
    char c = (char)PH_SERIAL.read();
    if (c == '\r') {
      ezoLine[ezoLen] = 0;
      if (ezoLen > 0) {
        if (isdigit((unsigned char)ezoLine[0]) || ezoLine[0] == '-') {
          float v = atof(ezoLine);
          if (v >= 0.0f && v <= 14.0f) {
            phValue = v;
            lastPhMs = millis();
          }
        } else {
          Serial.print("EZO -> ");
          Serial.println(ezoLine);
        }
      }
      ezoLen = 0;
    } else if (c != '\n' && ezoLen < sizeof(ezoLine) - 1) {
      ezoLine[ezoLen++] = c;
    }
  }
#if PH_TEMP_COMP
  uint32_t now = millis();
  if (!isnan(tempValue) && now - lastPhCompMs >= PH_COMP_PERIOD_MS) {
    lastPhCompMs = now;
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "T,%.1f", (double)tempValue);
    ezoSend(cmd);
  }
#endif
}

float hitungSuhuMentah() {
  long sumAdc = 0;
  for (int i = 0; i < 20; i++) {
    sumAdc += analogRead(TEMP_PIN);
    delayMicroseconds(500);
  }
  float voltage = (sumAdc / 20.0f / 4095.0f) * 3.3f;
  return (voltage / 3.0f) * 320.0f - 100.0f;
}

void loadTempOffset() {
  uint32_t magic = 0;
  float v = 0;
  EEPROM.get(EEPROM_MAGIC_ADDR, magic);
  EEPROM.get(EEPROM_OFFSET_ADDR, v);
  tempCalibrated = (magic == TEMP_MAGIC && !isnan(v));
  tempOffset = tempCalibrated ? v : 0.0f;
  Serial.print("Offset suhu EEPROM: ");
  Serial.print(tempOffset, 4);
  Serial.println(tempCalibrated ? " (valid)" : " (BELUM KALIBRASI)");
}

void pollTemp() {
  uint32_t now = millis();
  if (now - lastTempMs < TEMP_PERIOD_MS) return;
  lastTempMs = now;
  float t = hitungSuhuMentah() + tempOffset;
  tempValue = (t > -10.0f && t < 80.0f) ? t : NAN;
}

// ======================= SAMPLER =====================================
void onNewSample(const asamp::SampleResult &s) {
  lastSample = s;
  haveSample = true;

  Serial.print("[SAMPLE] k=");
  Serial.print((unsigned long)s.k);
  Serial.print(" s*=");
  Serial.print(s.s_star, 1);
  Serial.print(" S=");
  Serial.print(s.S_at, 1);
  Serial.print(" n=");
  Serial.print(s.n);
  Serial.print(" pH=");
  Serial.print(s.ph_mean, 3);
  Serial.print(" T=");
  Serial.print(s.temp_mean, 3);
  Serial.print(" v_var=");
  Serial.print(s.v_var, 5);
  Serial.println(s.high ? " HIGH" : " LOW");

  if (qCount == QCAP) {
    qTail = (qTail + 1) % QCAP;
    qCount--;
  }
  if (asamp::buildSampleJson(qBuf[qHead], QLEN, deviceId, s) > 0) {
    qHead = (qHead + 1) % QCAP;
    qCount++;
  }
}

void samplerTask() {
  uint32_t now = millis();
  if (now - lastSamplerMs < SAMPLER_PERIOD_MS) return;
  lastSamplerMs = now;

  Pos p = getPos();
  float ph = phFresh() ? phValue : NAN;
  asamp::SampleResult s;
  if (sampler.update(now, p.ok,
                     (int32_t)llround(p.lat * 1e7), (int32_t)llround(p.lon * 1e7),
                     p.v, ph, tempValue, &s)) {
    onNewSample(s);
  }
}

// ======================= GSM / MQTT ==================================
void onMessage(char *topic, byte *payload, unsigned int len) {
  char m[48] = {0};   // [HC-CMD] dari 24, "hc=-12.34,-45.67,123.45" > 23 karakter
  memcpy(m, payload, len < sizeof(m) - 1 ? len : sizeof(m) - 1);
  Serial.print("RX [");
  Serial.print(topic);
  Serial.print("]: ");
  Serial.println(m);
  if (strncmp(m, "pos=", 4) == 0) setPosSource((uint8_t)atoi(m + 4));

  // [GPS-CMD] ubah interval koreksi GPS dari web: "gps=<detik>"
  if (strncmp(m, "gps=", 4) == 0) {
    int s = atoi(m + 4);
    if (s >= 5 && s <= 120) {
      gpsCorrMs = (uint32_t)s * 1000UL;
      char b[21];
      snprintf(b, sizeof(b), "Sekarang: %d detik", s);
      lcdNotice("Koreksi GPS diubah", b);
      Serial.print("GPS_CORR -> ");
      Serial.println(s);
    } else {
      lcdNotice("gps= DITOLAK", "Rentang 5-120 dtk");
    }
  }

  // [DX-CMD] ubah jarak sampel dari web: "dx=<meter>"
  if (strncmp(m, "dx=", 3) == 0) {
    float d = atof(m + 3);
    if (d >= 2.0f && d <= 100.0f) {
      sampleDx = d;
      samplerCfg.dx = d;
      samplerCfg.db = d * 0.5f;   // rasio sama seperti 5 / 2.5 default
      sampler.begin(rowBuf, ROW_CAP, samplerCfg);   // jarak S lama tidak valid
      qHead = qTail = qCount = 0;
      haveSample = false;
      char b[21];
      snprintf(b, sizeof(b), "Sekarang: %.1f m", (double)d);
      lcdNotice("Jarak sampel diubah", b);
      Serial.print("SAMPLE_DX -> ");
      Serial.println(d, 1);
    } else {
      lcdNotice("dx= DITOLAK", "Rentang 2-100 m");
    }
  }

  // [HM-CMD] heading harmonic: "hm=0" mati, "hm=1" nyala
  if (strncmp(m, "hm=", 3) == 0) {
    int v = atoi(m + 3);
    if (v == 0 || v == 1) {
      hdgHarm = (v == 1);
      if (calibrated) heading = boatHeading();   // snap, biar tidak ada transien ke target baru
      lcdNotice("Heading harmonic", hdgHarm ? "Sekarang: ON" : "Sekarang: OFF");
      Serial.print("HDG_HARM -> ");
      Serial.println(v);
    } else {
      lcdNotice("hm= DITOLAK", "Isi 0 atau 1");
    }
  }

  // [HF-CMD] fit harmonic: "hf=1" mulai (reset), "hf=0" berhenti (hasil tetap)
  if (strncmp(m, "hf=", 3) == 0) {
    int v = atoi(m + 3);
    if (v == 1) {
      hfReset();
      hfOn = true;
      lcdNotice("Fit harmonic", "MULAI: putar >=2x");
      Serial.println("HF mulai");
    } else if (v == 0) {
      hfOn = false;
      lcdNotice("Fit harmonic", "BERHENTI");
      Serial.println("HF berhenti");
    } else {
      lcdNotice("hf= DITOLAK", "Isi 0 atau 1");
    }
  }

  // [HC-CMD] koefisien dari web: "hc=<c0>,<c1>,<c2>" (derajat, c0 = selisih dari HDG_C0)
  if (strncmp(m, "hc=", 3) == 0) {
    float a, b, c;
    if (sscanf(m + 3, "%f,%f,%f", &a, &b, &c) == 3 &&
        fabsf(a) <= 30.0f && fabsf(b) <= 90.0f && fabsf(c) <= 90.0f) {
      hdgC0 = HDG_C0 + a;
      hdgC1 = b;
      hdgC2 = c;
      if (calibrated) heading = boatHeading();   // snap, C0 selalu dipakai
      lcdNotice("Koefisien diterima", "Kirim hm=1 utk pakai");
      Serial.print("HDG_COEF -> ");
      Serial.print(a, 2);
      Serial.print(",");
      Serial.print(b, 2);
      Serial.print(",");
      Serial.println(c, 2);
    } else {
      lcdNotice("hc= DITOLAK", "Format/rentang salah");
    }
  }
}

bool initModem() {
  for (int i = 1; i <= 15; i++) {
    char buf[21];
    snprintf(buf, sizeof(buf), "Tunggu AT %d/15", i);
    tampilBoot("Init modem...", buf);
    if (modem.testAT(3000)) {
      modem.init();
      return true;
    }
  }
  return false;
}

bool connectNetwork() {
  for (int i = 1; i <= 3; i++) {
    char buf[21];
    snprintf(buf, sizeof(buf), "Percobaan %d/3", i);
    tampilBoot("Cari jaringan...", buf);
    if (modem.waitForNetwork(40000L)) return true;
  }
  return false;
}

bool connectGprs() {
  for (int i = 1; i <= 5; i++) {
    char buf[21];
    snprintf(buf, sizeof(buf), "Percobaan %d/5", i);
    tampilBoot("Konek data...", buf);
    if (modem.gprsConnect(apn)) return true;
    delay(3000);
  }
  return false;
}

bool connectMqtt() {
  String id = "teensy-" + String(deviceId) + "-" + String((unsigned long)(millis() & 0xFFFF));
  if (!mqtt.connect(id.c_str())) return false;
  mqtt.subscribe(topicSub);
  return true;
}

bool setupGsm() {
  SerialAT.addMemoryForRead(gsmRx, sizeof(gsmRx));
  SerialAT.begin(GSM_BAUD);
  delay(1000);

  if (!initModem()) {
    Serial.println("Modem gagal");
    tampilBoot("Modem GAGAL", "Lanjut tanpa GSM");
    delay(2000);
    return false;
  }
  Serial.println(modem.getModemInfo());

  bool simOk = (modem.getSimStatus() == 1);
  Serial.println(simOk ? "SIM READY" : "SIM TIDAK TERBACA");
  tampilBoot("Modem OK", simOk ? "SIM: READY" : "SIM: TIDAK TERBACA");
  delay(1000);

  if (!connectNetwork()) {
    Serial.println("Network gagal");
    tampilBoot("Network GAGAL", "Lanjut tanpa GSM");
    delay(2000);
    return false;
  }
  Serial.print("Operator: ");
  Serial.println(modem.getOperator());
  tampilBoot("Network OK", modem.getOperator().c_str());
  delay(1000);

  if (!connectGprs()) {
    Serial.println("GPRS gagal");
    tampilBoot("GPRS GAGAL", "Lanjut tanpa GSM");
    delay(2000);
    return false;
  }
  IPAddress ip = modem.localIP();
  char ipStr[21];
  snprintf(ipStr, sizeof(ipStr), "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
  Serial.print("IP: ");
  Serial.println(ipStr);
  tampilBoot("GPRS OK", ipStr);
  delay(1000);

  gprsOk = true;
  csq = (int)modem.getSignalQuality();

  mqtt.setServer(broker, port);
  mqtt.setCallback(onMessage);
  mqtt.setBufferSize(1100);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(3);
  return true;
}

void checkModem() {
  csq = (int)modem.getSignalQuality();
  gprsOk = modem.isGprsConnected();
  if (!gprsOk) {
    Serial.println("GPRS putus, reconnect...");
    gprsOk = modem.gprsConnect(apn);
  }
}

void publishData() {
  bool gOk = gps.location.isValid();
  double glat = gOk ? gps.location.lat() : 0.0;
  double glon = gOk ? gps.location.lng() : 0.0;
  unsigned sats = gps.satellites.isValid() ? (unsigned)gps.satellites.value() : 0;
  float hd = gps.hdop.isValid() ? (float)gps.hdop.hdop() : 0.0f;

  float eD = -1.0f, eP = -1.0f;
  if (drPure.init && gOk) {
    eD = (float)haversine(glat, glon, drGps.lat, drGps.lon);
    eP = (float)haversine(glat, glon, drPure.lat, drPure.lon);
  }

  Pos pp = getPos();

  char msg[900];   // [HF-CMD] dari 760, field hm/hc/hf menambah ~250 byte
  int n = snprintf(msg, sizeof(msg),
    "{\"sid\":\"%s\",\"device_id\":\"%s\",\"time_s\":%lu,"
    "\"lat\":%.6f,\"lon\":%.6f,\"pos_src\":\"%s\",\"pos_ok\":%d,"
    "\"gps_valid\":%d,\"gps_lat\":%.6f,\"gps_lon\":%.6f,"
    "\"dr_active\":%d,\"dr_lat\":%.6f,\"dr_lon\":%.6f,"
    "\"drp_lat\":%.6f,\"drp_lon\":%.6f,"
    "\"err_dr\":%.2f,\"err_drp\":%.2f,"
    "\"heading\":%.1f,\"v\":%.2f,\"still\":%d,"
    "\"sats\":%u,\"hdop\":%.2f,\"rssi\":%d",
    sessionId, deviceId, (unsigned long)(millis() / 1000UL),
    pp.lat, pp.lon, posName(), pp.ok ? 1 : 0,
    gOk ? 1 : 0, glat, glon,
    drPure.init ? 1 : 0, drGps.lat, drGps.lon,
    drPure.lat, drPure.lon,
    eD, eP,
    heading, lastV, still ? 1 : 0,
    sats, hd, csq);

  if (n > 0 && n < (int)sizeof(msg) - 80) {
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "ph", phFresh() ? phValue : NAN, 3);
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "temp", tempValue, 2);
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "S", sampler.distance(), 2);
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "to_next", sampler.toNext(), 2);
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "cur_n", curN, 3);
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "cur_e", curE, 3);
    // [GPS-CMD] nilai interval aktif, dipakai web sebagai konfirmasi
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "gps_corr", (float)(gpsCorrMs / 1000UL), 0);
    // [DX-CMD] jarak sampel aktif, dipakai web sebagai konfirmasi
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "dx", sampleDx, 1);
    // [HM-CMD] heading harmonic aktif (1/0), dipakai web sebagai konfirmasi
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hm", hdgHarm ? 1.0f : 0.0f, 0);
    // [HC-CMD] koefisien aktif (c0 = selisih dari HDG_C0), dipakai web sebagai konfirmasi
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hc0", hdgC0 - HDG_C0, 2);
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hc1", hdgC1, 2);
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hc2", hdgC2, 2);
    // [HF-CMD] status dan hasil fit harmonic (hasil dikirim kalau sudah ada sampel)
    n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf", hfOn ? 1.0f : 0.0f, 0);
    if (hfN > 0) {
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_n", (float)hfN, 0);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_cov", (float)hfCov(), 0);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_c0", hfC0, 2);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_c1", hfC1, 2);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_c2", hfC2, 2);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_r0", hfRmsRaw, 2);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_rc", hfRmsCur, 2);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_rf", hfRmsFit, 2);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_ok", hfReady ? 1.0f : 0.0f, 0);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_turn", (float)(hfTurn / 360.0), 1);
      n += asamp::jsonNum(msg + n, sizeof(msg) - n, "hf_stab", (float)hfStable, 0);
    }
  }

#if MQTT_SEND_RAW
  if (n > 0 && n < (int)sizeof(msg)) {
    n += snprintf(msg + n, sizeof(msg) - n,
      ",\"ax\":%.4f,\"ay\":%.4f,\"az\":%.4f"
      ",\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f"
      ",\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f",
      ax, ay, az, gx, gy, gz, rollD, pitchD, yawD);
  }
#endif
  if (n > 0 && n < (int)sizeof(msg) - 2) {
    msg[n++] = '}';
    msg[n] = '\0';
  }

  bool ok = mqtt.publish(topicPub, msg);
  if (ok) {
    sentOk++;
    Serial.print("TERKIRIM: ");
  } else {
    sentFail++;
    Serial.print("GAGAL KIRIM state=");
    Serial.print(mqtt.state());
    Serial.print(" ");
  }
  Serial.println(msg);
}

void publishSamples() {
  if (qCount == 0) return;
  if (mqtt.publish(topicSamp, qBuf[qTail])) {
    qTail = (qTail + 1) % QCAP;
    qCount--;
    sampSentOk++;
  }
}

void publishRaw() {
  if (rawLen == 0) return;
  size_t sent = 0;
  int chunks = 0;
  while (sent < rawLen && chunks < 3) {
    size_t end = sent + RAW_CHUNK;
    if (end >= rawLen) end = rawLen;
    else {
      while (end > sent && rawBuf[end - 1] != '\n') end--;
      if (end == sent) break;
    }
    if (!mqtt.publish(topicRaw, (const uint8_t *)(rawBuf + sent), (unsigned int)(end - sent))) break;
    sent = end;
    rawSentOk++;
    chunks++;
  }
  if (sent > 0) {
    memmove(rawBuf, rawBuf + sent, rawLen - sent);
    rawLen -= sent;
  }
}

void gsmTask() {
  uint32_t now = millis();

  if (now - lastCheck >= 15000UL) {
    lastCheck = now;
    checkModem();
  }
  if (!gprsOk) return;

  if (!mqtt.connected()) {
    if (now - lastMqttTry < MQTT_RETRY_MS) return;
    lastMqttTry = now;
    Serial.println("MQTT connect...");
    if (connectMqtt()) Serial.println("MQTT OK");
    else {
      Serial.print("MQTT gagal, state=");
      Serial.println(mqtt.state());
      return;
    }
  }

  mqtt.loop();

  publishSamples();

  if (now - lastPub >= MQTT_PERIOD_MS) {
    lastPub = now;
    publishData();
  }

  if (now - lastRawMs >= RAW_BATCH_MS) {
    lastRawMs = now;
    publishRaw();
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  analogReadResolution(12);

  Wire2.setSDA(LCD_SDA);
  Wire2.setSCL(LCD_SCL);
  Wire2.begin();
  Wire2.setClock(400000);
  lcd.begin(20, 4, Wire2);
  lcd.setBacklight(255);
  lcd.clear();
  tampilBoot("Mulai...");

  samplerCfg.dx = SAMPLE_DISTANCE;
  samplerCfg.db = WINDOW_HALF;
  samplerCfg.eps_v = EPS_V;
  samplerCfg.v_still = V_STILL;
  samplerCfg.still_n = STILL_N;
  samplerCfg.dt_max = DT_MAX;
  sampler.begin(rowBuf, ROW_CAP, samplerCfg);

  loadTempOffset();
  PH_SERIAL.addMemoryForRead(phRx, sizeof(phRx));
  PH_SERIAL.begin(PH_BAUD);
  ezoSend("C,1");

  GPS_SERIAL.addMemoryForRead(gpsRx, sizeof(gpsRx));
  GPS_SERIAL.begin(GPS_BAUD);

  delay(3000);
  gsmUp = setupGsm();
  lastCheck = millis();
  lastMqttTry = millis() - MQTT_RETRY_MS;

  GPS_SERIAL.clear();

  IMU_SERIAL.addMemoryForRead(imuRx, sizeof(imuRx));
  IMU_SERIAL.begin(IMU_BAUD);

  lcd.clear();
  printLine(0, "DR logger");
  printLine(1, "Diam 3 detik...");
  Serial.println("Diam 3 detik untuk kalibrasi");
}

void loop() {
  readCmd();
  readGPS();
  readIMU();
  pollPh();
  pollTemp();
  samplerTask();

  if (gsmUp) gsmTask();

  if (millis() - lastLcdMs >= LCD_PERIOD_MS) {
    lastLcdMs = millis();
    updateLCD();
  }
}