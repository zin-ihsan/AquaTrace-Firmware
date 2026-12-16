#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_PCF8574.h>
#include "common/pins.h"

#define TINY_GSM_MODEM_SIM7600
#define TINY_GSM_RX_BUFFER 1024
#define SerialAT GSM_SERIAL
#include <TinyGsmClient.h>
#include <PubSubClient.h>

const char apn[] = "indosatgprs";
const char broker[] = "broker.hivemq.com";
const int port = 1883;
const char topicPub[] = "adzin/teensy7600/pub";
const char topicSub[] = "adzin/teensy7600/sub";
const char sessionId[] = "s1";
const char deviceId[] = "usv-teensy";

TinyGsm modem(SerialAT);
TinyGsmClient gsmClient(modem);
PubSubClient mqtt(gsmClient);
LiquidCrystal_PCF8574 lcd(LCD_ADDR);

unsigned long lastPub = 0;
unsigned long lastStatus = 0;
unsigned long lastLcd = 0;
unsigned long lastCheck = 0;
uint32_t sentOk = 0;
uint32_t sentFail = 0;
int csq = 0;
bool gprsOk = false;

void printLine(uint8_t row, const char *text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void tampilBoot(const char *a, const char *b = "") {
  printLine(0, "== GSM MQTT ==");
  printLine(1, a);
  printLine(2, b);
  printLine(3, "");
}

void updateLcd() {
  char line[21];
  snprintf(line, sizeof(line), "MQTT:%s CSQ:%d",
           mqtt.connected() ? "OK " : "PUTUS", csq);
  printLine(0, line);

  printLine(1, gprsOk ? "GPRS: OK" : "GPRS: PUTUS");

  snprintf(line, sizeof(line), "Kirim OK : %lu", (unsigned long)sentOk);
  printLine(2, line);

  snprintf(line, sizeof(line), "Gagal    : %lu", (unsigned long)sentFail);
  printLine(3, line);
}

void onMessage(char* topic, byte* payload, unsigned int len) {
  Serial.print("RX [");
  Serial.print(topic);
  Serial.print("]: ");
  for (unsigned int i = 0; i < len; i++) Serial.print((char)payload[i]);
  Serial.println();
}

bool connectMqtt() {
  String id = "teensy-" + String(deviceId);
  if (!mqtt.connect(id.c_str())) return false;
  mqtt.subscribe(topicSub);
  return true;
}

void printStatus() {
  Serial.println("---- STATUS ----");
  Serial.print("GPRS    : ");
  Serial.println(gprsOk ? "OK" : "PUTUS");
  Serial.print("CSQ     : ");
  Serial.println(csq);
  Serial.print("MQTT    : ");
  Serial.println(mqtt.connected() ? "TERHUBUNG" : "PUTUS");
  Serial.print("Terkirim: ");
  Serial.print(sentOk);
  Serial.print(" | Gagal: ");
  Serial.println(sentFail);
  Serial.println("----------------");
}

void checkModem() {
  csq = (int)modem.getSignalQuality();
  gprsOk = modem.isGprsConnected();
  if (!gprsOk) {
    Serial.println("GPRS putus, reconnect...");
    printLine(1, "GPRS reconnect...");
    gprsOk = modem.gprsConnect(apn);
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
  for (int i = 1; i <= 5; i++) {
    char buf[21];
    snprintf(buf, sizeof(buf), "Percobaan %d/5", i);
    tampilBoot("Cari jaringan...", buf);
    if (modem.waitForNetwork(60000L)) return true;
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

void setup() {
  Serial.begin(115200);

  Wire2.setSDA(LCD_SDA);
  Wire2.setSCL(LCD_SCL);
  Wire2.begin();
  lcd.begin(20, 4, Wire2);
  lcd.setBacklight(255);
  lcd.clear();
  tampilBoot("Mulai...");

  delay(3000);
  SerialAT.begin(GSM_BAUD);
  delay(1000);

  Serial.println("Init modem...");
  if (!initModem()) {
    Serial.println("Modem gagal");
    tampilBoot("Modem GAGAL", "Cek daya/TX/RX");
    while (true) delay(1000);
  }
  Serial.println(modem.getModemInfo());

  Serial.print("SIM: ");
  bool simOk = (modem.getSimStatus() == 1);
  Serial.println(simOk ? "READY" : "TIDAK TERBACA");
  tampilBoot("Modem OK", simOk ? "SIM: READY" : "SIM: TIDAK TERBACA");
  delay(1000);

  Serial.println("Cari jaringan...");
  if (!connectNetwork()) {
    Serial.println("Network gagal");
    tampilBoot("Network GAGAL", "Cek SIM/sinyal");
    while (true) delay(1000);
  }
  Serial.print("Operator: ");
  Serial.println(modem.getOperator());
  Serial.print("CSQ: ");
  Serial.println(modem.getSignalQuality());
  tampilBoot("Network OK", modem.getOperator().c_str());
  delay(1000);

  Serial.print("Konek data, APN ");
  Serial.println(apn);
  if (!connectGprs()) {
    Serial.println("GPRS gagal");
    tampilBoot("GPRS GAGAL", "Cek APN/kuota");
    while (true) delay(1000);
  }
  Serial.print("IP: ");
  Serial.println(modem.localIP());
  IPAddress ip = modem.localIP();
  char ipStr[16];
  snprintf(ipStr, sizeof(ipStr), "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
  tampilBoot("GPRS OK", ipStr);
  delay(1000);

  gprsOk = true;
  csq = (int)modem.getSignalQuality();
  lastCheck = millis();

  mqtt.setServer(broker, port);
  mqtt.setCallback(onMessage);
  mqtt.setBufferSize(512);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(10);
}

void loop() {
  if (millis() - lastCheck > 10000) {
    lastCheck = millis();
    checkModem();
  }

  if (!gprsOk) {
    delay(1000);
    return;
  }

  if (!mqtt.connected()) {
    Serial.println("MQTT connect...");
    printLine(0, "MQTT connect...");
    if (connectMqtt()) {
      Serial.println("MQTT OK");
    } else {
      Serial.print("MQTT gagal, state=");
      Serial.println(mqtt.state());
      char line[21];
      snprintf(line, sizeof(line), "MQTT gagal st=%d", mqtt.state());
      printLine(0, line);
      delay(5000);
      return;
    }
  }

  mqtt.loop();

  if (millis() - lastPub > 1000) {
    lastPub = millis();
    double t = millis() / 1000.0;
    double temp = 28.5 + 1.5 * sin(t / 20.0);
    double ph = 7.1 + 0.4 * sin(t / 30.0);
    double lat = -6.9175 + 0.0005 * sin(t / 40.0);
    double lon = 107.6191 + 0.0005 * cos(t / 40.0);
    double bat = 4.1 - 0.0001 * t;
    int sats = 7 + (int)t % 3;
    char msg[320];
    snprintf(msg, sizeof(msg),
      "{\"sid\":\"%s\",\"device_id\":\"%s\",\"time_s\":%lu,"
      "\"gps_lat\":%.6f,\"gps_lon\":%.6f,"
      "\"dr_lat\":%.6f,\"dr_lon\":%.6f,"
      "\"temp\":%.2f,\"ph\":%.2f,"
      "\"battery_v\":%.2f,\"rssi\":%d,\"sats\":%d}",
      sessionId, deviceId, (unsigned long)t,
      lat, lon, lat, lon,
      temp, ph, bat, csq, sats);
    bool ok = mqtt.publish(topicPub, msg);
    if (ok) sentOk++;
    else sentFail++;
    Serial.print(ok ? "TERKIRIM: " : "GAGAL KIRIM: ");
    Serial.println(msg);
  }

  if (millis() - lastLcd > 1000) {
    lastLcd = millis();
    updateLcd();
  }

  if (millis() - lastStatus > 30000) {
    lastStatus = millis();
    printStatus();
  }
}