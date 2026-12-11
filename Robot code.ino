/*
 * ESP32 Smart Robot — JSON API (Station Mode)
 * Battery: 3× 3.7V Li-ion (11.1V nominal)
 * Speed:   default 85, range 50–200 (PWM clamped for the 11.1V pack)
 *
 * Safety / resilience:
 *  - HEARTBEAT_TIMEOUT 800ms  → stop if no dashboard request in 0.8s
 *  - Wi-Fi watchdog reconnects with backoff
 *  - Robot boots DISARMED — only /start arms it
 *  - Stall detection stops forward motion if blocked
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <DHT.h>
#include <LiquidCrystal_PCF8574.h>
#include <esp_wifi.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

const char* WIFI_SSID     = "Airtel_sahi_0849";
const char* WIFI_PASSWORD = "air99772";

WebServer server(80);

// ---------- Pins ----------
#define DHT_PIN   4
#define DHT_TYPE  DHT11
#define TRIG_PIN  5
#define ECHO_PIN  18
#define IN1 26
#define IN2 27
#define IN3 14
#define IN4 13
#define ENA 25
#define ENB 33
#define MPU_SDA 21
#define MPU_SCL 22
#define LCD_SDA 16
#define LCD_SCL 17

#define CH_A 0
#define CH_B 1

#define MPU_ADDR          0x68
#define REG_PWR_MGMT_1    0x6B
#define REG_ACCEL_XOUT_H  0x3B
#define REG_WHO_AM_I      0x75

// ---------- Speed limits (11.1V battery) ----------
const int   SPEED_MIN               = 50;
const int   SPEED_MAX               = 200;
const int   SPEED_DEFAULT           = 85;

// ---------- Safety ----------
const unsigned long COMMAND_TIMEOUT    = 500;   // no fresh cmd → stop
const unsigned long HEARTBEAT_TIMEOUT  = 800;   // no HTTP request at all → stop
const float AUTO_OBSTACLE_CM           = 25.0f;
const float MANUAL_OBSTACLE_CM         = 15.0f;

// ---------- Objects ----------
DHT dht(DHT_PIN, DHT_TYPE);
TwoWire lcdWire = TwoWire(1);
LiquidCrystal_PCF8574 lcd(0x27);

// ---------- State ----------
float temperature = 0, humidity = 0;
float ax = 0, ay = 0, az = 0;
float rawAx = 0, rawAy = 0, rawAz = 0;
float ax_offset = 0, ay_offset = 0;
float accelerationMagnitude = 0;
float distanceCm = -1;
float currentYaw = 0;

bool   mpuOK           = false;
bool   lcdOK           = false;
bool   clientConnected = false;
bool   automaticMode   = false;
bool   serverReady     = false;
bool   robotStarted    = false;
int    motorSpeed      = SPEED_DEFAULT;
String manualDirection = "S";
String currentIP       = "0.0.0.0";

unsigned long lastSensorRead    = 0;
unsigned long lastLCDUpdate     = 0;
unsigned long lastDistanceRead  = 0;
unsigned long lastCommandAt     = 0;
unsigned long lastHeartbeatAt   = 0;   // <-- NEW
unsigned long lastIPFlash       = 0;
unsigned long ipFlashStart      = 0;
bool          ipFlashActive     = false;

// Wi-Fi watchdog
unsigned long lastWifiCheck   = 0;
unsigned long wifiReconnectAt = 0;
uint32_t      wifiReconnects  = 0;

enum AutoState { DRIVE_FWD, LOOK_LEFT, LOOK_RIGHT, TURNING };
AutoState autoState = DRIVE_FWD;
float targetYaw = 0;
unsigned long autoStateTimer = 0;

// =============================================================
//  MPU
// =============================================================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}
bool mpuReadBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t received = Wire.requestFrom((uint8_t)MPU_ADDR, len, (uint8_t)true);
  if (received != len) { while (Wire.available()) Wire.read(); return false; }
  for (uint8_t i = 0; i < len; i++) {
    if (!Wire.available()) return false;
    buf[i] = Wire.read();
  }
  return true;
}
int16_t be16(uint8_t hi, uint8_t lo) { return (int16_t)((hi << 8) | lo); }

bool initMPU() {
  uint8_t id = 0;
  if (!mpuReadBytes(REG_WHO_AM_I, &id, 1)) return false;
  if (id != 0x68 && id != 0x70 && id != 0x74) return false;
  mpuWrite(REG_PWR_MGMT_1, 0x00);
  delay(100);
  return true;
}

void calibrateMPU() {
  if (!mpuOK) return;
  if (lcdOK) {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print("Calibrating...");
    lcd.setCursor(0, 1); lcd.print("KEEP STILL!");
  }
  Serial.println("Calibrating MPU6050. Keep robot still!");
  float sumX = 0, sumY = 0;
  int samples = 200;
  for (int i = 0; i < samples; i++) {
    uint8_t buf[14];
    if (mpuReadBytes(REG_ACCEL_XOUT_H, buf, 14)) {
      sumX += (be16(buf[0], buf[1]) / 16384.0) * 9.80665f;
      sumY += (be16(buf[2], buf[3]) / 16384.0) * 9.80665f;
    }
    delay(10);
  }
  ax_offset = sumX / samples;
  ay_offset = sumY / samples;
  Serial.print("Offsets -> X: "); Serial.print(ax_offset, 2);
  Serial.print(" Y: "); Serial.println(ay_offset, 2);
  if (lcdOK) {
    lcd.clear(); lcd.setCursor(0, 0); lcd.print("Calibrated!");
    delay(1000);
  }
}

bool readMPU() {
  uint8_t buf[14];
  if (!mpuReadBytes(REG_ACCEL_XOUT_H, buf, 14)) return false;
  rawAx = ((be16(buf[0], buf[1]) / 16384.0) * 9.80665f) - ax_offset;
  rawAy = ((be16(buf[2], buf[3]) / 16384.0) * 9.80665f) - ay_offset;
  rawAz = (be16(buf[4], buf[5]) / 16384.0) * 9.80665f;
  ax = rawAx; ay = rawAy; az = rawAz;
  accelerationMagnitude = sqrt(ax*ax + ay*ay + az*az);
  currentYaw = atan2(rawAy, rawAx) * 180.0 / PI;
  return true;
}

// =============================================================
//  Motors
// =============================================================
void applySpeed() {
  int s = constrain(motorSpeed, SPEED_MIN, SPEED_MAX);
  ledcWrite(CH_A, s);
  ledcWrite(CH_B, s);
}
void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  ledcWrite(CH_A, 0); ledcWrite(CH_B, 0);
}
void forward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  applySpeed();
}
void backward() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  applySpeed();
}
void turnLeft() {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  applySpeed();
}
void turnRight() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  applySpeed();
}

// =============================================================
//  Sensors
// =============================================================
float readDistance() {
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  if (duration == 0) return -1;
  return duration * 0.0343f / 2.0f;
}

void readSensors() {
  unsigned long now = millis();
  if (now - lastSensorRead >= 2000) {
    lastSensorRead = now;
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) temperature = t;
    if (!isnan(h)) humidity    = h;
  }
  if (now - lastDistanceRead >= 50) {
    lastDistanceRead = now;
    distanceCm = readDistance();
  }
  if (mpuOK) readMPU();
}

// =============================================================
//  JSON helpers
// =============================================================
static char jsonBuf[768];
void sendJson(int code, const char* body) {
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Connection",    "keep-alive");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(code, "application/json", body);
  server.client().setNoDelay(true);
  lastHeartbeatAt = millis();             // <-- refresh heartbeat on every send
}

// =============================================================
//  Endpoints
// =============================================================
void handleData() {
  clientConnected = true;
  char tStr[16], hStr[16], dStr[16];
  if (isnan(temperature)) strcpy(tStr, "null"); else snprintf(tStr, sizeof(tStr), "%.1f", temperature);
  if (isnan(humidity))    strcpy(hStr, "null"); else snprintf(hStr, sizeof(hStr), "%.1f", humidity);
  if (distanceCm < 0)     strcpy(dStr, "null"); else snprintf(dStr, sizeof(dStr), "%.1f", distanceCm);

  snprintf(jsonBuf, sizeof(jsonBuf),
    "{\"ip\":\"%s\",\"ssid\":\"%s\",\"mode\":\"%s\",\"started\":%s,\"speed\":%d,"
    "\"speed_min\":%d,\"speed_max\":%d,"
    "\"rssi\":%d,\"reconnects\":%u,"
    "\"temperature\":%s,\"humidity\":%s,"
    "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"magnitude\":%.2f,"
    "\"distance\":%s,\"dir\":\"%s\"}",
    currentIP.c_str(), WiFi.SSID().c_str(),
    automaticMode ? "AUTO" : "MANUAL",
    robotStarted ? "true" : "false",
    motorSpeed, SPEED_MIN, SPEED_MAX,
    WiFi.RSSI(), (unsigned)wifiReconnects,
    tStr, hStr, ax, ay, az, accelerationMagnitude, dStr,
    manualDirection.c_str());
  sendJson(200, jsonBuf);
}

void handleIP() {
  clientConnected = true;
  snprintf(jsonBuf, sizeof(jsonBuf),
    "{\"ip\":\"%s\",\"ssid\":\"%s\"}", currentIP.c_str(), WiFi.SSID().c_str());
  sendJson(200, jsonBuf);
}

void handleMode() {
  if (!server.hasArg("m")) { sendJson(400, "{\"error\":\"Missing mode\"}"); return; }
  String m = server.arg("m"); m.toUpperCase();
  if (m == "AUTO") {
    automaticMode = true; manualDirection = "S"; autoState = DRIVE_FWD; stopMotors();
  } else if (m == "MANUAL") {
    automaticMode = false; manualDirection = "S"; stopMotors();
  } else { sendJson(400, "{\"error\":\"Invalid mode\"}"); return; }
  snprintf(jsonBuf, sizeof(jsonBuf), "{\"ok\":true,\"mode\":\"%s\"}",
           automaticMode ? "AUTO" : "MANUAL");
  sendJson(200, jsonBuf);
}

void handleSpeed() {
  if (!server.hasArg("v")) { sendJson(400, "{\"error\":\"Missing v\"}"); return; }
  int v = server.arg("v").toInt();
  v = constrain(v, SPEED_MIN, SPEED_MAX);
  motorSpeed = v;
  snprintf(jsonBuf, sizeof(jsonBuf), "{\"ok\":true,\"speed\":%d}", motorSpeed);
  sendJson(200, jsonBuf);
}

void handleStart() {
  robotStarted = true;
  clientConnected = true;
  manualDirection = "S";
  stopMotors();
  lastCommandAt   = millis();     // <-- so first heartbeat is fresh
  sendJson(200, "{\"ok\":true,\"started\":true}");
}

void handleStop() {
  robotStarted = false;
  manualDirection = "S";
  stopMotors();
  sendJson(200, "{\"ok\":true,\"started\":false}");
}

void handleCommand() {
  if (!server.hasArg("d")) { sendJson(400, "{\"error\":\"Missing direction\"}"); return; }
  String d = server.arg("d"); d.toUpperCase();
  if (d != "F" && d != "B" && d != "L" && d != "R" && d != "S") {
    sendJson(400, "{\"error\":\"Invalid direction\"}"); return;
  }
  if (!robotStarted && d != "S") {
    sendJson(409, "{\"error\":\"Press START first\"}"); return;
  }
  if (automaticMode && d != "S") {
    sendJson(409, "{\"error\":\"Switch to MANUAL first\"}"); return;
  }
  manualDirection = d;
  lastCommandAt   = millis();
  clientConnected = true;
  snprintf(jsonBuf, sizeof(jsonBuf), "{\"ok\":true,\"dir\":\"%s\"}", d.c_str());
  sendJson(200, jsonBuf);
}

void handlePing() { sendJson(200, "{\"ok\":true}"); }

void handleRoot() {
  String html = "<html><body style='background:#101827;color:#f3f6fc;font-family:Arial;padding:30px'>";
  html += "<h1>Smart Robot API</h1>";
  html += "<p>IP: <b>" + currentIP + "</b></p>";
  html += "<p>RSSI: " + String(WiFi.RSSI()) + " dBm | Reconnects: " + String(wifiReconnects) + "</p>";
  html += "<p>Speed: " + String(motorSpeed) + " (range " + String(SPEED_MIN) +
          "–" + String(SPEED_MAX) + ")</p>";
  html += "<p>Mode: " + String(automaticMode ? "AUTO" : "MANUAL") +
          " | Started: " + String(robotStarted ? "YES" : "NO") +
          " | Dir: " + manualDirection + "</p>";
  html += "</body></html>";
  server.sendHeader("Connection", "keep-alive");
  server.send(200, "text/html", html);
  lastHeartbeatAt = millis();
}

// =============================================================
//  LCD
// =============================================================
void showIPScreen() {
  if (!lcdOK) return;
  lcd.clear();
  if (WiFi.status() != WL_CONNECTED) {
    lcd.setCursor(0, 0); lcd.print("NO WIFI");
    lcd.setCursor(0, 1); lcd.print("reconnecting...");
  } else {
    lcd.setCursor(0, 0); lcd.print("WiFi:"); lcd.print(WiFi.SSID());
    lcd.setCursor(0, 1); lcd.print("IP:");   lcd.print(currentIP);
  }
}

void updateLCD() {
  if (!lcdOK) return;
  unsigned long now = millis();
  if (!clientConnected) {
    if (!ipFlashActive && (now - lastIPFlash >= 6000)) {
      ipFlashActive = true; ipFlashStart = now; showIPScreen();
    }
    if (ipFlashActive) {
      if (now - ipFlashStart >= 2000) { ipFlashActive = false; lastIPFlash = now; }
      return;
    }
  }
  if (now - lastLCDUpdate < 1500) return;
  lastLCDUpdate = now;
  lcd.clear();
  if (!clientConnected) { showIPScreen(); return; }
  lcd.setCursor(0, 0);
  lcd.print("T:"); lcd.print(temperature, 1);
  lcd.print("C H:"); lcd.print(humidity, 0); lcd.print("%");
  lcd.setCursor(0, 1);
  lcd.print(automaticMode ? "AUTO" : "MAN ");
  lcd.print(robotStarted ? " ON " : " OFF");
  lcd.print(" S:"); lcd.print(motorSpeed);
  lcd.print(" "); lcd.print(manualDirection);
}

// =============================================================
//  Wi-Fi
// =============================================================
void hardenWiFi() {
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  esp_wifi_set_ps(WIFI_PS_NONE);
}

void startWiFi() {
  hardenWiFi();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(200);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {
    delay(500); Serial.print("."); tries++;
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    currentIP = WiFi.localIP().toString();
    Serial.print("IP: "); Serial.println(currentIP);
    Serial.print("RSSI: "); Serial.println(WiFi.RSSI());
  } else {
    Serial.println("Wi-Fi Failed. Retrying in background.");
    currentIP = "0.0.0.0";
  }
}

void wifiWatchdog() {
  unsigned long now = millis();
  if (now - lastWifiCheck < 3000) return;
  lastWifiCheck = now;
  if (WiFi.status() != WL_CONNECTED) {
    if (now - wifiReconnectAt > 3000) {
      wifiReconnectAt = now;
      wifiReconnects++;
      Serial.print("[wifi] reconnect #"); Serial.println(wifiReconnects);
      WiFi.disconnect(); delay(50);
      WiFi.mode(WIFI_STA);
      hardenWiFi();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      if (wifiReconnects % 20 == 0) {
        Serial.println("[wifi] hard restart");
        WiFi.mode(WIFI_OFF); delay(1000);
        WiFi.mode(WIFI_STA); hardenWiFi();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      }
    }
  } else {
    currentIP = WiFi.localIP().toString();
  }
}

void startServer() {
  server.on("/",       handleRoot);
  server.on("/data",   handleData);
  server.on("/ip",     handleIP);
  server.on("/mode",   handleMode);
  server.on("/speed",  handleSpeed);
  server.on("/start",  handleStart);
  server.on("/stop",   handleStop);
  server.on("/cmd",    handleCommand);
  server.on("/ping",   handlePing);
  server.enableCORS(true);
  server.begin();
  serverReady = true;
}

// =============================================================
//  Auto Mode
// =============================================================
void runAutoMode() {
  if (!robotStarted) { stopMotors(); return; }
  unsigned long now = millis();
  switch (autoState) {
    case DRIVE_FWD:
      if (distanceCm > 0 && distanceCm < AUTO_OBSTACLE_CM) {
        stopMotors(); autoState = LOOK_RIGHT; autoStateTimer = now;
      } else forward();
      break;
    case LOOK_RIGHT:
      turnRight();
      if (now - autoStateTimer > 500) {
        stopMotors(); delay(100);
        if (readDistance() > AUTO_OBSTACLE_CM) {
          targetYaw = currentYaw - 90; autoState = TURNING; autoStateTimer = now;
        } else { autoState = LOOK_LEFT; autoStateTimer = now; }
      }
      break;
    case LOOK_LEFT:
      turnLeft();
      if (now - autoStateTimer > 1000) {
        stopMotors(); delay(100);
        if (readDistance() > AUTO_OBSTACLE_CM) {
          targetYaw = currentYaw + 90; autoState = TURNING; autoStateTimer = now;
        } else { backward(); delay(500); stopMotors(); autoState = DRIVE_FWD; }
      }
      break;
    case TURNING:
      {
        float error = targetYaw - currentYaw;
        while (error > 180) error -= 360;
        while (error < -180) error += 360;
        if (abs(error) < 15.0) { stopMotors(); autoState = DRIVE_FWD; }
        else if (error > 0) turnRight();
        else turnLeft();
      }
      break;
  }
}

// =============================================================
//  Setup / Loop
// =============================================================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(400);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);

  ledcSetup(CH_A, 1000, 8);
  ledcSetup(CH_B, 1000, 8);
  ledcAttachPin(ENA, CH_A);
  ledcAttachPin(ENB, CH_B);
  stopMotors();

  Wire.begin(MPU_SDA, MPU_SCL);
  delay(50);
  mpuOK = initMPU();

  lcdWire.begin(LCD_SDA, LCD_SCL);
  delay(50);
  lcd.begin(16, 2, lcdWire);
  lcd.setBacklight(255);
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Smart Robot");
  lcd.setCursor(0, 1); lcd.print("Starting...");
  lcdOK = true;

  dht.begin();
  lastIPFlash     = millis();
  lastHeartbeatAt = millis();      // start heartbeat window
  if (mpuOK) calibrateMPU();
}

void loop() {
  static bool wifiStarted = false;
  if (!wifiStarted) {
    startWiFi();
    startServer();
    wifiStarted = true;
  }

  wifiWatchdog();
  if (serverReady) server.handleClient();
  readSensors();

  // ---------------- HEARTBEAT WATCHDOG ----------------
  // If no dashboard request for HEARTBEAT_TIMEOUT ms, stop everything.
  // This is the "auto-stop on disconnect" feature.
  bool heartbeatLost = (millis() - lastHeartbeatAt) > HEARTBEAT_TIMEOUT;
  if (heartbeatLost) {
    if (manualDirection != "S" || robotStarted) {
      // keep robotStarted true so we re-arm instantly on next /start
      manualDirection = "S";
      stopMotors();
      // force exit auto mode driving
      autoState = DRIVE_FWD;
    }
  }

  if (automaticMode) {
    if (heartbeatLost) stopMotors();
    else               runAutoMode();
  } else {
    if (!robotStarted || heartbeatLost) {
      stopMotors();
    } else {
      if (millis() - lastCommandAt > COMMAND_TIMEOUT) manualDirection = "S";

      if (manualDirection == "F" &&
          distanceCm > 0 && distanceCm < MANUAL_OBSTACLE_CM) {
        stopMotors();
        manualDirection = "S";
      }
      else if (manualDirection == "F") forward();
      else if (manualDirection == "B") backward();
      else if (manualDirection == "L") turnLeft();
      else if (manualDirection == "R") turnRight();
      else stopMotors();
    }
  }

  updateLCD();
  delay(1);
}