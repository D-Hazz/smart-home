/*
  maison_controller.ino
  ESP32 controller (DHT11, LDR, PIR), 2 lamps, Fan, Siren,
  WiFiManager provisioning + SoftAP fixed IP, SPIFFS persistence for config,
  APIs: /data, /api/update, /api/actuators, /api/history
  
  Version: 2.3.1 - Correction erreurs de compilation
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <DHT.h>
#include <ArduinoJson.h>
#include "SPIFFS.h"
#include <DNSServer.h>
#include <WiFiManager.h>
#include <time.h>

// --- System Constants ---
#define SKETCH_VERSION "2.3.1"
#define CONFIG_FILE "/config.json"
#define HISTORY_SIZE 2880
#define MEASURE_INTERVAL_MS 5000    // Réduit à 5s pour plus de réactivité
#define DEBOUNCE_MS 50
#define ACTUATOR_UPDATE_MS 100      // Mise à jour rapide des actionneurs

// --- Pin Definitions ---
#define DHTPIN 2
#define DHTTYPE DHT11

// Actuator pins (OUTPUT)
#define FAN_PIN 12
#define LAMP1_PIN 27
#define LAMP2_PIN 26
#define SIREN_PIN 25

// Sensors (INPUT)
#define LDR_PIN 35   // ADC - LDR
#define PIR_PIN 32   // Digital - PIR motion sensor

// Button (INPUT_PULLUP)
#define BUTTON_PIN 23   // Physical toggle for global 'enabled'

// --- Global Objects ---
DHT dht(DHTPIN, DHTTYPE);
WebServer server(80);
WiFiUDP udp;
IPAddress remoteIP(0, 0, 0, 0);
const uint16_t remotePort = 8888;

// --- Data Structures ---
enum Mode { AUTO_MODE, FORCE_ON, FORCE_OFF };

struct ActuatorCtrl {
  Mode mode = AUTO_MODE;
  unsigned long pulseUntilMs = 0;
  const char* key;
  int pin;              // Ajout du pin pour référence directe
  bool* statePtr;       // Pointeur vers l'état actuel
};

// runtime states (reflètent exactement les sorties) - DECLARATION AVANT USAGE
bool fanState   = false;
bool lamp1State = false;
bool lamp2State = false;
bool sirenState = false;

// Initialisation DES STRUCTURES APRÈS les variables d'état
ActuatorCtrl fanCtrl   = { .key = "fan",   .pin = FAN_PIN,   .statePtr = &fanState };
ActuatorCtrl lamp1Ctrl = { .key = "lamp1", .pin = LAMP1_PIN, .statePtr = &lamp1State };
ActuatorCtrl lamp2Ctrl = { .key = "lamp2", .pin = LAMP2_PIN, .statePtr = &lamp2State };
ActuatorCtrl sirenCtrl = { .key = "siren", .pin = SIREN_PIN, .statePtr = &sirenState };

ActuatorCtrl* allControls[] = { &fanCtrl, &lamp1Ctrl, &lamp2Ctrl, &sirenCtrl };

// global enable (persisté)
bool enabled = true;

// alarme armée (persisté)
bool alarmArmed = false;

// Thresholds structure (persisted)
struct Thresholds {
  float thTempMin = 20.0;
  float thTempMax = 27.0;
  float thHumMin  = 30.0;
  float thHumMax  = 60.0;
  int   thLightMin = 30;  // LDR : en-dessous = sombre => lampe1 auto ON
  int   thLightMax = 70;
} thresholds;

// History
struct DataPoint {
  float t;
  float h;
  int light;
  bool motion;
  unsigned long ts;
};
DataPoint history[HISTORY_SIZE];
int historyCount = 0;

// Dernières valeurs capteurs (pour logique auto hors mesure)
float lastT = 0, lastH = 0;
int lastLight = 0;
bool lastMotion = false;
unsigned long lastSensorRead = 0;

// --- Prototypes ---
void saveConfig();
void loadConfig();
void setCors();
void handleData();
void handleHistory();
void handleApiUpdate();
void handleApiActuators();
void handleNotFound();
void sendJson(WebServer &srv, int code, const String &json);
void applyMode(ActuatorCtrl &c, const String &m);
const char* modeToStr(Mode m);
Mode strToMode(const String &s);
int readLdrPercent();
bool readPir();
void setActuatorState(int pin, bool& currentState, bool newState);
void updateAllActuators(bool force = false);  // NOUVEAU: Mise à jour immédiate
bool calculateAutoState(ActuatorCtrl &ctrl);   // NOUVEAU: Calcule état auto

// --- Setup ---
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("===== ESP32 Maison Connectee =====");
  Serial.print("Sketch version: ");
  Serial.println(SKETCH_VERSION);

  // Initialisation des broches en OUTPUT et état LOW
  pinMode(FAN_PIN, OUTPUT);   digitalWrite(FAN_PIN, LOW);
  pinMode(LAMP1_PIN, OUTPUT); digitalWrite(LAMP1_PIN, LOW);
  pinMode(LAMP2_PIN, OUTPUT); digitalWrite(LAMP2_PIN, LOW);
  pinMode(SIREN_PIN, OUTPUT); digitalWrite(SIREN_PIN, LOW);

  pinMode(PIR_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  dht.begin();

  if (!SPIFFS.begin(true)) {
    Serial.println("[SPIFFS] mount failed - formatting...");
    SPIFFS.format();
    SPIFFS.begin(true);
  }
  loadConfig();

  WiFiManager wm;
  wm.setHostname("ESP32-Maison");
  Serial.println("[WiFi] Starting WiFiManager portal if needed...");
  bool res = wm.autoConnect("ESP32-Maison-Setup", "password");
  if (res) {
    Serial.print("[WiFi] Connected STA IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("[WiFi] WiFiManager: no STA connected (AP available only).");
  }

  IPAddress apIP(192, 168, 4, 1);
  IPAddress gw(192, 168, 4, 1);
  IPAddress sn(255, 255, 255, 0);
  WiFi.softAPConfig(apIP, gw, sn);
  WiFi.softAP("ESP32-Maison-AP");
  Serial.print("[WiFi] SoftAP IP: ");
  Serial.println(apIP);

  udp.begin(remotePort);
  Serial.print("[UDP] Listening on port ");
  Serial.println(remotePort);

  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  Serial.println("[NTP] Time config requested.");

  // Routes HTTP
  server.on("/", HTTP_GET, []() {
    File f = SPIFFS.open("/index.html", "r");
    if (!f) {
      Serial.println("[HTTP] / -> index.html not found on SPIFFS");
      server.send(500, "text/plain", "index not found");
      return;
    }
    Serial.println("[HTTP] Serving /index.html");
    server.streamFile(f, "text/html");
    f.close();
  });

  server.on("/data", HTTP_GET, handleData);

  server.on("/api/update", HTTP_OPTIONS, []() {
    setCors();
    server.send(200);
  });
  server.on("/api/update", HTTP_POST, handleApiUpdate);

  server.on("/api/actuators", HTTP_OPTIONS, []() {
    setCors();
    server.send(200);
  });
  server.on("/api/actuators", HTTP_POST, handleApiActuators);

  server.on("/api/history", HTTP_GET, handleHistory);
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("[HTTP] Server started.");
  
  // Première mise à jour des actionneurs
  updateAllActuators(true);
}

// --- Main Loop ---
void loop() {
  static unsigned long lastMeasure = 0;
  static unsigned long lastActuatorUpdate = 0;
  static bool lastButtonState = HIGH;
  static unsigned long lastDebounce = 0;

  server.handleClient();

  unsigned long now = millis();

  // Bouton physique => bascule enabled
  int reading = digitalRead(BUTTON_PIN);
  if (reading != lastButtonState) lastDebounce = now;
  if ((now - lastDebounce) > DEBOUNCE_MS) {
    if (reading == LOW && lastButtonState == HIGH) {
      enabled = !enabled;
      Serial.printf("[BTN] Global enabled toggled via button -> %s\n", enabled ? "ON" : "OFF");
      saveConfig();
      updateAllActuators(true);  // Mise à jour immédiate après changement enabled
    }
  }
  lastButtonState = reading;

  // Mise à jour rapide des actionneurs (pour pulses et réactivité)
  if (now - lastActuatorUpdate >= ACTUATOR_UPDATE_MS) {
    updateAllActuators();
    lastActuatorUpdate = now;
  }

  // Mesure capteurs périodique
  if (now - lastMeasure >= MEASURE_INTERVAL_MS) {
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    int lightPercent = readLdrPercent();
    bool motion = readPir();

    if (isnan(h) || isnan(t)) {
      Serial.println("[SENSORS] DHT read error");
    } else {
      // Stockage des dernières valeurs
      lastT = t;
      lastH = h;
      lastLight = lightPercent;
      lastMotion = motion;
      lastSensorRead = now;

      DataPoint newPoint = { t, h, lightPercent, motion, now };
      if (historyCount < HISTORY_SIZE) history[historyCount++] = newPoint;
      else {
        for (int i = 1; i < HISTORY_SIZE; i++) history[i - 1] = history[i];
        history[HISTORY_SIZE - 1] = newPoint;
      }

      // Mise à jour des actionneurs avec nouvelles données
      updateAllActuators(true);

      Serial.printf("[MEASURE] t=%.1f°C, h=%.1f%%, light=%d%%, motion=%s, enabled=%s, fan=%s, lamp1=%s, lamp2=%s, siren=%s, alarmArmed=%s\n",
                    t, h, lightPercent,
                    motion ? "true" : "false",
                    enabled ? "true" : "false",
                    fanState ? "true" : "false",
                    lamp1State ? "true" : "false",
                    lamp2State ? "true" : "false",
                    sirenState ? "true" : "false",
                    alarmArmed ? "true" : "false");

      // Broadcast UDP
      char buf[256];
      snprintf(buf, sizeof(buf),
               "{\"t\":%.1f,\"h\":%.1f,\"light\":%d,\"motion\":%s,"
               "\"enabled\":%s,"
               "\"fan\":%s,\"lamp1\":%s,\"lamp2\":%s,\"siren\":%s,"
               "\"alarmArmed\":%s}",
               t, h, lightPercent,
               motion ? "true" : "false",
               enabled ? "true" : "false",
               fanState ? "true" : "false",
               lamp1State ? "true" : "false",
               lamp2State ? "true" : "false",
               sirenState ? "true" : "false",
               alarmArmed ? "true" : "false");

      if (remoteIP != IPAddress(0, 0, 0, 0)) {
        udp.beginPacket(remoteIP, remotePort);
        udp.write((uint8_t*)buf, strlen(buf));
        udp.endPacket();
      } else {
        udp.beginPacket(IPAddress(255, 255, 255, 255), remotePort);
        udp.write((uint8_t*)buf, strlen(buf));
        udp.endPacket();
      }
    }
    lastMeasure = now;
  }

  delay(1);  // Réduit pour plus de réactivité
}

// ========== NOUVELLE FONCTION: Calcule l'état automatique ==========
bool calculateAutoState(ActuatorCtrl &ctrl) {
  if (!enabled) return false;
  
  if (strcmp(ctrl.key, "fan") == 0) {
    return lastT > thresholds.thTempMax;
  }
  else if (strcmp(ctrl.key, "lamp1") == 0) {
    return lastLight < thresholds.thLightMin;
  }
  else if (strcmp(ctrl.key, "siren") == 0) {
    return alarmArmed && lastMotion;
  }
  // lamp2 n'a pas de logique auto
  return false;
}

// ========== NOUVELLE FONCTION: Mise à jour immédiate de tous les actionneurs ==========
void updateAllActuators(bool force) {
  unsigned long now = millis();
  
  for (auto *ctrl : allControls) {
    bool newState = false;
    bool shouldWrite = force;
    
    // Gestion du pulse (priorité maximale)
    if (ctrl->pulseUntilMs > 0) {
      if (now < ctrl->pulseUntilMs) {
        newState = true;  // Pulse actif = forcé ON
      } else {
        // Pulse terminé, on réinitialise
        ctrl->pulseUntilMs = 0;
        Serial.printf("[PULSE] Pulse finished for %s\n", ctrl->key);
        // Recalculer l'état normal après pulse
        shouldWrite = true;
      }
    }
    
    // Si pas en pulse (ou pulse terminé), calculer selon le mode
    if (ctrl->pulseUntilMs == 0 || now >= ctrl->pulseUntilMs) {
      switch (ctrl->mode) {
        case FORCE_ON:
          newState = enabled;  // ON si système activé
          break;
        case FORCE_OFF:
          newState = false;    // Toujours OFF
          break;
        case AUTO_MODE:
        default:
          newState = calculateAutoState(*ctrl);
          break;
      }
    }
    
    // Application physique si changement ou forçage
    if (shouldWrite || *(ctrl->statePtr) != newState) {
      setActuatorState(ctrl->pin, *(ctrl->statePtr), newState);
    }
  }
}

// --- Actuator State Write Optimization ---
void setActuatorState(int pin, bool& currentState, bool newState) {
  if (currentState != newState) {
    digitalWrite(pin, newState ? HIGH : LOW);
    currentState = newState;
    Serial.printf("[ACTUATOR] pin %d (%s) -> %s\n", pin, 
                  pin == FAN_PIN ? "FAN" : 
                  pin == LAMP1_PIN ? "LAMP1" : 
                  pin == LAMP2_PIN ? "LAMP2" : 
                  pin == SIREN_PIN ? "SIREN" : "UNK",
                  newState ? "HIGH" : "LOW");
  }
}

// --------- HTTP / API helpers ----------
void setCors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void handleData() {
  setCors();
  
  // Lecture fraîche des capteurs pour les données temps réel
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  int lightPercent = readLdrPercent();
  bool motion = readPir();
  
  // Mise à jour des variables globales si valide
  if (!isnan(h) && !isnan(t)) {
    lastT = t;
    lastH = h;
    lastLight = lightPercent;
    lastMotion = motion;
  }

  StaticJsonDocument<512> doc;
  doc["t"] = isnan(t) ? lastT : t;
  doc["h"] = isnan(h) ? lastH : h;
  doc["light"] = lightPercent;
  doc["motion"] = motion;

  doc["enabled"] = enabled;
  doc["alarmArmed"] = alarmArmed;

  // états temps réel renvoyés au dashboard
  doc["fan"]   = fanState;
  doc["lamp1"] = lamp1State;
  doc["lamp2"] = lamp2State;
  doc["siren"] = sirenState;

  doc["fanMode"]   = modeToStr(fanCtrl.mode);
  doc["lamp1Mode"] = modeToStr(lamp1Ctrl.mode);
  doc["lamp2Mode"] = modeToStr(lamp2Ctrl.mode);
  doc["sirenMode"] = modeToStr(sirenCtrl.mode);

  doc["thTempMin"]  = thresholds.thTempMin;
  doc["thTempMax"]  = thresholds.thTempMax;
  doc["thHumMin"]   = thresholds.thHumMin;
  doc["thHumMax"]   = thresholds.thHumMax;
  doc["thLightMin"] = thresholds.thLightMin;
  doc["thLightMax"] = thresholds.thLightMax;

  if (WiFi.status() == WL_CONNECTED) doc["ip"] = WiFi.localIP().toString();
  else doc["ip"] = String("n/a");
  doc["apip"]   = "192.168.4.1";
  doc["rssi"]   = WiFi.RSSI();
  doc["uptime"] = String(millis() / 1000) + "s";
  doc["heap"]   = ESP.getFreeHeap();
  doc["version"] = SKETCH_VERSION;

  String out;
  serializeJson(doc, out);
  Serial.println("[HTTP] /data -> JSON sent");
  sendJson(server, 200, out);
}

void handleHistory() {
  setCors();
  DynamicJsonDocument doc(min((long)historyCount * 40L, 64L * 1024L));
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < historyCount; i++) {
    JsonObject p = arr.createNestedObject();
    p["t"] = history[i].t;
    p["h"] = history[i].h;
    p["light"] = history[i].light;
    p["motion"] = history[i].motion;
    p["ts"] = history[i].ts;
  }
  String out;
  serializeJson(doc, out);
  Serial.printf("[HTTP] /api/history -> %d points\n", historyCount);
  sendJson(server, 200, out);
}

void handleApiUpdate() {
  setCors();
  if (!server.hasArg("plain")) {
    server.send(400, "text/plain", "Bad Request");
    Serial.println("[API] /api/update -> no body");
    return;
  }
  String body = server.arg("plain");
  StaticJsonDocument<512> doc;
  auto err = deserializeJson(doc, body);
  if (err) {
    server.send(400, "text/plain", "Invalid JSON");
    Serial.printf("[API] /api/update -> JSON error: %s\n", err.c_str());
    return;
  }

  Serial.print("[API] /api/update body: ");
  Serial.println(body);

  bool configChanged = false;
  bool needActuatorUpdate = false;

  if (doc.containsKey("enabled")) {
    if (doc["enabled"].is<const char*>()) {
      const char* v = doc["enabled"];
      if (String(v) == "toggle") {
        enabled = !enabled;
        configChanged = true;
        needActuatorUpdate = true;  // Mettre à jour les sorties
        Serial.printf("[API] enabled toggled via UI -> %s\n", enabled ? "ON" : "OFF");
      }
    } else if (doc["enabled"].is<bool>()) {
      enabled = doc["enabled"].as<bool>();
      configChanged = true;
      needActuatorUpdate = true;
      Serial.printf("[API] enabled set via UI -> %s\n", enabled ? "ON" : "OFF");
    }
  }

  if (doc.containsKey("alarmArmed")) {
    alarmArmed = doc["alarmArmed"].as<bool>();
    configChanged = true;
    needActuatorUpdate = true;  // Peut affecter la sirène en mode AUTO
    Serial.printf("[API] alarmArmed set via UI -> %s\n", alarmArmed ? "true" : "false");
  }

  if (doc.containsKey("thresholds")) {
    JsonObject th = doc["thresholds"].as<JsonObject>();
    thresholds.thTempMin   = th["thTempMin"]   | thresholds.thTempMin;
    thresholds.thTempMax   = th["thTempMax"]   | thresholds.thTempMax;
    thresholds.thHumMin    = th["thHumMin"]    | thresholds.thHumMin;
    thresholds.thHumMax    = th["thHumMax"]    | thresholds.thHumMax;
    thresholds.thLightMin  = th["thLightMin"]  | thresholds.thLightMin;
    thresholds.thLightMax  = th["thLightMax"]  | thresholds.thLightMax;
    configChanged = true;
    needActuatorUpdate = true;  // Nouveaux seuils = recalcul auto
    Serial.printf("[API] thresholds updated via UI: tMin=%.1f tMax=%.1f hMin=%.1f hMax=%.1f lightMin=%d lightMax=%d\n",
                  thresholds.thTempMin, thresholds.thTempMax,
                  thresholds.thHumMin, thresholds.thHumMax,
                  thresholds.thLightMin, thresholds.thLightMax);
  }

  if (configChanged) {
    saveConfig();
  }
  
  // Mise à jour immédiate des actionneurs si nécessaire
  if (needActuatorUpdate) {
    updateAllActuators(true);
  }

  String out = "";
  StaticJsonDocument<128> res;
  res["ok"] = true;
  res["enabled"] = enabled;
  res["alarmArmed"] = alarmArmed;
  serializeJson(res, out);
  sendJson(server, 200, out);
}

// ---------- Mode & Sensor helpers ----------
Mode strToMode(const String &s) {
  if (s == "ON")  return FORCE_ON;
  if (s == "OFF") return FORCE_OFF;
  return AUTO_MODE;
}

const char* modeToStr(Mode m) {
  switch (m) {
    case FORCE_ON:  return "ON";
    case FORCE_OFF: return "OFF";
    default:        return "AUTO";
  }
}

int readLdrPercent() {
  int raw = analogRead(LDR_PIN); // 0–4095
  raw = constrain(raw, 0, 4095);
  return map(raw, 0, 4095, 0, 100);
}

bool readPir() {
  return digitalRead(PIR_PIN) == HIGH;
}

void applyMode(ActuatorCtrl &c, const String &m) {
  Mode oldMode = c.mode;
  c.mode = strToMode(m);
  c.pulseUntilMs = 0;  // Annule tout pulse en cours lors changement mode
  Serial.printf("[MODE] %s mode change: %s -> %s\n", c.key, modeToStr(oldMode), modeToStr(c.mode));
}

void handleApiActuators() {
  setCors();

  if (!server.hasArg("plain")) {
    server.send(400, "text/plain", "No body");
    return;
  }

  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, server.arg("plain"))) {
    server.send(400, "text/plain", "Bad JSON");
    return;
  }

  Serial.print("[API] /api/actuators body: ");
  Serial.println(server.arg("plain"));

  bool modeChanged = false;

  // Modes individuels
  if (doc.containsKey("fan"))   { applyMode(fanCtrl,   doc["fan"].as<String>()); modeChanged = true; }
  if (doc.containsKey("lamp1")) { applyMode(lamp1Ctrl, doc["lamp1"].as<String>()); modeChanged = true; }
  if (doc.containsKey("lamp2")) { applyMode(lamp2Ctrl, doc["lamp2"].as<String>()); modeChanged = true; }
  if (doc.containsKey("siren")) { applyMode(sirenCtrl, doc["siren"].as<String>()); modeChanged = true; }

  // Pulse global ou individuel
  if (doc.containsKey("pulseMs")) {
    unsigned long d = doc["pulseMs"];
    unsigned long until = millis() + d;
    
    // Pulse sur actionneurs spécifiés ou tous
    bool anyActuator = doc.containsKey("fan") || doc.containsKey("lamp1") || 
                       doc.containsKey("lamp2") || doc.containsKey("siren");
    
    if (!anyActuator) {
      // Pulse global sur tous
      for (auto *c : allControls) {
        c->pulseUntilMs = until;
      }
      Serial.printf("[PULSE] All actuators pulsed for %lu ms\n", d);
    } else {
      // Pulse seulement sur ceux spécifiés
      if (doc.containsKey("fan"))   fanCtrl.pulseUntilMs   = until;
      if (doc.containsKey("lamp1")) lamp1Ctrl.pulseUntilMs = until;
      if (doc.containsKey("lamp2")) lamp2Ctrl.pulseUntilMs = until;
      if (doc.containsKey("siren")) sirenCtrl.pulseUntilMs = until;
      Serial.printf("[PULSE] Specified actuators pulsed for %lu ms\n", d);
    }
    modeChanged = true;
  }

  if (modeChanged) {
    saveConfig();
    updateAllActuators(true);  // MISE À JOUR IMMÉDIATE DES SORTIES
  }

  StaticJsonDocument<64> res;
  res["ok"] = true;
  String out;
  serializeJson(res, out);
  sendJson(server, 200, out);
}

void handleNotFound() {
  setCors();
  String path = server.uri();
  if (path == "/") path = "/index.html";
  if (SPIFFS.exists(path)) {
    File f = SPIFFS.open(path, "r");
    if (f) {
      String ctype = "text/plain";
      if (path.endsWith(".html")) ctype = "text/html";
      else if (path.endsWith(".css")) ctype = "text/css";
      else if (path.endsWith(".js")) ctype = "application/javascript";
      server.sendHeader("Cache-Control", "max-age=86400");
      server.streamFile(f, ctype);
      f.close();
      Serial.printf("[HTTP] Static file served: %s\n", path.c_str());
      return;
    }
  }
  Serial.printf("[HTTP] 404 Not found: %s\n", path.c_str());
  server.send(404, "text/plain", "Not found");
}

void sendJson(WebServer &srv, int code, const String &json) {
  srv.sendHeader("Content-Encoding", "none");
  srv.send(code, "application/json", json);
}

// ---------- Persistence ----------
void saveConfig() {
  StaticJsonDocument<512> doc;
  doc["enabled"] = enabled;
  doc["alarmArmed"] = alarmArmed;

  doc["thTempMin"]   = thresholds.thTempMin;
  doc["thTempMax"]   = thresholds.thTempMax;
  doc["thHumMin"]    = thresholds.thHumMin;
  doc["thHumMax"]    = thresholds.thHumMax;
  doc["thLightMin"]  = thresholds.thLightMin;
  doc["thLightMax"]  = thresholds.thLightMax;

  // on persiste aussi les modes actuels
  doc["fanMode"]   = modeToStr(fanCtrl.mode);
  doc["lamp1Mode"] = modeToStr(lamp1Ctrl.mode);
  doc["lamp2Mode"] = modeToStr(lamp2Ctrl.mode);
  doc["sirenMode"] = modeToStr(sirenCtrl.mode);

  File f = SPIFFS.open(CONFIG_FILE, "w");
  if (!f) {
    Serial.println("[CFG] Failed to open config.json for write");
    return;
  }
  if (serializeJson(doc, f) == 0) {
    Serial.println("[CFG] Failed to write config.json");
  } else {
    Serial.println("[CFG] Config saved to SPIFFS.");
  }
  f.close();
}

void loadConfig() {
  if (!SPIFFS.exists(CONFIG_FILE)) {
    Serial.println("[CFG] No config.json, using defaults.");
    return;
  }
  File f = SPIFFS.open(CONFIG_FILE, "r");
  if (!f) {
    Serial.println("[CFG] Failed to open config.json");
    return;
  }

  DynamicJsonDocument doc(512);
  auto err = deserializeJson(doc, f);
  f.close();
  if (err) {
    Serial.printf("[CFG] Failed to parse config.json: %s. Using defaults.\n", err.c_str());
    return;
  }

  enabled    = doc["enabled"]    | enabled;
  alarmArmed = doc["alarmArmed"] | alarmArmed;

  thresholds.thTempMin   = doc["thTempMin"]   | thresholds.thTempMin;
  thresholds.thTempMax   = doc["thTempMax"]   | thresholds.thTempMax;
  thresholds.thHumMin    = doc["thHumMin"]    | thresholds.thHumMin;
  thresholds.thHumMax    = doc["thHumMax"]    | thresholds.thHumMax;
  thresholds.thLightMin  = doc["thLightMin"]  | thresholds.thLightMin;
  thresholds.thLightMax  = doc["thLightMax"]  | thresholds.thLightMax;

  fanCtrl.mode   = strToMode(doc["fanMode"]   | modeToStr(fanCtrl.mode));
  lamp1Ctrl.mode = strToMode(doc["lamp1Mode"] | modeToStr(lamp1Ctrl.mode));
  lamp2Ctrl.mode = strToMode(doc["lamp2Mode"] | modeToStr(lamp2Ctrl.mode));
  sirenCtrl.mode = strToMode(doc["sirenMode"] | modeToStr(sirenCtrl.mode));

  Serial.println("[CFG] Config loaded from SPIFFS.");
}