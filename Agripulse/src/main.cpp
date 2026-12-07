#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <ModbusMaster.h>
#include <SPIFFS.h>

// Agripulse ESP32 firmware
// - Reads a 7-in-1 RS485 (Modbus) soil sensor
// - Shows values on a 1.77" SPI TFT (ST77xx)
// - Provides a phone-accessible web UI via ESP32 Wi-Fi AP
// - Saves CSV history to SPIFFS
// This file is intentionally kept simple and well-commented
// so it's easier to understand and extend.

// ------------------------------------------------------------
// Agriculture sensor prototype for ESP32 + RS485 + TFT + phone
// ------------------------------------------------------------
// Hardware pins (change if your wiring differs)
// TFT (SPI)
#define TFT_SCLK 18
#define TFT_MOSI 23
#define TFT_CS    5
#define TFT_DC    26
#define TFT_RST   27
#define TFT_BL    25 // backlight

// User buttons (3 tact switches wired to GPIO and GND)
#define BTN_UP    13
#define BTN_DOWN  32
#define BTN_OK    33

// RS485 (Modbus) interface
#define RS485_DE  4   // driver enable pin (HIGH to transmit)
#define RS485_RE  14  // receiver enable pin (LOW to receive)
#define RS485_RX  16  // Serial2 RX
#define RS485_TX  17  // Serial2 TX

// Holding-register profile for the SN-3002-TR-ECTHNPKPH-N01 family.
// Sensor readings are read from the base register range. NPK readings are
// corrected using the software calibration constants below.
#define SENSOR_SLAVE_ID       1
#define REGISTER_COUNT        9
#define CSV_VALUE_COUNT       7
#define SENSOR_START_REGISTER 0x0000
#define MOISTURE_REGISTER     0
#define TEMPERATURE_REGISTER  1
#define EC_REGISTER           2
#define PH_REGISTER           3
#define NITROGEN_REGISTER     4
#define PHOSPHORUS_REGISTER   5
#define POTASSIUM_REGISTER    6

constexpr float NITROGEN_SLOPE = 115.0f / 90.0f;
constexpr float NITROGEN_OFFSET = -10.555556f;
constexpr float PHOSPHORUS_SLOPE = 1.16f;
constexpr float PHOSPHORUS_OFFSET = -3.6f;
constexpr float POTASSIUM_SLOPE = 180.0f / 145.0f;
constexpr float POTASSIUM_OFFSET = -15.862069f;

// Misc constants
#define WIFI_AP_SSID    "Agripulse-Setup"
#define WIFI_AP_PASSWORD "agri1234"
#define SERVER_PORT      80
#define LOG_PATH         "/log.csv"
#define CSV_HEADER       "timestamp,N_mgkg_est,P_mgkg_est,K_mgkg_est,pH,EC,Moisture,Temp"
#define LEGACY_CSV_HEADER "timestamp,N_raw,P_raw,K_raw,pH,EC,Moisture,Temp"
#define MIGRATED_LOG_PATH "/log_migrated.csv"
#define LOG_BACKUP_PATH   "/log_backup.csv"
#define BUTTON_DEBOUNCE_MS 220
#define SCAN_DURATION_MS 5500
#define SCAN_POLL_INTERVAL_MS 1000
const char *AP_SSID = WIFI_AP_SSID;
const char *AP_PASSWORD = WIFI_AP_PASSWORD;
constexpr bool ENABLE_WIFI_AP = true;

struct SoilReading {
  float nitrogen = 0.0f;
  float phosphorus = 0.0f;
  float potassium = 0.0f;
  float ph = 0.0f;
  float ec = 0.0f;
  float moisture = 0.0f;
  float temperature = 0.0f;
};

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
WebServer server(SERVER_PORT);
ModbusMaster modbus;
uint32_t sensorBaud = 4800;

SoilReading lastReading;
String lastStatus = "Ready";

int menuIndex = 0;
const char *menuItems[] = {"Start scanning", "History"};
const int menuCount = 2;
bool historyView = false;
bool readingView = false;
int historyOffset = 0;
bool accessPointStarted = false;
bool soilProbePresent = false;
bool scanningActive = false;
bool scanPollPending = false;
bool scanHasLoggedReading = false;
uint32_t lastSensorPoll = 0;
uint32_t lastLoggedReading = 0;

void setBacklight(bool enabled) {
  // Turn display backlight on/off
  digitalWrite(TFT_BL, enabled ? HIGH : LOW);
}

// Show a short status message on the bottom of the TFT.
void showMessage(const String &message) {
  lastStatus = message;
  tft.fillRect(0, 120, 128, 40, ST7735_BLACK);
  tft.setCursor(4, 122);
  tft.setTextColor(ST7735_WHITE, ST7735_BLACK);
  tft.setTextSize(1);
  tft.print(message.substring(0, 18));
}

// Helper to format float values consistently with one decimal place.
String fmt(float v) {
  return String(v, 1);
}

float calibrateNpk(float rawValue, float slope, float offset) {
  const float calibratedValue = slope * rawValue + offset;
  return calibratedValue < 0.0f ? 0.0f : calibratedValue;
}

void renderMenu() {
  tft.fillScreen(ST7735_BLACK);
  tft.setTextColor(ST7735_GREEN, ST7735_BLACK);
  tft.setTextSize(2);
  tft.setCursor(10, 4);
  tft.println("AgriPulse");

  for (int i = 0; i < menuCount; ++i) {
    int y = 35 + i * 26;
    uint16_t background = i == menuIndex ? ST7735_BLUE : ST7735_BLACK;
    uint16_t text = i == menuIndex ? ST7735_WHITE : ST7735_GREEN;

    tft.fillRoundRect(6, y - 2, 116, 22, 4, background);
    tft.setTextColor(text, background);
    tft.setTextSize(1);
    tft.setCursor(14, y);
    tft.print(i == 0 && scanningActive ? "Stop scanning" : menuItems[i]);
  }

  tft.setTextColor(ST7735_YELLOW, ST7735_BLACK);
  tft.setCursor(4, 110);
  tft.setTextSize(1);
  tft.println("Up/Down/OK");

  showMessage(lastStatus);
}

void renderReading(const SoilReading &reading) {
  tft.fillScreen(ST7735_BLACK);
  tft.setTextColor(ST7735_WHITE, ST7735_BLACK);
  tft.setTextSize(1);
  if (reading.moisture <= 0.0f) {
    tft.setCursor(12, 48);
    tft.print("Insert probe in soil");
    tft.setCursor(12, 66);
    tft.print(lastStatus);
    return;
  }

  tft.setCursor(2, 5);
  tft.print("N mg/kg est");
  tft.setCursor(98, 5);
  tft.print(fmt(reading.nitrogen));

  tft.setCursor(2, 22);
  tft.print("P mg/kg est");
  tft.setCursor(98, 22);
  tft.print(fmt(reading.phosphorus));

  tft.setCursor(2, 39);
  tft.print("K mg/kg est");
  tft.setCursor(98, 39);
  tft.print(fmt(reading.potassium));

  tft.setCursor(2, 56);
  tft.print("pH:");
  tft.setCursor(98, 56);
  tft.print(fmt(reading.ph));

  tft.setCursor(2, 73);
  tft.print("EC:");
  tft.setCursor(98, 73);
  tft.print(fmt(reading.ec));

  tft.setCursor(2, 90);
  tft.print("Moisture");
  tft.setCursor(98, 90);
  tft.print(fmt(reading.moisture));

  tft.setCursor(2, 107);
  tft.print("Temperature");
  tft.setCursor(98, 107);
  tft.print(fmt(reading.temperature));
}

String buildCsv() {
  String csv = String(CSV_HEADER) + "\n";
  if (lastReading.moisture <= 0.0f) {
    return csv;
  }

  csv += String(millis());
  csv += ",";
  csv += String(lastReading.nitrogen, 1);
  csv += ",";
  csv += String(lastReading.phosphorus, 1);
  csv += ",";
  csv += String(lastReading.potassium, 1);
  csv += ",";
  csv += String(lastReading.ph, 1);
  csv += ",";
  csv += String(lastReading.ec, 1);
  csv += ",";
  csv += String(lastReading.moisture, 1);
  csv += ",";
  csv += String(lastReading.temperature, 1);
  csv += "\n";
  return csv;
}

bool migrateLegacyLog();

bool appendReadingToLog(const SoilReading &reading) {
  if (reading.moisture <= 0.0f) {
    return false;
  }

  if (!SPIFFS.begin(true)) {
    Serial.println("Failed to mount SPIFFS");
    return false;
  }

  if (!migrateLegacyLog()) {
    return false;
  }

  bool writeHeader = !SPIFFS.exists(LOG_PATH);
  File f = SPIFFS.open(LOG_PATH, FILE_APPEND);
  if (!f) {
    Serial.println("Failed to open log file");
    return false;
  }

  if (writeHeader) {
    f.println(CSV_HEADER);
  }

  String line = "";
  line += String(millis());
  line += "," + String(reading.nitrogen, 1);
  line += "," + String(reading.phosphorus, 1);
  line += "," + String(reading.potassium, 1);
  line += "," + String(reading.ph, 1);
  line += "," + String(reading.ec, 1);
  line += "," + String(reading.moisture, 1);
  line += "," + String(reading.temperature, 1);

  f.println(line);
  f.close();
  return true;
}

String buildJson() {
  const bool readingAvailable = lastReading.moisture > 0.0f;
  String json = "{\n";
  json += "  \"scanning\": ";
  json += scanningActive ? "true,\n" : "false,\n";
  json += "  \"reading_available\": ";
  json += readingAvailable ? "true,\n" : "false,\n";
  json += "  \"status\": \"";
  json += lastStatus;
  json += "\",\n";
  json += "  \"nitrogen\": ";
  if (readingAvailable) {
    json += String(lastReading.nitrogen, 1);
  } else {
    json += "null";
  }
  json += ",\n";
  json += "  \"phosphorus\": ";
  if (readingAvailable) {
    json += String(lastReading.phosphorus, 1);
  } else {
    json += "null";
  }
  json += ",\n";
  json += "  \"potassium\": ";
  if (readingAvailable) {
    json += String(lastReading.potassium, 1);
  } else {
    json += "null";
  }
  json += ",\n";
  json += "  \"npk_unit\": \"mg/kg estimate\",\n";
  json += "  \"rice_sufficiency_index_available\": false,\n";
  json += "  \"ph\": ";
  if (readingAvailable) {
    json += String(lastReading.ph, 1);
  } else {
    json += "null";
  }
  json += ",\n  \"ec\": ";
  if (readingAvailable) {
    json += String(lastReading.ec, 1);
  } else {
    json += "null";
  }
  json += ",\n  \"moisture\": ";
  if (readingAvailable) {
    json += String(lastReading.moisture, 1);
  } else {
    json += "null";
  }
  json += ",\n  \"temperature\": ";
  if (readingAvailable) {
    json += String(lastReading.temperature, 1);
  } else {
    json += "null";
  }
  json += "\n";
  json += "}\n";
  return json;
}

bool parseHistoryLine(const String &line, SoilReading &reading) {
  if (line.length() == 0 || line.startsWith("timestamp")) {
    return false;
  }

  float values[CSV_VALUE_COUNT];
  int fieldStart = 0;
  for (int field = 0; field < CSV_VALUE_COUNT + 1; ++field) {
    int fieldEnd = line.indexOf(',', fieldStart);
    if (fieldEnd < 0) {
      fieldEnd = line.length();
    }

    if (field > 0) {
      values[field - 1] = line.substring(fieldStart, fieldEnd).toFloat();
    }

    fieldStart = fieldEnd + 1;
    if (fieldEnd == line.length()) {
      break;
    }
  }

  reading.nitrogen = values[0];
  reading.phosphorus = values[1];
  reading.potassium = values[2];
  reading.ph = values[3];
  reading.ec = values[4];
  reading.moisture = values[5];
  reading.temperature = values[6];
  return true;
}

bool migrateLegacyLog() {
  if (!SPIFFS.exists(LOG_PATH)) {
    return true;
  }

  File source = SPIFFS.open(LOG_PATH, "r");
  if (!source) {
    Serial.println("Failed to read existing log");
    return false;
  }

  String header = source.readStringUntil('\n');
  source.close();
  if (header.endsWith("\r")) {
    header.remove(header.length() - 1);
  }
  if (header == CSV_HEADER) {
    return true;
  }
  if (header != LEGACY_CSV_HEADER) {
    Serial.println("Existing log has an unsupported CSV header");
    return false;
  }
  if (SPIFFS.exists(LOG_BACKUP_PATH)) {
    Serial.println("Log migration backup already exists");
    return false;
  }
  if (SPIFFS.exists(MIGRATED_LOG_PATH) && !SPIFFS.remove(MIGRATED_LOG_PATH)) {
    Serial.println("Failed to remove incomplete migrated log");
    return false;
  }

  source = SPIFFS.open(LOG_PATH, "r");
  File migrated = SPIFFS.open(MIGRATED_LOG_PATH, FILE_WRITE);
  if (!source || !migrated) {
    Serial.println("Failed to open files for log migration");
    if (source) {
      source.close();
    }
    if (migrated) {
      migrated.close();
    }
    SPIFFS.remove(MIGRATED_LOG_PATH);
    return false;
  }

  source.readStringUntil('\n');
  migrated.println(CSV_HEADER);
  bool migrationSucceeded = true;
  while (source.available()) {
    String oldLine = source.readStringUntil('\n');
    SoilReading reading;
    if (!parseHistoryLine(oldLine, reading)) {
      continue;
    }

    const int timestampEnd = oldLine.indexOf(',');
    if (timestampEnd < 0) {
      migrationSucceeded = false;
      break;
    }

    String newLine = oldLine.substring(0, timestampEnd);
    newLine += "," + String(calibrateNpk(reading.nitrogen, NITROGEN_SLOPE, NITROGEN_OFFSET), 1);
    newLine += "," + String(calibrateNpk(reading.phosphorus, PHOSPHORUS_SLOPE, PHOSPHORUS_OFFSET), 1);
    newLine += "," + String(calibrateNpk(reading.potassium, POTASSIUM_SLOPE, POTASSIUM_OFFSET), 1);
    newLine += "," + String(reading.ph, 1);
    newLine += "," + String(reading.ec, 1);
    newLine += "," + String(reading.moisture, 1);
    newLine += "," + String(reading.temperature, 1);
    migrated.println(newLine);
  }

  source.close();
  migrated.close();
  if (!migrationSucceeded) {
    Serial.println("Invalid row found during log migration");
    SPIFFS.remove(MIGRATED_LOG_PATH);
    return false;
  }
  if (!SPIFFS.rename(LOG_PATH, LOG_BACKUP_PATH)) {
    Serial.println("Failed to preserve original log during migration");
    SPIFFS.remove(MIGRATED_LOG_PATH);
    return false;
  }
  if (!SPIFFS.rename(MIGRATED_LOG_PATH, LOG_PATH)) {
    Serial.println("Failed to install migrated log");
    if (!SPIFFS.rename(LOG_BACKUP_PATH, LOG_PATH)) {
      Serial.println("ERROR: Failed to restore original log");
    }
    return false;
  }
  if (!SPIFFS.remove(LOG_BACKUP_PATH)) {
    Serial.println("Warning: migrated log backup could not be removed");
  }
  return true;
}

bool loadHistoryRecord(int offset, SoilReading &reading) {
  if (!SPIFFS.begin(true) || !SPIFFS.exists(LOG_PATH)) {
    return false;
  }

  File file = SPIFFS.open(LOG_PATH, "r");
  if (!file) {
    return false;
  }

  int recordCount = 0;
  while (file.available()) {
    String line = file.readStringUntil('\n');
    SoilReading ignored;
    if (parseHistoryLine(line, ignored)) {
      ++recordCount;
    }
  }
  file.close();

  int target = recordCount - 1 - offset;
  if (target < 0) {
    return false;
  }

  file = SPIFFS.open(LOG_PATH, "r");
  if (!file) {
    return false;
  }

  int recordIndex = 0;
  while (file.available()) {
    String line = file.readStringUntil('\n');
    SoilReading current;
    if (parseHistoryLine(line, current)) {
      if (recordIndex == target) {
        reading = current;
        file.close();
        return true;
      }
      ++recordIndex;
    }
  }

  file.close();
  return false;
}

void renderHistory() {
  SoilReading reading;
  if (loadHistoryRecord(historyOffset, reading)) {
    lastStatus = "History scan";
    renderReading(reading);
    return;
  }

  tft.fillScreen(ST7735_BLACK);
  tft.setTextColor(ST7735_GREEN, ST7735_BLACK);
  tft.setTextSize(1);
  tft.setCursor(4, 4);
  tft.println("History");
  tft.setTextColor(ST7735_WHITE, ST7735_BLACK);
  tft.setCursor(4, 30);
  tft.println("No saved scans");
  tft.setTextColor(ST7735_YELLOW, ST7735_BLACK);
  tft.setCursor(4, 112);
  tft.println("OK = back");
  showMessage("No history");
}

String buildReadingCards(const SoilReading &reading);

void sendHistory(bool download) {
  if (!SPIFFS.begin(true)) {
    server.send(500, "text/plain", "SPIFFS error");
    return;
  }

  if (!SPIFFS.exists(LOG_PATH)) {
    server.send(200, "text/plain", "No history");
    return;
  }

  File f = SPIFFS.open(LOG_PATH, "r");
  if (!f) {
    server.send(500, "text/plain", "Failed to open log");
    return;
  }

  String csv = "";
  while (f.available()) {
    csv += (char)f.read();
  }
  f.close();
  if (download) {
    server.sendHeader("Content-Disposition", "attachment; filename=agri_history.csv");
  }
  server.send(200, "text/csv", csv);
}

void handleHistory() {
  if (!SPIFFS.begin(true)) {
    server.send(500, "text/plain", "SPIFFS error");
    return;
  }

  String rows = "";
  int scanNumber = 0;
  if (SPIFFS.exists(LOG_PATH)) {
    File file = SPIFFS.open(LOG_PATH, "r");
    if (!file) {
      server.send(500, "text/plain", "Failed to open log");
      return;
    }

    while (file.available()) {
      String line = file.readStringUntil('\n');
      SoilReading reading;
      if (!parseHistoryLine(line, reading)) {
        continue;
      }

      int timestampEnd = line.indexOf(',');
      String timestamp = timestampEnd < 0 ? "" : line.substring(0, timestampEnd);
      rows += "<tr><td>" + String(++scanNumber) + "</td><td>" + timestamp + "</td>";
      rows += "<td>" + String(reading.nitrogen, 1) + "</td>";
      rows += "<td>" + String(reading.phosphorus, 1) + "</td>";
      rows += "<td>" + String(reading.potassium, 1) + "</td>";
      rows += "<td>" + String(reading.ph, 1) + "</td>";
      rows += "<td>" + String(reading.ec, 1) + "</td>";
      rows += "<td>" + String(reading.moisture, 1) + "%</td>";
      rows += "<td>" + String(reading.temperature, 1) + " C</td></tr>";
    }
    file.close();
  }

  if (rows.length() == 0) {
    rows = "<tr><td colspan='9'>No saved scans yet</td></tr>";
  }

  String html = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<style>*{box-sizing:border-box}body{margin:0;padding:24px;background:#eef3eb;color:#20352c;"
                "font-family:Arial,sans-serif}.page{max-width:960px;margin:0 auto}h1{font-size:24px}"
                ".readings{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}"
                ".reading{aspect-ratio:1;border:2px solid #749477;background:#fff;border-radius:6px;"
                "display:flex;flex-direction:column;align-items:center;justify-content:center;text-align:center;padding:12px}"
                ".label{font-size:14px;color:#52685a}.value{font-size:clamp(22px,7vw,32px);font-weight:700;margin-top:8px}"
                ".actions{display:flex;gap:10px;margin:20px 0}.actions a{padding:10px 14px;background:#315b43;"
                "color:#fff;text-decoration:none;border-radius:4px}.table-wrap{overflow-x:auto}table{width:100%;"
                "border-collapse:collapse;background:#fff}th,td{padding:10px;border:1px solid #c7d3c5;text-align:left;white-space:nowrap}"
                "th{background:#dce8d9}</style></head><body><main class='page'><h1>Current scan</h1>"
                "<section class='readings'>";
  if (lastReading.moisture > 0.0f) {
    html += buildReadingCards(lastReading);
  } else {
    html += "<p style='grid-column:1/-1;text-align:center'>Insert the probe into soil to see readings.</p>";
  }
  html += "</section><nav class='actions'><a href='/'>Back to dashboard</a>"
          "<a href='/history/download'>Download CSV</a></nav><h1>Past scans</h1>"
          "<div class='table-wrap'><table><thead><tr><th>Scan</th><th>Timestamp (ms)</th>"
          "<th>N (mg/kg est.)</th><th>P (mg/kg est.)</th><th>K (mg/kg est.)</th><th>pH</th><th>EC</th>"
          "<th>Moisture</th><th>Temperature</th></tr></thead><tbody>";
  html += rows;
  html += "</tbody></table></div></main></body></html>";
  server.send(200, "text/html", html);
}

void handleHistoryDownload() {
  sendHistory(true);
}

String buildReadingCards(const SoilReading &reading) {
  const bool readingAvailable = reading.moisture > 0.0f;
  const String nitrogen = readingAvailable ? String(reading.nitrogen, 1) : String("--");
  const String phosphorus = readingAvailable ? String(reading.phosphorus, 1) : String("--");
  const String potassium = readingAvailable ? String(reading.potassium, 1) : String("--");
  const String ph = readingAvailable ? String(reading.ph, 1) : String("--");
  const String ec = readingAvailable ? String(reading.ec, 1) : String("--");
  const String moisture = readingAvailable ? String(reading.moisture, 1) : String("--");
  const String temperature = readingAvailable ? String(reading.temperature, 1) : String("--");
  String cards = "<div class='reading'><span class='label'>Nitrogen (mg/kg est.)</span><span class='value' data-reading='nitrogen'>" + nitrogen + "</span></div>";
  cards += "<div class='reading'><span class='label'>Phosphorus (mg/kg est.)</span><span class='value' data-reading='phosphorus'>" + phosphorus + "</span></div>";
  cards += "<div class='reading'><span class='label'>Potassium (mg/kg est.)</span><span class='value' data-reading='potassium'>" + potassium + "</span></div>";
  cards += "<div class='reading'><span class='label'>pH</span><span class='value' data-reading='ph'>" + ph + "</span></div>";
  cards += "<div class='reading'><span class='label'>EC</span><span class='value' data-reading='ec'>" + ec + "</span></div>";
  cards += "<div class='reading'><span class='label'>Moisture</span><span class='value' data-reading='moisture' data-suffix='%'>" + moisture + "%</span></div>";
  cards += "<div class='reading'><span class='label'>Temperature</span><span class='value' data-reading='temperature' data-suffix=' C'>" + temperature + " C</span></div>";
  return cards;
}

void handleRoot() {
  String html = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<style>"
                "*{box-sizing:border-box}body{margin:0;padding:24px;background:#eef3eb;color:#20352c;"
                "font-family:Arial,sans-serif}.readings{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));"
                "gap:12px;max-width:520px;margin:0 auto}.reading{aspect-ratio:1;border:2px solid #749477;"
                "background:#fff;border-radius:6px;display:flex;flex-direction:column;align-items:center;"
                "justify-content:center;text-align:center;padding:12px}.label{font-size:14px;color:#52685a}"
                ".value{font-size:clamp(22px,7vw,32px);font-weight:700;margin-top:8px}"
                ".actions{display:flex;justify-content:center;margin:20px auto;max-width:520px}"
                ".actions a{padding:10px 18px;background:#315b43;color:#fff;text-decoration:none;border-radius:4px}"
                "</style></head><body><h1 style='text-align:center'>AgriPulse Soil Readings</h1>"
                "<p id='status' role='status' style='text-align:center'></p>"
                "<main class='readings'>";
  html += buildReadingCards(lastReading);
  html += "</main><nav class='actions'><a href='/history'>History</a></nav>"
          "<script>const statusElement=document.getElementById('status');"
          "async function updateReadings(){try{const response=await fetch('/readings',{cache:'no-store'});"
          "if(!response.ok)throw new Error('Readings request failed');const data=await response.json();"
          "statusElement.textContent=data.scanning?data.status+' (live scanning)':data.status;"
          "document.querySelectorAll('[data-reading]').forEach(function(element){"
          "const value=data[element.dataset.reading];"
          "element.textContent=value===null||value===undefined?'--':value+(element.dataset.suffix||'');});"
          "}catch(error){statusElement.textContent='Connection lost; retrying...';}}"
          "updateReadings();setInterval(updateReadings,1000);</script></body></html>";
  server.send(200, "text/html", html);
}

void handleDownload() {
  String csv = buildCsv();
  server.sendHeader("Content-Disposition", "attachment; filename=agri_scan.csv");
  server.send(200, "text/csv", csv);
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

uint8_t requestSensorRegisters() {
  modbus.clearResponseBuffer();
  modbus.clearTransmitBuffer();

  return modbus.readHoldingRegisters(SENSOR_START_REGISTER, REGISTER_COUNT);
}

bool readSensorFromModbus() {
  uint32_t configuredBaud = sensorBaud;
  uint8_t result = requestSensorRegisters();
  uint32_t baudUsed = sensorBaud;
  if (result != modbus.ku8MBSuccess) {
    baudUsed = sensorBaud == 9600 ? 4800 : 9600;
    Serial2.updateBaudRate(baudUsed);
    result = requestSensorRegisters();
    if (result == modbus.ku8MBSuccess) {
      sensorBaud = baudUsed;
    } else {
      Serial2.updateBaudRate(sensorBaud);
    }
  }

  if (result == modbus.ku8MBSuccess) {
    if (modbus.getResponseBuffer(MOISTURE_REGISTER) == 0xFFFF) {
      lastStatus = "Invalid sensor data";
      lastReading = SoilReading{};
      return false;
    }

    const float moisture =
      static_cast<float>(modbus.getResponseBuffer(MOISTURE_REGISTER)) / 10.0f;
    if (moisture <= 0.0f) {
      lastReading = SoilReading{};
      lastStatus = "Waiting for soil";
      return true;
    }

    const float rawNitrogen = static_cast<float>(modbus.getResponseBuffer(NITROGEN_REGISTER));
    const float rawPhosphorus = static_cast<float>(modbus.getResponseBuffer(PHOSPHORUS_REGISTER));
    const float rawPotassium = static_cast<float>(modbus.getResponseBuffer(POTASSIUM_REGISTER));
    SoilReading reading;
    reading.ph = static_cast<float>(modbus.getResponseBuffer(PH_REGISTER)) / 10.0f;
    reading.ec = static_cast<float>(modbus.getResponseBuffer(EC_REGISTER));
    reading.moisture = moisture;
    reading.temperature = static_cast<float>(static_cast<int16_t>(
      modbus.getResponseBuffer(TEMPERATURE_REGISTER))) / 10.0f;

    reading.nitrogen = calibrateNpk(rawNitrogen, NITROGEN_SLOPE, NITROGEN_OFFSET);
    reading.phosphorus = calibrateNpk(rawPhosphorus, PHOSPHORUS_SLOPE,
                                      PHOSPHORUS_OFFSET);
    reading.potassium = calibrateNpk(rawPotassium, POTASSIUM_SLOPE, POTASSIUM_OFFSET);

    lastReading = reading;
    lastStatus = "Sensor ready";
    Serial.print("Sensor reply at ");
    Serial.print(baudUsed);
    Serial.println(" baud");
    return true;
  }

  lastStatus = "Sensor read failed";
  lastReading = SoilReading{};
  Serial.print("Modbus read failed at ");
  Serial.print(configuredBaud);
  Serial.print(" and ");
  Serial.print(baudUsed);
  Serial.print(" baud, response code: ");
  Serial.println(result);
  return false;
}

void beginScanning(bool clearCurrentReading) {
  scanningActive = true;
  scanPollPending = true;
  scanHasLoggedReading = false;
  lastSensorPoll = millis();
  lastLoggedReading = 0;
  if (clearCurrentReading) {
    lastReading = SoilReading{};
    lastStatus = "Scanning...";
  }
  if (readingView) {
    renderReading(lastReading);
  }
}

void stopScanning() {
  scanningActive = false;
  scanPollPending = false;
  lastStatus = "Scan stopped";
  if (readingView) {
    showMessage(lastStatus);
  }
}

void updateActiveScan() {
  const uint32_t now = millis();
  if (!scanPollPending && now - lastSensorPoll < SCAN_POLL_INTERVAL_MS) {
    return;
  }

  scanPollPending = false;
  lastSensorPoll = now;
  readSensorFromModbus();
  soilProbePresent = lastReading.moisture > 0.0f;

  if (lastReading.moisture > 0.0f &&
      (!scanHasLoggedReading || now - lastLoggedReading >= SCAN_DURATION_MS)) {
    appendReadingToLog(lastReading);
    scanHasLoggedReading = true;
    lastLoggedReading = now;
  }

  if (readingView) {
    renderReading(lastReading);
    showMessage(lastStatus);
  }
}

void checkForSoilInsertion() {
  static uint32_t lastProbeCheck = 0;
  if (scanningActive || historyView ||
      millis() - lastProbeCheck < SCAN_POLL_INTERVAL_MS) {
    return;
  }
  lastProbeCheck = millis();

  if (!readSensorFromModbus()) {
    return;
  }

  if (lastReading.moisture <= 0.0f) {
    soilProbePresent = false;
    return;
  }

  if (!soilProbePresent) {
    soilProbePresent = true;
    beginScanning(false);
    scanPollPending = false;
    lastSensorPoll = millis();
    appendReadingToLog(lastReading);
    scanHasLoggedReading = true;
    lastLoggedReading = millis();
    readingView = true;
    renderReading(lastReading);
    showMessage(lastStatus);
  }
}

void initTft() {
  pinMode(TFT_BL, OUTPUT);
  setBacklight(true);

  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(3);
  tft.fillScreen(ST7735_BLACK);
  tft.setTextWrap(false);
}

void initButtons() {
  pinMode(BTN_UP, INPUT_PULLUP);
  pinMode(BTN_DOWN, INPUT_PULLUP);
  pinMode(BTN_OK, INPUT_PULLUP);
}

void initRs485() {
  pinMode(RS485_DE, OUTPUT);
  pinMode(RS485_RE, OUTPUT);
  digitalWrite(RS485_DE, LOW);
  digitalWrite(RS485_RE, LOW);

  Serial2.begin(sensorBaud, SERIAL_8N1, RS485_RX, RS485_TX);
  modbus.begin(SENSOR_SLAVE_ID, Serial2);
  modbus.preTransmission([]() {
    digitalWrite(RS485_DE, HIGH);
    digitalWrite(RS485_RE, HIGH);
  });
  modbus.postTransmission([]() {
    digitalWrite(RS485_DE, LOW);
    digitalWrite(RS485_RE, LOW);
  });
}

bool startAccessPoint() {
  bool started = WiFi.mode(WIFI_AP);
  if (started) {
    WiFi.setTxPower(WIFI_POWER_2dBm);
    started = WiFi.softAP(AP_SSID, AP_PASSWORD);
  }
  if (!started) {
    Serial.println("AP start failed; retrying");
    WiFi.mode(WIFI_OFF);
    delay(250);
    started = WiFi.mode(WIFI_AP);
    if (started) {
      WiFi.setTxPower(WIFI_POWER_2dBm);
      started = WiFi.softAP(AP_SSID, AP_PASSWORD);
    }
  }

  delay(1000);
  if (started) {
    Serial.print("AP SSID: ");
    Serial.println(AP_SSID);
    Serial.print("AP IP: ");
    Serial.println(WiFi.softAPIP());
    lastStatus = "WiFi up";
  } else {
    Serial.println("ERROR: AP failed to start");
    lastStatus = "WiFi AP failed";
  }
  return started;
}

void handleOnBoardButtons() {
  static unsigned long lastPress = 0;
  static bool pressHandled = false;
  const bool upPressed = digitalRead(BTN_UP) == LOW;
  const bool downPressed = digitalRead(BTN_DOWN) == LOW;
  const bool okPressed = digitalRead(BTN_OK) == LOW;

  if (!upPressed && !downPressed && !okPressed) {
    pressHandled = false;
    return;
  }

  if (pressHandled || millis() - lastPress < BUTTON_DEBOUNCE_MS) {
    return;
  }
  pressHandled = true;
  lastPress = millis();

  if (readingView) {
    if (okPressed) {
      stopScanning();
      readingView = false;
      renderMenu();
    }
    return;
  }

  if (historyView) {
    if (upPressed) {
      if (historyOffset > 0) {
        --historyOffset;
        renderHistory();
      } else {
        showMessage("Newest scan");
      }
      return;
    }

    if (downPressed) {
      ++historyOffset;
      if (!loadHistoryRecord(historyOffset, lastReading)) {
        --historyOffset;
        showMessage("Oldest scan");
      } else {
        renderHistory();
      }
      return;
    }

    if (okPressed) {
      historyView = false;
      historyOffset = 0;
      renderMenu();
      return;
    }
  }

  if (upPressed) {
    menuIndex = (menuIndex + menuCount - 1) % menuCount;
    renderMenu();
    return;
  }

  if (downPressed) {
    menuIndex = (menuIndex + 1) % menuCount;
    renderMenu();
    return;
  }

  if (okPressed) {
    if (menuIndex == 0) {
      if (scanningActive) {
        stopScanning();
        renderMenu();
      } else {
        readingView = true;
        beginScanning(true);
        showMessage(lastStatus);
      }
    } else if (menuIndex == 1) {
      historyView = true;
      historyOffset = 0;
      renderHistory();
    }
  }
}

void setup() {
  Serial.begin(115200);
  initTft();
  initButtons();
  initRs485();
  if (ENABLE_WIFI_AP) {
    accessPointStarted = startAccessPoint();
  }
  // prepare filesystem for history logging
  if (!SPIFFS.begin(true)) {
    Serial.println("Warning: SPIFFS mount failed");
  } else if (!migrateLegacyLog()) {
    Serial.println("Warning: saved history migration failed");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/scan", HTTP_GET, []() {
    if (readSensorFromModbus()) {
      if (lastReading.moisture > 0.0f) {
        appendReadingToLog(lastReading);
      }
      server.send(200, "application/json", buildJson());
    } else {
      server.send(500, "text/plain", "Sensor read failed");
    }
  });
  server.on("/download", HTTP_GET, handleDownload);
  server.on("/history", HTTP_GET, handleHistory);
  server.on("/history/download", HTTP_GET, handleHistoryDownload);
  server.on("/readings", HTTP_GET, []() {
    server.send(200, "application/json", buildJson());
  });
  server.onNotFound(handleNotFound);
  if (accessPointStarted) {
    server.begin();
  }

  renderMenu();
  Serial.println(accessPointStarted ? "Setup complete; AP enabled" : "Setup complete; AP disabled");
}

void loop() {
  static uint32_t lastHeartbeat = 0;
  if (accessPointStarted) {
    server.handleClient();
  }
  handleOnBoardButtons();
  if (scanningActive) {
    updateActiveScan();
  } else {
    checkForSoilInsertion();
  }

  const uint32_t now = millis();
  if (now - lastHeartbeat >= 5000) {
    lastHeartbeat = now;
    Serial.println(accessPointStarted ? "Firmware running; AP enabled" : "Firmware running; AP disabled");
  }
}