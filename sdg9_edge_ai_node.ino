/**
 * ============================================================================
 * UN SDG GOAL 9: EDGE AI PREDICTIVE MAINTENANCE NODE FOR DEFENSE SMEs
 * Target Board : ESP32-C3 Super Mini (3.3V Logic Only — NOT 5V Tolerant)
 * Sensors      : MPU6050 (Vibration), DS18B20 (Temp), ACS712 (Current)
 * Outputs      : 0.96" I2C OLED (SSD1306), 5V Relay, 3-Pin Buzzer
 * Dashboard    : Air-Gapped Local Wi-Fi AP -> http://192.168.4.1
 *                SSID: Defense_SME_EdgeAI | PASS: sdg9project
 *
 * Arduino IDE Libraries Required:
 *   - Adafruit MPU6050
 *   - Adafruit SSD1306
 *   - Adafruit GFX Library
 *   - OneWire
 *   - DallasTemperature
 * ============================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// ── 1. ESP32-C3 SUPER MINI PIN DEFINITIONS ──────────────────────────────────
#define PIN_I2C_SDA       6   // Shared I2C Data  (MPU6050 + OLED)
#define PIN_I2C_SCL       7   // Shared I2C Clock (MPU6050 + OLED)
#define PIN_DS18B20       4   // OneWire Temp Probe (4.7k pull-up to 3V3)
#define PIN_ACS712        0   // ADC1_CH0 (via 1k/2k voltage divider)
#define PIN_RELAY         3   // 5V Relay IN (Motor Auto-Cutoff)
#define PIN_BUZZER        10  // 3-Pin Buzzer 'S' Pin
#define PIN_RESET_BTN     9   // Onboard BOOT button (Active LOW)
#define PIN_STATUS_LED    8   // Onboard Blue LED (Active LOW on C3 Super Mini)

// Set according to your relay module (HIGH = Active-HIGH, LOW = Active-LOW)
#define RELAY_MOTOR_ON    HIGH
#define RELAY_MOTOR_OFF   LOW

// Set to false if your 3-pin buzzer only clicks with HIGH (passive buzzer)
#define BUZZER_IS_ACTIVE  true

// ACS712 sensitivity scaled by 2k/(1k+2k) voltage divider (0.6667):
//   ACS712-5A  -> 0.185 * 0.6667 = 0.1233 V/A
//   ACS712-20A -> 0.100 * 0.6667 = 0.0667 V/A
//   ACS712-30A -> 0.066 * 0.6667 = 0.0440 V/A
const float ACS_DIVIDED_V_PER_A = 0.0667f;

// ── 2. DISPLAY & SENSOR OBJECTS ─────────────────────────────────────────────
#define SCREEN_WIDTH      128
#define SCREEN_HEIGHT     64
#define OLED_RESET        -1
#define OLED_I2C_ADDR     0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Adafruit_MPU6050 mpu;
OneWire oneWire(PIN_DS18B20);
DallasTemperature tempSensor(&oneWire);
WebServer server(80);

// ── 3. AIR-GAPPED WI-FI ACCESS POINT CREDENTIALS ────────────────────────────
const char* AP_SSID = "Defense_SME_EdgeAI";
const char* AP_PASS = "sdg9project";

// ── 4. BASELINE & 3-TIER ANOMALY THRESHOLDS ─────────────────────────────────
float baselineVibrationG = 0.12f;
float baselineCurrentA   = 0.40f;
float zeroCurrentVoltage = 1.67f;  // ~2.5V * (2/3 divider)

const float WARN_VIB_MULTIPLIER = 1.40f;  // +40% vibration -> Bearing Wear
const float CRIT_VIB_MULTIPLIER = 2.20f;  // +120% vibration -> Severe Fault
const float WARN_TEMP_C         = 45.0f;  // Warning casing temp (°C)
const float CRIT_TEMP_C         = 58.0f;  // Critical overheat cutoff (°C)
const float CRIT_CURRENT_ADD_A  = 0.65f;  // +0.65A surge -> Mechanical Jam

// ── 5. LIVE TELEMETRY & STATE ───────────────────────────────────────────────
bool mpuAvailable  = false;
bool oledAvailable = false;

float liveVibrationG = 0.0f;
float liveTempC      = 28.0f;
float liveCurrentA   = 0.0f;

int    healthStatus   = 0;  // 0 = HEALTHY, 1 = WARNING, 2 = CRITICAL CUTOFF
bool   faultLatched   = false;
int    warningStreak  = 0;
int    criticalStreak = 0;
String faultReason    = "Normal Operation";

unsigned long lastSampleMs = 0;
const unsigned long SAMPLE_INTERVAL_MS = 250; // 4 Hz telemetry loop

// ── 6. BUZZER HELPER (ACTIVE OR PASSIVE) ────────────────────────────────────
void setBuzzer(bool on) {
  if (BUZZER_IS_ACTIVE) {
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
  } else {
    if (on) tone(PIN_BUZZER, 2000);
    else    noTone(PIN_BUZZER);
  }
}

// ── 7. READ DYNAMIC VIBRATION RMS (g) FROM MPU6050 ──────────────────────────
float readVibrationRMS(int samples = 24) {
  if (!mpuAvailable) return 0.0f;
  double sumSq = 0.0;
  for (int i = 0; i < samples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    float totalG = sqrt(a.acceleration.x * a.acceleration.x +
                        a.acceleration.y * a.acceleration.y +
                        a.acceleration.z * a.acceleration.z) / 9.80665f;
    float dynamicG = fabs(totalG - 1.0f);
    sumSq += dynamicG * dynamicG;
    delay(2);
  }
  return sqrt(sumSq / samples);
}

// ── 8. READ MOTOR CURRENT (A) FROM ACS712 VIA CALIBRATED ADC1 ───────────────
float readMotorCurrentA(int samples = 30) {
  long mvSum = 0;
  for (int i = 0; i < samples; i++) {
    mvSum += analogReadMilliVolts(PIN_ACS712);
    delay(1);
  }
  float pinVoltage = (mvSum / (float)samples) / 1000.0f;
  return fabs(pinVoltage - zeroCurrentVoltage) / ACS_DIVIDED_V_PER_A;
}

// ── 9. STARTUP AUTO-CALIBRATION (5 SECONDS) ─────────────────────────────────
void runBaselineCalibration() {
  faultLatched   = false;
  healthStatus   = 0;
  warningStreak  = 0;
  criticalStreak = 0;
  faultReason    = "Calibrating Baseline";

  digitalWrite(PIN_RELAY, RELAY_MOTOR_ON);
  digitalWrite(PIN_STATUS_LED, LOW); // Onboard blue LED ON
  setBuzzer(false);

  if (oledAvailable) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(F("SDG-9 EDGE AI NODE"));
    display.println(F("--------------------"));
    display.println(F("Learning Healthy"));
    display.println(F("Motor Baseline..."));
    display.println(F("Keep Motor Steady!"));
    display.display();
  }

  delay(1500); // Allow motor spin-up to settle

  float vibAccum = 0.0f;
  float curAccum = 0.0f;
  const int calSteps = 12;

  for (int i = 0; i < calSteps; i++) {
    vibAccum += readVibrationRMS(24);
    curAccum += readMotorCurrentA(30);
    delay(150);
  }

  baselineVibrationG = max(0.06f, vibAccum / calSteps);
  baselineCurrentA   = max(0.15f, curAccum / calSteps);
  faultReason        = "All Parameters OK";

  // Double-beep confirmation
  for (int b = 0; b < 2; b++) {
    setBuzzer(true);
    delay(70);
    setBuzzer(false);
    delay(70);
  }
}

// ── 10. AIR-GAPPED WEB DASHBOARD (HTTP://192.168.4.1) ───────────────────────
void handleRoot() {
  String badgeColor = (healthStatus == 0) ? "#10b981" : ((healthStatus == 1) ? "#f59e0b" : "#ef4444");
  String statusText = (healthStatus == 0) ? "HEALTHY - NORMAL OPERATION" :
                      ((healthStatus == 1) ? "WARNING - SCHEDULE MAINTENANCE" :
                                             "CRITICAL FAULT - MOTOR CUTOFF");

  String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<meta http-equiv='refresh' content='2'>";
  html += "<title>Defense SME Edge AI Node</title>";
  html += "<style>";
  html += "body{font-family:Arial,sans-serif;background:#0f172a;color:#f8fafc;margin:0;padding:20px;text-align:center;}";
  html += ".hdr{font-size:12px;color:#38bdf8;letter-spacing:1px;font-weight:bold;margin-bottom:6px;}";
  html += "h1{font-size:21px;margin:0 0 14px;}";
  html += ".badge{background:" + badgeColor + ";color:#0f172a;font-weight:bold;padding:12px;border-radius:8px;font-size:16px;margin-bottom:14px;}";
  html += ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:12px;max-width:600px;margin:0 auto 16px;}";
  html += ".card{background:#1e293b;padding:14px;border-radius:8px;border-top:3px solid #0284c7;}";
  html += ".lbl{font-size:11px;color:#94a3b8;text-transform:uppercase;}";
  html += ".val{font-size:24px;font-weight:bold;margin:6px 0;}";
  html += ".sub{font-size:11px;color:#64748b;}";
  html += ".btn{display:inline-block;background:#0284c7;color:#fff;text-decoration:none;padding:12px 20px;border-radius:6px;font-weight:bold;}";
  html += "</style></head><body>";
  html += "<div class='hdr'>UN SDG GOAL 9 | AIR-GAPPED LOCAL TELEMETRY</div>";
  html += "<h1>Defense SME Edge AI Maintenance Node</h1>";
  html += "<div class='badge'>" + statusText + "</div>";
  html += "<p style='color:#cbd5e1;margin-top:0;'>Diagnosis: <b>" + faultReason + "</b></p>";
  html += "<div class='grid'>";
  html += "<div class='card'><div class='lbl'>Vibration (RMS)</div><div class='val'>" + String(liveVibrationG, 2) + " g</div><div class='sub'>Base: " + String(baselineVibrationG, 2) + " g</div></div>";
  html += "<div class='card'><div class='lbl'>Casing Temp</div><div class='val'>" + String(liveTempC, 1) + " &deg;C</div><div class='sub'>Limit: " + String(CRIT_TEMP_C, 0) + " &deg;C</div></div>";
  html += "<div class='card'><div class='lbl'>Motor Current</div><div class='val'>" + String(liveCurrentA, 2) + " A</div><div class='sub'>Base: " + String(baselineCurrentA, 2) + " A</div></div>";
  html += "</div>";
  html += "<a class='btn' href='/reset'>Reset Relay &amp; Recalibrate Baseline</a>";
  html += "</body></html>";

  server.send(200, "text/html", html);
}

void handleReset() {
  runBaselineCalibration();
  server.sendHeader("Location", "/");
  server.send(303);
}

// ── 11. OLED DISPLAY UPDATE ─────────────────────────────────────────────────
void updateOLED() {
  if (!oledAvailable) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  if (healthStatus == 0)      display.println(F("STATUS: [ HEALTHY ]"));
  else if (healthStatus == 1) display.println(F("STATUS: [!WARNING!]"));
  else                        display.println(F("STATUS: [CUTOFF!!]"));

  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  display.setCursor(0, 15);
  display.print(F("Vib : "));
  display.print(liveVibrationG, 2);
  display.print(F("g (B:"));
  display.print(baselineVibrationG, 2);
  display.println(F(")"));

  display.setCursor(0, 27);
  display.print(F("Temp: "));
  display.print(liveTempC, 1);
  display.println(F(" C"));

  display.setCursor(0, 39);
  display.print(F("Curr: "));
  display.print(liveCurrentA, 2);
  display.print(F("A (B:"));
  display.print(baselineCurrentA, 2);
  display.println(F(")"));

  display.setCursor(0, 53);
  display.println(faultReason.substring(0, 21));
  display.display();
}

// ── 12. SETUP ───────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);
  pinMode(PIN_RESET_BTN, INPUT_PULLUP);
  analogReadResolution(12);

  oledAvailable = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
  if (!oledAvailable) {
    Serial.println(F("Warning: OLED not found at 0x3C. Check SDA=6, SCL=7."));
  }

  mpuAvailable = mpu.begin();
  if (!mpuAvailable) {
    Serial.println(F("Warning: MPU6050 not found at 0x68. Check SDA=6, SCL=7."));
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  tempSensor.begin();

  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/reset", handleReset);
  server.begin();

  runBaselineCalibration();
}

// ── 13. MAIN REAL-TIME LOOP ─────────────────────────────────────────────────
void loop() {
  server.handleClient();

  if (digitalRead(PIN_RESET_BTN) == LOW) {
    delay(50);
    if (digitalRead(PIN_RESET_BTN) == LOW) {
      runBaselineCalibration();
    }
  }

  if (millis() - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = millis();

    liveVibrationG = readVibrationRMS(24);
    tempSensor.requestTemperatures();
    float rawTemp = tempSensor.getTempCByIndex(0);
    if (rawTemp > -40.0f && rawTemp < 125.0f) {
      liveTempC = rawTemp;
    }
    liveCurrentA = readMotorCurrentA(30);

    if (!faultLatched) {
      bool isCritVib  = (liveVibrationG > baselineVibrationG * CRIT_VIB_MULTIPLIER) && (liveVibrationG > 0.35f);
      bool isCritCurr = (liveCurrentA > baselineCurrentA + CRIT_CURRENT_ADD_A);
      bool isCritTemp = (liveTempC >= CRIT_TEMP_C);

      bool isWarnVib  = (liveVibrationG > baselineVibrationG * WARN_VIB_MULTIPLIER) && (liveVibrationG > 0.18f);
      bool isWarnTemp = (liveTempC >= WARN_TEMP_C);

      if (isCritVib || isCritCurr || isCritTemp) {
        criticalStreak++;
        if (criticalStreak >= 3) { // ~0.75s persistence rejects noise
          healthStatus = 2;
          faultLatched = true;
          digitalWrite(PIN_RELAY, RELAY_MOTOR_OFF);
          if (isCritCurr)      faultReason = "Motor Jam / Overload!";
          else if (isCritVib)  faultReason = "Severe Shaft Fault!";
          else                 faultReason = "Critical Overheat!";
        }
      } else {
        criticalStreak = 0;
        if (isWarnVib || isWarnTemp) {
          warningStreak++;
          if (warningStreak >= 4) { // ~1.0s persistence
            healthStatus = 1;
            faultReason  = isWarnVib ? "Bearing Wear / Imbal." : "High Casing Temp";
          }
        } else {
          warningStreak = 0;
          healthStatus  = 0;
          faultReason   = "All Parameters OK";
        }
      }
    }

    // Two-tier local alert indicators
    if (healthStatus == 0) {
      digitalWrite(PIN_STATUS_LED, LOW); // Solid ON = Healthy
      setBuzzer(false);
    } else if (healthStatus == 1) {
      digitalWrite(PIN_STATUS_LED, ((millis() / 500) % 2 == 0) ? LOW : HIGH);
      setBuzzer((millis() / 500) % 2 == 0);
    } else {
      digitalWrite(PIN_STATUS_LED, ((millis() / 150) % 2 == 0) ? LOW : HIGH);
      setBuzzer(true); // Continuous alarm on relay cutoff
    }

    updateOLED();

    // CSV stream for Arduino Serial Plotter (115200 baud)
    Serial.print("Vibration_g:");
    Serial.print(liveVibrationG, 3);
    Serial.print(",Baseline_Vib_g:");
    Serial.print(baselineVibrationG, 3);
    Serial.print(",Current_A:");
    Serial.print(liveCurrentA, 2);
    Serial.print(",Temp_C:");
    Serial.print(liveTempC, 1);
    Serial.print(",Status_Level:");
    Serial.println(healthStatus);
  }
}