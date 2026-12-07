#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <ESP32Servo.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

const char* AP_SSID = "M-HBS-Telemetry";
const char* AP_PASS = "12345678";

// ================= KONFIGURASI PIN =================
#define I2C_SDA_PIN        21
#define I2C_SCL_PIN        22

#define BTN_PIN            18   // Push button rem ke GND (INPUT_PULLUP, aktif LOW)
#define NTC_FRONT_PIN      39   // VN (ADC1) - NTC Depan
#define NTC_REAR_PIN       34   // ADC1      - NTC Belakang
#define SERVO_FRONT_PIN    4    // Servo Rem Depan (GPIO 4)
#define SERVO_REAR_PIN     16   // Servo Rem Belakang (GPIO 16)
#define BUZZER_PIN         23   // Buzzer

// PIN RIG PENGUJIAN (CLOSED-LOOP TILT & MOTOR L298N)
#define SERVO_TILT_PIN     17   // Servo Penggeser Gyro Closed-Loop (GPIO 17)
#define MOTOR_PWM_PIN      5    // PWM Motor L298N (2 roda paralel, 60 Hz)

// ================= KONFIGURASI PWM MOTOR (60 Hz) =================
const int   MOTOR_PWM_FREQ_HZ = 60;
const int   MOTOR_PWM_RES_BIT = 8;
const float MAX_SLOPE_FOR_PWM = 25.0f;

// ================= KONFIGURASI OLED 0.91" (128x32) =================
#define SCREEN_WIDTH       128
#define SCREEN_HEIGHT      32
#define OLED_RESET         -1
#define OLED_ADDR          0x3C

// ================= KONFIGURASI NTC 100K + R 150K =================
const float SERIES_RESISTOR = 150000.0f;
const float NTC_R0          = 100000.0f;
const float NTC_T0_K        = 298.15f;
const float NTC_BETA        = 3950.0f;

// ================= PARAMETER AMBANG BATAS =================
const float HILL_ANGLE_ON_DEG = 10.0f;  // >= 10 deg = M-HBS; < 10 deg (0 deg) = Rem Biasa

#ifdef LAB_TEST_MODE
  const float TEMP_WARN_C     = 45.0f;
  const float TEMP_DANGER_C   = 60.0f;
#else
  const float TEMP_WARN_C     = 140.0f; // Acuan Wet Boiling Point DOT 3
  const float TEMP_DANGER_C   = 155.0f; // Acuan Wet Boiling Point DOT 4
#endif

const float TEMP_DIFF_SWITCH  = 10.0f;

// ================= KONSTANTA ML (HASIL TRAINING Brake_Temp.csv) =================
const float ML_SLOPE_NORM      = 0.036875f; // 3.3187 / 90.0
const float ML_INTERCEPT_NORM  = 0.015700f; // 1.4130 / 90.0

// Kompensasi percepatan dinamis MPU6050
const float ACC_THRUST_GAIN    = 0.08f;
const float ACC_DEADBAND_MS2   = 0.30f;
const float ACC_FILTER_ALPHA   = 0.25f;

// Durasi pergantian adaptif M-HBS
const float DUR_MAX_MS         = 2500.0f;
const float DUR_MIN_MS         = 700.0f;

// Rem depan 70% (anti-nyungsep) + overlap 400 ms + rasio rem biasa di 0 deg
const float FRONT_BRAKE_FACTOR = 0.70f;
const float MANUAL_BRAKE_RATIO = 0.65f;
const unsigned long OVERLAP_MS = 400;

// ================= PARAMETER CLOSED-LOOP SERVO TILT (PIN 17) =================
const float TILT_KP            = 0.35f;
const float TILT_DEADBAND_DEG  = 0.40f;
const float TILT_MAX_STEP_DEG  = 2.0f;
const int   TILT_SERVO_MIN     = 0;
const int   TILT_SERVO_MAX     = 180;

// ================= TIMER NON-BLOCKING =================
const unsigned long BUZZ_ON_MS         = 150;
const unsigned long BUZZ_OFF_MS        = 500;
const unsigned long TILT_INTERVAL_MS   = 50;
const unsigned long SENSOR_INTERVAL_MS = 100;
const unsigned long OLED_INTERVAL_MS   = 200;

// ================= OBJEK PERANGKAT =================
MPU6050 mpu(Wire);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Servo servoFront;
Servo servoRear;
Servo servoTilt;
ESP32PWM motorPwm;
WebServer server(80);
Preferences prefs;

// ================= DATA KALIBRASI SELURUH SENSOR (NVS) =================
// 1. Servo Rem Depan & Belakang
int   calFrontMin    = 0;
int   calFrontMax    = 30;
int   calRearMin     = 0;
int   calRearMax     = 30;

// 2. Batas Auto-PWM 60 Hz
int   pwmMinPct      = 50;
int   pwmMaxPct      = 80;
int   pwmBrakeMinPct = 0;

// 3. Sensor Suhu NTC (Kalibrasi 1-Titik Suhu Ruang, default 27.0 C)
float calRefRoomTempC = 27.0f;
float calT1Offset     = 0.0f;
float calT2Offset     = 0.0f;

// 4. Sensor MPU6050 (Kalibrasi 0 deg & Baseline Gravitasi 1g)
float calPitchOffset  = 0.0f;
float calAccBaseG     = 1.0f;
float calGyroYOff     = 0.0f;

// 5. Arah Servo Penggeser Closed-Loop
int   tiltServoDir    = 1;

bool  calMode         = false;

// ================= VARIABEL CLOSED-LOOP & SENSOR =================
bool  mpuReady         = false;
bool  tiltClosedLoop   = true;
float targetTiltDeg    = 0.0f;
float tiltServoPos     = 90.0f;
bool  tiltLocked       = false;

float motorCurrentPct  = 50.0f;
int   motorCurrentDuty = 128;

enum SystemState {
  STATE_STANDBY,
  STATE_MANUAL_BRAKE, // Pengereman biasa di 0 deg (< 10 deg) tanpa M-HBS
  STATE_ACTIVE,       // M-HBS aktif (>= 10 deg + tombol ON)
  STATE_BAHAYA        // Fail-safe overheat
};
SystemState currentState = STATE_STANDBY;

enum BrakePhase {
  PHASE_OFF,
  PHASE_MANUAL,
  PHASE_REAR,
  PHASE_OVERLAP_TO_FRONT,
  PHASE_FRONT,
  PHASE_OVERLAP_TO_REAR
};
BrakePhase brakePhase = PHASE_OFF;

float pitchRawDeg     = 0.0f;   // Sudut mentah MPU6050
float pitchDeg        = 0.0f;   // Sudut terkalibrasi (dipakai sistem)
float linearAccMs2    = 0.0f;
float tempFrontRaw    = 0.0f;   // Suhu mentah NTC Depan
float tempRearRaw     = 0.0f;   // Suhu mentah NTC Belakang
float tempFront       = 0.0f;   // Suhu terkalibrasi NTC Depan
float tempRear        = 0.0f;   // Suhu terkalibrasi NTC Belakang
int   rawFrontAdc     = 0;
int   rawRearAdc      = 0;
bool  ntcFrontOk      = false;
bool  ntcRearOk       = false;
bool  btnActive       = false;

int   cmdFrontDeg     = 0;
int   cmdRearDeg      = 0;
float thrustRatioNow  = 0.0f;
float thrustPct       = 0.0f;
unsigned long mlDurationMs    = 2500;
unsigned long lastInferenceUs = 0;

unsigned long lastTiltMs      = 0;
unsigned long lastSensorMs    = 0;
unsigned long lastOledMs      = 0;
unsigned long phaseStartMs    = 0;
unsigned long lastBuzzMs      = 0;
bool          buzzState       = false;

// ============================================================
// HALAMAN WEB TELEMETRI + KALIBRASI SELURUH SENSOR + CLOSED-LOOP
// ============================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>M-HBS v5.0 Full Test & Kalibrasi Sensor</title>
  <style>
    :root {
      --bg: #0b1120; --card: rgba(22, 33, 56, 0.85); --border: rgba(148, 163, 184, 0.18);
      --text: #e2e8f0; --muted: #94a3b8; --blue: #38bdf8; --green: #22c55e;
      --amber: #f59e0b; --red: #ef4444; --purple: #a855f7; --cyan: #06b6d4;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: 'Segoe UI', system-ui, sans-serif; }
    body { background: radial-gradient(circle at top right, #172554, var(--bg) 60%); color: var(--text); min-height: 100vh; padding: 16px; }
    .wrap { max-width: 1020px; margin: 0 auto; }
    header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 16px; padding-bottom: 12px; border-bottom: 1px solid var(--border); gap: 10px; flex-wrap: wrap; }
    h1 { font-size: 1.2rem; }
    .sub { font-size: 0.78rem; color: var(--muted); }
    .pill { padding: 6px 14px; border-radius: 999px; font-weight: 700; font-size: 0.82rem; background: #1e293b; border: 1px solid var(--border); }
    .pill.STANDBY   { color: var(--blue); border-color: var(--blue); }
    .pill.REM_BIASA { color: var(--cyan); border-color: var(--cyan); background: rgba(6,182,212,0.14); }
    .pill.ACTIVE    { color: var(--amber); border-color: var(--amber); background: rgba(245,158,11,0.14); }
    .pill.BAHAYA    { color: #fff; background: var(--red); border-color: var(--red); animation: pulse 0.8s infinite; }
    .pill.KALIBRASI { color: var(--green); border-color: var(--green); background: rgba(34,197,94,0.15); }
    @keyframes pulse { 0%,100% { opacity: 1; } 50% { opacity: 0.45; } }
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(215px, 1fr)); gap: 12px; margin-bottom: 14px; }
    .card { background: var(--card); backdrop-filter: blur(10px); border: 1px solid var(--border); border-radius: 14px; padding: 14px 16px; margin-bottom: 14px; }
    .grid .card { margin-bottom: 0; }
    .label { font-size: 0.75rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.6px; }
    .val { font-size: 1.65rem; font-weight: 700; margin: 6px 0 4px; }
    .unit { font-size: 0.88rem; font-weight: 500; color: var(--muted); }
    .meta { font-size: 0.77rem; color: var(--muted); }
    .cal-head { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px; flex-wrap: wrap; gap: 8px; }
    .cal-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(290px, 1fr)); gap: 14px; }
    .cal-box { background: rgba(15, 23, 42, 0.78); border: 1px solid var(--border); border-radius: 12px; padding: 12px; }
    .slider-row { display: flex; align-items: center; gap: 10px; margin: 9px 0; }
    input[type=range] { flex: 1; accent-color: var(--blue); cursor: pointer; }
    input[type=number] { width: 82px; padding: 6px 8px; border-radius: 6px; border: 1px solid var(--border); background: #0f172a; color: var(--text); font-weight: 700; text-align: center; }
    .deg-badge { min-width: 54px; text-align: center; font-weight: 700; color: var(--blue); background: #1e293b; padding: 4px 6px; border-radius: 6px; }
    .btn-row { display: flex; gap: 8px; flex-wrap: wrap; margin-top: 8px; }
    button { border: none; border-radius: 8px; padding: 8px 12px; font-size: 0.79rem; font-weight: 600; cursor: pointer; transition: 0.15s; }
    button:disabled { opacity: 0.4; cursor: not-allowed; }
    .btn-primary { background: var(--blue); color: #0b1120; }
    .btn-purple  { background: var(--purple); color: #fff; }
    .btn-save    { background: var(--green); color: #052e16; width: 100%; padding: 10px; margin-top: 12px; font-size: 0.88rem; }
    .btn-sec     { background: #334155; color: var(--text); }
    .btn-warn    { background: var(--amber); color: #0b1120; }
    .btn-target  { flex: 1; min-width: 60px; padding: 10px 8px; font-size: 0.92rem; background: #1e293b; color: var(--text); border: 1px solid var(--border); }
    .btn-target.active { background: var(--purple); color: #fff; border-color: #c084fc; }
    .ep-info { display: flex; justify-content: space-between; font-size: 0.79rem; color: var(--muted); margin-top: 8px; padding-top: 8px; border-top: 1px dashed var(--border); gap: 6px; flex-wrap: wrap; }
    .ep-info b { color: var(--text); }
    table { width: 100%; border-collapse: collapse; margin-top: 8px; font-size: 0.8rem; }
    th, td { padding: 7px 8px; border-bottom: 1px solid var(--border); text-align: left; }
    th { color: var(--muted); font-weight: 600; }
    td b { color: var(--blue); }
    canvas { width: 100%; height: 180px; display: block; margin-top: 8px; }
    .legend { display: flex; gap: 14px; flex-wrap: wrap; font-size: 0.75rem; color: var(--muted); margin-top: 6px; }
    .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 5px; }
    .msg { font-size: 0.8rem; color: var(--green); margin-top: 8px; text-align: center; min-height: 17px; }
  </style>
</head>
<body>
  <div class="wrap">
    <header>
      <div>
        <h1>M-HBS v5.0 — Full Test & Kalibrasi Seluruh Sensor</h1>
        <div class="sub">MPU6050 Closed-Loop + Kalibrasi NTC Suhu Ruang (27°C) + Rem Biasa 0° + NVS</div>
      </div>
      <div id="stateBadge" class="pill STANDBY">STANDBY</div>
    </header>

    <div class="grid">
      <div class="card">
        <div class="label">Sudut MPU6050 (<span id="mpuStat">OK</span>)</div>
        <div class="val"><span id="pitch">0.0</span><span class="unit"> °</span></div>
        <div class="meta">Raw: <b id="pitchRaw">0.0°</b> | Tombol: <b id="btn">OFF</b> | Acc: <b id="acc">0.00</b></div>
      </div>
      <div class="card">
        <div class="label">Auto-PWM Motor 60Hz (Pin 5)</div>
        <div class="val"><span id="pwmPct">50</span><span class="unit"> %</span></div>
        <div class="meta">Duty: <b id="pwmDuty">128</b>/255 | Thrust: <b id="thrust">0%</b></div>
      </div>
      <div class="card">
        <div class="label">Suhu Kaliper Terkalibrasi</div>
        <div class="val" style="font-size:1.45rem;"><span id="t1">--</span> / <span id="t2">--</span><span class="unit"> °C</span></div>
        <div class="meta">Servo D(4): <b id="sFront">0°</b> | B(16): <b id="sRear">0°</b></div>
      </div>
      <div class="card">
        <div class="label">Fase Pengereman</div>
        <div class="val" style="font-size:1.3rem;"><span id="phase">OFF</span></div>
        <div class="meta">Durasi: <b id="dur">0</b> ms | ML: <b id="mlUs">0</b> µs | <b id="conn">...</b></div>
      </div>
    </div>

    <!-- PANEL 1: KALIBRASI SUHU RUANG (27°C) & MPU6050 + REKAP SELURUH SENSOR -->
    <div class="card" style="border-color: rgba(34,197,94,0.45);">
      <div class="cal-head">
        <div>
          <div class="label" style="color:#4ade80;">Kalibrasi Seluruh Sensor (Tampil di Web & Serial Monitor)</div>
          <div class="meta">Kalibrasi NTC cukup 1 titik pada suhu ruang (default 27,0°C). Semua hasil disimpan ke NVS.</div>
        </div>
        <button class="btn-sec" onclick="printSerial()">Cetak Rekap ke Serial Monitor</button>
      </div>

      <div class="cal-grid">
        <div class="cal-box">
          <div class="label">Kalibrasi Sensor Suhu NTC (Suhu Ruang)</div>
          <div class="slider-row">
            <span class="meta">Suhu Ruang Ref (°C):</span>
            <input type="number" id="inRoomTemp" step="0.1" value="27.0">
            <button class="btn-primary" onclick="calNtc()">Kalibrasi NTC</button>
            <button class="btn-sec" onclick="resetNtc()">Reset</button>
          </div>
          <div class="ep-info">
            <span>T1 Raw: <b id="t1Raw">--</b> | Off: <b id="t1Off">0.00</b></span>
            <span>T2 Raw: <b id="t2Raw">--</b> | Off: <b id="t2Off">0.00</b></span>
          </div>
          <div id="ntcMsg" class="msg"></div>
        </div>

        <div class="cal-box">
          <div class="label">Kalibrasi Sensor MPU6050 (0° & Baseline 1g)</div>
          <div class="meta" style="margin-top:6px;">Pastikan dudukan gyro datar (0°), lalu klik tombol di bawah untuk mengkalibrasi offset sudut dan akselerometer.</div>
          <div class="btn-row">
            <button class="btn-warn" onclick="zeroGyro()">Kalibrasi 0° MPU6050 (Simpan NVS)</button>
          </div>
          <div class="ep-info">
            <span>Pitch Off: <b id="pOff">0.00°</b></span>
            <span>Acc Base: <b id="aBase">1.000g</b></span>
            <span>GyroY Off: <b id="gYOff">0.00</b></span>
          </div>
          <div id="mpuMsg" class="msg"></div>
        </div>
      </div>

      <!-- TABEL REKAP DATA HASIL KALIBRASI SELURUH SENSOR -->
      <div style="margin-top:12px; overflow-x:auto;">
        <div class="label">Rekap Data Hasil Kalibrasi Seluruh Sensor (Aktif & Tersimpan di NVS)</div>
        <table>
          <thead>
            <tr>
              <th>Sensor / Aktuator</th>
              <th>Nilai Mentah (Raw)</th>
              <th>Parameter Kalibrasi (NVS)</th>
              <th>Nilai Akhir / Output</th>
            </tr>
          </thead>
          <tbody>
            <tr>
              <td>NTC Depan (GPIO 39)</td>
              <td id="recT1Raw">--</td>
              <td id="recT1Cal">Ref 27.0°C | Offset 0.00°C</td>
              <td><b id="recT1Out">--</b></td>
            </tr>
            <tr>
              <td>NTC Belakang (GPIO 34)</td>
              <td id="recT2Raw">--</td>
              <td id="recT2Cal">Ref 27.0°C | Offset 0.00°C</td>
              <td><b id="recT2Out">--</b></td>
            </tr>
            <tr>
              <td>MPU6050 Pitch & Acc (I2C)</td>
              <td id="recMpuRaw">--</td>
              <td id="recMpuCal">PitchOff 0.00° | Base 1.000g</td>
              <td><b id="recMpuOut">--</b></td>
            </tr>
            <tr>
              <td>Servo Rem Depan (GPIO 4)</td>
              <td>Rentang 0°–180°</td>
              <td id="recSfCal">0%: 0° | 100%: 30° (Limit 70%)</td>
              <td><b id="recSfOut">0°</b></td>
            </tr>
            <tr>
              <td>Servo Rem Belakang (GPIO 16)</td>
              <td>Rentang 0°–180°</td>
              <td id="recSrCal">0%: 0° | 100%: 30°</td>
              <td><b id="recSrOut">0°</b></td>
            </tr>
            <tr>
              <td>Servo Tilt (GPIO 17) & PWM (GPIO 5)</td>
              <td id="recPwmRaw">60 Hz (8-bit)</td>
              <td id="recPwmCal">Arah +1 | PWM 50–80% (Min 0%)</td>
              <td><b id="recPwmOut">50%</b></td>
            </tr>
          </tbody>
        </table>
      </div>
    </div>

    <!-- PANEL 2: CLOSED-LOOP PENGGESER GYRO (PIN 17) & BATAS PWM -->
    <div class="card" style="border-color: rgba(168,85,247,0.45);">
      <div class="cal-head">
        <div>
          <div class="label" style="color:#c084fc;">Kontrol Closed-Loop Penggeser Gyro (Servo Pin 17)</div>
          <div class="meta">Pilih target 0° (Rem Biasa), 10°, 15°, atau 20° (M-HBS). Servo Pin 17 menggeser hingga MPU6050 pas.</div>
        </div>
        <div class="btn-row" style="margin-top:0;">
          <button id="btnClToggle" class="btn-purple" onclick="toggleCL()">Closed-Loop: ON</button>
          <button id="btnDirToggle" class="btn-sec" onclick="toggleDir()">Arah: +1</button>
        </div>
      </div>

      <div class="cal-grid">
        <div class="cal-box">
          <div class="label">Target Sudut Uji MPU6050</div>
          <div class="btn-row" style="margin-top:10px;">
            <button id="tBtn0"  class="btn-target active" onclick="setTarget(0)">0°</button>
            <button id="tBtn10" class="btn-target" onclick="setTarget(10)">10°</button>
            <button id="tBtn15" class="btn-target" onclick="setTarget(15)">15°</button>
            <button id="tBtn20" class="btn-target" onclick="setTarget(20)">20°</button>
          </div>
          <div class="ep-info">
            <span>Target: <b id="tTarget">0°</b></span>
            <span>Servo Pin 17: <b id="tServo">90°</b></span>
            <span>Status: <b id="tLock">SEEKING</b></span>
          </div>
          <div id="tiltMsg" class="msg"></div>
        </div>

        <div class="cal-box">
          <div class="label">Batas Auto-PWM Motor (60 Hz)</div>
          <div class="slider-row">
            <span class="meta" style="min-width:86px;">Min (0°):</span>
            <input type="range" id="slPwmMin" min="0" max="100" value="50" oninput="updatePwmLimitsUI()">
            <span id="valPwmMin" class="deg-badge">50%</span>
          </div>
          <div class="slider-row">
            <span class="meta" style="min-width:86px;">Max (25°):</span>
            <input type="range" id="slPwmMax" min="0" max="100" value="80" oninput="updatePwmLimitsUI()">
            <span id="valPwmMax" class="deg-badge">80%</span>
          </div>
          <div class="slider-row">
            <span class="meta" style="min-width:86px; color:#f59e0b;">Full Thrust:</span>
            <input type="range" id="slPwmBrk" min="0" max="80" value="0" oninput="updatePwmLimitsUI()">
            <span id="valPwmBrk" class="deg-badge" style="color:#f59e0b;">0%</span>
          </div>
          <button class="btn-primary" style="width:100%;" onclick="savePwmLimits()">Simpan Batas PWM ke NVS</button>
          <div id="pwmMsg" class="msg"></div>
        </div>
      </div>
    </div>

    <!-- PANEL 3: KALIBRASI BRACKET SERVO REM -->
    <div class="card">
      <div class="cal-head">
        <div>
          <div class="label">Kalibrasi Batas Bracket Servo Rem (0% & 100% Thrust)</div>
          <div class="meta">Atur batas aman Servo Depan (Pin 4) & Belakang (Pin 16), lalu simpan ke NVS.</div>
        </div>
        <button id="btnCalToggle" class="btn-warn" onclick="toggleCalMode()">Mode Kalibrasi: OFF</button>
      </div>

      <div class="cal-grid">
        <div class="cal-box">
          <div class="label">Servo Rem Depan (GPIO 4)</div>
          <div class="slider-row">
            <input type="range" id="slFront" min="0" max="180" value="0" disabled oninput="moveServo('f', this.value)">
            <span id="valFront" class="deg-badge">0°</span>
          </div>
          <div class="btn-row">
            <button class="btn-sec cal-ctrl" disabled onclick="step('f', -1)">-1°</button>
            <button class="btn-sec cal-ctrl" disabled onclick="step('f', 1)">+1°</button>
            <button class="btn-primary cal-ctrl" disabled onclick="setPoint('f','min')">Set 0%</button>
            <button class="btn-primary cal-ctrl" disabled onclick="setPoint('f','max')">Set 100%</button>
          </div>
          <div class="ep-info">
            <span>Titik 0%: <b id="fMinTxt">0°</b></span>
            <span>Titik 100%: <b id="fMaxTxt">30°</b></span>
          </div>
        </div>

        <div class="cal-box">
          <div class="label">Servo Rem Belakang (GPIO 16)</div>
          <div class="slider-row">
            <input type="range" id="slRear" min="0" max="180" value="0" disabled oninput="moveServo('r', this.value)">
            <span id="valRear" class="deg-badge">0°</span>
          </div>
          <div class="btn-row">
            <button class="btn-sec cal-ctrl" disabled onclick="step('r', -1)">-1°</button>
            <button class="btn-sec cal-ctrl" disabled onclick="step('r', 1)">+1°</button>
            <button class="btn-primary cal-ctrl" disabled onclick="setPoint('r','min')">Set 0%</button>
            <button class="btn-primary cal-ctrl" disabled onclick="setPoint('r','max')">Set 100%</button>
          </div>
          <div class="ep-info">
            <span>Titik 0%: <b id="rMinTxt">0°</b></span>
            <span>Titik 100%: <b id="rMaxTxt">30°</b></span>
          </div>
        </div>
      </div>

      <button id="btnSave" class="btn-save cal-ctrl" disabled onclick="saveCalibration()">Simpan Kalibrasi Servo ke Memori ESP32 (NVS)</button>
      <div id="saveMsg" class="msg"></div>
    </div>

    <div class="card">
      <div class="label">Grafik Telemetri Real-Time</div>
      <canvas id="chart"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#38bdf8"></i>Sudut MPU (°)</span>
        <span><i class="dot" style="background:#a855f7"></i>PWM Motor (%)</span>
        <span><i class="dot" style="background:#f59e0b"></i>Suhu Depan (°C)</span>
        <span><i class="dot" style="background:#22c55e"></i>Suhu Belakang (°C)</span>
      </div>
    </div>
  </div>

  <script>
    const $ = id => document.getElementById(id);
    const hist = [];
    const MAX_PTS = 50;
    let isCalMode = false;
    let clOn = true;
    let tiltDir = 1;
    let curTarget = 0;
    let cal = { fMin: 0, fMax: 30, rMin: 0, rMax: 30, pwmMin: 50, pwmMax: 80, pwmBrkMin: 0, refT: 27.0, t1Off: 0, t2Off: 0, pOff: 0, aBase: 1.0, gYOff: 0 };

    function updateTargetButtons() {
      [0, 10, 15, 20].forEach(v => {
        const b = $('tBtn' + v);
        if (b) b.className = 'btn-target' + (curTarget === v ? ' active' : '');
      });
      $('tTarget').textContent = curTarget + '°';
    }

    function updateTiltUI() {
      $('btnClToggle').textContent = clOn ? 'Closed-Loop: ON' : 'Closed-Loop: OFF';
      $('btnClToggle').className = clOn ? 'btn-purple' : 'btn-sec';
      $('btnDirToggle').textContent = tiltDir > 0 ? 'Arah: +1' : 'Arah: -1';
      updateTargetButtons();
    }

    function updateCalUI() {
      $('fMinTxt').textContent = cal.fMin + '°';
      $('fMaxTxt').textContent = cal.fMax + '°';
      $('rMinTxt').textContent = cal.rMin + '°';
      $('rMaxTxt').textContent = cal.rMax + '°';
      $('btnCalToggle').textContent = isCalMode ? 'Mode Kalibrasi: ON (Klik Selesai)' : 'Mode Kalibrasi: OFF';
      $('btnCalToggle').className = isCalMode ? 'btn-primary' : 'btn-warn';
      $('slFront').disabled = !isCalMode;
      $('slRear').disabled  = !isCalMode;
      document.querySelectorAll('.cal-ctrl').forEach(b => b.disabled = !isCalMode);
    }

    function updatePwmLimitsUI() {
      let mn  = parseInt($('slPwmMin').value, 10);
      let mx  = parseInt($('slPwmMax').value, 10);
      let brk = parseInt($('slPwmBrk').value, 10);
      if (mn > mx)  { mx = mn;  $('slPwmMax').value = mx; }
      if (brk > mn) { brk = mn; $('slPwmBrk').value = brk; }
      $('valPwmMin').textContent = mn + '%';
      $('valPwmMax').textContent = mx + '%';
      $('valPwmBrk').textContent = brk + '%';
    }

    async function calNtc() {
      const ref = parseFloat($('inRoomTemp').value) || 27.0;
      const r = await fetch('/api/cal/ntc?ref=' + ref.toFixed(1));
      const d = await r.json();
      if (d.ok) {
        $('ntcMsg').textContent = `NTC terkalibrasi di ${ref.toFixed(1)}°C! Off T1:${d.t1Off.toFixed(2)}, T2:${d.t2Off.toFixed(2)} (NVS & Serial)`;
        loadInit();
      } else {
        $('ntcMsg').textContent = 'Gagal: pastikan sensor NTC terpasang.';
      }
    }

    async function resetNtc() {
      await fetch('/api/cal/ntc?reset=1');
      $('ntcMsg').textContent = 'Offset NTC direset ke 0.00°C.';
      loadInit();
    }

    async function zeroGyro() {
      $('mpuMsg').textContent = 'Mengkalibrasi 0° MPU6050 (jangan gerakkan rig)...';
      const r = await fetch('/api/tilt/zero');
      const d = await r.json();
      if (d.ok) {
        $('mpuMsg').textContent = `MPU6050 terkalibrasi! PitchOff:${d.pOff.toFixed(2)}° Base:${d.aBase.toFixed(3)}g (NVS & Serial)`;
        loadInit();
      } else {
        $('mpuMsg').textContent = 'MPU6050 tidak terdeteksi.';
      }
    }

    async function printSerial() {
      await fetch('/api/cal/print');
      $('ntcMsg').textContent = 'Rekap kalibrasi seluruh sensor dicetak ke Serial Monitor (115200 bps).';
    }

    async function setTarget(deg) {
      curTarget = deg;
      updateTargetButtons();
      await fetch('/api/tilt/target?deg=' + deg);
      $('tiltMsg').textContent = `Target diubah ke ${deg}°.`;
    }

    async function toggleCL() {
      clOn = !clOn;
      await fetch('/api/tilt/mode?on=' + (clOn ? '1' : '0'));
      updateTiltUI();
    }

    async function toggleDir() {
      tiltDir = -tiltDir;
      await fetch('/api/tilt/dir?d=' + tiltDir);
      updateTiltUI();
      loadInit();
    }

    async function savePwmLimits() {
      const mn  = parseInt($('slPwmMin').value, 10);
      const mx  = parseInt($('slPwmMax').value, 10);
      const brk = parseInt($('slPwmBrk').value, 10);
      const r = await fetch(`/api/test/pwmlim?min=${mn}&max=${mx}&brk=${brk}`);
      const d = await r.json();
      if (d.ok) {
        $('pwmMsg').textContent = `Tersimpan: Min ${mn}% | Max ${mx}% | Full Thrust ${brk}%`;
        loadInit();
      }
    }

    async function loadInit() {
      try {
        const r = await fetch('/api/cal/get', { cache: 'no-store' });
        const d = await r.json();
        cal = {
          fMin: d.fMin, fMax: d.fMax, rMin: d.rMin, rMax: d.rMax,
          pwmMin: d.pwmMin, pwmMax: d.pwmMax, pwmBrkMin: d.pwmBrkMin,
          refT: d.refT, t1Off: d.t1Off, t2Off: d.t2Off,
          pOff: d.pOff, aBase: d.aBase, gYOff: d.gYOff
        };
        isCalMode = d.calMode;
        clOn      = d.clOn;
        tiltDir   = d.tiltDir;
        curTarget = d.targetDeg;

        $('inRoomTemp').value = d.refT.toFixed(1);
        $('t1Off').textContent = (d.t1Off >= 0 ? '+' : '') + d.t1Off.toFixed(2) + '°C';
        $('t2Off').textContent = (d.t2Off >= 0 ? '+' : '') + d.t2Off.toFixed(2) + '°C';
        $('pOff').textContent  = (d.pOff  >= 0 ? '+' : '') + d.pOff.toFixed(2) + '°';
        $('aBase').textContent = d.aBase.toFixed(3) + 'g';
        $('gYOff').textContent = d.gYOff.toFixed(2);

        $('recT1Cal').textContent  = `Ref ${d.refT.toFixed(1)}°C | Off ${(d.t1Off>=0?'+':'')+d.t1Off.toFixed(2)}°C`;
        $('recT2Cal').textContent  = `Ref ${d.refT.toFixed(1)}°C | Off ${(d.t2Off>=0?'+':'')+d.t2Off.toFixed(2)}°C`;
        $('recMpuCal').textContent = `PitchOff ${(d.pOff>=0?'+':'')+d.pOff.toFixed(2)}° | Base ${d.aBase.toFixed(3)}g`;
        $('recSfCal').textContent  = `0%: ${d.fMin}° | 100%: ${d.fMax}° (Limit 70%)`;
        $('recSrCal').textContent  = `0%: ${d.rMin}° | 100%: ${d.rMax}°`;
        $('recPwmCal').textContent = `Arah ${d.tiltDir>0?'+1':'-1'} | PWM ${d.pwmMin}–${d.pwmMax}% (Min ${d.pwmBrkMin}%)`;

        $('slFront').value  = d.fMin;      $('valFront').textContent  = d.fMin + '°';
        $('slRear').value   = d.rMin;      $('valRear').textContent   = d.rMin + '°';
        $('slPwmMin').value = d.pwmMin;    $('valPwmMin').textContent = d.pwmMin + '%';
        $('slPwmMax').value = d.pwmMax;    $('valPwmMax').textContent = d.pwmMax + '%';
        $('slPwmBrk').value = d.pwmBrkMin; $('valPwmBrk').textContent = d.pwmBrkMin + '%';
        updateCalUI();
        updateTiltUI();
      } catch (e) {}
    }

    async function toggleCalMode() {
      isCalMode = !isCalMode;
      await fetch('/api/cal/mode?on=' + (isCalMode ? '1' : '0'));
      updateCalUI();
      $('saveMsg').textContent = isCalMode ? 'Mode kalibrasi aktif. Motor & closed-loop dijeda.' : 'Kembali ke mode normal.';
    }

    let moveTimer = null;
    function moveServo(side, val) {
      const v = parseInt(val, 10);
      if (side === 'f') { $('slFront').value = v; $('valFront').textContent = v + '°'; }
      else              { $('slRear').value  = v; $('valRear').textContent  = v + '°'; }
      clearTimeout(moveTimer);
      moveTimer = setTimeout(() => { fetch(`/api/cal/move?side=${side}°=${v}`); }, 30);
    }

    function step(side, delta) {
      const el = side === 'f' ? $('slFront') : $('slRear');
      const nv = Math.max(0, Math.min(180, parseInt(el.value, 10) + delta));
      moveServo(side, nv);
    }

    function setPoint(side, which) {
      const val = parseInt(side === 'f' ? $('slFront').value : $('slRear').value, 10);
      if (side === 'f' && which === 'min') cal.fMin = val;
      if (side === 'f' && which === 'max') cal.fMax = val;
      if (side === 'r' && which === 'min') cal.rMin = val;
      if (side === 'r' && which === 'max') cal.rMax = val;
      updateCalUI();
      $('saveMsg').textContent = 'Titik diperbarui sementara. Klik "Simpan Kalibrasi Servo".';
    }

    async function saveCalibration() {
      const url = `/api/cal/save?fMin=${cal.fMin}&fMax=${cal.fMax}&rMin=${cal.rMin}&rMax=${cal.rMax}`;
      const r = await fetch(url);
      const d = await r.json();
      if (d.ok) {
        $('saveMsg').textContent = 'Kalibrasi servo tersimpan permanen di NVS & dicetak ke Serial!';
        loadInit();
      }
    }

    function drawChart() {
      const c = $('chart'), ctx = c.getContext('2d');
      const dpr = window.devicePixelRatio || 1;
      const w = c.clientWidth, h = c.clientHeight;
      c.width = w * dpr; c.height = h * dpr; ctx.scale(dpr, dpr);
      ctx.clearRect(0, 0, w, h);
      ctx.strokeStyle = 'rgba(148,163,184,0.15)';
      for (let i = 0; i <= 4; i++) {
        const y = 10 + (i * (h - 20) / 4);
        ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
      }
      if (hist.length < 2) return;
      const plot = (key, maxVal, color) => {
        ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath();
        hist.forEach((p, idx) => {
          const x = (idx / (MAX_PTS - 1)) * w;
          const v = Math.max(0, Math.min(maxVal, p[key]));
          const y = (h - 10) - (v / maxVal) * (h - 20);
          idx === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
        });
        ctx.stroke();
      };
      plot('pitch', 30, '#38bdf8');
      plot('pwmPct', 100, '#a855f7');
      plot('t1', 200, '#f59e0b');
      plot('t2', 200, '#22c55e');
    }

    async function poll() {
      try {
        const r = await fetch('/api/telemetry', { cache: 'no-store' });
        const d = await r.json();
        $('conn').textContent = 'Online'; $('conn').style.color = '#22c55e';
        $('stateBadge').textContent = d.state; $('stateBadge').className = 'pill ' + d.state;
        $('mpuStat').textContent  = d.mpu_ok ? 'AKTIF' : 'ERR';
        $('pitch').textContent    = d.pitch.toFixed(1);
        $('pitchRaw').textContent = d.pitch_raw.toFixed(1) + '°';
        $('acc').textContent      = d.acc.toFixed(2);
        $('btn').textContent      = d.btn ? 'ON' : 'OFF';
        $('pwmPct').textContent   = d.pwm_pct.toFixed(0);
        $('pwmDuty').textContent  = d.pwm_duty;
        $('thrust').textContent   = d.thrust.toFixed(0) + '%';
        $('dur').textContent      = d.dur_ms;
        $('mlUs').textContent     = d.ml_us;
        $('t1').textContent       = d.t1_ok ? d.t1.toFixed(1) : 'ERR';
        $('t2').textContent       = d.t2_ok ? d.t2.toFixed(1) : 'ERR';
        $('t1Raw').textContent    = d.t1_ok ? d.t1_raw.toFixed(1) + '°C' : 'ERR';
        $('t2Raw').textContent    = d.t2_ok ? d.t2_raw.toFixed(1) + '°C' : 'ERR';
        $('sFront').textContent   = d.s_front + '°';
        $('sRear').textContent    = d.s_rear + '°';
        $('phase').textContent    = d.phase;
        $('tServo').textContent   = d.t_servo + '°';
        $('tLock').textContent    = d.t_lock ? 'LOCKED' : 'SEEKING';
        $('tLock').style.color    = d.t_lock ? '#22c55e' : '#f59e0b';

        // Update tabel rekap kalibrasi seluruh sensor
        $('recT1Raw').textContent  = d.t1_ok ? `${d.t1_raw.toFixed(1)}°C (ADC ${d.adc1})` : 'ERR';
        $('recT1Out').textContent  = d.t1_ok ? `${d.t1.toFixed(1)}°C` : 'ERR';
        $('recT2Raw').textContent  = d.t2_ok ? `${d.t2_raw.toFixed(1)}°C (ADC ${d.adc2})` : 'ERR';
        $('recT2Out').textContent  = d.t2_ok ? `${d.t2.toFixed(1)}°C` : 'ERR';
        $('recMpuRaw').textContent = d.mpu_ok ? `Raw ${d.pitch_raw.toFixed(2)}°` : 'ERR';
        $('recMpuOut').textContent = d.mpu_ok ? `${d.pitch.toFixed(2)}° | ${d.acc.toFixed(2)} m/s²` : 'ERR';
        $('recSfOut').textContent  = `${d.s_front}°`;
        $('recSrOut').textContent  = `${d.s_rear}°`;
        $('recPwmOut').textContent = `Tilt ${d.t_servo}° | PWM ${d.pwm_pct.toFixed(0)}%`;

        hist.push({ pitch: d.pitch, pwmPct: d.pwm_pct, t1: d.t1_ok ? d.t1 : 0, t2: d.t2_ok ? d.t2 : 0 });
        if (hist.length > MAX_PTS) hist.shift();
        drawChart();
      } catch (e) {
        $('conn').textContent = 'Terputus'; $('conn').style.color = '#ef4444';
      }
    }

    loadInit();
    setInterval(poll, 250);
    window.addEventListener('resize', drawChart);
  </script>
</body>
</html>
)rawliteral";

// ============================================================
// CETAK REKAP HASIL KALIBRASI SELURUH SENSOR KE SERIAL MONITOR
// ============================================================
void printAllCalibrationToSerial(const char* triggerReason) {
  Serial.println("\n================ REKAP KALIBRASI SELURUH SENSOR (NVS) ================");
  Serial.printf("Sumber       : %s\n", triggerReason);
  Serial.printf("1. NTC Depan : Ref=%.1fC | Raw=%.2fC (ADC=%d) | Offset=%+.2fC | Cal=%.2fC\n",
                calRefRoomTempC, tempFrontRaw, rawFrontAdc, calT1Offset, tempFront);
  Serial.printf("2. NTC Blkg  : Ref=%.1fC | Raw=%.2fC (ADC=%d) | Offset=%+.2fC | Cal=%.2fC\n",
                calRefRoomTempC, tempRearRaw, rawRearAdc, calT2Offset, tempRear);
  Serial.printf("3. MPU6050   : Status=%s | PitchRaw=%.2fd | PitchOff=%+.2fd | AccBase=%.3fg | GyroYOff=%.2f\n",
                mpuReady ? "OK" : "ERR", pitchRawDeg, calPitchOffset, calAccBaseG, calGyroYOff);
  Serial.printf("4. Servo Rem : Depan(GPIO4)=[%d..%d deg] | Belakang(GPIO16)=[%d..%d deg]\n",
                calFrontMin, calFrontMax, calRearMin, calRearMax);
  Serial.printf("5. Rig & PWM : TiltDir=%+d | AutoPWM 60Hz=[Min %d%%, Max %d%%, FullThrust %d%%]\n",
                tiltServoDir, pwmMinPct, pwmMaxPct, pwmBrakeMinPct);
  Serial.println("======================================================================\n");
}

// ============================================================
// MEMORI PERMANEN (NVS / PREFERENCES)
// ============================================================
void loadSettingsFromNVS() {
  prefs.begin("mhbs-cal", true);
  calFrontMin     = constrain(prefs.getInt("fMin", 0),   0, 180);
  calFrontMax     = constrain(prefs.getInt("fMax", 30),  0, 180);
  calRearMin      = constrain(prefs.getInt("rMin", 0),   0, 180);
  calRearMax      = constrain(prefs.getInt("rMax", 30),  0, 180);
  pwmMinPct       = constrain(prefs.getInt("pMin", 50),  0, 100);
  pwmMaxPct       = constrain(prefs.getInt("pMax", 80),  0, 100);
  pwmBrakeMinPct  = constrain(prefs.getInt("pBrk", 0),   0, 100);
  tiltServoDir    = (prefs.getInt("tDir", 1) >= 0) ? 1 : -1;

  calRefRoomTempC = prefs.getFloat("tRef", 27.0f);
  calT1Offset     = prefs.getFloat("t1Off", 0.0f);
  calT2Offset     = prefs.getFloat("t2Off", 0.0f);
  calPitchOffset  = prefs.getFloat("pOff",  0.0f);
  calAccBaseG     = prefs.getFloat("aBase", 1.0f);
  calGyroYOff     = prefs.getFloat("gYOff", 0.0f);

  if (pwmMinPct > pwmMaxPct) pwmMaxPct = pwmMinPct;
  if (pwmBrakeMinPct > pwmMinPct) pwmBrakeMinPct = pwmMinPct;
  prefs.end();
}

void saveCalibrationToNVS() {
  prefs.begin("mhbs-cal", false);
  prefs.putInt("fMin", calFrontMin);
  prefs.putInt("fMax", calFrontMax);
  prefs.putInt("rMin", calRearMin);
  prefs.putInt("rMax", calRearMax);
  prefs.end();
}

void savePwmLimitsToNVS() {
  prefs.begin("mhbs-cal", false);
  prefs.putInt("pMin", pwmMinPct);
  prefs.putInt("pMax", pwmMaxPct);
  prefs.putInt("pBrk", pwmBrakeMinPct);
  prefs.end();
}

void saveNtcCalToNVS() {
  prefs.begin("mhbs-cal", false);
  prefs.putFloat("tRef",  calRefRoomTempC);
  prefs.putFloat("t1Off", calT1Offset);
  prefs.putFloat("t2Off", calT2Offset);
  prefs.end();
}

void saveMpuCalToNVS() {
  prefs.begin("mhbs-cal", false);
  prefs.putFloat("pOff",  calPitchOffset);
  prefs.putFloat("aBase", calAccBaseG);
  prefs.putFloat("gYOff", calGyroYOff);
  prefs.end();
}

int mapThrustToServo(float ratio, int minDeg, int maxDeg) {
  ratio = constrain(ratio, 0.0f, 1.0f);
  float deg = minDeg + ratio * (float)(maxDeg - minDeg);
  return constrain((int)round(deg), 0, 180);
}

// ============================================================
// CLOSED-LOOP PENGGESER GYRO (SERVO PIN 17 -> TARGET 0/10/15/20 DEG)
// ============================================================
void updateTiltClosedLoop() {
  if (!mpuReady || !tiltClosedLoop || calMode) return;

  float actualDeg = fabs(mpu.getAngleY() - calPitchOffset);
  float error     = targetTiltDeg - actualDeg;

  if (fabs(error) <= TILT_DEADBAND_DEG) {
    tiltLocked = true;
    return;
  }

  tiltLocked = false;
  float step = constrain(error * TILT_KP, -TILT_MAX_STEP_DEG, TILT_MAX_STEP_DEG);
  tiltServoPos = constrain(tiltServoPos + (step * (float)tiltServoDir),
                           (float)TILT_SERVO_MIN, (float)TILT_SERVO_MAX);
  servoTilt.write((int)round(tiltServoPos));
}

// ============================================================
// PERCEPATAN DINAMIS MPU6050 (m/s^2) MENGGUNAKAN BASELINE KALIBRASI
// ============================================================
float readLinearAccelerationMs2() {
  if (!mpuReady) return 0.0f;
  float ax = mpu.getAccX();
  float ay = mpu.getAccY();
  float az = mpu.getAccZ();

  float totalG = sqrtf(ax * ax + ay * ay + az * az);
  float dynAccMs2 = fabsf(totalG - calAccBaseG) * 9.81f;
  if (dynAccMs2 < ACC_DEADBAND_MS2) dynAccMs2 = 0.0f;

  linearAccMs2 = (ACC_FILTER_ALPHA * dynAccMs2) + ((1.0f - ACC_FILTER_ALPHA) * linearAccMs2);
  return linearAccMs2;
}

// ============================================================
// BACA NTC 100K (RAW & TERKALIBRASI SUHU RUANG 27.0 C)
// ============================================================
bool readNtcCelcius(int pin, float offsetC, float &rawTempOut, float &calTempOut, int &rawAdcOut) {
  long sum = 0;
  for (int i = 0; i < 10; i++) sum += analogRead(pin);
  float raw = sum / 10.0f;
  rawAdcOut = (int)round(raw);

  if (raw <= 5.0f || raw >= 4090.0f) {
    rawTempOut = -99.0f;
    calTempOut = -99.0f;
    return false;
  }

  float vRatio     = raw / 4095.0f;
  float resistance = SERIES_RESISTOR * ((1.0f - vRatio) / vRatio);
  float steinhart  = log(resistance / NTC_R0) / NTC_BETA + (1.0f / NTC_T0_K);
  rawTempOut       = (1.0f / steinhart) - 273.15f;
  calTempOut       = rawTempOut + offsetC;
  return true;
}

// ============================================================
// ML: PREDIKSI THRUST & DURASI ADAPTIF
// ============================================================
void runMLInference(float slopeDeg, float accMs2, float &thrustRatioOut, unsigned long &durMsOut) {
  unsigned long tStart = micros();

  if (slopeDeg < HILL_ANGLE_ON_DEG) {
    thrustRatioOut = 0.0f;
    durMsOut       = (unsigned long)DUR_MAX_MS;
  } else {
    float baseThrust = (ML_SLOPE_NORM * slopeDeg) + ML_INTERCEPT_NORM;
    float accBoost   = accMs2 * ACC_THRUST_GAIN;
    thrustRatioOut   = constrain(baseThrust + accBoost, 0.0f, 1.0f);

    float dur = DUR_MAX_MS - (thrustRatioOut * (DUR_MAX_MS - DUR_MIN_MS));
    durMsOut  = (unsigned long)constrain(dur, DUR_MIN_MS, DUR_MAX_MS);
  }

  lastInferenceUs = micros() - tStart;
}

// ============================================================
// AUTO-PWM MOTOR L298N (60 Hz, GPIO 5)
// ============================================================
void updateMotorAutoPWM() {
  float slopeRatio    = constrain(pitchDeg / MAX_SLOPE_FOR_PWM, 0.0f, 1.0f);
  float targetNoBrake = (float)pwmMinPct + slopeRatio * (float)(pwmMaxPct - pwmMinPct);

  if (calMode) {
    motorCurrentPct = 0.0f;
  } else if (currentState == STATE_MANUAL_BRAKE) {
    const float rampManualStep = 4.0f;
    float targetStop = (float)pwmBrakeMinPct;
    if (motorCurrentPct > targetStop) {
      motorCurrentPct = max(targetStop, motorCurrentPct - rampManualStep);
    }
  } else if (currentState == STATE_ACTIVE) {
    float targetBrakePct;
    if (thrustRatioNow >= 0.90f) {
      targetBrakePct = (float)pwmBrakeMinPct;
    } else {
      targetBrakePct = targetNoBrake - (thrustRatioNow * (targetNoBrake - (float)pwmBrakeMinPct));
    }

    const float rampBrakeStep = 3.0f;
    if (motorCurrentPct > targetBrakePct) {
      motorCurrentPct = max(targetBrakePct, motorCurrentPct - rampBrakeStep);
    } else if (motorCurrentPct < targetBrakePct) {
      motorCurrentPct = min(targetBrakePct, motorCurrentPct + rampBrakeStep);
    }
  } else {
    const float rampFreeStep = 5.0f;
    if (motorCurrentPct < targetNoBrake) {
      motorCurrentPct = min(targetNoBrake, motorCurrentPct + rampFreeStep);
    } else if (motorCurrentPct > targetNoBrake) {
      motorCurrentPct = max(targetNoBrake, motorCurrentPct - rampFreeStep);
    }
  }

  motorCurrentPct  = constrain(motorCurrentPct, 0.0f, (float)pwmMaxPct);
  motorCurrentDuty = constrain((int)round((motorCurrentPct / 100.0f) * 255.0f), 0, 255);
  motorPwm.write(motorCurrentDuty);
}

// ============================================================
// BUZZER NON-BLOCKING
// ============================================================
void updateBuzzer() {
  if (calMode) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzState = false;
    return;
  }

  unsigned long now = millis();
  if (currentState == STATE_BAHAYA) {
    digitalWrite(BUZZER_PIN, HIGH);
    buzzState = true;
  } else if (currentState == STATE_ACTIVE) {
    unsigned long interval = buzzState ? BUZZ_ON_MS : BUZZ_OFF_MS;
    if (now - lastBuzzMs >= interval) {
      lastBuzzMs = now;
      buzzState = !buzzState;
      digitalWrite(BUZZER_PIN, buzzState ? HIGH : LOW);
    }
  } else {
    digitalWrite(BUZZER_PIN, LOW);
    buzzState = false;
  }
}

// ============================================================
// KENDALI SERVO REM (REM BIASA DI 0 DEG vs M-HBS >= 10 DEG)
// ============================================================
void updateServos() {
  if (calMode) return;
  unsigned long now = millis();

  // 1. Pengereman Biasa (< 10 deg / 0 deg): TANPA M-HBS
  if (currentState == STATE_MANUAL_BRAKE) {
    brakePhase     = PHASE_MANUAL;
    thrustRatioNow = MANUAL_BRAKE_RATIO;
    thrustPct      = MANUAL_BRAKE_RATIO * 100.0f;
    mlDurationMs   = 0;

    cmdRearDeg  = mapThrustToServo(MANUAL_BRAKE_RATIO, calRearMin, calRearMax);
    cmdFrontDeg = mapThrustToServo(MANUAL_BRAKE_RATIO * FRONT_BRAKE_FACTOR, calFrontMin, calFrontMax);
    servoRear.write(cmdRearDeg);
    servoFront.write(cmdFrontDeg);
    return;
  }

  // 2. STANDBY atau BAHAYA
  if (currentState != STATE_ACTIVE) {
    brakePhase     = PHASE_OFF;
    thrustRatioNow = 0.0f;
    thrustPct      = 0.0f;
    cmdFrontDeg    = calFrontMin;
    cmdRearDeg     = calRearMin;
    servoFront.write(cmdFrontDeg);
    servoRear.write(cmdRearDeg);
    return;
  }

  // 3. M-HBS ACTIVE (>= 10 deg)
  runMLInference(pitchDeg, linearAccMs2, thrustRatioNow, mlDurationMs);
  thrustPct = thrustRatioNow * 100.0f;

  int targetRearDeg  = mapThrustToServo(thrustRatioNow, calRearMin, calRearMax);
  int targetFrontDeg = mapThrustToServo(thrustRatioNow * FRONT_BRAKE_FACTOR, calFrontMin, calFrontMax);

  bool frontTooHot = ntcFrontOk && ((tempFront >= TEMP_WARN_C) || (ntcRearOk && (tempFront - tempRear) >= TEMP_DIFF_SWITCH));
  bool rearTooHot  = ntcRearOk  && ((tempRear  >= TEMP_WARN_C) || (ntcFrontOk && (tempRear - tempFront) >= TEMP_DIFF_SWITCH));

  if (brakePhase == PHASE_OFF || brakePhase == PHASE_MANUAL) {
    brakePhase   = PHASE_REAR;
    phaseStartMs = now;
  }

  unsigned long elapsed = now - phaseStartMs;

  switch (brakePhase) {
    case PHASE_REAR:
      if ((elapsed >= mlDurationMs || rearTooHot) && !frontTooHot) {
        brakePhase   = PHASE_OVERLAP_TO_FRONT;
        phaseStartMs = now;
      }
      break;
    case PHASE_OVERLAP_TO_FRONT:
      if (elapsed >= OVERLAP_MS) {
        brakePhase   = PHASE_FRONT;
        phaseStartMs = now;
      }
      break;
    case PHASE_FRONT:
      if ((elapsed >= mlDurationMs || frontTooHot) && !rearTooHot) {
        brakePhase   = PHASE_OVERLAP_TO_REAR;
        phaseStartMs = now;
      }
      break;
    case PHASE_OVERLAP_TO_REAR:
      if (elapsed >= OVERLAP_MS) {
        brakePhase   = PHASE_REAR;
        phaseStartMs = now;
      }
      break;
    default:
      brakePhase = PHASE_REAR;
      break;
  }

  if (brakePhase == PHASE_REAR) {
    cmdRearDeg  = targetRearDeg;
    cmdFrontDeg = calFrontMin;
  } else if (brakePhase == PHASE_FRONT) {
    cmdRearDeg  = calRearMin;
    cmdFrontDeg = targetFrontDeg;
  } else if (brakePhase == PHASE_OVERLAP_TO_FRONT || brakePhase == PHASE_OVERLAP_TO_REAR) {
    cmdRearDeg  = targetRearDeg;
    cmdFrontDeg = targetFrontDeg;
  }

  servoRear.write(cmdRearDeg);
  servoFront.write(cmdFrontDeg);
}

String getPhaseName() {
  if (calMode) return "KALIBRASI";
  switch (brakePhase) {
    case PHASE_MANUAL:           return "REM BIASA";
    case PHASE_REAR:             return "BELAKANG";
    case PHASE_FRONT:            return "DEPAN";
    case PHASE_OVERLAP_TO_FRONT:
    case PHASE_OVERLAP_TO_REAR:  return "OVERLAP";
    default:                     return "OFF";
  }
}

// ============================================================
// OLED 0.91" (128x32)
// ============================================================
void updateOLED() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  if (calMode) {
    display.setCursor(0, 0);  display.print("== MODE KALIBRASI ==");
    display.setCursor(0, 10); display.printf("DPN:%3dd [%d-%d]", cmdFrontDeg, calFrontMin, calFrontMax);
    display.setCursor(0, 20); display.printf("BLK:%3dd [%d-%d]", cmdRearDeg,  calRearMin,  calRearMax);
    display.display();
    return;
  }

  display.setCursor(0, 0);
  if (currentState == STATE_STANDBY)           display.print("ST:STANDBY");
  else if (currentState == STATE_MANUAL_BRAKE) display.print("ST:REM_BS ");
  else if (currentState == STATE_ACTIVE)       display.print("ST:M-HBS  ");
  else                                         display.print("ST:BAHAYA!");
  display.setCursor(76, 0);
  display.printf("PWM:%3d%%", (int)round(motorCurrentPct));

  display.setCursor(0, 8);
  display.printf("MPU:%.1f/%.0f", pitchDeg, targetTiltDeg);
  display.setCursor(72, 8);
  display.print(tiltLocked ? "LOCK" : "SEEK");

  display.setCursor(0, 16);
  display.print("T1:");
  if (ntcFrontOk) { display.print(tempFront, 1); display.print("C"); } else display.print("ERR");
  display.setCursor(66, 16);
  display.print("T2:");
  if (ntcRearOk) { display.print(tempRear, 1); display.print("C"); } else display.print("ERR");

  display.setCursor(0, 24);
  if (currentState == STATE_BAHAYA) {
    display.print("OVERHEAT! SEGERA TEPI");
  } else {
    display.printf("D:%dd B:%dd %s", cmdFrontDeg, cmdRearDeg, getPhaseName().substring(0, 6).c_str());
  }
  display.display();
}

// ============================================================
// HANDLER WEB SERVER & API KALIBRASI SELURUH SENSOR
// ============================================================
void handleRoot() { server.send_P(200, "text/html", INDEX_HTML); }

void handleTelemetry() {
  String st = calMode ? "KALIBRASI" :
              (currentState == STATE_STANDBY)      ? "STANDBY"   :
              (currentState == STATE_MANUAL_BRAKE) ? "REM_BIASA" :
              (currentState == STATE_ACTIVE)       ? "ACTIVE"    : "BAHAYA";

  String json = "{";
  json += "\"state\":\"" + st + "\",";
  json += "\"mpu_ok\":" + String(mpuReady ? "true" : "false") + ",";
  json += "\"pitch_raw\":" + String(pitchRawDeg, 2) + ",";
  json += "\"pitch\":" + String(pitchDeg, 2) + ",";
  json += "\"acc\":" + String(linearAccMs2, 2) + ",";
  json += "\"t1_raw\":" + String(tempFrontRaw, 1) + ",";
  json += "\"t2_raw\":" + String(tempRearRaw, 1) + ",";
  json += "\"t1\":" + String(tempFront, 1) + ",";
  json += "\"t2\":" + String(tempRear, 1) + ",";
  json += "\"adc1\":" + String(rawFrontAdc) + ",";
  json += "\"adc2\":" + String(rawRearAdc) + ",";
  json += "\"t1_ok\":" + String(ntcFrontOk ? "true" : "false") + ",";
  json += "\"t2_ok\":" + String(ntcRearOk ? "true" : "false") + ",";
  json += "\"btn\":" + String(btnActive ? "true" : "false") + ",";
  json += "\"s_front\":" + String(cmdFrontDeg) + ",";
  json += "\"s_rear\":" + String(cmdRearDeg) + ",";
  json += "\"thrust\":" + String(thrustPct, 1) + ",";
  json += "\"dur_ms\":" + String(mlDurationMs) + ",";
  json += "\"ml_us\":" + String(lastInferenceUs) + ",";
  json += "\"pwm_pct\":" + String(motorCurrentPct, 1) + ",";
  json += "\"pwm_duty\":" + String(motorCurrentDuty) + ",";
  json += "\"t_servo\":" + String((int)round(tiltServoPos)) + ",";
  json += "\"t_lock\":" + String(tiltLocked ? "true" : "false") + ",";
  json += "\"phase\":\"" + getPhaseName() + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

void handleCalGet() {
  String json = "{";
  json += "\"fMin\":" + String(calFrontMin) + ",";
  json += "\"fMax\":" + String(calFrontMax) + ",";
  json += "\"rMin\":" + String(calRearMin) + ",";
  json += "\"rMax\":" + String(calRearMax) + ",";
  json += "\"calMode\":" + String(calMode ? "true" : "false") + ",";
  json += "\"clOn\":" + String(tiltClosedLoop ? "true" : "false") + ",";
  json += "\"tiltDir\":" + String(tiltServoDir) + ",";
  json += "\"targetDeg\":" + String((int)round(targetTiltDeg)) + ",";
  json += "\"pwmMin\":" + String(pwmMinPct) + ",";
  json += "\"pwmMax\":" + String(pwmMaxPct) + ",";
  json += "\"pwmBrkMin\":" + String(pwmBrakeMinPct) + ",";
  json += "\"refT\":" + String(calRefRoomTempC, 1) + ",";
  json += "\"t1Off\":" + String(calT1Offset, 2) + ",";
  json += "\"t2Off\":" + String(calT2Offset, 2) + ",";
  json += "\"pOff\":" + String(calPitchOffset, 2) + ",";
  json += "\"aBase\":" + String(calAccBaseG, 3) + ",";
  json += "\"gYOff\":" + String(calGyroYOff, 2);
  json += "}";
  server.send(200, "application/json", json);
}

void handleCalNtc() {
  if (server.hasArg("reset") && server.arg("reset") == "1") {
    calT1Offset = 0.0f;
    calT2Offset = 0.0f;
    saveNtcCalToNVS();
    printAllCalibrationToSerial("RESET OFFSET NTC VIA WEB");
    server.send(200, "application/json", "{\"ok\":true,\"t1Off\":0,\"t2Off\":0}");
    return;
  }

  float refC = server.hasArg("ref") ? server.arg("ref").toFloat() : 27.0f;
  calRefRoomTempC = constrain(refC, 10.0f, 50.0f);

  // Baca ulang nilai mentah saat ini
  ntcFrontOk = readNtcCelcius(NTC_FRONT_PIN, 0.0f, tempFrontRaw, tempFront, rawFrontAdc);
  ntcRearOk  = readNtcCelcius(NTC_REAR_PIN,  0.0f, tempRearRaw,  tempRear,  rawRearAdc);

  if (!ntcFrontOk && !ntcRearOk) {
    server.send(200, "application/json", "{\"ok\":false}");
    return;
  }

  if (ntcFrontOk) {
    calT1Offset = calRefRoomTempC - tempFrontRaw;
    tempFront   = tempFrontRaw + calT1Offset;
  }
  if (ntcRearOk) {
    calT2Offset = calRefRoomTempC - tempRearRaw;
    tempRear    = tempRearRaw + calT2Offset;
  }

  saveNtcCalToNVS();
  printAllCalibrationToSerial("KALIBRASI SUHU RUANG NTC VIA WEB");

  String json = "{\"ok\":true,\"t1Off\":" + String(calT1Offset, 2) + ",\"t2Off\":" + String(calT2Offset, 2) + "}";
  server.send(200, "application/json", json);
}

void handleTiltZero() {
  if (!mpuReady) {
    server.send(200, "application/json", "{\"ok\":false}");
    return;
  }
  mpu.calcOffsets();
  mpu.update();

  pitchRawDeg    = mpu.getAngleY();
  calPitchOffset = pitchRawDeg;
  calGyroYOff    = mpu.getGyroYoffset();

  float ax = mpu.getAccX(), ay = mpu.getAccY(), az = mpu.getAccZ();
  calAccBaseG    = sqrtf(ax * ax + ay * ay + az * az);
  if (calAccBaseG < 0.5f || calAccBaseG > 1.5f) calAccBaseG = 1.0f;

  targetTiltDeg  = 0.0f;
  tiltLocked     = true;

  saveMpuCalToNVS();
  printAllCalibrationToSerial("KALIBRASI 0 DEG MPU6050 VIA WEB");

  String json = "{\"ok\":true,\"pOff\":" + String(calPitchOffset, 2) + ",\"aBase\":" + String(calAccBaseG, 3) + "}";
  server.send(200, "application/json", json);
}

void handleCalPrint() {
  printAllCalibrationToSerial("PERMINTAAN CETAK MANUAL DARI WEB");
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTiltTarget() {
  if (server.hasArg("deg")) {
    int deg = server.arg("deg").toInt();
    if (deg == 0 || deg == 10 || deg == 15 || deg == 20) {
      targetTiltDeg = (float)deg;
      tiltLocked = false;
    }
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTiltMode() {
  if (server.hasArg("on")) tiltClosedLoop = (server.arg("on") == "1");
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleTiltDir() {
  if (server.hasArg("d")) {
    tiltServoDir = (server.arg("d").toInt() >= 0) ? 1 : -1;
    prefs.begin("mhbs-cal", false);
    prefs.putInt("tDir", tiltServoDir);
    prefs.end();
    printAllCalibrationToSerial("UBAH ARAH SERVO TILT VIA WEB");
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handlePwmLimits() {
  if (server.hasArg("min")) pwmMinPct      = constrain(server.arg("min").toInt(), 0, 100);
  if (server.hasArg("max")) pwmMaxPct      = constrain(server.arg("max").toInt(), 0, 100);
  if (server.hasArg("brk")) pwmBrakeMinPct = constrain(server.arg("brk").toInt(), 0, 100);
  if (pwmMinPct > pwmMaxPct) pwmMaxPct = pwmMinPct;
  if (pwmBrakeMinPct > pwmMinPct) pwmBrakeMinPct = pwmMinPct;
  savePwmLimitsToNVS();
  printAllCalibrationToSerial("SIMPAN BATAS AUTO-PWM VIA WEB");
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleCalMode() {
  if (server.hasArg("on")) {
    calMode = (server.arg("on") == "1");
    if (!calMode) {
      cmdFrontDeg = calFrontMin;
      cmdRearDeg  = calRearMin;
      servoFront.write(cmdFrontDeg);
      servoRear.write(cmdRearDeg);
    }
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleCalMove() {
  if (!calMode) {
    server.send(200, "application/json", "{\"ok\":false}");
    return;
  }
  if (server.hasArg("side") && server.hasArg("deg")) {
    String side = server.arg("side");
    int deg = constrain(server.arg("deg").toInt(), 0, 180);
    if (side == "f") { cmdFrontDeg = deg; servoFront.write(deg); }
    else if (side == "r") { cmdRearDeg = deg; servoRear.write(deg); }
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleCalSave() {
  if (server.hasArg("fMin")) calFrontMin = constrain(server.arg("fMin").toInt(), 0, 180);
  if (server.hasArg("fMax")) calFrontMax = constrain(server.arg("fMax").toInt(), 0, 180);
  if (server.hasArg("rMin")) calRearMin  = constrain(server.arg("rMin").toInt(), 0, 180);
  if (server.hasArg("rMax")) calRearMax  = constrain(server.arg("rMax").toInt(), 0, 180);
  saveCalibrationToNVS();
  printAllCalibrationToSerial("SIMPAN KALIBRASI BRACKET SERVO VIA WEB");
  server.send(200, "application/json", "{\"ok\":true}");
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  loadSettingsFromNVS();
  motorCurrentPct = (float)pwmMinPct;

  pinMode(BTN_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(NTC_FRONT_PIN, ADC_11db);
  analogSetPinAttenuation(NTC_REAR_PIN, ADC_11db);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 4);
    display.println("M-HBS v5.0 AllCal");
    display.println("Kalibrasi MPU6050...");
    display.display();
  }

  if (mpu.begin() == 0) {
    mpuReady = true;
    delay(600);
    mpu.calcOffsets();
    calGyroYOff = mpu.getGyroYoffset();
  } else {
    mpuReady = false;
  }

  // Pembacaan awal NTC untuk rekap kalibrasi saat boot
  ntcFrontOk = readNtcCelcius(NTC_FRONT_PIN, calT1Offset, tempFrontRaw, tempFront, rawFrontAdc);
  ntcRearOk  = readNtcCelcius(NTC_REAR_PIN,  calT2Offset, tempRearRaw,  tempRear,  rawRearAdc);

  // Timer 0 & 1 untuk 3 Servo (50 Hz), Timer 2 khusus Motor PWM (60 Hz)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);

  servoFront.setPeriodHertz(50);
  servoRear.setPeriodHertz(50);
  servoTilt.setPeriodHertz(50);

  servoFront.attach(SERVO_FRONT_PIN, 500, 2400);
  servoRear.attach(SERVO_REAR_PIN,   500, 2400);
  servoTilt.attach(SERVO_TILT_PIN,   500, 2400);

  cmdFrontDeg = calFrontMin;
  cmdRearDeg  = calRearMin;
  servoFront.write(cmdFrontDeg);
  servoRear.write(cmdRearDeg);
  servoTilt.write((int)round(tiltServoPos));

  motorPwm.attachPin(MOTOR_PWM_PIN, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BIT);
  motorCurrentDuty = (int)round((motorCurrentPct / 100.0f) * 255.0f);
  motorPwm.write(motorCurrentDuty);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP Aktif! Buka http://");
  Serial.println(WiFi.softAPIP());

  // Cetak seluruh hasil kalibrasi NVS ke Serial Monitor saat boot
  printAllCalibrationToSerial("BOOT AWAL (MUAT DARI NVS)");

  server.on("/",                HTTP_GET, handleRoot);
  server.on("/api/telemetry",   HTTP_GET, handleTelemetry);
  server.on("/api/cal/get",     HTTP_GET, handleCalGet);
  server.on("/api/cal/ntc",     HTTP_GET, handleCalNtc);
  server.on("/api/cal/print",   HTTP_GET, handleCalPrint);
  server.on("/api/cal/mode",    HTTP_GET, handleCalMode);
  server.on("/api/cal/move",    HTTP_GET, handleCalMove);
  server.on("/api/cal/save",    HTTP_GET, handleCalSave);
  server.on("/api/tilt/target", HTTP_GET, handleTiltTarget);
  server.on("/api/tilt/mode",   HTTP_GET, handleTiltMode);
  server.on("/api/tilt/dir",    HTTP_GET, handleTiltDir);
  server.on("/api/tilt/zero",   HTTP_GET, handleTiltZero);
  server.on("/api/test/pwmlim", HTTP_GET, handlePwmLimits);
  server.begin();
}

// ============================================================
// LOOP UTAMA
// ============================================================
void loop() {
  server.handleClient();

  if (mpuReady) {
    mpu.update();
  }

  unsigned long now = millis();

  if (now - lastTiltMs >= TILT_INTERVAL_MS) {
    lastTiltMs = now;
    updateTiltClosedLoop();
  }

  if (now - lastSensorMs >= SENSOR_INTERVAL_MS) {
    lastSensorMs = now;

    if (mpuReady) {
      pitchRawDeg  = mpu.getAngleY();
      pitchDeg     = fabs(pitchRawDeg - calPitchOffset);
      linearAccMs2 = readLinearAccelerationMs2();
    } else {
      pitchRawDeg  = 0.0f;
      pitchDeg     = 0.0f;
      linearAccMs2 = 0.0f;
    }

    ntcFrontOk = readNtcCelcius(NTC_FRONT_PIN, calT1Offset, tempFrontRaw, tempFront, rawFrontAdc);
    ntcRearOk  = readNtcCelcius(NTC_REAR_PIN,  calT2Offset, tempRearRaw,  tempRear,  rawRearAdc);
    btnActive  = (digitalRead(BTN_PIN) == LOW);

    if (!calMode) {
      bool overheat = (ntcFrontOk && tempFront >= TEMP_DANGER_C) ||
                      (ntcRearOk  && tempRear  >= TEMP_DANGER_C);

      if (overheat) {
        currentState = STATE_BAHAYA;
      } else if (btnActive && pitchDeg >= HILL_ANGLE_ON_DEG) {
        currentState = STATE_ACTIVE;        // >= 10 deg: M-HBS menyala
      } else if (btnActive && pitchDeg < HILL_ANGLE_ON_DEG) {
        currentState = STATE_MANUAL_BRAKE;  // 0 deg (< 10 deg): Rem biasa saja
      } else {
        currentState = STATE_STANDBY;
      }

      updateServos();
    }

    updateMotorAutoPWM();

    Serial.printf("ST:%d | MPU:%.1f(raw:%.1f)/Tgt:%.0f | T1:%.1fC(raw:%.1f) T2:%.1fC(raw:%.1f) | PWM:%.0f%% | D:%d B:%d\n",
                  currentState, pitchDeg, pitchRawDeg, targetTiltDeg,
                  tempFront, tempFrontRaw, tempRear, tempRearRaw,
                  motorCurrentPct, cmdFrontDeg, cmdRearDeg);
  }

  updateBuzzer();

  if (now - lastOledMs >= OLED_INTERVAL_MS) {
    lastOledMs = now;
    updateOLED();
  }
}