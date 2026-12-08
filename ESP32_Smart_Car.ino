#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

// =====================================
// ESP32 SMART CAR - DEMO VERSION
// ESP32-Based Smart Vehicle Safety System with Alcohol Detection,
// Fire Detection, Speed Control, and Location Monitoring
// =====================================
//
// Board : ESP32 Dev Module (30-pin)
// Core  : Arduino-ESP32 core 3.x (ledcAttach / ledcWrite(pin, duty))
// Wi-Fi : connects to phone hotspot; falls back to ESP32_SMART_CAR AP if unavailable.
//
// PROTOTYPE / DEMO MODE:
// MQ-3 values are raw ADC readings (0-4095) with demonstration
// thresholds. They are NOT blood-alcohol (BAC) measurements.
// A reading near 0 can also mean the sensor is disconnected or failed.
// =====================================

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR < 3)
#error "This sketch needs Arduino-ESP32 core 3.x (Boards Manager: esp32 by Espressif Systems 3.0.0 or newer)."
#endif

// WIFI
const char* ssid = "ESP32_SMART_CAR";
const char* password = "12345678";

// Hotspot and notification settings (configured).
// Turn ON mobile data + hotspot on YOUR Android phone.
const char* PHONE_HOTSPOT_SSID = "YOUR_HOTSPOT_NAME";
const char* PHONE_HOTSPOT_PASSWORD = "YOUR_HOTSPOT_PASSWORD";
const char* NTFY_TOPIC = "your-unique-topic-name"; // Both phones subscribe to this topic.

bool internetMode = false;
String dashboardIP = "192.168.4.1";
double carLatitude = 0, carLongitude = 0;
bool carLocationValid = false;
unsigned long carLocationAt = 0;
bool previousHighEvent = false, previousFireEvent = false;
uint8_t pendingAlerts = 0; // bit 0 alcohol, bit 1 fire
unsigned long lastAlertTry = 0;
uint8_t alertAttempts = 0;

IPAddress apIP(192, 168, 4, 1);
IPAddress apMask(255, 255, 255, 0);

WebServer server(80);

// SENSOR PINS
#define MQ3_PIN 34      // MQ-3 AO through 10k/15k divider
#define FLAME_PIN 35    // HW-484 DO: LOW = no fire, HIGH = fire
#define BUZZER_PIN 26

// L298N MOTOR PINS
#define ENA 25
#define IN1 27
#define IN2 14
#define IN3 18
#define IN4 19
#define ENB 33

// ALCOHOL THRESHOLDS (raw ADC, demo values - NOT BAC)
#define LOW_LEVEL 0         // 0 - 499: SAFE (no separate low category)
#define WARNING_LEVEL 500   // 500 - 1000 : speed limited to 50%
#define LOCK_LEVEL 1001     // 1001 - 4095 : stop + lock

#define FULL_PWM 255
#define LIMITED_PWM 127

// SETTINGS
const unsigned long START_DELAY = 10000;      // countdown from power-on
const unsigned long COMMAND_TIMEOUT = 1000;   // auto-stop without keep-alive
const unsigned long FIRE_DEBOUNCE = 300;      // flame DO must be stable this long
const unsigned long SENSOR_INTERVAL = 20;     // sensor + safety update period
const unsigned long RAMP_INTERVAL = 10;       // speed ramp-up tick
const uint8_t RAMP_STEP = 6;                  // duty step per tick (~0.4 s 0->255)
const unsigned long PRINT_INTERVAL = 1000;    // serial status line period

const uint32_t PWM_FREQ = 1000;   // Hz
const uint8_t PWM_RES = 8;        // bits -> duty 0..255
const uint8_t ADC_SAMPLES = 8;    // oversampling per reading

// Set true only if the buzzer is connected
// through a verified, correctly rated driver.
const bool BUZZER_DRIVER_VERIFIED = false;

// =====================================
// STATE
// =====================================

enum Direction : uint8_t {
  DIR_STOP,
  DIR_FORWARD,
  DIR_BACKWARD,
  DIR_LEFT,
  DIR_RIGHT
};

enum AlcoholLevel : uint8_t {
  ALC_LOW,
  ALC_NORMAL,
  ALC_WARNING,
  ALC_HIGH
};

// SENSOR VALUES
int alcoholValue = 0;
AlcoholLevel alcoholLevel = ALC_LOW;

int flameValue = LOW;
bool fireDetected = false;
bool fireCandidate = false;
unsigned long fireChangeTime = 0;

// SAFETY / MOTOR STATE
bool systemReady = false;       // true after the 10 s countdown
bool alcoholLock = false;       // latched HIGH until demo reset
bool warningLatched = false;    // latched 50% cap until demo reset
bool needNewPress = true;       // a NEW press is required after any stop

Direction movement = DIR_STOP;          // commanded direction
Direction appliedDirection = DIR_STOP;  // direction on the IN pins

uint8_t requestedSpeed = 180;   // slider value
uint8_t maxAllowedSpeed = 0;    // set by safety state
uint8_t targetSpeed = 0;        // min(requested, maxAllowed) while moving
uint8_t appliedSpeed = 0;       // duty actually written to ENA/ENB
uint8_t lastLoggedSpeed = 0;

unsigned long startTime = 0;
unsigned long lastCommandTime = 0;
unsigned long lastPrintTime = 0;
unsigned long lastSensorTime = 0;
unsigned long lastRampTime = 0;

volatile bool clientLeft = false;   // set from Wi-Fi event task

char apIPText[16] = "192.168.4.1";
static char jsonBuffer[1000];

// =====================================
// NAMES
// =====================================

const char* directionName(Direction d) {
  switch (d) {
    case DIR_FORWARD:  return "FORWARD";
    case DIR_BACKWARD: return "BACKWARD";
    case DIR_LEFT:     return "LEFT";
    case DIR_RIGHT:    return "RIGHT";
    default:           return "STOP";
  }
}

// Short code used by the dashboard
const char* levelCode(AlcoholLevel level) {
  switch (level) {
    case ALC_NORMAL:  return "SAFE";
    case ALC_WARNING: return "WARNING";
    case ALC_HIGH:    return "HIGH";
    default:          return "LOW";
  }
}

const char* alcoholCode() {
  return levelCode(alcoholLevel);
}

const char* alcoholStatus() {
  switch (alcoholLevel) {
    case ALC_NORMAL:  return "NORMAL";
    case ALC_WARNING: return "WARNING - SPEED LIMITED";
    case ALC_HIGH:    return "HIGH - CAR LOCKED";
    default:          return "VERY LOW / CHECK SENSOR";
  }
}

// =====================================
// STARTUP COUNTDOWN
// =====================================

unsigned long countdownMs() {
  unsigned long elapsed = millis() - startTime;
  if (elapsed >= START_DELAY) {
    return 0;
  }
  return START_DELAY - elapsed;
}

int countdown() {
  return (countdownMs() + 999) / 1000;
}

// =====================================
// LOCK LOGIC
// =====================================

bool carLocked() {
  // Locked during the startup countdown and on HIGH alcohol.
  // Fire does NOT lock the motors (demo behaviour).
  return !systemReady || alcoholLock;
}

const char* lockReason() {
  if (!systemReady) {
    return "STARTUP WAIT";
  }
  if (alcoholLock) {
    return "HIGH ALCOHOL";
  }
  return "NONE";
}

const char* stateName() {
  if (alcoholLock)                 return "ALCOHOL_LOCK";
  if (!systemReady)                return "COUNTDOWN";
  if (warningLatched)              return "SPEED_LIMITED";
  return "READY";
}

// =====================================
// SPEED LIMIT
// =====================================

// The slider can never override the alcohol limit.
uint8_t allowedSpeed() {
  return (requestedSpeed < maxAllowedSpeed) ? requestedSpeed : maxAllowedSpeed;
}

// =====================================
// MOTOR FUNCTIONS
// =====================================

void writePwm(uint8_t duty) {
  ledcWrite(ENA, duty);
  ledcWrite(ENB, duty);
}

// Tested forward mapping: Left IN1=HIGH IN2=LOW, Right IN3=LOW IN4=HIGH
void setDirectionPins(Direction d) {
  switch (d) {
    case DIR_FORWARD:
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
      break;

    case DIR_BACKWARD:
      digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
      break;

    case DIR_LEFT:   // left side reverse, right side forward
      digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
      digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
      break;

    case DIR_RIGHT:  // left side forward, right side reverse
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
      break;

    default:
      digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
      break;
  }
}

void stopMotors(const char* reason) {
  bool wasMoving = (movement != DIR_STOP) || (appliedSpeed > 0);

  writePwm(0);
  setDirectionPins(DIR_STOP);

  movement = DIR_STOP;
  appliedDirection = DIR_STOP;
  targetSpeed = 0;
  appliedSpeed = 0;
  lastLoggedSpeed = 0;

  // Any stop means the car only moves again on a NEW press.
  needNewPress = true;

  if (wasMoving) {
    Serial.printf("[MOTOR] STOP  reason=%s  appliedPWM=0\n", reason);
  }
}

void stopMotors() {
  stopMotors("STOP");
}

// Puts the commanded direction on the IN pins. On a direction change,
// PWM drops to 0 first and then ramps up again (protects driver/motors).
void moveMotors() {
  if (movement == DIR_STOP) {
    stopMotors("NO DIRECTION");
    return;
  }

  if (appliedDirection != movement) {
    appliedSpeed = 0;
    writePwm(0);
    setDirectionPins(movement);
    appliedDirection = movement;
    Serial.printf("[MOTOR] Direction -> %s\n", directionName(movement));
  }
}

// Runs every loop: re-applies the speed limit continuously while moving.
void updateMotorSpeed() {
  if (movement == DIR_STOP) {
    targetSpeed = 0;
    if (appliedSpeed != 0) {
      appliedSpeed = 0;
      writePwm(0);
    }
    return;
  }

  targetSpeed = allowedSpeed();
  moveMotors();

  bool changed = false;
  unsigned long now = millis();

  if (appliedSpeed > targetSpeed) {
    // Reductions (alcohol limit, slider down) are immediate.
    appliedSpeed = targetSpeed;
    changed = true;
  }
  else if (appliedSpeed < targetSpeed && now - lastRampTime >= RAMP_INTERVAL) {
    // Increases ramp smoothly.
    lastRampTime = now;
    uint16_t next = (uint16_t)appliedSpeed + RAMP_STEP;
    appliedSpeed = (next > targetSpeed) ? targetSpeed : (uint8_t)next;
    changed = true;
  }

  if (changed) {
    writePwm(appliedSpeed);

    if (appliedSpeed == targetSpeed && appliedSpeed != lastLoggedSpeed) {
      lastLoggedSpeed = appliedSpeed;
      Serial.printf("[PWM] dir=%s requested=%u maxAllowed=%u applied=%u\n",
                    directionName(movement), requestedSpeed,
                    maxAllowedSpeed, appliedSpeed);
    }
  }
}

// =====================================
// SENSOR READING
// =====================================

void readSensors() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(MQ3_PIN);
  }
  alcoholValue = sum / ADC_SAMPLES;

  if (alcoholValue < LOW_LEVEL) {
    alcoholLevel = ALC_LOW;
  }
  else if (alcoholValue < WARNING_LEVEL) {
    alcoholLevel = ALC_NORMAL;
  }
  else if (alcoholValue < LOCK_LEVEL) {
    alcoholLevel = ALC_WARNING;
  }
  else {
    alcoholLevel = ALC_HIGH;
  }

  // Observed module behaviour:
  // DO LOW (0)  = no fire
  // DO HIGH (1) = fire detected
  flameValue = digitalRead(FLAME_PIN);
  bool rawFire = (flameValue == HIGH);

  // Debounce: DO must stay in the new state for FIRE_DEBOUNCE ms
  unsigned long now = millis();
  if (rawFire != fireCandidate) {
    fireCandidate = rawFire;
    fireChangeTime = now;
  }
  else if (rawFire != fireDetected && now - fireChangeTime >= FIRE_DEBOUNCE) {
    fireDetected = rawFire;
    Serial.printf("[FIRE] %s (DO=%d) - motors NOT locked (demo)\n",
                  fireDetected ? "FIRE DETECTED" : "Fire cleared", flameValue);
  }
}

// =====================================
// SAFETY STATE
// =====================================

void updateSafetyState() {
  unsigned long now = millis();

  // Startup countdown. The car never moves by itself afterwards.
  if (!systemReady && countdownMs() == 0) {
    systemReady = true;
    needNewPress = true;
    Serial.println("[STATE] Countdown finished -> READY (waiting for manual command)");
  }

  static AlcoholLevel lastLevel = ALC_LOW;
  if (alcoholLevel != lastLevel) {
    Serial.printf("[ALCOHOL] %s -> %s (ADC=%d)\n",
                  levelCode(lastLevel), alcoholCode(), alcoholValue);
    lastLevel = alcoholLevel;
  }

  // LATCHED RESTRICTIONS: once triggered, never auto-clear.
  // HIGH has priority over WARNING.
  if (alcoholLevel == ALC_HIGH && !alcoholLock) {
    alcoholLock = true;
    warningLatched = true;
    stopMotors("ALCOHOL HIGH - LATCHED");
    Serial.printf("[LOCK] HIGH ADC=%d: PWM=0 until demo reset\n", alcoholValue);
  } else if (alcoholLevel == ALC_WARNING && !warningLatched) {
    warningLatched = true;
    Serial.printf("[LIMIT] WARNING ADC=%d: PWM capped at 127 until demo reset\n", alcoholValue);
  }

  if (carLocked()) {
    maxAllowedSpeed = 0;
  } else if (warningLatched) {
    maxAllowedSpeed = LIMITED_PWM;
  } else {
    maxAllowedSpeed = FULL_PWM;
  }

  // Communication timeout
  if (movement != DIR_STOP && now - lastCommandTime > COMMAND_TIMEOUT) {
    stopMotors("COMMAND TIMEOUT");
  }

  // Phone left the hotspot
  if (clientLeft) {
    clientLeft = false;
    stopMotors("PHONE DISCONNECTED");
    Serial.println("[WIFI] A device disconnected from the hotspot");
  }
}

// =====================================
// BUZZER - FIRE WARNING ONLY
// =====================================

void updateBuzzer() {
  if (!BUZZER_DRIVER_VERIFIED) {
    digitalWrite(BUZZER_PIN, LOW);
    return;
  }

  // Fire warning only. Does not affect motor control.
  digitalWrite(BUZZER_PIN, fireDetected ? HIGH : LOW);
}

// =====================================
// SERIAL STATUS
// =====================================

void printStatus() {
  unsigned long now = millis();
  if (now - lastPrintTime < PRINT_INTERVAL) {
    return;
  }
  lastPrintTime = now;

  Serial.printf("[STATUS] Alcohol: %d (%s) | Flame: %d | Fire Warning: %s | Countdown: %d | "
                "Move: %s | Req: %u | Max: %u | Applied: %u | Locked: %s (%s) | Clients: %d\n",
                alcoholValue, alcoholStatus(), flameValue,
                fireDetected ? "YES" : "NO", countdown(),
                directionName(movement), requestedSpeed, maxAllowedSpeed, appliedSpeed,
                carLocked() ? "YES" : "NO", lockReason(),
                (internetMode ? (WiFi.status() == WL_CONNECTED ? 1 : 0) : WiFi.softAPgetStationNum()));
}

// =====================================
// DASHBOARD
// =====================================

const char webpage[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#04070f">
<title>Smart Car Control Center</title>
<style>
:root{--bg:#04070f;--panel:rgba(14,24,46,.62);--line:rgba(120,170,255,.13);--line2:rgba(120,170,255,.28);--text:#e9f2ff;--muted:#8ea3c7;--dim:#566a90;--blue:#2f7bff;--cyan:#22e4ff;--green:#1fe08a;--amber:#ffb224;--red:#ff3d5e;--r:20px;--mono:ui-monospace,SFMono-Regular,Menlo,Consolas,"Liberation Mono",monospace;--sans:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Inter,"Helvetica Neue",Arial,sans-serif}
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
html,body{background:var(--bg);color:var(--text);font-family:var(--sans)}
body{min-height:100vh;overflow-x:hidden;line-height:1.45;font-size:15px;padding-bottom:env(safe-area-inset-bottom)}
button,input,a{font-family:inherit;color:inherit}
svg{display:block}
/* ---------- animated background ---------- */
.bg{position:fixed;inset:0;z-index:-1;overflow:hidden;background:radial-gradient(1100px 600px at 85% -15%,#0d2556 0%,transparent 60%),radial-gradient(900px 520px at -15% 115%,#07323f 0%,transparent 60%),var(--bg)}
.orb{position:absolute;border-radius:50%;filter:blur(70px);opacity:.38;animation:float 18s ease-in-out infinite alternate}
.o1{width:380px;height:380px;background:#1b5cff;top:-140px;right:-90px}
.o2{width:320px;height:320px;background:#00b8d4;bottom:-130px;left:-110px;animation-delay:-7s}
@keyframes float{to{transform:translate(-70px,60px) scale(1.18)}}
.grid{position:absolute;left:-50%;right:-50%;bottom:-20%;height:70%;background-image:linear-gradient(rgba(34,228,255,.12) 1px,transparent 1px),linear-gradient(90deg,rgba(34,228,255,.12) 1px,transparent 1px);background-size:46px 46px;transform:perspective(500px) rotateX(62deg);transform-origin:bottom;animation:gridmove 6s linear infinite;-webkit-mask-image:linear-gradient(to top,#000 10%,transparent 75%);mask-image:linear-gradient(to top,#000 10%,transparent 75%)}
@keyframes gridmove{to{background-position:0 46px}}
.flash{position:fixed;inset:0;pointer-events:none;z-index:60;box-shadow:inset 0 0 160px 50px rgba(255,61,94,.75);opacity:0}
.flash.go{animation:flash 1.5s ease-out}
@keyframes flash{15%{opacity:1}100%{opacity:0}}
/* ---------- splash ---------- */
#splash{position:fixed;inset:0;z-index:80;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:18px;background:radial-gradient(600px 400px at 50% 40%,#0b1a3a,#03060d);transition:opacity .6s,visibility .6s;text-align:center;padding:24px}
#splash.hide{opacity:0;visibility:hidden}
.spin{width:72px;height:72px;border-radius:50%;border:3px solid rgba(34,228,255,.12);border-top-color:var(--cyan);border-right-color:var(--blue);animation:rot 1s linear infinite;box-shadow:0 0 40px rgba(34,228,255,.25)}
@keyframes rot{to{transform:rotate(360deg)}}
.sp-t{font-weight:800;letter-spacing:.22em;font-size:14px}
.sp-s{color:var(--muted);font-size:13px;max-width:320px}
/* ---------- header ---------- */
.top{position:sticky;top:0;z-index:40;display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;padding:12px 16px;background:rgba(4,8,18,.74);-webkit-backdrop-filter:blur(14px);backdrop-filter:blur(14px);border-bottom:1px solid var(--line)}
.brand{display:flex;align-items:center;gap:12px;min-width:0}
.logo{flex:none;width:42px;height:42px;border-radius:13px;display:grid;place-items:center;background:linear-gradient(135deg,var(--blue),var(--cyan));box-shadow:0 0 26px rgba(34,228,255,.38)}
.logo svg{width:24px;height:24px;color:#03101f}
.brand h1{font-size:14px;letter-spacing:.16em;font-weight:800;white-space:nowrap}
.brand small{display:block;color:var(--muted);font-size:11px;letter-spacing:.06em}
.pills{display:flex;gap:8px;flex-wrap:wrap}
.pill{display:inline-flex;align-items:center;gap:7px;padding:6px 11px;border-radius:999px;font-size:11px;font-weight:800;letter-spacing:.08em;border:1px solid var(--line2);background:rgba(20,34,64,.55);white-space:nowrap;transition:all .3s}
.dot{width:8px;height:8px;border-radius:50%;background:var(--dim);flex:none}
.pill.ok{border-color:rgba(31,224,138,.45);color:#bff8dc}.pill.ok .dot{background:var(--green);animation:pingG 1.6s infinite}
.pill.warn{border-color:rgba(255,178,36,.5);color:#ffe2a8}.pill.warn .dot{background:var(--amber);animation:pingA 1.4s infinite}
.pill.bad{border-color:rgba(255,61,94,.6);color:#ffc2cd}.pill.bad .dot{background:var(--red);animation:pingR 1s infinite}
.pill.info{border-color:rgba(34,228,255,.5);color:#bdf6ff}.pill.info .dot{background:var(--cyan);animation:pingC 1.4s infinite}
@keyframes pingG{70%{box-shadow:0 0 0 8px rgba(31,224,138,0)}0%{box-shadow:0 0 0 0 rgba(31,224,138,.7)}}
@keyframes pingA{70%{box-shadow:0 0 0 8px rgba(255,178,36,0)}0%{box-shadow:0 0 0 0 rgba(255,178,36,.7)}}
@keyframes pingR{70%{box-shadow:0 0 0 9px rgba(255,61,94,0)}0%{box-shadow:0 0 0 0 rgba(255,61,94,.8)}}
@keyframes pingC{70%{box-shadow:0 0 0 8px rgba(34,228,255,0)}0%{box-shadow:0 0 0 0 rgba(34,228,255,.7)}}
.live .dot{background:var(--red)}
.live.on .dot{animation:pingR 1.2s infinite}
@media(max-width:520px){.brand small{display:none}.brand h1{font-size:12px;letter-spacing:.12em}.top{padding:10px 12px}}
/* ---------- alert banners ---------- */
.alerts{max-width:1280px;margin:0 auto;padding:0 16px}
.banner{display:none;align-items:flex-start;gap:14px;margin-top:16px;padding:16px 18px;border-radius:18px;-webkit-backdrop-filter:blur(12px);backdrop-filter:blur(12px)}
.banner.show{display:flex;animation:rise .4s ease both}
.banner .bi{flex:none;width:46px;height:46px;border-radius:14px;display:grid;place-items:center;background:rgba(255,255,255,.12)}
.banner .bi svg{width:26px;height:26px}
.banner strong{display:block;font-size:17px;letter-spacing:.06em;font-weight:900}
.banner p{font-size:13px;color:#ffdbe2;margin-top:4px}
.banner .bloc{font-family:var(--mono);font-size:12px;color:#fff}
.banner .bloc a{color:var(--cyan)}
.banner.red{background:linear-gradient(135deg,rgba(255,61,94,.32),rgba(110,0,28,.45));border:1px solid rgba(255,61,94,.75);animation:alarm 1.1s infinite}
.banner.fire{background:linear-gradient(135deg,rgba(255,128,32,.32),rgba(255,61,94,.3));border:1px solid rgba(255,140,40,.8);animation:alarmF 0.9s infinite}
@keyframes alarm{50%{box-shadow:0 0 0 2px rgba(255,61,94,.55),0 0 46px rgba(255,61,94,.45)}}
@keyframes alarmF{50%{box-shadow:0 0 0 2px rgba(255,140,40,.6),0 0 46px rgba(255,100,40,.5)}}
/* ---------- layout & cards ---------- */
.layout{max-width:1280px;margin:0 auto;padding:16px;display:grid;gap:16px;grid-template-columns:minmax(0,1fr)}
@media(min-width:960px){.layout{grid-template-columns:repeat(12,minmax(0,1fr))}.c-status,.c-sys{grid-column:1/-1}.c-control{grid-column:span 7}.c-alc{grid-column:span 5}.c-fire,.c-loc,.c-notif{grid-column:span 4}}
.card{position:relative;background:linear-gradient(180deg,rgba(22,36,68,.62),rgba(9,16,33,.66));border:1px solid var(--line);border-radius:var(--r);padding:18px;-webkit-backdrop-filter:blur(16px);backdrop-filter:blur(16px);box-shadow:0 12px 40px rgba(0,0,0,.38),inset 0 1px 0 rgba(255,255,255,.05);overflow:hidden;animation:rise .6s ease both;transition:border-color .4s,box-shadow .4s}
.card::before{content:"";position:absolute;left:0;right:0;top:0;height:1px;background:linear-gradient(90deg,transparent,rgba(34,228,255,.55),transparent)}
@keyframes rise{from{opacity:0;transform:translateY(12px)}to{opacity:1;transform:none}}
.card h2{display:flex;align-items:center;gap:10px;font-size:12px;letter-spacing:.16em;color:var(--muted);font-weight:800;text-transform:uppercase;margin-bottom:14px}
.card h2 svg{width:18px;height:18px;color:var(--cyan);flex:none}
.card h2 .right{margin-left:auto}
.tag{font-size:10px;letter-spacing:.12em;padding:4px 9px;border-radius:999px;border:1px solid var(--line2);color:var(--muted);font-weight:800}
.tag.g{color:var(--green);border-color:rgba(31,224,138,.5)}.tag.a{color:var(--amber);border-color:rgba(255,178,36,.5)}.tag.r{color:var(--red);border-color:rgba(255,61,94,.6)}.tag.c{color:var(--cyan);border-color:rgba(34,228,255,.5)}
.note{font-size:12px;color:var(--muted);margin-top:12px;line-height:1.5}
/* ---------- status chips ---------- */
.chips{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}
.chip{display:flex;align-items:center;gap:10px;padding:13px 14px;border-radius:14px;border:1px solid var(--line);background:rgba(255,255,255,.02);color:var(--dim);font-weight:800;font-size:12px;letter-spacing:.1em;transition:all .35s}
.chip i{width:10px;height:10px;border-radius:50%;background:currentColor;opacity:.4;flex:none}
.chip.on i{opacity:1;animation:blink 1.1s infinite}
.chip.on.g{color:var(--green);background:rgba(31,224,138,.08);border-color:rgba(31,224,138,.5);box-shadow:0 0 26px rgba(31,224,138,.16)}
.chip.on.b{color:var(--cyan);background:rgba(34,228,255,.08);border-color:rgba(34,228,255,.5);box-shadow:0 0 26px rgba(34,228,255,.16)}
.chip.on.a{color:var(--amber);background:rgba(255,178,36,.09);border-color:rgba(255,178,36,.55);box-shadow:0 0 26px rgba(255,178,36,.18)}
.chip.on.r{color:var(--red);background:rgba(255,61,94,.1);border-color:rgba(255,61,94,.6);box-shadow:0 0 26px rgba(255,61,94,.22)}
@keyframes blink{50%{opacity:.3}}
.cd{margin-top:14px}
.cd-top{display:flex;justify-content:space-between;align-items:baseline;font-size:13px;color:var(--muted);margin-bottom:8px;gap:10px}
.cd-top b{font-family:var(--mono);font-size:20px;color:var(--cyan)}
.track{height:8px;border-radius:8px;background:rgba(255,255,255,.07);overflow:hidden}
.fill{height:100%;width:0;border-radius:8px;background:linear-gradient(90deg,var(--blue),var(--cyan));box-shadow:0 0 14px rgba(34,228,255,.6);transition:width .4s linear}
.cd.done .fill{background:linear-gradient(90deg,#11b46b,var(--green));box-shadow:0 0 14px rgba(31,224,138,.6)}
.cd.done .cd-top b{color:var(--green)}
/* ---------- control ---------- */
.hint{font-size:13px;color:var(--muted);text-align:center;min-height:20px;transition:color .3s}
.hint.warn{color:var(--amber)}.hint.bad{color:var(--red)}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:12px;max-width:340px;margin:12px auto 18px;touch-action:none;-webkit-user-select:none;user-select:none}
.btn-d{position:relative;aspect-ratio:1/1;border-radius:22px;border:1px solid var(--line2);background:linear-gradient(160deg,rgba(44,76,140,.55),rgba(10,20,42,.85));display:flex;flex-direction:column;align-items:center;justify-content:center;gap:2px;cursor:pointer;-webkit-user-select:none;user-select:none;-webkit-touch-callout:none;touch-action:none;transition:transform .12s,box-shadow .2s,background .2s,opacity .3s;box-shadow:0 10px 22px rgba(0,0,0,.45),inset 0 1px 0 rgba(255,255,255,.09);outline:none}
.btn-d svg{width:42%;height:42%;pointer-events:none;color:var(--cyan);filter:drop-shadow(0 0 6px rgba(34,228,255,.5))}
.btn-d span{font-size:10px;letter-spacing:.14em;font-weight:800;color:var(--muted);pointer-events:none}
.btn-d.active{transform:scale(.93);background:linear-gradient(160deg,var(--blue),#0d347e);box-shadow:0 0 0 2px rgba(34,228,255,.7),0 0 34px rgba(34,228,255,.5)}
.btn-d.active svg{color:#fff}.btn-d.active span{color:#dff6ff}
.btn-d.blocked{animation:shake .4s}
@keyframes shake{20%,60%{transform:translateX(-6px)}40%,80%{transform:translateX(6px)}}
.pad.disabled .btn-d:not(.estop){opacity:.42;filter:grayscale(.5)}
.btn-d.estop{border-radius:50%;background:radial-gradient(circle at 35% 30%,#ff7189,#d4103b 58%,#6e0520);border:3px solid rgba(255,255,255,.16);box-shadow:0 0 0 6px rgba(255,61,94,.14),0 12px 32px rgba(255,61,94,.45)}
.btn-d.estop b{font-size:20px;font-weight:900;letter-spacing:.08em;color:#fff;pointer-events:none}
.btn-d.estop small{font-size:8px;letter-spacing:.16em;color:#ffd0d8;font-weight:800;pointer-events:none}
.btn-d.estop:active,.btn-d.estop.active{transform:scale(.92);box-shadow:0 0 0 10px rgba(255,61,94,.25),0 0 40px rgba(255,61,94,.8)}
.speed{border-top:1px solid var(--line);padding-top:16px}
.sp-head{display:flex;justify-content:space-between;align-items:baseline;font-size:12px;letter-spacing:.14em;color:var(--muted);font-weight:800}
.sp-head b{font-family:var(--mono);font-size:22px;color:var(--text);letter-spacing:0}
input[type=range]{-webkit-appearance:none;appearance:none;width:100%;height:38px;background:transparent;cursor:pointer;touch-action:pan-y}
input[type=range]::-webkit-slider-runnable-track{height:10px;border-radius:10px;background:linear-gradient(90deg,var(--blue),var(--cyan)) 0/var(--p,70%) 100% no-repeat,rgba(255,255,255,.08)}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:28px;height:28px;margin-top:-9px;border-radius:50%;background:#fff;border:5px solid var(--cyan);box-shadow:0 0 18px rgba(34,228,255,.75)}
input[type=range]::-moz-range-track{height:10px;border-radius:10px;background:rgba(255,255,255,.08)}
input[type=range]::-moz-range-progress{height:10px;border-radius:10px;background:linear-gradient(90deg,var(--blue),var(--cyan))}
input[type=range]::-moz-range-thumb{width:20px;height:20px;border-radius:50%;background:#fff;border:5px solid var(--cyan);box-shadow:0 0 18px rgba(34,228,255,.75)}
.presets{display:flex;gap:8px;margin:2px 0 14px}
.presets button{flex:1;padding:8px 0;border-radius:10px;border:1px solid var(--line2);background:rgba(255,255,255,.03);font-size:12px;font-weight:800;letter-spacing:.06em;cursor:pointer;transition:all .2s}
.presets button:active{background:rgba(34,228,255,.15);border-color:var(--cyan)}
.lbar{position:relative;height:10px;border-radius:10px;background:repeating-linear-gradient(45deg,rgba(255,61,94,.28) 0 6px,rgba(255,61,94,.12) 6px 12px);overflow:visible}
.lbar .allow{position:absolute;left:0;top:0;bottom:0;width:0;border-radius:10px;background:rgba(31,224,138,.28);transition:width .35s}
.lbar .appl{position:absolute;left:0;top:2px;bottom:2px;width:0;border-radius:10px;background:linear-gradient(90deg,var(--blue),var(--cyan));box-shadow:0 0 12px rgba(34,228,255,.7);transition:width .15s linear}
.lbar .reqm{position:absolute;top:-5px;width:3px;height:20px;margin-left:-1px;border-radius:2px;background:#fff;box-shadow:0 0 8px #fff;left:0;transition:left .2s}
.lleg{display:flex;gap:14px;flex-wrap:wrap;font-size:11px;color:var(--muted);margin:10px 0 12px}
.lleg i{display:inline-block;width:10px;height:10px;border-radius:3px;margin-right:6px;vertical-align:-1px}
.lg-a{background:rgba(31,224,138,.5)}.lg-p{background:var(--cyan)}.lg-r{background:#fff}.lg-x{background:rgba(255,61,94,.5)}
.stats{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.stat{padding:12px;border-radius:14px;border:1px solid var(--line);background:rgba(255,255,255,.025);text-align:center}
.stat small{display:block;font-size:9px;letter-spacing:.14em;color:var(--muted);font-weight:800}
.stat b{font-family:var(--mono);font-size:26px;font-weight:700;display:inline-block;margin-top:2px}
.stat em{font-style:normal;color:var(--dim);font-size:11px;font-family:var(--mono)}
.stat.hl{border-color:rgba(34,228,255,.4);background:rgba(34,228,255,.06)}.stat.hl b{color:var(--cyan);text-shadow:0 0 14px rgba(34,228,255,.6)}
.capnote{min-height:18px;margin-top:10px;font-size:12px;color:var(--amber);text-align:center}
.kbd{font-size:11px;color:var(--dim);text-align:center;margin-top:8px}
/* ---------- gauge ---------- */
.gauge{position:relative;max-width:300px;margin:0 auto}
.gauge svg{width:100%;height:auto;overflow:visible}
.g-bg{fill:none;stroke:rgba(255,255,255,.06);stroke-width:18;stroke-linecap:round}
.g-z{fill:none;stroke-width:4}
.gz1{stroke:var(--green);stroke-dasharray:24.4 100}
.gz2{stroke:var(--amber);stroke-dasharray:24.4 100;stroke-dashoffset:-24.4}
.gz3{stroke:var(--red);stroke-dasharray:51.2 100;stroke-dashoffset:-48.8}
.g-val{fill:none;stroke-width:14;stroke-linecap:round;stroke:var(--cyan);stroke-dasharray:0 100;transition:stroke-dasharray .45s ease,stroke .4s;filter:drop-shadow(0 0 6px currentColor)}
.g-val.g{stroke:var(--green);color:var(--green)}.g-val.a{stroke:var(--amber);color:var(--amber)}.g-val.r{stroke:var(--red);color:var(--red)}.g-val.c{stroke:var(--cyan);color:var(--cyan)}
#needle{transform-origin:110px 115px;transform-box:view-box;transform:rotate(-90deg);transition:transform .45s cubic-bezier(.3,1.4,.5,1)}
#needle line{stroke:#fff;stroke-width:3;stroke-linecap:round}
#needle circle{fill:#0b1530;stroke:#fff;stroke-width:3}
.g-tk{fill:var(--dim);font-size:8px;font-family:var(--mono)}
.g-read{position:absolute;left:0;right:0;bottom:-6px;text-align:center}
.g-read b{display:block;font-family:var(--mono);font-size:34px;font-weight:700;line-height:1}
.g-read small{font-size:10px;color:var(--muted);letter-spacing:.12em}
.lvl{margin:18px auto 12px;width:max-content;padding:8px 18px;border-radius:999px;font-weight:900;letter-spacing:.16em;font-size:13px;border:1px solid var(--line2);transition:all .3s}
.lvl.g{color:var(--green);border-color:rgba(31,224,138,.55);background:rgba(31,224,138,.08)}
.lvl.a{color:var(--amber);border-color:rgba(255,178,36,.6);background:rgba(255,178,36,.09)}
.lvl.r{color:var(--red);border-color:rgba(255,61,94,.65);background:rgba(255,61,94,.12);animation:blink 1s infinite}
.lvl.c{color:var(--cyan);border-color:rgba(34,228,255,.55);background:rgba(34,228,255,.08)}
.restr{display:flex;justify-content:space-between;align-items:center;gap:10px;padding:12px 14px;border-radius:14px;background:rgba(255,255,255,.03);border:1px solid var(--line)}
.restr small{font-size:10px;letter-spacing:.14em;color:var(--muted);font-weight:800}
.restr b{font-size:13px;text-align:right}
.thr{width:100%;border-collapse:separate;border-spacing:0 6px;margin-top:10px;font-size:12px}
.thr td{padding:8px 10px;background:rgba(255,255,255,.02);color:var(--muted);transition:all .3s}
.thr td:first-child{border-radius:10px 0 0 10px;font-family:var(--mono);white-space:nowrap}
.thr td:last-child{border-radius:0 10px 10px 0;text-align:right}
.thr i{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:8px}
.thr tr.cur td{color:var(--text);background:rgba(34,228,255,.08)}
.thr tr.cur td:first-child{box-shadow:inset 3px 0 0 var(--cyan)}
/* ---------- fire ---------- */
.fire-main{display:flex;align-items:center;gap:16px}
.flame-ic{flex:none;width:72px;height:72px;border-radius:20px;display:grid;place-items:center;background:rgba(31,224,138,.08);border:1px solid rgba(31,224,138,.35);transition:all .3s}
.flame-ic svg{width:38px;height:38px;color:var(--green)}
.fire-st{font-size:22px;font-weight:900;letter-spacing:.08em;color:var(--green)}
.sub{font-size:12px;color:var(--muted)}.sub b{font-family:var(--mono);color:var(--text)}
.c-fire.danger{border-color:rgba(255,61,94,.75);background:linear-gradient(180deg,rgba(90,14,30,.7),rgba(30,6,14,.75));animation:firepulse 1s infinite}
.c-fire.danger .flame-ic{background:rgba(255,61,94,.18);border-color:rgba(255,61,94,.7)}
.c-fire.danger .flame-ic svg{color:#ff7a3d;animation:flick .35s infinite alternate}
.c-fire.danger .fire-st{color:var(--red)}
@keyframes firepulse{50%{box-shadow:0 0 0 2px rgba(255,61,94,.55),0 0 54px rgba(255,61,94,.5)}}
@keyframes flick{to{transform:scale(1.12) rotate(-4deg)}}
.fire-loc{margin-top:14px;padding:10px 12px;border-radius:12px;background:rgba(255,255,255,.03);border:1px solid var(--line);font-size:12px;font-family:var(--mono);color:var(--muted);word-break:break-word}
.fire-loc a{color:var(--cyan)}
/* ---------- location ---------- */
.kv2{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.kv2 div,.sys div{padding:10px 12px;border-radius:12px;background:rgba(255,255,255,.03);border:1px solid var(--line);min-width:0}
.kv2 small,.sys small{display:block;font-size:9px;letter-spacing:.14em;color:var(--muted);font-weight:800}
.kv2 b,.sys b{display:block;font-family:var(--mono);font-size:14px;font-weight:600;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.row{display:flex;gap:10px;margin-top:12px;flex-wrap:wrap}
.btn{flex:1;min-width:120px;display:inline-flex;align-items:center;justify-content:center;gap:8px;padding:11px 14px;border-radius:12px;border:1px solid var(--line2);background:rgba(255,255,255,.04);font-size:13px;font-weight:700;cursor:pointer;text-decoration:none;transition:all .2s}
.btn:hover{border-color:var(--cyan)}
.btn:active{transform:scale(.97)}
.btn.pri{background:linear-gradient(135deg,var(--blue),#1a56c9);border-color:transparent;box-shadow:0 6px 20px rgba(47,123,255,.4)}
.btn[aria-disabled=true],.btn:disabled{opacity:.4;pointer-events:none}
.btn svg{width:16px;height:16px}
.gmsg{font-size:12px;margin-top:10px;min-height:0;color:var(--muted)}
.gmsg.warn{color:var(--amber)}.gmsg.bad{color:var(--red)}.gmsg.ok{color:var(--green)}
.manual{display:grid;grid-template-columns:1fr 1fr auto;gap:8px;margin-top:12px}
.manual input{min-width:0;padding:11px 12px;border-radius:12px;border:1px solid var(--line2);background:rgba(0,0,0,.25);font-size:14px;font-family:var(--mono);outline:none;transition:border-color .2s}
.manual input:focus{border-color:var(--cyan);box-shadow:0 0 0 3px rgba(34,228,255,.15)}
.manual .btn{min-width:0}
/* ---------- notifications ---------- */
.count{font-family:var(--mono);font-size:11px;padding:3px 9px;border-radius:999px;background:rgba(34,228,255,.12);color:var(--cyan)}
.nlist{list-style:none;max-height:300px;overflow-y:auto;display:flex;flex-direction:column;gap:8px;padding-right:4px}
.nlist li{display:flex;gap:10px;padding:10px 12px;border-radius:12px;background:rgba(255,255,255,.03);border:1px solid var(--line);font-size:13px;animation:rise .35s ease both}
.nlist li i{flex:none;width:8px;height:8px;border-radius:50%;margin-top:6px;background:var(--cyan)}
.nlist li.ok i{background:var(--green)}.nlist li.warn i{background:var(--amber)}.nlist li.bad i{background:var(--red)}
.nlist li.bad{border-color:rgba(255,61,94,.35)}
.nlist time{display:block;font-family:var(--mono);font-size:10px;color:var(--dim)}
.nlist .empty{justify-content:center;color:var(--dim)}
.nlist::-webkit-scrollbar{width:6px}.nlist::-webkit-scrollbar-thumb{background:var(--line2);border-radius:6px}
/* ---------- system ---------- */
.sys{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:10px}
/* ---------- toasts ---------- */
.toasts{position:fixed;left:50%;bottom:calc(16px + env(safe-area-inset-bottom));transform:translateX(-50%);z-index:70;display:flex;flex-direction:column;gap:8px;width:min(440px,calc(100% - 24px));pointer-events:none}
.toast{display:flex;align-items:center;gap:10px;padding:12px 16px;border-radius:14px;background:rgba(10,18,36,.92);border:1px solid var(--line2);-webkit-backdrop-filter:blur(12px);backdrop-filter:blur(12px);box-shadow:0 12px 30px rgba(0,0,0,.5);font-size:13px;font-weight:600;animation:tin .3s ease both}
.toast i{flex:none;width:10px;height:10px;border-radius:50%;background:var(--cyan)}
.toast.ok{border-color:rgba(31,224,138,.5)}.toast.ok i{background:var(--green)}
.toast.warn{border-color:rgba(255,178,36,.55)}.toast.warn i{background:var(--amber)}
.toast.bad{border-color:rgba(255,61,94,.65);background:rgba(60,8,20,.94)}.toast.bad i{background:var(--red)}
.toast.out{animation:tout .3s ease forwards}
@keyframes tin{from{opacity:0;transform:translateY(14px) scale(.97)}}
@keyframes tout{to{opacity:0;transform:translateY(10px)}}
footer{max-width:1280px;margin:0 auto;padding:6px 16px 90px;font-size:11px;color:var(--dim);text-align:center;line-height:1.6}
footer b{color:var(--amber)}
@media(prefers-reduced-motion:reduce){*{animation-duration:.01ms!important;animation-iteration-count:1!important;transition-duration:.01ms!important}}
</style>
</head>
<body>
<div class="bg"><div class="orb o1"></div><div class="orb o2"></div><div class="grid"></div></div>
<div class="flash" id="flash"></div>

<div id="splash">
  <div class="spin"></div>
  <div class="sp-t">SMART CAR CONTROL CENTER</div>
  <div class="sp-s" id="spMsg">Connecting to ESP32 vehicle&hellip;</div>
</div>

<header class="top">
  <div class="brand">
    <div class="logo"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M5 16l1.5-5.2A2 2 0 0 1 8.4 9.4h7.2a2 2 0 0 1 1.9 1.4L19 16"/><rect x="3" y="16" width="18" height="4" rx="1.5"/><circle cx="7.5" cy="20" r="1"/><circle cx="16.5" cy="20" r="1"/><path d="M12 3v3M8 4.5l1 2M16 4.5l-1 2"/></svg></div>
    <div><h1>SMART CAR CONTROL CENTER</h1><small>ESP32 Vehicle Safety System &middot; Prototype / Demo</small></div>
  </div>
  <div class="pills">
    <span class="pill bad" id="pConn"><i class="dot"></i><b>OFFLINE</b></span>
    <span class="pill" id="pState"><i class="dot"></i><b>&mdash;</b></span>
    <span class="pill live" id="pLive"><i class="dot"></i><b>LIVE</b></span>
  </div>
</header>

<div class="alerts">
  <div class="banner red" id="bnAlc">
    <div class="bi"><svg viewBox="0 0 24 24" fill="none" stroke="#fff" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><rect x="5" y="11" width="14" height="10" rx="2"/><path d="M8 11V7a4 4 0 0 1 8 0v4"/></svg></div>
    <div>
      <strong>ALCOHOL LEVEL HIGH &mdash; VEHICLE LOCKED</strong>
      <p>MQ-3 ADC <b id="bnAdc">0</b> is above 1000. Motors are stopped and locked. Press RESET SAFETY SYSTEM after the reading falls below 500.</p>
      <p class="bloc" id="bnAlcLoc"></p>
    </div>
  </div>
  <div class="banner fire" id="bnFire">
    <div class="bi"><svg viewBox="0 0 24 24" fill="#fff"><path d="M12 2c1 3.5-1.5 5-1.5 7.5 0 1.4 1 2.5 2.3 2.5 1.6 0 2.4-1.4 2-3.4C17.6 10.5 19 13 19 15.5 19 19.1 15.9 22 12 22s-7-2.9-7-6.5C5 10.6 10.5 8 12 2z"/></svg></div>
    <div>
      <strong>FIRE DETECTED &mdash; WARNING</strong>
      <p>Flame sensor triggered. Motors are NOT locked (demonstration behaviour).</p>
      <p class="bloc" id="bnFireLoc"></p>
    </div>
  </div>
</div>

<main class="layout">

  <!-- B. VEHICLE STATUS -->
  <section class="card c-status">
    <h2><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"><path d="M3 12h4l3-8 4 16 3-8h4"/></svg>Vehicle Status<span class="right tag" id="stTag">&mdash;</span></h2>
    <div class="chips">
      <div class="chip g" id="chReady"><i></i>READY</div>
      <div class="chip b" id="chCount"><i></i>STARTUP COUNTDOWN</div>
      <div class="chip a" id="chLimit"><i></i>SPEED LIMITED</div>
      <div class="chip r" id="chLock"><i></i>ALCOHOL LOCK</div>
      <div class="chip r" id="chFire"><i></i>FIRE WARNING</div>
    </div>
    <div class="cd" id="cdWrap">
      <div class="cd-top"><span id="cdText">Waiting for vehicle&hellip;</span><b id="cdNum">--</b></div>
      <div class="track"><div class="fill" id="cdBar"></div></div>
    </div>
  </section>

  <!-- E. VEHICLE CONTROL -->
  <section class="card c-control">
    <h2><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"><circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="3"/><path d="M12 3v6M12 15v6M3 12h6M15 12h6"/></svg>Vehicle Control<span class="right tag" id="dirTag">STOPPED</span></h2>
    <div class="hint" id="hint">Press and hold a direction. Release to stop.</div>
    <div class="pad disabled" id="pad">
      <div></div>
      <button class="btn-d" data-dir="FORWARD" aria-label="Forward"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"><path d="M6 15l6-6 6 6"/></svg><span>FORWARD</span></button>
      <div></div>
      <button class="btn-d" data-dir="LEFT" aria-label="Left"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"><path d="M15 6l-6 6 6 6"/></svg><span>LEFT</span></button>
      <button class="btn-d estop" id="estop" aria-label="Emergency stop"><b>STOP</b><small>EMERGENCY</small></button>
      <button class="btn-d" data-dir="RIGHT" aria-label="Right"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"><path d="M9 6l6 6-6 6"/></svg><span>RIGHT</span></button>
      <div></div>
      <button class="btn-d" data-dir="BACKWARD" aria-label="Backward"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"><path d="M6 9l6 6 6-6"/></svg><span>BACKWARD</span></button>
      <div></div>
    </div>

    <div class="speed">
      <div class="sp-head"><span>SPEED REQUEST</span><b id="spdVal">180</b></div>
      <input type="range" id="spd" min="0" max="255" step="1" value="180" aria-label="Speed request">
      <div class="row"><button class="btn" id="alarmEnable" type="button">ENABLE PHONE SIREN</button><button class="btn" id="alarmMute" type="button">MUTE SIREN</button></div>
      <div class="row"><button class="btn" id="resetSafety" type="button" style="border-color:var(--amber);color:var(--amber)">RESET ALCOHOL LIMIT / LOCK</button></div>
      <div class="presets"><button data-p="64">25%</button><button data-p="127">50%</button><button data-p="191">75%</button><button data-p="255">100%</button></div>
      <div class="lbar"><div class="allow" id="lbAllow"></div><div class="appl" id="lbApp"></div><div class="reqm" id="lbReq"></div></div>
      <div class="lleg"><span><i class="lg-a"></i>Allowed</span><span><i class="lg-x"></i>Blocked</span><span><i class="lg-p"></i>Applied</span><span><i class="lg-r"></i>Requested</span></div>
      <div class="stats">
        <div class="stat"><small>REQUESTED</small><b id="vReq">0</b><em>/255</em></div>
        <div class="stat hl"><small>APPLIED PWM</small><b id="vApp">0</b><em>/255</em></div>
        <div class="stat"><small>MAX ALLOWED</small><b id="vMax">0</b><em>/255</em></div>
      </div>
      <div class="capnote" id="capNote"></div>
    </div>
    <p class="kbd">Keyboard: W A S D or arrow keys &middot; Space = STOP</p>
  </section>

  <!-- C. ALCOHOL -->
  <section class="card c-alc">
    <h2><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M9 3h6M10 3v6L5 19a1.5 1.5 0 0 0 1.3 2h11.4a1.5 1.5 0 0 0 1.3-2L14 9V3"/><path d="M7.5 14h9"/></svg>Alcohol Monitoring<span class="right tag" id="alcTag">MQ-3</span></h2>
    <div class="gauge">
      <svg viewBox="0 0 220 130">
        <path class="g-bg" d="M20 115 A90 90 0 0 1 200 115" pathLength="100"/>
        <path class="g-z gz1" d="M20 115 A90 90 0 0 1 200 115" pathLength="100"/>
        <path class="g-z gz2" d="M20 115 A90 90 0 0 1 200 115" pathLength="100"/>
        <path class="g-z gz3" d="M20 115 A90 90 0 0 1 200 115" pathLength="100"/>
        <path class="g-val" id="gVal" d="M20 115 A90 90 0 0 1 200 115" pathLength="100"/>
        <text class="g-tk" x="6" y="128">0</text><text class="g-tk" x="190" y="128">4095</text>
        <g id="needle"><line x1="110" y1="115" x2="110" y2="44"/><circle cx="110" cy="115" r="7"/></g>
      </svg>
      <div class="g-read" style="bottom:auto;top:58%"><b id="adcNum">0</b><small>RAW ADC</small></div>
    </div>
    <div class="lvl" id="alcLvl">&mdash;</div>
    <div class="restr"><small>MOTOR RESTRICTION</small><b id="alcRestr">&mdash;</b></div>
    <table class="thr">
      <tr id="thr0"><td><i style="background:var(--cyan)"></i>0&ndash;99</td><td>Very low / check sensor &middot; manual after 10 s</td></tr>
      <tr id="thr1"><td><i style="background:var(--green)"></i>0&ndash;499</td><td>SAFE &middot; normal speed (255)</td></tr>
      <tr id="thr2"><td><i style="background:var(--amber)"></i>500&ndash;1000</td><td>WARNING &middot; PWM max 127</td></tr>
      <tr id="thr3"><td><i style="background:var(--red)"></i>1001&ndash;4095</td><td>HIGH &middot; stop + lock</td></tr>
    </table>
    <p class="note">Demonstration thresholds on raw ADC values &mdash; not a blood-alcohol (BAC) measurement. A reading near 0 can also mean a disconnected or failed sensor.</p>
  </section>

  <!-- D. FIRE -->
  <section class="card c-fire" id="fireCard">
    <h2><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"><path d="M12 2c1 3.5-1.5 5-1.5 7.5 0 1.4 1 2.5 2.3 2.5 1.6 0 2.4-1.4 2-3.4C17.6 10.5 19 13 19 15.5 19 19.1 15.9 22 12 22s-7-2.9-7-6.5C5 10.6 10.5 8 12 2z"/></svg>Fire Monitoring<span class="right tag g" id="fireTag">CLEAR</span></h2>
    <div class="fire-main">
      <div class="flame-ic"><svg viewBox="0 0 24 24" fill="currentColor"><path d="M12 2c1 3.5-1.5 5-1.5 7.5 0 1.4 1 2.5 2.3 2.5 1.6 0 2.4-1.4 2-3.4C17.6 10.5 19 13 19 15.5 19 19.1 15.9 22 12 22s-7-2.9-7-6.5C5 10.6 10.5 8 12 2z"/></svg></div>
      <div>
        <div class="fire-st" id="fireSt">NO FIRE</div>
        <div class="sub">Flame sensor DO (GPIO35): <b id="flameDO">-</b></div>
        <div class="sub">Debounced &middot; LOW = no fire, HIGH = fire</div>
      </div>
    </div>
    <div class="fire-loc" id="fireLoc">Location: not set</div>
    <p class="note">Fire warning does not lock the motors (requested demo behaviour). Buzzer output: <b id="buzSt">disabled</b>.</p>
  </section>

  <!-- F. LOCATION -->
  <section class="card c-loc">
    <h2><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M12 21s-7-6.2-7-11.5a7 7 0 0 1 14 0C19 14.8 12 21 12 21z"/><circle cx="12" cy="9.5" r="2.5"/></svg>Live Location<span class="right tag" id="locTag">NONE</span></h2>
    <div class="kv2">
      <div><small>LATITUDE</small><b id="lat">&mdash;</b></div>
      <div><small>LONGITUDE</small><b id="lng">&mdash;</b></div>
      <div><small>ACCURACY</small><b id="acc">&mdash;</b></div>
      <div><small>LAST UPDATED</small><b id="upd">&mdash;</b></div>
    </div>
    <div class="row"><button class="btn pri" id="gpsBtn"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><circle cx="12" cy="12" r="7"/><circle cx="12" cy="12" r="2.5"/><path d="M12 2v3M12 19v3M2 12h3M19 12h3"/></svg>Use Phone GPS</button></div>
    <div class="gmsg" id="gpsMsg"></div>
    <div class="manual">
      <input id="mLat" inputmode="decimal" autocomplete="off" placeholder="Latitude (-90..90)">
      <input id="mLng" inputmode="decimal" autocomplete="off" placeholder="Longitude (-180..180)">
      <button class="btn" id="mSet">Set</button>
    </div>
    <div class="row">
      <a class="btn" id="mapBtn" target="_blank" rel="noopener" aria-disabled="true">Open in Google Maps</a>
      <button class="btn" id="copyBtn" disabled>Copy coordinates</button>
    </div>
    <p class="note">This is the <b>phone's</b> location, used as an approximation of the car's position. On <b>http://192.168.4.1</b> most browsers block GPS because it is not a secure (HTTPS) context &mdash; use manual entry if the button fails. Opening Google Maps needs internet.</p>
  </section>

  <!-- G. NOTIFICATIONS -->
  <section class="card c-notif">
    <h2><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M6 8a6 6 0 0 1 12 0c0 7 3 8 3 8H3s3-1 3-8"/><path d="M10.3 20a2 2 0 0 0 3.4 0"/></svg>Notification Center<span class="right count" id="nCount">0</span></h2>
    <ul class="nlist" id="nList"><li class="empty">No events yet</li></ul>
    <div class="row"><button class="btn" id="nClear">Clear</button><button class="btn" id="nPerm">Browser alerts</button></div>
  </section>

  <!-- H. SYSTEM -->
  <section class="card c-sys">
    <h2><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"><rect x="4" y="4" width="16" height="16" rx="2"/><rect x="9" y="9" width="6" height="6"/><path d="M9 1v3M15 1v3M9 20v3M15 20v3M1 9h3M1 15h3M20 9h3M20 15h3"/></svg>System Information</h2>
    <div class="sys">
      <div><small>ESP32 LINK</small><b id="sConn">&mdash;</b></div>
      <div><small>WI-FI SSID</small><b id="sSsid">&mdash;</b></div>
      <div><small>IP ADDRESS</small><b id="sIp">&mdash;</b></div>
      <div><small>CONNECTED DEVICES</small><b id="sCli">&mdash;</b></div>
      <div><small>MQ-3 ADC</small><b id="sAdc">&mdash;</b></div>
      <div><small>FLAME DO</small><b id="sFlame">&mdash;</b></div>
      <div><small>MOTOR DIRECTION</small><b id="sDir">&mdash;</b></div>
      <div><small>COMMANDED PWM</small><b id="sPwm">&mdash;</b></div>
      <div><small>MOTOR LOCK</small><b id="sLock">&mdash;</b></div>
      <div><small>UPTIME</small><b id="sUp">&mdash;</b></div>
      <div><small>FREE HEAP</small><b id="sHeap">&mdash;</b></div>
      <div><small>LATENCY</small><b id="sLat">&mdash;</b></div>
    </div>
  </section>
</main>

<footer><b>PROTOTYPE / DEMO MODE.</b> MQ-3 thresholds are raw ADC demonstration values, not BAC. Never use this system to decide whether a person is fit to drive. Location is the phone's own position and may be unavailable on HTTP.</footer>
<div class="toasts" id="toasts"></div>

<script>
(function(){
'use strict';
var $=function(id){return document.getElementById(id);};
var LS={get:function(k,d){try{var v=localStorage.getItem(k);return v===null?d:JSON.parse(v);}catch(e){return d;}},set:function(k,v){try{localStorage.setItem(k,JSON.stringify(v));}catch(e){}}};
var DIRNAME={STOP:'STOPPED',FORWARD:'FORWARD',BACKWARD:'BACKWARD',LEFT:'LEFT',RIGHT:'RIGHT'};
var S=null,online=false,everOnline=false,fails=0,busy=null,latency=0;
var pressDir=null,pressBtn=null,pressTimer=null;
var reqSpeed=LS.get('spd',180); if(typeof reqSpeed!=='number'||reqSpeed<0||reqSpeed>255)reqSpeed=180;
var loc=LS.get('loc',null);
var prev={init:false};
var recent={},toastRecent={};
var KEEPALIVE_MS=150;
// Custom phone siren: uploaded MP3 embedded in this dashboard (no extra hardware).
var alarmMuted=false, alarmAudio=new Audio('data:audio/mpeg;base64,SUQzBAAAAAAAIlRTU0UAAAAOAAADTGF2ZjYwLjMuMTAwAAAAAAAAAAAAAAD/+5QAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABJbmZvAAAADwAAAQYAAYqAAAMGCAsOEBMVGBsdICMkJyksLzE0Nzk8PkFERklKTVBSVVhaXV9iZWdqbW5xc3Z5e36Bg4aIi46QkpSXmpyfoqSnqayvsbS2uLu9wMPFyMrN0NLV2Nrc3uHk5uns7vHz9vn7/gAAAABMYXZjNjAuMy4AAAAAAAAAAAAAAAAAAAAAAAAAAAGKgJx7T9cAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAD/+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAK4ABpAAAAAAAADSAAAAAAAAGkAAAAAAAANIAAAAD/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////+5QEAAAITgBpAAAAAAAADSAAAAAAAAGkAAAAAUkC3gD3tEn//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////ve97x8x55yZ4eGAABA/xAAAAYfn/nh4eHhnP8eAAAAIv/gAAHh5f/eHh4eAYf5ggAAADP/EAYeHh//48PDADn/7kCCDv//w+PHt//3DD///tJf/+5QEAAADSklFAe9q8EtDioA970oKsK1WB73pgUgXbUGHtTC0F2rGt2nG1mS6oV7A2worPhjVakZVGbihTaoQg/2ZklftTqdmZVtwjHQu40Tet///+pndnat2PnzRPrt/dmdrez/u7fu//+tI8ednZ2PnjxuU/+3////////////////////////////Y2ckA6B9jjKgOg3zg0wLky2p65vJIKHvorO2PY6vanUdSOtvNZ390zJFnfwJYTI/janf4cCZBZAveN3KChMJygXz6/aQL/eX/sSH5Ij99NZWVfxM+GuhbEJLnC3AVjIrE4choOMR+2JxWKxQSs7yJp/Iyahx8x8PJr41t+/f3+Kf01Dvv/0f7pR481vw1fPAeBMu2D4Y0L//3uxAIP/58H5uJSYuvBUy5YBK+dVjLnEgSEzPN/HN862lvXm1HkES9DnOx1ZDGGObjgJpsxmZGhIHzhQOHjRRmZOppfp0P6jTV26C2esvpsZuoIEyhxWz/Txb/+5QEAANy7ynbAe96YFYly4Bh70wKwKtwB73pgUgU7kD3vTB5RklG+5P18sbRFPw6UfEO1sQ9/AcVtgVhOFYyWYIEPEN/HeStOvHj0pimt7vilcXj21fEO2oGvf4peBeSlL3lj5hx1iBcQClaQA4Qf////7v/////////////////RYygsLuSyOq2uVGUmGYIHpgKN45xj9MpVSPTo7g3wGV7Iw2b3SngyVvbNd1y98KFC/hRoms0j2+K53WN32t4pT3vfd4/8mc5ziBtHm3kAAU/br///+7F9myIRCjHCL1QzHkPhHxms8Q6ERBNEdE87EbaxCV002HjizMGaNjWxd+rNeFE3aHf2gv8/ElK73WH9e+I1N/fq/+8x4lACFz6A6ffkUNAN/5uj/p1bYU7OVI4Hkc4SteQEcWxV7Z1SOBEM50kIfwVMa6o1I8xh44q5grhszC2/YNZpE3Gvn7lnv8YvXe6w669/al/v1f/5nBAAtag6femRRKX+qV//+3/+5QEAA/ziyhcgw96YE7lC5Bh70wJvK9yB72pgTeV7kD3tTCQZ2WcNhylr/lQ1C5MMIinvYC+l7naz4Qtki7ZWeFNWArImducbbc5RIr2Sf103PIlVc8mly3W3j7ruL8Po/18vfbL0ew6JTo06T9zO3u///////////////////////////////////////////////IM6VrDdcpbDZUNXdvYRXKWjgX1BuS+fBxqiLtWq+E41gKyJna3G23PnkV7JPium55Eq+bIkOrdi9Puu4vxCv9fMH2y9HsOiUIjTpP3M/uhSKY4iRD6YY5mAUH2tn6qG6dTyx1XHhKdqYHJEyd8wGbvGh9JA8s2Lg5XNDo4TYupGRqgYE0ozdVC5jZqdXV2U7NSmCprWrX9nrV9qsnCkUxxE+JUwxzMAoPouz9VDdOp8x1XHhKdqYHI7ZO+YDN3jRFJA8ty4PE+XDo4TYupGRqgYE0ozdVC5jY9T+rsp2alMFTWtWv7PWr7VZP/+5QEAA/y0SbcAe96UFUk24A970oKyK9uDD3pgVoV7cGHvTDsEAvYcREMysDMOYhjYxH6XFzwcSiO5GIRCXJjoud+mRAMQ5V2+jxHE/oqv0pozx7SNM/oxOSl891Y/9f3lN/4zvds/MzxdocPm2FEWLVS9236tX/9v//////2CAXsOIiGZWBmHMQxsYi+lxc+cSiO5GIRCXJToud+fIpGJYK7Yo8RxP6Kr9KaM8e0jTP6PozD58qx/6/vKb/xne7Z+Zni7Q4fNsKIsWql7tv1av/7X+vSVaIWAlxLnmiYYcRlRmk7Ok4olUKUZWwVC6C9JfCRMEs2SDK/RL+BPHYtPWzEZ/vGGZVuczUnYdJte14NXjp567iemqZ9sSa3663KlJ0oWeW2ee7H+vSVaIgAmZLnmiYYcMlDy3O0JOKJVCkLK2CoXQR0l8JEwSpZIOYaJfwJ47Fp62YjP94wzKtzmak7DpNr2vB08dRPXdPTVM+2JNb9dbhpSdKFnltnnuz/+5QEAA/zMCVcAe96UkvEq4A/D0pKqJ1wB73pQVQTrgD3vSiE6ZT/DgCJaVMToV8EQZmHx8G5I3O1kWFLHW0s5IIlmNNF9hqZ83RczPG1mw9uwV3K+lfNNdNcuqxf801qzfmnz6x7mP7/04aofa3///////////////////////////////////+E6ZT/FcDJaVMToV8iIzzCmfB0Lk1RyFXMKd+Ty9kFjsrkJ+w2J83RczPG1mw9urM7lhSvmmumuXVYv+aa1iHmnz6x7mP7/04aoeZZdzRk2EuPVOP0SLsGen1OlESSFC4cVXAzhwRq4J0jX6XiHfa8SPCV9mR7tja54kXDO8ZZZITy2tSyx9YY66+ZJ5vWR5jfkEIvGqDKBRC1p/+j9H6q713NGTYS49U4/RIkQGuf6nSh+khQuHFVwLIcEauCdI1jS8RJ7vSPCV9mR7tTtc7yLhneMsskJ5aupZd6wx118yTzesjzG/IIWxqgygUQtaf/o/R+qu//+5QEAAdzayhcgw96YFMFC5Bh70wJwI10B73pQTaRroD3vSj79aKL6Jp3X3lNMDCV718ytZr7iK87hezxHjQhdGd+8TsWe9T5W4LZZ64STTwIDhEeb1hk+dxpYe6z7/jRsfesf/EKO5g0+LRAy0ejq/Z1f/7f3f//////////////////////////////////+79aKL6Jp3X3lMaAnlG9fMq+U+4ivO4Xs8R40IXRnfvFbFnvU+VuC2WeuGJp4EjhEeb1hk+dxpYe6z7/jRsfesf/EKO5g0+LRAy0ejq/Z1f/7f3WixCZLJAjySSRhnuhh5qyCrybsUWSQh+3jxVSsFtQdFJNejC8xWFEbHnYvSu3ssrC8/htdv4N59z6gQBVx9hAAhBQwezHD79nu///X/3WixCZLJAjySSRazPOg81ZBT482KLJIQ/bx4qpWC2oNSkmvRheYrCiNjzsXpnb2WVhefw2u38G8+59UgCrj7CBQIKGD2Y4ffs93//6/+7/+5QEAAdzYSjcge96YFRFG5A970wJtLV0B72pgTgWroD3tTCbTdkoBI0NclNFM98SqIhlSyVlVMzEbPOBo3WV+pk3BhJm7D3j4vdHkJ6w1hK5hi7jTUUr/cvvmJ8UxPrb3D7ECbzQonzDNCA6UgRdb5DITn/+j/s////////////////////////////////NpuyYAkaGuSmilW+JVEQyKVDJVdMxGzzgaN1lfqZNvYSZuw94+L3R5CevawlcwxdxpqKV/uX3zE+KYn1t7h9iBN5oUT5hmhAdKQIut8hkJz//R/2TzK4o08Idd6WagLw+bG14rxYVfHV9FQgsSu205KOL3Jyv5+bkmSBYZpokqaJGBocMD5g5xRLqPZ5fXXZ0VVLManSo2es9ktbaml6Ef+yeZXFGnhDrvSzUBNHzY2sCvExY46voqEFiV22nJSK9ycr+fm5JkgWGZuiSpokYGhwwPmDnFEuo9nl9ddnRVUsxqdKjZ6z2S1tqaB6Ef+z/+5QEAA/y9Cpcge9qYFLFS5A97UwKsJ9wB73pgVUT7gD3vTCDeGyKkXd8+N83xgDVYi3MywK8rmR68I+Ir2tpXRxppsjwVSnNPUSmXhkmEepDL5MHeakmxfnpgTjdZi11nXndzdVPrtdAyDAHEzpbVXZ/+3u3r7//////////////+t4bIqR3vnxvm+MAarEW5mWBJlcyPXhHxFe1tK6ONNQLwWVOd6iWl4ZJhHqQyTJg7y6SbF+emBON1mLXWded3N1U+u10DIMAcTOltVdn/7e7evvi6i7fBLlWrzTOiKIi/YlU+OofiebjnVo6XiHwoqGngjJtNTklMsbMh6nldL2GKJmjyKxOsQ2BiZou7x731feXm5Y+Mb/9IsLp0OOovrHPqqRq/Xv/ui6i7fBLlWrzTOiKIi/YlU+QofiebjnVo6XiHwoqGngjJu1LSUyxsyHqeV0vYYomaQIrE6xDYGJmi7vHvfV95eblj4xv/0iwunQ46i+sc+qpGr9e/+7/+5QEAAdzICzdAe96YE+lm6A970wKiKFyB73pgVCULkD3vTCeK+hnYcryG3CuG2FfajI0PCskSJxMD7LLd8zJVXwIUjW4629iyXrGa2Fxgwu5yvHsaK5s2I80e8aNjNdzRbYxj/4x6Yv96rPprZGj/r+/b///////////////////////////3FfQzsOV5DbhXDbCvtRkaHhWSJE4mB9llu+Zkqo4EKRrcdbexZL1fNatcYMLucrx7GiubNiPNHvGjYzXc0W2MY/+MemL/eqz6a2Ro/6/v2qWddG4YQR+PlwPwmYcSrjQmIzhmvpE9ztQnSPfNSrbXvZlCsMN5njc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///7j640fwIiNEyxwSINT61UZSx7me9Mri/NTFOKJodfq21+B95fXd+36puRSzSSNFrsXzMv3rONWpZYf60/WctqMEus97GHUoy/Ronvv//Zth/PtJmX0IoXLeF1F0iPiJIASs2pWxmJSReN0mJ6WsvxyUxoGaWPByuoyJIYqKazJiVNlutQdC4ur9RKvu5z1ot51fUr1GfK/T/9f+cZD+faTMvoRQuW8LqLpEfESQAlZtStjMSki8bpMT0tZfjkpjQM0seDldRkSQxUU1mTEqbLdag6FxdX6iVfdznrRbzq+pXqM+V+n/6/84z/+5QEAA/zXirbgw9qYE+FW3Bh7UwKDM9sDD2rgUGZ7YGHtXCVV97lCHhGmn5grh8HDNiRiDHPPUjx4RoVs0lYxBzbifGU+XVudQCuQdjhLBBn15iiXUtQxyg+okTfWcJP1KPPrLr6biF4T9/b/1XL/uLe//////////////////////////////////////5VX3uUIeEaafmCuHwcM2JGIMc89SPHhGhWzSVjEHNuJ8ZT5dW51AK5B2OEsEGfXmKJdS1DHKD6iRN9Zwk/Uo8+suvpuIXhP39v/Vcv+4t75bZ3QxwkYRwnvucSWRsOlWwP01mSdqlHMNvVewjRFHreIZM1jWs3XKzfOjhG9Jzqx9Rei541dVI4faqbN1mZgl2PtqS6535kvKZfM5j/7vi8ts7oY4SMI4T33OJLI2HSrYH6azJO1SjmG3qvYRoij1vEMmaxrWbrlZvnRwjek51Y+ovRc8auqkcPtVNm6zMwS7H21Jdc78yXlMvmcx/93xf/+5QEAAMzgTZaAy9q4FCmy0Bl7VwJtOdmDM2rgTac7MGZtXCW3+XaIVMJ2L+splN4xZ/u4JMintYU4ggzs6zK6BFa3SGO01f8R0S/+TiSG5pjY89SBLoPnCJ7Gx7onkfJBXUaIdZ1ur85kVz24TWdum3/p2f/////////////////////////////////////////y2/y7RCphOxf1lMpvGLP93BJkU9rCnEEGdnWZXQIrW6Qx2mr/iOiX/ycSQ3NMbHnqQJdB84RPY2PdE8j5IK6jRDrOt1fnMiue3Cazt02/9OyMc/6rbEfF/mGQiADpNZ0CuyObhg4O3ZkgHODtLUtMnBbXqOCuEkquXB1Q4nyeonBzX5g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FQiPODb5FL3mZd0969Rrm9gqhn8iq9v27t2evfz75IqV1Y/2uSnETeWJ9YmwHRltNi6FBB43dgyYN7QXk0Gmu9RkMV86aJG9TjcHYiqs6LYe4zh66jcXusqNfKyN50tfrV5g3rf1N9//t///6/1/W3nr38++SKldWP9rkpxE3lifWJsB0ZbTYuhQQeN3YMmDe0F5NBprvUZDFfOmiRvU43B2IqrOi2HuM4euo3F7rKjXysjedLX61eYN639Tff/7f//+v9f1t57/+5QEAA/y61fZgzNrclUq+zBmbW5KmUdmCk2rwVMo7MFJtXi9rm8SoeToXt3elgwor1keQDBgP+XLOQwHNephGQafZzEcsMwfzAmxV9ZpP8awkjqy4Kie1C6R18fR4+VFPzo2N0SP6/Ukb/f1J//+r9v/V+3zb7/P///////////3tc3iVDydC9u70sGFFesjyAYMB/y5ZyGA5r1MIyDT7OYjlhmD+YE2KvrNJ/jWEkdWXBUT2oXSOvj6PHyop+dGxuiR/X6kjf7+pP//1ft/6v2+bff59taQJCwpNRrLgRCA+aKSKASQD9JoUw6gMQXkcdQXGetEP+HG+KHG0hnTRN9SYLieofBEHq40jITrjWMvqi39RKtyot+3nTb7+s/9vW/3+n/9//ntmxtaQJCwpNRrLgRCA+aKSKASQD9JoUw6gMQXkcdQXGetEP+HG+KHG0hnTRN9SYLieofBEHq40jITrjWMvqi39RKtyot+3nTb7+s/9vW/3+n/9//ntmz/+5QEAAdzKVfaApNrck/q+0BSbW5KcUdmClGrwU4o7MFKNXjVOhnYMRdYhEDla1mzhAgFxGOdDhBzV3QNw7XiIkRQTqF2ZMrRHfqUPsSV6o1CGoc1CkbmIcflZS8wL/mRp9/WafQ9bff7/+s////60/r+b////////////////////////////+qdDOwYi6xCIHK1rNnCBALiMc6HCDmrugbh2vERIignULsyZWiO/UofYkr1RqENQ5qFI3MQ4/Kyl5gX/MjT7+s0+h62+/3/9Z////1p/X83bog0Ag6o1zpKBSOfTPG4JGAWHO9MIgB2u1RDxJvDqjjo0BWRbPLImaamUGMxSXiyCneyhiBK9yQEq8imnnCE/cg+tvmv2+j6z/2/+afX9v/n9uHG6INAIOqNc6SgUjn0zxuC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foFNNfHm/UOrer2Nlw0i/Yr3FoZya7lSG3/bs////////////////////////////////////d6/oD1BEQfCjo7gLh1/5uASIfvdZykmYov7cgNe1vD9R4GQoVIE41ayiseSkcfwu6tZsJ36BTTXx5v1Dq3q9jZcNIv2K9xaGcmu5Uht/27DTYyBoEHMTSmIR4DGpeQQkMBgM0QnxFARDS4nUN0bzZwh4yKO5HEPS3RE4GtBMkAbSHGKSyfMDVWth6esof+o1+g3Wkl6/r9S/Ur1/m6vf/sNNjIGgQcxNKYhHgMal5BCQwGAzRCfEUBENLidQ3RvNnCHjIo7kcQ9LdETga0EyQBtIcYpLJ8wNVa2Hp6yh/6jX6DdaSXr+v1L9SvX+bq9/+z/+5QEAA/zUDFZAlpq4FCGKyBLTVwKGMVkCVGrgUMYrIEqNXAvtWsMdBHKrl0ENEZuVVMvTsHi9rtq6h0ZrLK+/et8rv75BbQ7X/umdbNOsWAWkuIYsgTBd0jgUl6MdjeX0G7V879F/O7t6LlXIuTf0//3Kv//////////////////////////////////L7VrDHQRyq5dBDRGblVTL07B4va7auodGayyvv3rfK7++QW0O1/7pnWzTrFgFpLiGLIEwXdI4FJejHY3l9Bu1fO/Rfzu7ei5VyLk39P/9yryuiy4f0KycdZMDSB6McuZJhAIDVSRsuG6Cx82NahqiSO1M8I39ibVrMgLZdOOcJMHIa6yIMOlzhP8wKaPm/rNG6y8h1nHnBNdu/5fRq0fTdvK6LLh/QrJx1kwNIHoxy5kmEAgNVJGy4boLHzY1qGqJI7Uzwjf2JtWsyAtl045wkwchrrIgw6XOE/zApo+b+s0brLyHWcecE127/l9GrR9N2//+5QEAAZjPDDYgxlq4FNGGxBjLVwKFMNgDOGrgUKYbAGcNXCT/hhKEpx5s/2pBAwc+wpbc4/hItOyunr5QENDQvDubc1m8l/070OFY7+LY2+zSWYFEJAeQPIB3CLn1MgkF6tnB+84RvdBudNfmPy7r+R////25L//////////////////////////+T/hhKEpx5s/2pBAwc+wpbc4/hItOyunr5QENDQvDubc1m8l/070OFY7+LY2+zSWYFEJAeQPIB3CLn1MgkF6tnB+84RvdBudNfmPy7r+R////25Kj+7JZYKQi2GHxmICoYkhaty5WELm8je6Ww3dGiW617sCy633cIKGgUnfrx1glmtEdwk5cPpOOEEaLq+Nh7UkFzbQpN5/5qrzJ/N9//////2Uf3ZLLBSEWww+MxAVDEkLVuXKwhc3kb3S2G7o0S3WvdgWXW+7hBQ0Ck79eOsEs1ojuEnLh9JxwgjRdXxsPakgubaFJvP/NVeZP5vv/////+z/+5QEAA/y8zDXAzpq4FGmGuBnTVwKwVNaDUmtwVgqa0GpNbjtmniMkINQ+XnL0aRtGwktt1Y2KiELIGzsW3ADBs5+61MJIs6blSJpE67rdIynKtlhfj6DnRmHqarrKhd1KKx+X5J+szX1JP5d+XPv////+Szv/////////////////bNPEZIQah8vOXo0jaNhJbbqxsVEIWQNnYtuAGDZz91qYSRZ03KkTSJ13W6RlOVbLC/H0HOjMPU1XWVC7qUVj8vyT9ZmvqSfy78uff////8lnbGuVpUQwR6xQ3v0MCilrLKZMuggwHYXjNzEM6DE5wzMSkaBlgu0DEZ0SYnmqIEMsnyVJw+lk8GMOouCln5WLT1IPzpV6zZH0vl/6X1f////////+o9ssa5WlRDBHrFDe/QwKKWsspky6CDAdheM3MQzoMTnDMxKRoGWC7QMRnRJieaogQyyfJUnD6WTwYw6i4KWflYtPUg/OlXrNkfS+X/pfV/////////6j2z/+5QEAA7i6VTWA1hrclSqmsBrDW5KpMNWDWWrgVSYasGstXC9/a8eHJ41dvaykQWfAtDFMcY2m8TUvbw45aFWFzXsKLe/v611xMufuAFLb387tCC93dyPsBufvUril7/y+i9UkPmvrMfoI+Tm9bfb///////v/843///////////e/tePDk8au3tZSILPgWhimOMbTeJqXt4cctCrC5r2FFvf39a64mXP3AClt7+d2hBe7u5H2A3P3qVxS9/5fReqSHzX1mP0EfJzetvt///////3/+caK63KZYQ2xbjy/cmypgAYM5X3taQ9LYr3bkCiQk9nhZa+PRyez3CCXRnOZdiSo550jojgeS4uocIBhKW0vDLR6RKGWpMf1+X1ecS9/kiq7er///2fIxXW5TLCG2LceX7k2VMADBnK+9rSHpbFe7cgUSEns8LLXx6OT2e4QS6M5zLsSVHPOkdEcDyXF1DhAMJS2l4ZaPSJQy1Jj+vy+rziXv8kVXb1f//+z5H/+5QEAA/zGTDVg1iS4E5mGrBrElwKqMNSDWWrgVUYakGstXCc7lQViSeUUaWfuSkguJ9xrX1GQJMw/ndzJBB1ZbX15UWmld/e5KiXnh/OsGzzA6CMjq1Il4QajsXR2O2YE4Y9ik/UXEfPfb5lv/////2////////////////////////////OdyoKxJPKKNLP3JSQXE+41r6jIEmYfzu5kgg6str68qLTSu/vclRLzw/nWDZ5gdBGR1akS8INR2Lo7HbMCcMexSfqLiPnvt8y3/////7Yru/aoCCmGPbUao4iCfQLvdelwlyyiIyLyH8yqYpvWsXJeQDjakIv4dboqa3+rsBtTsPJwswB8RSaahTn9RgXD3Mhbv5KtaorV1/WpXQNd2c////+Tiu79qgIKYY9tRqjiIJ9Au916XCXLKIjIvIfzKpim9axcl5AONqQi/h1uiprf6uwG1Ow8nCzAHxFJpqFOf1GBcPcyFu/kq1qitXX9aldA13Zz////5P/+5QEAA7i9jDUg1pq4FVGGpBrTVwKgMNQDW2rgVAYagGttXCBdSuIyQYpjy1360upSG0C8cus/JhwEHLIelPc0ZhYvTawurQAQ2k3z3iczD+XH1l1FpEwFNMHdRMAMQzPtKQSPzp1+dJPzJ0etD1maPn13/////bnP////////////gXUriMkGKY8td+tLqUhtAvHLrPyYcBByyHpT3NGYWL02sLq0AENpN894nMw/lx9ZdRaRMBTTB3UTADEMz7SkEj86dfnST8ydHrQ9Zmj59d/////25yE26tPbFbIOQRmpjTAl0JoTUqWa4zYmRY/yvYjYYfSv8qrtIlT2Oeph7+d/WcF2dYzDDHTqzhuBTlT1DFC1J9EZvOFzzpe9ZI+tD1Fz7lT3///05CE26tPbFbIOQRmpjTAl0JoTUqWa4zYmRY/yvYjYYfSv8qrtIlT2Oeph7+d/WcF2dYzDDHTqzhuBTlT1DFC1J9EZvOFzzpe9ZI+tD1Fz7lT3///05D/+5QEAA7jCjFUA1tq4FGGKoBrbVwKlMVQDOmrgVKYqgGdNXCBd4y2AAtLHtsbsZS1MIHiUKsX6AVFSI4k1P2sOg5QJQBa7dnIP12p14mOVe7ryhplx8zB3n7qJoHxJ6lh4PPqF1LnDvy63nz/Wr5f6f////7v////////////////////4F3jLYAC0se2xuxlLUwgeJQqxfoBUVIjiTU/aw6DlAlAFrt2cg/XanXiY5V7uvKGmXHzMHefuomgfEnqWHg8+oXUucO/LrefP9avl/p/////uhOPLU6VdyOSN533wHbQWeitS3ZKg0eQzla7QEAsiERHL68EjQv8cvpmSz1re2wJg23w/hFikp5mDrLp+sqHKz1m4T5fOHn82+RPu/QNG0f////2/dCceWp0q7kckbzvvgO2gs9FaluyVBo8hnK12gIBZEIiOX14JGhf45fTMlnrW9tgTBtvh/CLFJTzMHWXT9ZUOVnrNwny+cPP5t8ifd+gaNo/////t+7/+5QEAAZjMjDUAzhq4FJGGoBnDVwKOLdODOWpgUcW6cGctTCQ5fWxGaSbWtlt9ip2X+dOgxnSq9ltHer8dEpjFO7qN3TG/L9VX47v825J5UyDLMAJ0orRUSAHoaVzcJc21l0RJ59Rc9Mvv5r6zD5X1f////27f//////////////////////////kOX1sRmkm1rZbfYqdl/nToMZ0qvZbR3q/HRKYxTu6jd0xvy/VV+O7/NuSeVMgyzACdKK0VEgB6Glc3CXNtZdESefUXPTL7+a+sw+V9X////9u2TU+4KphTlBWLy2Uv8SaieGqahxESd6NyLd2IC1Mpz+5CCZyd/9PWHltEug7HVWMQXzzKQNgG2Zbh3E2T2SE3MOob280o8vv5ezy7/v////25GTU+4KphTlBWLy2Uv8SaieGqahxESd6NyLd2IC1Mpz+5CCZyd/9PWHltEug7HVWMQXzzKQNgG2Zbh3E2T2SE3MOob280o8vv5ezy7/v////25H/+5QEAAuzIjDTAzpq4FEGGmBnTVwKbN1KDWpLiU2bqUGtSXGQX92peM6qwQPZgm+DGSOjFO0NOShwwfEo5erkgJ1YDsX7qTypZdj/qdtfy+5SdYfe2H4YZaalDwALI1UqXQvt86JMba0i6n1F/1kh9A95iu7/////////////////////////5Bf3al4zqrBA9mCb4MZI6MU7Q05KHDB8Sjl6uSAnVgOxfupPKll2P+p21/L7lJ1h97YfhhlpqUPAAsjVSpdC+3zokxtrSLqfUX/WSH0D3mK7pNP1bNAVIbJ3ixf173gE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////////6H8q1YQM5uBK9+AwrWDe7BoxM1iEuPAr+7lKQCDJAatPnSLmA1qL2M+Kdrz1+uxwtzcacF0CiH3sKgOVtSxKEVUTgyi09mQwp7rGF86RPu3l7JSyX2ZRIhFamc89WVsRAtAHPlLqWeviAVJjuRWZVXIQwOK4Hr/aY2ggpa3L7MUcuXd0t1BbR5TFAEhLipwvCsatOnBOjybUy8mzzp1TcqfrRb0W84v7JZL7MokQitTOeerK2IgWgDnSl1LPXxEJkxvIrMqrkIcHFbz1932NoIKWty+zFHLl3dLdQW0eUxQBIS4qcLwrGrTpwTo8m1MvJs86dU3Kn60W9FvOL+z/+5QEAAAC8SVMAxl6UFRkqYBjL0oKmHFiB73pQVMOLED3vShr9HaxlQ4uNPG87twxDoDep68ulcBjx0Qu1IYmhoLtictU4XN48CsN/NmfTadMXe8Pk3T7u3l1n+M11ne6S1xnflfcKE0fChPxrP8DNJgFf//YaAIt////////////tfo7WMqIFxp43nduMPqd4FSlo43AY8dMXZRDFMNDdvTlqnC5vHgVfv5vbTadMXe8Pk3T7u3l1n+M11ne6S1xnflfcKE0fChPxrP8DHyYB//pziQCz+AhiRIWxLlaLnsR8G+ZajSAhAsCqThKA1B4G+TsnZc1klY41t4rC2IRBQxkeRGNns8eMaHxnmt0y/iXOCCHA+D4UBBYY3ifVg/nBpyfWcev////5z+AhiRIWxLlaLnsR8G+ZajSAhAsCqThKA1B4G+TsnZc1klY41t4rC2IRBQxkeRGNns8eMaHxnmt0y/iXOCCHA+D4UBBYY3ifVg/nBpyfWcev////5z/+5QEAAdzKx5cAe96UEujy4A970oKsKVwB73pgVYUrgD3vTDOS3oecoORAD0oedyCJochzqiqiVMdvXZxn0fJxPKQ8nw6udEeC8s4tOG1z8XL1kxV5A3iLWPvMO70iogHGkicmxlJ80GF/F////9///////////////////////////////////nJb0POUHIgB6UPO5BE0OQ51RVRKmO3rs4z6Pk4nlIeT4dXOiPBeWcWnDa5+Ll6yYq8gbxFrH3mHd6RUQDjSROTYyk+aDC/i////++aU91U7OgyTzCSkUjDST5yGJDG4SFyZFwZUOIfi3JFVp3xXrkspqzVEgpjGmyBK3uDJDvqCywYDN74vbO9WzmNj2i59M5+9TaQgggyVfmLcr/ZZ/Wq2aU91U7OgyTzCSkUjDST5yGJDG4SFyZFwZUOIfi3JFVp3xXrkspqzVEgpjGmyBK3uDJDvqCywYDN74vbO9WzmNj2i59M5+9TaQgggyVfmLcr/ZZ/Wq3/+5QEAAdzVypcAe96YFDlS4A970wKBHNwDD3pQUCObgGHvSh/DOAyVtWGUDTYUPHDKxiamTzkL+zxxcR6I6ejGggWNkO9Xxy4s887+aafTOx0jzMkryaNHvhig71bcnznXm/+rZ1utqYzu8sxJOB/jqm9Gp///////////////////////////////////v4ZwGStqwygabCh44ZWMTUyechf2eOLiPRHT0Y0ECxsh3q+OXFnnnfzTT6Z2OkeZkleTRo98MUHerbk+c683/1bOt1tTGd3lmJJwP8dU3o1PlFp4hljELKwKbCg78sQ3R5wjsIE4pFXr4seoSKgKRRKmNOrmJganJpa2VQvtxXkeLPDge+o2m27zA8KsOA06p4mAgqxMPOTXsq/pf6tvs/fKLTxDLGIWVgU2FB35YhujzhHYQJxSKvXxY9QkVAUiiVMadXMTA1OTS1sqhfbivI8WeHA99RtNt3mB4VYcBp1TxMBBViYecmvZV/S/1bfZ+//+5QEAA/zESpcge96YFHlS5A970wKgINyDD3pQVAQbkGHvSh7M1k+FZEgOh1KBiO4XZGQ0keaEM78mSjqwHMjZLPluG2Mz9mxBtrcr6H7Vf38bMWWPqnz4Oa0xA1rOvjd7/Hh382KTVCxdFFtH012Sy8V///Z/////////////////////72ZrJ8KyJAdDqUDEdwuyMhpI80IZ35MlHVgOZGyWfLcNsZn7NiDbW5X0P2q/v42YssfVPnwc1piBrWdfG73+PDv5sUmqFi6KLaPprsll4r//+yk3SuWlHS5u2SDVohtcEiKv2IV0xHbIX5TqORmVcrNLEkiyvWSl2JmiZao3xWLPH3nLZ7ZngZxJ4VHJLkSoOAIWPhwXFBcppYltIatSxXQUtcr/+6k3SuWlHS5u2SDVohtcEiKv2IV0xHbIX5TqORmVcrNLEkiyvWSl2JmiZao3xWLPH3nLZ7ZngZxJ4VHJLkSoOAIWPhwXFBcppYltIatSxXQUtcr/+7/+5QEAA/y8yvcge96YFRle5A970wKlJFwB73pQVKSLgD3vShtlUxOSQD7fsafDRZ4bwgx4JOE1K15SMcyQ0/XlJad/01PnB8vrw552CBFVza7jtsBVw6vXOsX11ieDr+280x/95tXOsw83nw4DcML+z25Ohzv/uG/////////////7bKpickgH2/Y0+Gizw3hBjwScJqVrykY5khp+vKS07/pqfOD5fXhzzsECKrm13HbYCrh1eudYvrrE8HX9t5pj/7zaudZh5vPhwG4YX9ntydDnf/cNzGUzcFCHi0PRdxColpzCPeBBR8FTPlKxk9fyOKHH8Yk05/HE6grlkQiE82uYD1yZFc/zeFVy+JY+q1i71vEO1PaWCIXOjxo4PAcqym5L6ZdPq/93ZmMpm4KEPFoei7iFRLTmEe8CCj4KmfKVjJ6/kcUOP4xJpz+OJ1BXLIhEJ5tcwHrkyK5/m8Krl8Sx9VrF3reIdqe0sEQudHjRweA5VlNyX0y6fV/7uz/+5QEAA/zJSjcge96YFQlG5A970wKNKNyB73pgUaUbkD3vTBnam8fRJCG6WxbCemIzrSETreWFZN9ZRyy/Lym2hcKZFqPWmVQz2et0bNY+Ic1Jezaj3kYKywK+WuI8WelcZzrXt/rz5Y1FzwwqkiJKMW/R+Tv/bf/////////////////////+ztTePokhDdLYthPTEZ1pCJ1vLCsm+so5Zfl5TbQuFMi1HrTKoZ7PW6NmsfEOakvZtR7yMFZYFfLXEeLPSuM51r2/158sai54YVSRElGLfo/J3/tvfxmREF+B+OB7HIBVHQdLO9P5XyP7m6PQsRm5PDr2+k0xVjxXz7571xj0x382HkzbnHeQ4tPXOrtb2I/jfe6fetfd4GxgiNMTZo993X/871b/e/jMiIL8D8cD2OQCqOg6Wd6fyvkf3N0ehYjNyeHXt9JpirHivn3z3rjHpjv5sPJm3OO8hxaeudXa3sR/G+90+9a+7wNjBEaYmzR77uv/53q3+//+5QEAAuy0yjcge96YFVlG5A970wKxJ9yB73pgViT7kD3vTB7GRTmG0HmKxkyNoHg3M55Is6HjaqnwUNrT0GAaKFxMNqodQZZ5n8V9Gjv30Wr9WQ+2VgRd4jQfLeLiBu14UOfGZLSQd/4i5A4KGk2n+t1/o/f//p93//////vYyKcw2g8xWMmRtA8G5nPJFnQ8bVU+ChtaegwDRQuJhtVDqDLPM/ivo0d++i1fqyH2ysCLvEaD5bxcQN2vChz4zJaSDv/EXIHBQ0m0/1uv9H7//9PuV0B8zhsC5uT9mN4GmwskSVFF4fMdn4TcN+2OSFPnHLGxxoNYDWcb6FBlXHpBXCvctYrPJLr7o+1v3zDxJnPlxbMX4hQZAVqrmbklLupepmuz+h9KWfYroD5nDYFzcn7MbwNNhZIkqKLw+Y7Pwm4b9sckKfOOWNjjQawGs430KDKuPSCuFe5axWeSXX3R9rfvmHiTOfLi2YvxCgyArVXM3JKXdS9TNdn9D6Us+z/+5QEAA/zTCHdge96UE3EO7A970oKTJl0B73pQUmTLoD3vSjcdlP1BhdOnzY5rKnVdn7UUqiwwMpfoOLPW2O9lgSsj/M+WJwl3trteZnq5/dZIL3ELDD87hVf6hEhQKDRc4GD1ofWMcj9b9u4Z/Sv6rf////////////////////////////////////9x2U/UGF06fNjmsqdV2ftRSqLDAyl+g4s9bY72WBKyP8z5YnCXe2u15mern91kgvcQsMPzuFV/qESFAoNFzgYPWh9YxyP1v27hn9K/qtcbQkQW4XrPDTuyiZkKRER8KGZ+pl2Lqr4T8+FK4uJ5xnpwwu+iMLJ8TtTFN47x/f+8ODrcZ5NmI9hRok2s5efO/LJFnz4SlDAaf/qNdXVuTR8842hIgtwvWeGndlEzIUiIj4UMz9TLsXVXwn58KVxcTzjPThhd9EYWT4namKbx3j+/94cHW4zybMR7CjRJtZy8+d+WSLPnwlKGA0//Ua6urcmj57/+5QEAAdzBCjcgw96YFWFG5Bh70wKYIdyB73pQUwQ7kD3vSiN7vv4zwSX842KREicU6ZEB4E29cUtsnp5wIOX7EoNTQTc3GxCoqfjcJVzRbwNW1usSBEgwouLx/CxuSFemsY3rcWmawg0XE6LRRZ+1Nfe3/3qX9VOz//////////////43u+/jPBJfzjYpESJxTpkQHgTb1xS2yennAg5fsSg1NBNzcbEKip+NwlXNFvA1bW6xIESDCi4vH8LG5IV6axjetxaZrCDRcTotFFn7U197f/epf1U7JO9W2gvk6HQAjYiot74vrM2E4S6vUNzORTdEjQCAo/b9rVj/bEyqo9GSO7gPJoL+LC3NjG4Clc8S71vWdYeCYWeFQ4gDmxZR0w5C1VyiivT0f+Zk71baC+TodACNiKi3vi+szYThLq9Q3M5FN0SNAICj9v2tWP9sTKqj0ZI7uA8mgv4sLc2MbgKVzxLvW9Z1h4JhZ4VDiAObFlHTDkLVXKKK9PR/5n/+5QEAAdzIiLcAe96UFIEW4A970oKXIlyB73pQUuRLkD3vSikfTwkQOt62TLApIl5375tMBCGZPOJklgUrMgkPYjKZNeZkWc5T86/Gs2um6NNHliTPcRurHOabzPGryQHzPwyI7QVfSgvetJ6idrK/P//s9nt////////////////////////6R9PCRA63rZMsCkiXnfvm0wEIZk84mSWBSsyCQ9iMpk15mRZzlPzr8aza6bo00eWJM9xG6sc5pvM8avJAfM/DIjtBV9KC960nqJ2sr8//+z2e2G7bmA/AuVayELI1DTER4yulcTVuuxxifvUZZkP0kxpsMSHCiTRYilXUB/LDSkmryxmKTUSLJaHr/cbH3I8GFQQKJEixaEDDqJOKvbvrq6d9vV2w3bcwH4FyrWQhZGoaYiPGV0riat12OMT96jLMh+kmNNhiQ4USaLEUq6gP5YaUk1eWMxSaiRZLQ9f7jY+5HgwqCBRIkWLQgYdRJxV7d9dXTvt6u3/+5QEAA/y8Cvcge96YFPFe5A970wKpLFyB73pgVSWLkD3vTBWT5ayBH45K9PkiJAAqzwHJSmAasiQR5lIxBpJVvFOoHTFFfzuEKsLKLZ2p9puSkV/JCU0VlxEX7+bUr6BnOYka+o8W9P6Uniff+4/kv9AOqb7hzf/////////////Vk+WsgR+OSvT5IiQAKs8ByUpgGrIkEeZSMQaSVbxTqB0xRX87hCrCyi2dqfabkpFfyQlNFZcRF+/m1K+gZzmJGvqPFvT+lJ4n3/uP5L/QDqm+4c1qZ7uj+BFsrs3TrIeTZ85wz/DuPF++J40MD9sO6JUg7LBrFc39J4jm3rcd84PmBos/g5V+bUg4iS4peHjXxT6xSmKb/rCp/7vdznEclvs+ihvexv7GNTPd0fwItldm6dZDybPnOGf4dx4v3xPGhgfth3RKkHZYNYrm/pPEc29bjvnB8wNFn8HKvzakHESXFLw8a+KfWKUxTf9YVP/d7uc4jkt9n0UN72N/Yz/+5QEAA/zGCrcAe96YFMFW4A970wKYKdwB+HpgUwU7gD8PTDd4jxVBns6mbi4hzB4ZH1GQeQINlc0gVhfZVmLp+gHe8q67M+eP5GFYmgTRHzBHmr1K5Yy+o/n+4mY9tSPq/E280rvd8Z1rMsXaxfZ6qv6MXX3bP/////////////////////d4jxVBns6mbi4hzB4ZH1GQeQINlc0gVhfZVmLp+gHe8q67M+eP5GFYmgTRHzBHmr1K5Yy+o/n+4mY9tSPq/E280rvd8Z1rMsXaxfZ6qv6MXX3bG5niMSCAa0dpBK2OiS6stpYg4IkKkpb76x2M8qX5VAV/68vtQzXkQ9/dG6RL2FDm1PBeM076b7xHtbUOBJv+aNFxv49PussTvHva46kj//R/+/ubmeIxIIBrR2kErY6JLqy2liDgiQqSlvvrHYzypflUBX/ry+1DNeRD390bpEvYUObU8F4zTvpvvEe1tQ4Em/5o0XG/j0+6yxO8e9rjqSP/9H/7+7/+5QEAA/zGSbbge96UFNk23A970oKWJluB+HpQUsTLcD8PShUO5X7CAeKpZ+kNCcgM78wBcwKENzcmYnKOgytR/CPJWSIvRT8UWpY6+5u5HdG1X4dZo8j7ZKVbJqVm2/vBmkz6f99Hy0KjY5DA1crQrX+v/b/dZ////////////////////+qHcr9hAPFUs/SGhOQGd+YAuYFCG5uTMTlHQZWo/hHkrJEXop+KLUsdfc3cjujar8Os0eR9slKtk1Kzbf3gzSZ9P++j5aFRschgauVoVr/X/t/usZVXuEPIC8SzauncgOVDlPehthyad2xYiLetciFechy1T+Cd78wp/AYl9Dat1pIR2PLOelezTXmu3VrDklh719Wg4pvMOhOFVlgP6CtyFf/1f/7mVV7hDyAvEs2rp3IDlQ5T3obYcmndsWIi3rXIhXnIctU/gne/MKfwGJfQ2rdaSEdjyznpXs015rt1aw5JYe9fVoOKbzDoThVZYD+grchX/9X/+7/+5QEAA/zITVcgw9q4E+mq5Bh7VwKhLdyDD3pgVCW7kGHvTD79+pXVTc2rJK0NhYarqwot0NB+uGpDXhy7an51HYec8V7EYL0jouOr87hGjifozGfLqKyVQOEubH8xdA87GaStkjRTvSrdFjBXt2/Muj/f////////////////////////////fv1K6qbm1ZJWhsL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q5T3fu3bZIkKszsTYf0GMsiZBrziM+sE5CiPoi8IXxXDjaAkwvdRuS9CZnShzhfIFrnDVuRX6j3qd+pvUVcreXKRLlEeBV0a/u7P///////////////////////////////////7fdfkSrlPd+7dtkiQqzOxNh/QYyyJkGvOIz6wTkKI+iLwhfFcONoCTC91G5L0JmdKHOF8gWucNW5FfqPep36m9RVyt5cpEuUR4FXRr+7sJ7wiNBkM2UdLgNRg9FaifGQBcLpomIQDFSU7IhfoOAPtcXQ2t3EuOtVH4bfJchNUsulitIYpR8nN5In+xm/l1XWe9019RxcPb2z3DtjbeR+j7Ce8IjQZDNlHS4DUYPRWonxkAXC6aJiEAxUlOyIX6DgD7XF0NrdxLjrVR+G3yXITVLLpYrSGKUfJzeSJ/sZv5dV1nvdNfUcXD29s9w7Y23kfo+z/+5QEAAdzPjZZApNq4FLGyyBSbVwKGM9kCmGrgUMZ7IFMNXAk2nDcLUguepnC4ESAuCpnDXA8pWRrFCh2jWthrhmXadFoFWlmgxxVfWXBeXnQo0kaz4m5rzpfPPqNKs4NBH869qjJ18y+dV5/JFPO/t+rIZDRs////////////////////////////JNpw3C1ILnqZwuBEgLgqZw1wPKVkaxQodo1rYa4Zl2nRaBVpZoMcVX1lwXl50KNJGs+Jua86Xzz6jSrODQR/OvaoydfMvnVefyRTzv7fqyGQ0bD6d0RQ4PRtcsg1GJQ48papCYm529cqsLVfe7rpKFbv8+6+C/uZ16r60XOXBaalhRjoesZHk09Z2rSJx/pD8h6HrM/oeoyrlcdgb/6l27m3KvPp3RFDg9G1yyDUYlDjylqkJibnb1yqwtV97uukoVu/z7r4L+5nXqvrRc5cFpqWFGOh6xkeTT1natInH+kPyHoesz+h6jKuVx2Bv/qXbubcq//+5QEAA/zQy3YgphqYFFluxBTDUwKJK1iCmGpgUSVrEFMNTAdzVEoHFg+WpjtUUUjD2kp7hUcRlpruNdrKMfMfrod3M/914ACG2cfiN0iXE5eoxEKKyFBxrL/MDpu/Min0Thp2JzdZm2XxbLYCye37sGPu/3//////////////////////////////+O5qiUDiwfLUx2qKKRh7SU9wqOIy013Gu1lGPmP10O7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cA5DKymG9mx9OHEgw7ayYChkq2F4Ow1as3EC9Y/jRfWN0k1aqHpEbycU/Ky30Sl6izzh5uo1/+bev/9H6n9vv878w+e////////8+vWDQ8FWZjphMECJhoGQNcA5DKymG9mx9OHEgw7ayYChkq2F4Ow1as3EC9Y/jRfWN0k1aqHpEbycU/Ky30Sl6izzh5uo1/+bev/9H6n9vv878w+et5fhcISRGz1zWBCABdtBjYGrgoilOD5DtGynPihwWO2dH4KDRppi1Eiyp0jxMXXQHeeP8XSl5y3JMbPMil5WffUo/5xHzhr6j329afrX/9X3/+3zTP7beX4XCEkRs9c1gQgAXbQY2Bq4KIpTg+Q7Rspz4ocFjtnR+Cg0aaYtRIsqdI8TF10B3nj/F0pectyTGzzIpeVn31KP+cR84a+o99vWn61//V9//t80z+3/+5QEAA/zTzPYgpNq4EzmexBSbVwKVPVgDWGrgUqerAGsNXAbTzh0GpYKujHhkgPIkapKBo4HURfGuLdqLIf0LzdqxrBwbLZEhxL86dEg+5340oekp+NZB+fbnSg25xLVOH+tR9chkMPZPP785ndv3f/////////////////////////////////////+Np5w6DUsFXRjwyQHkSNUlA0cDqIvjXFu1FkP6F5u1Y1g4NlsiQ4l+dOiQfc78aUPSU/Gsg/PtzpQbc4lqnD/Wo+uQyGHsnn9+czu37nv7+dcUSE+et+siAYUwxzuWR1RSDDmWm72MefdLBSIXeftbDFsf5T5qvv1nS0gpZwuG76BWi+o6WvxdX6zVqpwXvkD1Jes2/+n6z3Xq15XX9fyb39/OuKJCfPW/WRAMKYY53LI6opBhzLTd7GPPulgpELvP2thi2P8p81X36zpaQUs4XDd9ArRfUdLX4ur9Zq1U4L3yB6kvWbf/T9Z7r1a8rr+v5P/+5QEAA/y3lfYg1JrclPK+xBqTW5KyV9iDUWtyVkr7EGotbmm5rmRUQE8K7hquQBihZe9UISB4G62WN0aDNRCThxx6tES4rHnWsfYcEf0zpdT0ygNA9pT6XMxb+TRO31oFnkQWrc6Qft5m3/1f///X6/0v/s//nP//////////pua5kVEBPCu4arkAYoWXvVCEgeButljdGgzUQk4ccerREuKx51rH2HBH9M6XU9MoDQPaU+lzMW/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Z0LT7jtfrJdHsSPyefbm7dK3ZF+7fMeSpLfZt0X53d////////////////////////////////+8r/gHaV8mKwghBGyrhhUW2RJ3vvwAoT/7qLZRWr6/UGutz/3Mq90nYmiYLsonlSWpYW9Ws6Fp9x2v1kuj2JH5PPtzdulbsi/dvmPJUlvs26L87uHjwz0aXOg0oHxRW5wUKJxc1xahC5+tIogtw1dpTm76Y31cniNqssrCrn1bhdOtET7bGpXWQT786/kgk3R9S26bP5n67+vzCqnJKo+jbkR48M9GlzoNKB8UVucFCicXNcWoQufrSKILcNXaU5u+mN9XJ4jarLKwq59W4XTrRE+2xqV1kE+/Ov5IJN0fUtumz+Z+u/r8wqpySqPo25H/+5QEAA/zUVfbAm9rclKq+2BN7W5J9P1qCcGrgT6frUE4NXAbPhwy4vMwjILSUFZgqdw399Pgj3f8pAA1MDP8qjjf4gGR//xiTb34hnf/5Z9/5RPdRNNeokkvMH1TY8upRh6jDrdWrO/pdl+u3an0rdL//9/OP///////////////////////////////jZ8OGXF5mEZBaSgrMFTuG/vp8Ee7/lIAGpgZ/lUcb/EAyP/+MSbe/EM7//LPv/KJ7qJpr1Ekl5g+qbHl1KMPUYdbq1Z39Lsv127U+lbpf//v5xyE1qDclR3VBPQ55PUDEmRPmmZB3RnDNJSIoYKx9tRPHuYENSfKg21aySHae5wPDa0B9fsSj+X28y9Sa/SbqV6ldbHfb58lPLtF/fnWarlzxCa1BuSo7qgnoc8nqBiTInzTMg7ozhmkpEUMFY+2onj3MCGpPlQbatZJDtPc4HhtaA+v2JR/L7eZepNfpN1K9Sutjvt8+Snl2i/vzrNVy57/+5QEAA/zTUDaAnNq4E8oG0BObVwKNP9mCWWrgUaf7MEstXAkesNeMghMkQa0BGc+tM8NcMojWoc0C6DVVR0UEZtnB2o7F4VsiqygeE9bDsP6kA9t1DUz1HTZuswfpI/RdqqLav5z2W3z3omt/Uivpo/2f//////////////////////////////////5I9Ya8ZBCZIg1oCM59aZ4a4ZRGtQ5oF0GqqjooIzbODtR2LwrZFVlA8J62HYf1IB7bqGpnqOmzdZg/SR+i7VUW1fznstvnvRNb+pFfTR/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F////+z////////////////////////imFmX4jrBP3L8KkYCro2BRvt2WjANL5PWypiqDv5lRY131CEWxuzeYSmdPc78RezrVDhAeDV5w3C69SiXP+Saus2fnEz3Ug3r+ez+xf////sit6luyAZSCXqnltLABDXB/KB5VqfHSillNKv6h1CClmvfqp/KnpsdfKXivb1826t/UNATUgWTcBeN2qHuG8f6jU/1mDdIvp9ZL/V8/+L////+4rdFb1LdkAykEvVPLaWACGuD+UDyrU+OlFLKaVf1DqEFLNe/VT+VPTY6+UvFe3r5t1b+oaAmpAsm4C8btUPcN4/1Gp/rMG6RfT6yX+r5/8X////9xW7/+5QEAA/zXjFUA1lq4FQGKoBrLVwJxKtSDWmpgTiVakGtNTCE2M4nLhxQGs/kFiUDu8FxPreuxdDkLYSjf7ewWxeWf1Xl6a3efu+pvzDu5Q8FrjGJI6iyx2AjBRQRWJaFI27CfJ8zOt1lSus8/r9Rc6f////7t27///////////////////////////////4TYzicuHFAaz+QWJQO7wXE+t67F0OQthKN/t7BbF5Z/VeXprd5+76m/MO7lDwWuMYkjqLLHYCMFFBFYloUjbsJ8nzM63WVK6zz+v1Fzp/////u3bpDYuVHkCowTHSKxWiAijg4pQ2LdhIweaTNJ+ZIIEhrrZ15t8WT2Les5gLI3rRJAd6tjcCjltVAKdFswEpbnA5vnT3qW3mCJPDf/////yMhsXKjyBUYJjpFYrRARRwcUobFuwkYPNJmk/MkECQ11s682+LJ7FvWcwFkb1okgO9WxuBRy2qgFOi2YCUtzgc3zp71LbzBEnhv/////5H/+5QEAAdzCyrTg1qKYFQlWnBrUUwKaMNODOmrgU0YacGdNXCDtVpVMjoIFkruqV9go/E3lejuPgnMNVLfP4MkhYO3/anWNkRqvz9xwmDZ50g4F8Z6hPIYiNnY6Q4Oab3chwn/ol8Pslzpe9Rt8rJ0woq/////7M9/////////////////8HarSqZHQQLJXdUr7BR+JvK9HcfBOYaqW+fwZJCwdv+1OsbIjVfn7jhMGzzpBwL4z1CeQxEbOx0hwc03u5DhP/RL4fZLnS96jb5WTphRV/////2Z6K8tXJeFBiOKc3ezL+j9hjl/G4jeJPaa3z0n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y5Bh70oKXKFyB73pgUuULkD3vTCkpawyZ1M4ZXauOPPAxWaCuEmV7+GkyCKXLDBs+q8VOVKvRIb1vi738Qa+876NO+nxuDi2MzhMiHQEH0lnjhWcHHHPHkDv1F29dv10/7f///////////////////////////////////pKWsMmdTOGV2rjjzwMVmgrhJle/hpMgilywwbPqvFTlSr0SG9b4u9/EGvvO+jTvp8bg4tjM4TIh0BB9JZ44VnBxxzx5A79RdvXb9dP+2k+TuKlzhLAYCF0VBOVHOwvw62VxSJNNv0NOB/HkY3nlnePKwnddeA4eDEjx38u807zWrZ18Wvm8977tr51qW8EGCbBUqcMnHmWxWmx/ZW1H0220nydxUucJYDAQuioJyo52F+HWyuKRJpt+hpwP48jG88s7x5WE7rrwHDwYkeO/l3mnea1bOvi183nvfdtfOtS3ggwTYKlThk48y2K02P7K2o+m23/+5QEAA/y8C1cge96YFQFq5A970wKoJVyB73pQVQSrkD3vShkxCJ2OJNzp8TYGveFHIU9imiXQvEB+1GGlqWQp4rIjK1s8PDkzywVK0VZWW7PDhbZKaeQXuJoLlmt7U1n5rnOsb3v6p7W3Tf1vwm47T7DL36rd+3/////////////ZMQidjiTc6fE2Br3hRyFPYpol0LxAftRhpalkKeKyIytbPDw5M8sFStFWVluzw4W2SmnkF7iaC5Zre1NZ+a5zrG97+qe1t039b8JuO0+wy9+q3ftj+pij5UinXZwAOT1XvS+ngzxTcbWF2wnc46yyL73q6h2NlplLJAeOD5dyzSq7O/ZwtVdOeveuJsy/Of86tJgUIHGgy84hQcCzEsUh7zF73X29muj74/qYo+VIp12cADk9V70vp4M8U3G1hdsJ3OOssi+96uodjZaZSyQHjg+Xcs0quzv2cLVXTnr3ribMvzn/OrSYFCBxoMvOIUHAsxLFIe8xe919vZro+//+5QEAAdzFihcge96YFJFC5A970wKcKdyB73pgU4U7kD3vTC+towlhN08ymEMlRwZ1OTmWLBVszxYgJ5hUygqfpJJXlmJDPEkXd1jrp24SXxHz7N7ykLTyPiT6pF8H/ev/9+952MU9wFGAIDLkCsqLdnT23/7f/////////////////////762jCWE3TzKYQyVHBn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QVGTrgD3vSiG8liL4NZqekqOMSohChu0Khld1RbAsHnHOaLpJH0X+15jueWj4Zo8RnjK2I4SRH8dSqmBeN9VY/SBA3qu4Mfeom4UXgRZ6UP7XrHpXv13///7f///////////////////hvJYi+DWanpKjjEqIQobtCoZXdUWwLB5xzmi6SR9F/teY7nlo+GaPEZ4ytiOEkR/HUqpgXjfVWP0gQN6ruDH3qJuFF4EWelD+16x6V79d///+1Ou19MlWCDhvy2D3EcABLp3aEJCj5jhPxzJzR8XhkPQ14UJ9RPMrXnKvVCrmraydZorplerEHUNS+BiBia1re2/843v+NsSjTtBkm3R7mJsZ///u3p12vpkqwQcN+Wwe4jgAJdO7QhIUfMcJ+OZOaPi8Mh6GvChPqJ5la85V6oVc1bWTrNFdMr1Yg6hqXwMQMTWtb23/nG9/xtiUadoMk26PcxNjP//92//+5QEAAdy+SRcAe96UFTki4A970oKgJtwB+HpQVATbgD8PSi8JvVpMwsWZnTxuFKT6VUVWxplgTasJW3wIkcv0VjIS5PoTY5M7mzxZqk3u/3OyKKlYURFv7vdQZ/r4l8P4+YUlQfICEM1HVsS5D9drUdyVd/9/yPd/////////////94TerSZhYszOnjcKUn0qoqtjTLAm1YStvgRI5forGQlyfQmxyZ3NnizVJvd/udkUVKwoiLf3e6gz/XxL4fx8wpKg+QEIZqOrYlyH67Wo7kq7/7/ke5Fw3OYt5AlpXHWSJb6ONFH77PWWEVL/s/iURdSvOZTTPqz1qi3e6UzlFhs0zCq3R3P2V0wPlhzjeeDvUGNPln3TGN234v8PQjUFQLeoDixtaf//+5Fw3OYt5AlpXHWSJb6ONFH77PWWEVL/s/iURdSvOZTTPqz1qi3e6UzlFhs0zCq3R3P2V0wPlhzjeeDvUGNPln3TGN234v8PQjUFQLeoDixtaf//+7/+5QEAA/zCStcge96YE4la5A970wKzKVuB73pgVmUrcD3vTCaPCjN4SBGN86uZwLUj+U9xxEzljqlGvWusZ3BViogsDI1SySKuZctE7NNI3W3CbmeNe0+KxM7pHizZrv+uoE3mj/7vj0+pzzAgqQ///b/////////////////////////zR4UZvCQIxvnVzOBakfynuOImcsdUo1611jO4KsVEFgZGqWSRVzLlonZppG624Tczxr2nxWJndI8WbNd/11Am80f/d8en1OeYEFSH//7Tx3VhP8BTUL1/3wNl+rI6tNIBWiPZi3spWQEm1I1SoGIxI5+erS+YZtFzr4vnRDyLaDAhsrNvt+tYjZs83vFmPGtYtJn7y1QHBkXuWXM4v+mr///pV9h47qwn+ApqF6/74Gy/VkdWmkArRHsxb2UrICTakapUDEYkc/PVpfMM2i518Xzoh5FtBgQ2Vm32/WsRs2eb3izHjWsWkz95aoDgyL3LLmcX/TV///0q+z/+5QEAA/zjixcAe96YE+Fi4A970wJrKVyB+HpgTWUrkD8PTBreakSwSVHzR2hdAHz1tjPCaiIv22CX90ZNXrw5yUGJCyiVGwue4rL3uYMDEQ9/LJJBheDvcFk1PnMFxzvdf9694NtZ9Iv/xaRT1Udv//+7/////////////////////////////////////////////2t5qRLBJUfNHaF0AfPW2M8JqIi/bYJf3Rk1evDnJQYkLKJUbC57isve5gwMRD38skkGF4O9wWTU+cwXHO91/3r3g21n0i//FpFPVR2///7rzagPUMIfFY5myko4rbsyqQutPUubiUUD1pRQS1wn9/tNHILpmaMd0zH4N8Tn5O8kky/3mbXbY//rXxKTxNW/+I/+Mx0pBN07tsb//i95tQHqGEPisczZSUcVt2ZVIXWnqXNxKKB60ooJa4T+/2mjkF0zNGO6Zj8G+Jz8neSSZf7zNrtsf/1r4lJ4mrf/Ef/GY6Ugm6d22N//xf/+5QEAAdziSxcge96YE8li5A970wJvI9wB73pQTeR7gD3vShRLNJYACgeaw9Owgo3VXuDp+MGIvOKjU4/GFUvYzGY+6yvWF4+ewozWq9P22MkptuLfRqvrE2oU2M6lvuSHC+r/Oc7p8emfvd4K4zJ7Nv3/////////////////////////////////////////////6iWaSwAFA81h6dhBRuqvcHT8YMRecVGpx+MKpexmMx91lesLx89hRmtV6ftsZJTbcW+jVfWJtQpsZ1LfckOF9X+c53T49M/e7wVxmT2bfvyzti4VQClGfsJUKYASN0ekxLAOkZ4xoliO9syrpxxnhmnenscMloj6pepIG4y4e7tJ39qT32rYHiy1ifck9XosHzjS6UuC1/XYLb9GzflnbFwqgFKM/YSoUwAkbo9JiWAdIzxjRLEd7ZlXTjjPDNO9PY4ZLRH1S9SQNxlw93aTv7UnvtWwPFlrE+5J6vRYPnGl0pcFr+uwW36Nm//+5QEAA/zIC9bgfh6YFVF63A/D0wKLLNuB+HpgUWWbcD8PTBleNh6KsTgSl3x0PAgmXpT50i6wuekwld59WsVKa1XepwYvX1yT2okbcGdVeM+lPx5WryWaf1iyO6fcsV5F/la7fef3+70rWJr/eXn/jYahir/5v/7v///////////////////ZXjYeirE4Epd8dDwIJl6U+dIusLnpMJXefVrFSmtV3qcGL19ck9qJG3BnVXjPpT8eVq8lmn9Ysjun3LFeRf5Wu33n9/u9K1ia/3l5/42GoYq/+b/+5U9gV66BgAiJ3zW44VOvWXVM3BJoOrfuSt9GD7p6XUiZ9T51as7KokDcNtRlcw0m9ntLL6z6mkfv4/zJdsxP9xpNf6tXevjF//nw/Qx5Ygr/NKnsCvXQMAERO+a3HCp16y6pm4JNB1b9yVvowfdPS6kTPqfOrVnZVEgbhtqMrmGk3s9pZfWfU0j9/H+ZLtmJ/uNJr/Vq718Yv/8+H6GPLEFf5r/+5QEAA/zHS1bgxh6YFZlq3BjD0wKILNwB+GpgUQWbgD8NTCfyyzwL/lBa0QjrziAq36ezWdIYE89HlUjTJaOzT27zGZmkxuULWXUSaVoYdXsuYqqiaxK/fZ12WWb51SF/PtlpN/nELfr9wf/vwMFxonZXp+q//R//d/////////////////8/llngX/KC1ohHXnEBVv09ms6QwJ56PKpGmS0dmnt3mMzNJjcoWsuok0rQw6vZcxVVE1iV++zrsss3zqkL+fbLSb/OIW/X7g//fgYLjROyvT9V/+j/+5CrTQHgIyM2kdjtqHOfV3Xhowjntz8orMou17VVsDZKXfLsoeY8Ym58dpLKdE1Lw8DU+gSJfNGyo6WbnTY93X7H2qXQfVPqnqWbdeQy//q/+9CrTQHgIyM2kdjtqHOfV3Xhowjntz8orMou17VVsDZKXfLsoeY8Ym58dpLKdE1Lw8DU+gSJfNGyo6WbnTY93X7H2qXQfVPqnqWbdeQy//q/+//+5QEAAMzLC/cAw96YFGF+4Bh70wKUJ1sDGHpQUoTrYGMPSi9njleFex3WeEM/DjxiCiZ1ikKdYONkni1Vwx3kbWIxwxPWWRWyXvBepPEuILp5ve9zLGM6gUie+LQb/NawafGdZ1jHxBx//Kht0U1a7v///7///////////////////////////vZ45XhXsd1nhDPw48YgomdYpCnWDjZJ4tVcMd5G1iMcMT1lkVsl7wXqTxLiC6eb3vcyxjOoFInvi0G/zWsGnxnWdYx8Qcf/yobdFNWu7///++BbVflsqZRLmK9HFREiky5VjJdljlbKGIITRp5RfrS1nK1NWBOUVMy5YWKL53anSU+8SLhR73mkTePa76+//ibe8QvMkNgibO1zVqUwl7d3b/+2BbVflsqZRLmK9HFREiky5VjJdljlbKGIITRp5RfrS1nK1NWBOUVMy5YWKL53anSU+8SLhR73mkTePa76+//ibe8QvMkNgibO1zVqUwl7d3b/+3/+5QEAA/zMTZbgw9q4E5my3Bh7VwKeM1uDGGrgU8ZrcGMNXCV4XtRtG0pHcpKekc8ak8COzDIMXGn66Fmd2g9IDu3SW6lROKvYXV8eqnJUa+gbESgboHzjKrPnPOF+9Zw6upH6VtN3VrdNvOch//9X/Of///////////////////////////////K8L2o2jaUjuUlPSOeNSeBHZhkGLjT9dCzO7QekB3bpLdSonFXsLq+PVTkqNfQNiJQN0D5xlVnznnC/es4dXUj9K2m7q1um3nOQ//+r/nIHt52+kAic9LndrlQLQabXKhUU/drVd1GcTuWFylvTvfq4vZRauVKF/M9omQxB2PdMxH9czcmEj00jX3Nu7m1TLWbbUWazInupE86R0H0v//0dmcge3nb6QCJz0ud2uVAtBptcqFRT92tV3UZxO5YXKW9O9+ri9lFq5UoX8z2iZDEHY90zEf1zNyYSPTSNfc27ubVMtZttRZrMie6kTzpHQfS///R2Zz/+5QEAA/zTDNbgw9q4E6Ga3Bh7VwKQJ9sDGGpgUgT7YGMNTCRX7UzSBRhRfO1dlzilYrbRuK8HqXEOK/WL9lqGTW25XE/tajdc2mhMYHB750+4yl7l452Y2bmZ7RY1ZVJTIalINvdfonoaEv//+ntz/7v///////////////////////////////////5FftTNIFGFF87V2XOKVittG4rwepcQ4r9Yv2WoZNbblcT+1qN1zaaExgcHvnT7jKXuXjnZjZuZntFjVlUlMhqUg291+iehoS///6e3P/uhNq5VgwR4FnZWq8BKVLht0tSXCE7JrNypflc5bq1YYTTebmXKS4YGsxQDkp6Q8STPzGXRzNMk0iRPajhjqUYp91G0ugI3lmOWkzy3ZX/2/Yz7YTauVYMEeBZ2VqvASlS4bdLUlwhOyazcqX5XOW6tWGE03m5lykuGBrMUA5KekPEkz8xl0czTJNIkT2o4Y6lGKfdRtLoCN5ZjlpM8t2V/9v2M+3/+5QEAA3TgDNagw9q4FAGa1Bh7VwJwMFsDD2rgTgYLYGHtXCU97cmiSTJvrVomF8l5ne4bwlLjWrAwKW2IMWAOw1tS2jlHTWIVX7/rOKGQfQTUiNLmiTxyvWaKKauovtonDFeiovpem2tfqOVpH/Zin//7///////////////////////////////////////////lPe3Jokkyb61aJhfJeZ3uG8JS41qwMCltiDFgDsNbUto5R01iFV+/6zihkH0E1IjS5ok8cr1miimrqL7aJwxXoqL6XptrX6jlaR/2Yp//++1zu4oMoq1bd99SDYHODuKiD/3Dw8Pwe7T5XqoKiN42Yx+pXPxltWvUOwJsXGsZi1ZFckSWM6zRi8/l011rNrcudf6jTMFPot/7fs9n5O1zu4oMoq1bd99SDYHODuKiD/3Dw8Pwe7T5XqoKiN42Yx+pXPxltWvUOwJsXGsZi1ZFckSWM6zRi8/l011rNrcudf6jTMFPot/7fs9n5P/+5QEAA/zTzBbgxhq4FXmC3BjDVwJxNtwB72rgTibbgD3tXC5c7nGiUTr4cvUrLSJV7nYiIUr8wyztuBWx5dpCUDyZ/nV7IavMLrDLfqcqJU9U5UpbaAcx1UTqHmBKM1SKbu1ZutSa5e6U+tw3JqlbqZNzuz93s5DJ///////////////////////////cudzjRKJ18OXqVlpEq9zsREKV+YZZ23ArY8u0hKB5M/zq9kNXmF1hlv1OVEqeqcqUttAOY6qJ1DzAlGapFN3as3WpNcvdKfW4bk1St1Mm53Z+72chk5s78AEkzQrt7w9Ae+qxGER0PNoflW5vS7aLmR1tZioZDrrEVJ1uqsLuzUXJH1F8w0nM/MDFJXRdHuk/LrIazim1O3WYbdy+Vav/9V+5V82d+ACSZoV294egPfVYjCI6Hm0Pyrc3pdtFzI62sxUMh11iKk63VWF3ZqLkj6i+YaTmfmBikrouj3Sfl1kNZxTanbrMNu5fKtX/+q/cq//+5QEAA/y5jbbgfhq4FLG23A/DVwKyKluDD3pgVkVLcGHvTB7jUSQP5V7iyTgzFnVbO6icieO6W7Tshgep+pSQHh3L+2V5W87lzN0JZmmgbkUl60kS3ZTDWbLdSKPmRm3TMEtTmTNy41te6qfzOh6cpu/6v9fv/////////////3uNRJA/lXuLJODMWdVs7qJyJ47pbtOyGB6n6lJAeHcv7ZXlbzuXM3QlmaaBuRSXrSRLdlMNZst1Io+ZGbdMwS1OZM3LjW17qp/M6Hpym7/q/1+97926tcUdA9/OsshzGPuajUIcE5q2ZAtBava6Uwfq3nPnVqrjSR3xzxcbkhp8x95hQcxtZ9iQZzEtI8prdcT1//jTX3S79U+s8fuFF2KWcXar/2o/y+57926tcUdA9/OsshzGPuajUIcE5q2ZAtBava6Uwfq3nPnVqrjSR3xzxcbkhp8x95hQcxtZ9iQZzEtI8prdcT1//jTX3S79U+s8fuFF2KWcXar/2o/y+7/+5QEAA/zKjPbgw9q4FSGe3Bh7VwKJOdqDL2rgUSc7UGXtXCiw7U4SMTz1vKyrKU24Nnx6BuxYbyMJ07tJ2oR9Bb1uIrj7z5ZD9Z/OGwkgnWccvmrUFEuXHucKZrRmJO9ieeSeiav1HX5lfUo5xJiTK/57N9Xv67v/////////////////////+iw7U4SMTz1vKyrKU24Nnx6BuxYbyMJ07tJ2oR9Bb1uIrj7z5ZD9Z/OGwkgnWccvmrUFEuXHucKZrRmJO9ieeSeiav1HX5lfUo5xJiTK/57N9Xv67pBr9ZiCxEqzyvXZ+Q7FdNi0IjjvmYUx9Lr0BDkVTcjDOR+byK4wGbNjYK4eWiiSJYeVUeZqllZ7r+ouo9a39PqSOO2uzcy+dRREen6FTvV5xsg1+sxBYiVZ5Xrs/IdiumxaERx3zMKY+l16AhyKpuRhnI/N5FcYDNmxsFcPLRRJEsPKqPM1Sys91/UXUetb+n1JHHbXZuZfOooiPT9Cp3q843/+5QEAAMyyDnZg1hq4FYHOzBrDVwK0OVmDUmrgVocrMGpNXCbu6zlBJMciv29SrZXHfuzsvqFDO2+3CUlfX4Uaf5MexvelZ2bc1/y6i3mIxDxrnBhCjn0i1HqLH50kD/d35wkEuou+s56lM2Zm3z25SqcCX9H3J9Sb////5u7rOUEkxyK/b1Ktlcd+7Oy+oUM7b7cJSV9fhRp/kx7G96VnZtzX/LqLeYjEPGucGEKOfSLUeosfnSQP93fnCQS6i76znqUzZmbfPblKpwJf0fcn1JvbTLnzQjiFAi9zKkHSIMOddYJIDGWtMzCSDJmrG58B0A8y4pTiuk941yqcc1NggCNrMiWReYIhaT9pwkkuiZm1SlFXqL/pPqeXvr8xZ/Ni/uOwp/s477G0y580I4hQIvcypB0iDDnXWCSAxlrTMwkgyZqxufAdAPMuKU4rpPeNcqnHNTYIAjazIlkXmCIWk/acJJLomZtUpRV6i/6T6nl76/MWfzYv7jsKf7OO+z/+5QEAA/y+TNZg1Jq4FPmazBqTVwKkP9mDWGrgVIf7MGsNXCW3vq5jsIiKU/LFdJUHegm5cEiBym60ygKYTyapkEuDQjJ0S4WS/zg6Svpng7CIvTMjXUcE2UjyXWhpmPrM1+gj1GF7rR+bqpdSmfTitojneu/pyH//////////////8tvfVzHYREUp+WK6SoO9BNy4JEDlN1plAUwnk1TIJcGhGTolwsl/nB0lfTPB2ERemZGuo4JspHkutDTMfWZr9BHqML3Wj83VS6lM+nFbRHO9d/TkJ/eu1SSAPJN44U9kmdSfn0gMTB1juVIdIpZz5cJZS7PncGqxb//TYXvvunQFG86mWPrLxZzoulPTj+y9Ed5v6b9Iyfsv5i/Wj6kLdW2YVvokFejrun967VJIA8k3jhT2SZ1J+fSAxMHWO5Uh0ilnPlwllLs+dwarFv/9Nhe++6dAUbzqZY+svFnOi6U9OP7L0R3m/pv0jJ+y/mL9aPqQt1bZhW+iQV6Ou7/+5QEAA/zUD9ZgpNq4E0H6zBSbVwKUMNkDOGrgUoYbIGcNXBJ9gk+BFApKMiHAso8qdCcg5p6tEPaEkXog1AI0Ty8JGO7U5iN93x7i948Ci+xKFnOoFvcut5cKauYP535z5gpT6vrZvfzvzpL2dOz7P//////////////////////////////////////SfYJPgRQKSjIhwLKPKnQnIOaerRD2hJF6INQCNE8vCRju1OYjfd8e4vePAovsShZzqBb3LreXCmrmD+d+c+YKU+r62b38786S9nTs+yXZfnoZ+J3MPu06MhE+zvK8OYbX92r0GKEY9uWZ5LHv8qKpxbn/k6Eutvk8Wib3B4O3SUO8s6yVP84ZmmtAZi95xvJlvPIMga4T69Wrr1a/r1e6XZfnoZ+J3MPu06MhE+zvK8OYbX92r0GKEY9uWZ5LHv8qKpxbn/k6Eutvk8Wib3B4O3SUO8s6yVP84ZmmtAZi95xvJlvPIMga4T69Wrr1a/r1e7/+5QEAA/y7SrYg1hqYFWlWxBrDUwKjKliCmGpgVGVLEFMNTCX65T8HIBGEr9xj5KwpHljT0hU9P37dvBohMHL7dZJVRDvNVk2yd6ZLH2pm4kEXSRCIE7bmp5rHTQ21Hy6RnuiSTes0uHTrLxHcI9SEFsj9/X7l6rs7//////////8v1yn4OQCMJX7jHyVhSPLGnpCp6fv27eDRCYOX26ySqiHearJtk70yWPtTNxIIukiEQJ23NTzWOmhtqPl0jPdEkm9ZpcOnWXiO4R6kILZH7+v3L1XZ0l0DyKYSkA8IpfEYETe/WVUZxI7et12lkwL2GMpTTXDvf4MLJA89MqIb1oCAjahmwsA9p6hnMa6bP1l4jKqmRp2JpefW86XuLTDZ4c+q/9Ojbo2fJkugeRTCUgHhFL4jAib36yqjOJHb1uu0smBewxlKaa4d7/BhZIHnplRDetAQEbUM2FgHtPUM5jXTZ+svEZVUyNOxNLz63nS9xaYbPDn1X/p0bdGz5P/+5QEAA/zCz9Yg1hq4FNn6xBrDVwKdM9gDVGrgU6Z7AGqNXCVXea0SSCuNXtfTEpAi/9+9SkGL+v3YU7Shsfq6vFtbGP9Ko4E/XK8Qg+/nCeQG0i8HHdzgunWpJpJPrGYs9Rp0kT/nX9V/dvd9f6/nW+eRb/1fb//////////////////8qu81okkFcava+mJSBF/796lIMX9fuwp2lDY/V1eLa2Mf6VRwJ+uV4hB9/OE8gNpF4OO7nBdOtSTSSfWMxZ6jTpIn/Ov6r+7e76/1/Ot88i3/q+2N2vrbHahGo3qpdKpQHHj7OdCBAKm60VjkgwATmw6RoU50M5FENErjPEulnERasgtRPEiedbibm/crLUtYzHvnl60Db0fWYq8wewT6NOHPmtP+f3Ru19bY7UI1G9VLpVKA48fZzoQIBU3WisckGACc2HSNCnOhnIoholcZ4l0s4iLVkFqJ4kTzrcTc37lZalrGY988vWgbej6zFXmD2CfRpw581p/z+7/+5QEAA/y/TZXg1lq4FXmyvBrLVwKaOdgDWWrgU0c7AGstXBvv5uqS3COxP6rXh0UUTf2zGyro5+WsNPuTE0Wf36qrd/+KHqnr3N4puPdu6BmEIrmgvn61CekPoxvfjMUG6ih/5kb/fzI4/JueFL+K+9PvRam4npuI/////////////t9/N1SW4R2J/Va8Oiiib+2Y2VdHPy1hp9yYmiz+/VVbv/xQ9U9e5vFNx7t3QMwhFc0F8/WoT0h9GN78Zig3UUP/Mjf7+ZHH5NzwpfxX3p96LU3E9NxGD8dbqkMQjWz/49HBRQ1+qtcgqW/l+d2ASgSW97SpHsV7+PUn2Oa/lRVK1f1DFDUpp8XBbpZkMc+2s3HVPUSRp2K2879EtS5z6v29R77/9O3Zu+2D8dbqkMQjWz/49HBRQ1+qtcgqW/l+d2ASgSW97SpHsV7+PUn2Oa/lRVK1f1DFDUpp8XBbpZkMc+2s3HVPUSRp2K2879EtS5z6v29R77/9O3Zu+3/+5QEAA/zVznYgplq4FHnOxBTLVwJ9V9kCk2tyT6r7IFJtbk3qohA0B5Q9UmEBAmG3czmCWBKO9zLV0rAs97XUdov/9EgbFLP6uxyF2lGSA+ihUpRUJ275Ftpl0j+pH79NZ71G/pv5x/WafLir/8nqzO7ftXZ/////////////////////////////////m9VEIGgPKHqkwgIEw27mcwSwJR3uZaulYFnva6jtF//okDYpZ/V2OQu0oyQH0UKlKKhO3fIttMukf1I/fprPeo39N/OP6zT5cVf/k9WZ3b9q7DJ7wmmCn0/lwJig3pzpeMQh8Fx0OwaYe0RLyy68MdECPc6Q4lz/H8VXcmB6flE36jhD9NvMD/saN1FqudT859A97s3ov6v/v/6lP6/q+3zhk94TTBT6fy4ExQb050vGIQ+C46HYNMPaIl5ZdeGOiBHudIcS5/j+KruTA9Pyib9Rwh+m3mB/2NG6i1XOp+c+ge92b0X9X/3/9Sn9f1fb5z/+5QEAA/zYzbZApNq4Enm2yBSbVwKXPNiCk2rgUuebEFJtXAt6lA1PAyEvcJCgzbpGpqE7BQxzkoG8a0QtuTzs7huxbexcIU/1Cs2oPgivJ5grmRH8rZXKn84aN1H/Oq9Rv89grp/27MjnNue3//////////////////////////////////////////////lvUoGp4GQl7hIUGbdI1NQnYKGOclA3jWiFtyedncN2Lb2LhCn+oVm1B8EV5PMFcyI/lbK5U/nDRuo/51XqN/nsFdP+3Zkc5tz28ru9waoAqgN5xIICgMHZzgT0DnGM8kSgOAWlOdCJxb2rhnomh9suD26qhNQyuvDsMptQ+nvJgtvK28qP1POGvnC3zrdaj/qPf+dbT9+e0Z/OZ3OFd3uDVAFUBvOJBAUBg7OcCegc4xnkiUBwC0pzoROLe1cM9E0Ptlwe3VUJqGV14dhlNqH095MFt5W3lR+p5w184W+dbrUf9R7/zrafvz2jP5zO5z/+5QEAA/y61TYgpNrcFRqmxBSbW4KpNtgDU2rgVSbbAGptXA+2oEjgPUn82CAoDgVOkENgco86p8KBXcshnoh+YngkEYB9dZgLe9lD+Kg71i6Im2odZOeXj/lbeVH/OHvUf9Zp6ym3Ue90/Wh62/+r531fr+/zLP////////////n21AkcB6k/mwQFAcCp0ghsDlHnVPhQK7lkM9EPzE8EgjAPrrMBb3sofxUHesXRE21DrJzy8f8rbyo/5w96j/rNPWU26j3un60PW3/1fO+r9f3+ZZ+m/X0xKiKaNvmOhVADhqpOEGAoZWxRCgD9SIQDDNLWmUQgGME2SYzLwh9cmCHCNZSxNi9bE1IyWsyMm5NJfrJxb1lS/OJesofN/Ue25LZ/mvhrO53OU36+mJURTRt8x0KoAcNVJwgwFDK2KIUAfqRCAYZpa0yiEAxgmyTGZeEPrkwQ4RrKWJsXrYmpGS1mRk3JpL9ZOLesqX5xL1lD5v6j23JbP818NZ3O5z/+5QEAA/zRkjYgpNq8FLJGxBSbV4KCPNiDU2rgUEebEGptXAi9czCaIHsDBaB0JmguucQM0wgoHO2cwDzXl8O+IG1GgZ6RXcpmwk1pwbooraxZKbUPo2Nzh5vG/1G2qVFPrMD3oFH1n/nvW/ot62//+b/Rns9t/////////////////////////////yL1zMJogewMFoHQmaC65xAzTCCgc7ZzAPNeXw74gbUaBnpFdymbCTWnBuiitrFkptQ+jY3OHm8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RsP4Zn4/kv5iXvMyl50tf1+s0+3qT+aff7es9t3fPbN/////////////////////////+e7BHgUaf0A/oMwaz50IYg6ZeZjooQGAQWmcFZJI9rGcEmbYhwk9VQ6ifvUKpWitSxjgvJo2H8Mz8fyX8xL3mZS86Wv6/Wafb1J/NPv9vWe27vntm9HwkgBwV1oJDVB9DVJSwgaC306odwPqzqUOknG1jcLZruTYcG6lTYKd1uoWYOc/WoP49uoWI5l86LfyeUPMfrKXrPv1L+/zb/5p8/nNn2fPI+EkAOCutBIaoPoapKWEDQW+nVDuB9WdSh0k42sbhbNdybDg3UqbBTut1CzBzn61B/Ht1CxHMvnRb+Tyh5j9ZS9Z9+pf3+bf/NPn85s+z57/+5QEAA/zrFTaApNrcFSKm0BSbW4JIPNqCc2rgSQebUE5tXBmusIUQXkfXPmoLPDQ6giDQoVWaLwyYmT66jEeb4ziT1sLWIcf1FkQOfn1l0Lrn+OkQxs4SIiG0Tht1yz3P+gf9ElPl71Ifb1n/Wj/9L6/v6/r/P7////////////////////////////////////////////2a6whRBeR9c+ags8NDqCINChVZovDJiZPrqMR5vjOJPWwtYhx/UWRA5+fWXQuuf46RDGzhIiIbROG3XLPc/6B/0SU+XvUh9vWf9aP/0vr+/r+v8/vPNUmE8BdY/WUiAAzDJqWIqDGmjYkQo7tUUCW1MQ4n+iJGRbxZkktVMZhMms6wyt3Hj809RG9avUe9Rr62+/q/NMnn9mfz27J7DzVJhPAXWP1lIgAM0yaliKgxpo2JEKO7VFAltTEOJ/oiRkW8WZJLVTGYTJrOsMrdx4/NPURvWr1HvUa+tvv6vzTJ5/Zn89uyez/+5QEAAdzW0jZgpRq8FTpGzBSjV4JvOdoCk2rgTec7QFJtXAnFawgVCNTBeEgQLVDVM1NhXQcqRXYbgLB0uKcO9thjBRz6peD/hxiO41RRFqyIFIe4/D1Umti+l1LL7c4XVeWeo6/U3rR9Rh5x/nfX+r/5hmd+Z+7/////////////////////////////+TitYQKhGpgvCQIFqhVTNTYV0HKkV2G4CwdLinDvbYYwUc+qXg/4cYjuNUURasiBSHuPw9VJrYvpdSy+3OF1XlnqOv1N60fUYecf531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jFHqb1m+Q3qn89ksNY3DOnO7d+//+5QEAA/y81Jagm9q8lJqS1BN7V5KtOdoCcmrgVac7QE5NXAuI5wyIM1bhBMyGvceKEvBqTTQZzNDzve8JJD5P7Gym8a+1yh0f+jGM69PyKF3S5FGGTfRHB5063Oj+3USTczL7+ZJ9jJvMX/9f1f+pXq//+s+3///////////////5cRzhkQZq3CCZkNe48UJeDUmmgzmaHne94SSHyf2NlN419rlDo/9GMZ16fkULulyKMMm+iODzp1udH9uokm5mX38yT7GTeYv/6/q/9SvV//9Z9iLr0hWBbLMwQRAvjuigEOg4XRQNTgoE+1Ai4I3PtTH8LvP5wsiadQRIgzoHpcAni9qJoLBtSIyzXWiMo9pRyPadMW6Jg/liu7N5x+xzWjV5nNKo07dhF16QrAtlmYIIgXx3RQCHQcLooGpwUCfagRcEbn2pj+F3n84WRNOoIkQZ0D0uATxe1E0Fg2pEZZrrRGUe0o5HtOmLdEwfyxXdm84/Y5rRq8zmlUaduz/+5QEAA/zVzRbgbJq4Epmi3A2TVwKbPNsB82rgU2ebYD5tXAb31h2HQwsoFCDKNElpBEyBqWqYFd1LULWKCN9ZDBOXcvFPzUCAHk0Y+D0bWVD6/cbX1y625x9WXX/1qNvnX94ksL659F+7dxXVd///////////////////////////////////////////je+sOw6GFlAoQZRoktIImQNS1TArupahaxQRvrIYJy7l4p+agQA8mjHwejayofX7ja+uXW3OPqy6/+tRt86/vElhfXPov3buK6rkH/q4ayvn1SREg8Jde4RKBaaRjm5MJ1KGdBgDV2jcFENeUCYResagk6Wo+KJqrRHk9eMMhrl0/3W/kT5if1zH3NH856k27nUw7cAtSpbJLkMhkNqD/1cNZXz6pIiQeEuvcIlAtNIxzcmE6lDOgwBq7RuCiGvKBMIvWNQSdLUfFE1VojyevGGQ1y6f7rfyJ8xP65j7mj+c9SbdzqYduAWpUtklyGQyG3/+5QEAAuyzTbbAfhq4FTm22A/DVwK2M9sB+GrgVsZ7YD8NXByzi84nCPlxSVFNdjGdbBgJG61j2gdBbn4f9llNztepTos8/eoIkuStQJMX3VH8d6+ZmSudKz2thhvUYPqUie8yP62d26T+X1TSr7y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/////////////8s59t/SBQPxZH9POliGHsrtJcgskBEQ76lWu6Kppqp+DcisjLuZ/QMHlXfqMxSA7dIiIE4z0x/Bbkm6ajEkzbmJGv1EMb0flL5z1kW+xf///kvh6cqdnLpAgJ4Eu5QxAqXQlqV8wvjhDUqe3S5QAJQUtzccJQS4FfDlKzx/qL/+PJq1ErBiApTLRJAEgPvmQveZkfqSH9uxSP9Rdb026y793////yWycqdnLpAgJ4Eu5QxAqXQlqV8wvjhDUqe3S5QAJQUtzccJQS4FfDlKzx/qL/+PJq1ErBiApTLRJAEgPvmQveZkfqSH9uxSP9Rdb026y793////yWz/+5QEAA7i/DDVA1mS4FKGGqBrMlwKoMNSDWWrgVQYakGstXCE178xTkggbM09FSxIZ2qDU9NqKJbI536PCnVkDmZyz9ZmJTDIe7pHSIgKX/96IYvorRJoC5FZOgXxW6SswIkhzoznsT3qKqHUr6Xzbf1f///+z/////////////////hNe/MU5IIGzNPRUsSGdqg1PTaiiWyOd+jwp1ZA5mcs/WZiUwyHu6R0iICl//eiGL6K0SaAuRWToF8VukrMCJIc6M57E96iqh1K+l8239X////shzGvI4ZKoopSS6BZXARLzB8EYo6siKow1HJ5zVcqCUsos28V8AI2Y587ff21/5tUlOuVgFoSqmmYKYbqWZDtErXugMVuo96Bef0Pu3lBc5nf////kIcxryOGSqKKUkugWVwES8wfBGKOrIiqMNRyec1XKglLKLNvFfACNmOfO339tf+bVJTrlYBaEqppmCmG6lmQ7RK17oDFbqPegXn9D7t5QXOZ3////5D/+5QEAA7jLjDUA1tq4FRGGoBrbVwKIMVSDWmrgUQYqkGtNXCEfUrtxEAIPcS6W232EHEBgjiy7ckIQYaFq9L+KHYMJ6fHLFI4aFqPeWcdgqW6+5DTjXmrJgT1FdAzAN0hp2HeJQ+tAeD+SfuS79RKv5ivqL67c9u///////////////////////4R9Su3EQAg9xLpbbfYQcQGCOLLtyQhBhoWr0v4odgwnp8csUjhoWo95Zx2Cpbr7kNONeasmBPUV0DMA3SGnYd4lD60B4P5J+5Lv1Eq/mK+ovrtz26KXbkfqDIITWxTOUxscYlPh7b9LGRQQ7mqm7zlkxu9+ttljX/vJ42u4c/ucN4IOskiA7NLoFGWbql0OFusbj76jnrLi+okn9/lzlP////7F++KXbkfqDIITWxTOUxscYlPh7b9LGRQQ7mqm7zlkxu9+ttljX/vJ42u4c/ucN4IOskiA7NLoFGWbql0OFusbj76jnrLi+okn9/lzlP////7F+//+5QEAA7jSitUgzpqYFBFapBnTUwKKMNQDOmrgUUYagGdNXCQbwqQyIkCemOVaW2goH1WOV7U+SmkSKa/zMsAwcGt5YdaOpff5/XxE7Ka2i6HpFrJgN+rTBTVJVqGDSatQUhj1Gzeb/JzXFrhNp/////1+7/////////////////////////////////kG8KkMiJAnpjlWltoKB9Vjle1PkppEimv8zLAMHBreWHWjqX3+f18ROymtouh6RayYDfq0wU1SVahg0mrUFIY9Rs3m/yc1xa4Taf////9fuk2GFySCihOTIbNXYWwA4l1btSqSjCIxL69WoQB0DKXPdIqiz6v3u461q//0rpkQCxpDWCtGaSM6DqW2RQlk6pEDjMm6/v8mt6HrMlf////+HJNhhckgooTkyGzV2FsAOJdW7UqkowiMS+vVqEAdAylz3SKos+r97uOtav/9K6ZEAsaQ1grRmkjOg6ltkUJZOqRA4zJuv7/Jreh6zJX/////hz/+5QEAAqjMjHUAzhq4E9GOoBnDVwKaMNMDOorgU0YaYGdRXCcw5qHhCARa7vTT+juiHd+p/KkGBE3b1LnfWyTgudxyoSLF63/+ze9/9hlffp1GISrOpSwKUwXUYhOEebjyPNrKHzb5f+c+XT27/////JbP//////////////////////////////nMOah4QgEWu700/o7oh3fqfypBgRN29S531sk4LnccqEixet//s3vf/YZX36dRiEqzqUsClMF1GIThHm48jzayh82+X/nPl09u/////yWyQ0uE1trITxlUmIZFfAOLh7G36aQ00hE/WvrACSXufdjAJLekx1nACUX73hXYV/IYX3U50oAM4zUoyMBWvdYopn1lZvJ35MfnvPqvzq7f///8hiKQ0uE1trITxlUmIZFfAOLh7G36aQ00hE/WvrACSXufdjAJLekx1nACUX73hXYV/IYX3U50oAM4zUoyMBWvdYopn1lZvJ35MfnvPqvzq7f///8hiL/+5QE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2dBrTVxKRMM8DWmrgUiYZ4GtNXDCtldi0oF5MptbpQoZJwEilEpl4qkMgAfmjq22cB1yUW8ZhYMHMt/dzemN0nPpZ8mD2dQhwZq7EkAPbvmwoorqOiemj00xLX8gOhWw9vlz51us76zP//////////////////+FbK7FpQLyZTa3ShQyTgJFKJTLxVIZAA/NHVts4Drkot4zCwYOZb+7m9MbpOfSz5MHs6hDgzV2JIAe3fNhRRXUdE9NHppiWv5Adq2Ht8uX51us76zO99qkelFYjaQTW4+zMSjo1alz0SDhco8suzpyqKCAMx3lRYFAyK5Xb0dZxV/uTouFi1ITUAtCw6uSADkL75cIV84UX5iOJVTmBMbrNT3qby/u3XvtUj0orEbSCa3H2ZiUdGrUueiQcLlHll2dOVRQQBmO8qLAoGRXK7ejrOKv9ydFwsWpCagFoWHVyQAchffLhCvnCi/MRxKqcwJjdZqe9TeX927/+5QEAAAC/DDOg1qK4FNGGdBrUVwKlMU4DWZrgVKYpwGszXD8+RuB0Zg+6/16tAowYFwOFNMraBosDmcJNlGUlgyXRR2xBc4LAbF67iz9u893DtPAnHeRgeiVDySyBggpPPuRfy8O9fSJVuodbL0CLnvOt5zP5//////////////////PkbgdGYPuv9erQKMGBcDhTTK2gaLA5nCTZRlJYMl0UdsQXOCwGxeu4s/bvPdw7TwJx3kYHolQ8ksgYIKTz7kX8vDvX0iVbqHWy9Ai57zrecz+fvfg+MTEIMnwOrceKPkrJAtl1LLXlFYwETA0r7SDIIT9bmubpkoL/eZQSLRw9vK1AT64vWQ4PmdE8TI7AD1D0i8xIxuURjj3USztqOPqWXH878md3be/B8YmIQZPgdW48UfJWSBbLqWMvKKxgImBpX2kGQQn63Nc3TJQX+8ygkWjh7eVqAn1xeshwfM6J4mR2AHqHpF5iRjcojHHuolnbUcfUsuP535M7u3/+5QEAAAC+jFOA1qS4FQGKcBrUlwKjJU6DGHpQVGSp0GMPSidtUVPbT4DWr5V5qKiqA6IGGKWffEwAcaRxaWW44SlUjG41KSv7R6P+U62ENufhm6Vym0CPFxn9AP8BeB4pYzLakw/VuiLOPOgyTemarful5lrEeL//////////////+dtUVPbT4DWr5V5qKiqA6IGGKWffEwAcaRxaWW44SlUjG41KSv7R6P+U62ENufhm6Vym0CPFxn9AP8BeB4pYzLakw/VuiLOPOhSb0zVb90vMtYjxdnLdnTbRMILLOA3AceFslANj/RNdkrtRtrLKmnOi7DfAhIGi+kNyd/XiJdGtBeE+NF5PXD6euMZit072TbcrWWm6wo3+M0VzlXHkTriBQkudEX+R3M5bs6baJhBZZwG4DjwtkoBsf6JrsldqNtZZU050XYb4EJA0X0huTv68RLo1oLwnxovJ64fT1xjMVuneybblay03WFG/xmiucq48idcQKElzoi/yO4=');
alarmAudio.loop=true;
alarmAudio.preload='auto';
alarmAudio.volume=1.0;
var sirenPlayPending=false;
function stopSiren(){
  sirenPlayPending=false;
  try{alarmAudio.pause();alarmAudio.currentTime=0;}catch(e){}
}
function syncSiren(j){
  var danger=!!(j&&(j.locked||j.fire));
  if(!danger||alarmMuted){stopSiren();return;}
  if(!alarmAudio.paused || sirenPlayPending)return;
  sirenPlayPending=true;
  var p=alarmAudio.play();
  if(p&&typeof p.then==='function'){
    p.then(function(){sirenPlayPending=false;}).catch(function(){sirenPlayPending=false;});
  }else{ sirenPlayPending=false; }
}
function enableSiren(){
  alarmMuted=false;
  // A user tap grants the browser permission to play audio when an alert occurs.
  try{
    var wasDanger=!!(S&&(S.locked||S.fire));
    if(wasDanger){
      alarmAudio.play().then(function(){toast('ok','Custom phone siren enabled. Keep dashboard open.');syncSiren(S);}).catch(function(){toast('warn','Tap ENABLE PHONE SIREN again if audio is blocked.');});
    }else{
      toast('ok','Custom phone siren enabled. It will play during an alert.');
    }
  }catch(e){toast('bad','Audio unsupported in this browser');}
}


function pad2(n){return(n<10?'0':'')+n;}
function clock(d){d=d||new Date();return pad2(d.getHours())+':'+pad2(d.getMinutes())+':'+pad2(d.getSeconds());}
function fmtUp(ms){var s=Math.floor(ms/1000),h=Math.floor(s/3600),m=Math.floor(s%3600/60);return h+':'+pad2(m)+':'+pad2(s%60);}
function vibrate(p){try{if(navigator.vibrate)navigator.vibrate(p);}catch(e){}}
function setPill(el,cls,txt){el.className='pill '+(cls||'')+(el.id==='pLive'?' live':'');el.querySelector('b').textContent=txt;}

/* ---------------- networking (strictly one request in flight) ---------------- */
function api(path,timeout){
  var ctl=(typeof AbortController!=='undefined')?new AbortController():null;
  var t=setTimeout(function(){if(ctl)ctl.abort();},timeout||1500);
  var t0=performance.now();
  return fetch(path,{cache:'no-store',signal:ctl?ctl.signal:undefined})
    .then(function(r){return r.json();})
    .then(function(j){latency=Math.round(performance.now()-t0);goodComm();render(j);return j;})
    .catch(function(){badComm();return null;})
    .then(function(j){clearTimeout(t);return j;});
}
function send(path,timeout){
  var go=function(){
    if(busy)return busy.then(go,go);
    var p=api(path,timeout);busy=p;
    return p.then(function(j){if(busy===p)busy=null;return j;});
  };
  return go();
}
function poll(){
  var next=function(){setTimeout(poll,online?350:1000);};
  if(pressDir){next();return;}
  send('/status').then(next,next);
}
function goodComm(){
  fails=0;
  if(!online){
    online=true;setConn(true);
    notify(everOnline?'ok':'ok',everOnline?'Reconnected to ESP32':'Connected to ESP32 vehicle');
    if(!everOnline){everOnline=true;send('/speed?v='+reqSpeed);}
    $('splash').classList.add('hide');
  }
}
function badComm(){
  fails++;
  if(fails>=3&&online){
    online=false;setConn(false);
    notify('bad','Wi-Fi connection to ESP32 lost — motors auto-stop within 1 s');
    endPress(false);
  }
}
function setConn(ok){
  setPill($('pConn'),ok?'ok':'bad',ok?'ESP32 ONLINE':'OFFLINE');
  $('pLive').classList.toggle('on',ok);
  $('sConn').textContent=ok?'Connected':'Disconnected';
  $('sConn').style.color=ok?'var(--green)':'var(--red)';
}

/* ---------------- notifications ---------------- */
function addLog(lvl,msg){
  var ul=$('nList'),e=ul.querySelector('.empty');if(e)e.remove();
  var li=document.createElement('li');li.className=lvl;
  var i=document.createElement('i'),d=document.createElement('div'),tm=document.createElement('time');
  tm.textContent=clock();d.appendChild(tm);d.appendChild(document.createTextNode(msg));
  li.appendChild(i);li.appendChild(d);ul.insertBefore(li,ul.firstChild);
  while(ul.children.length>50)ul.removeChild(ul.lastChild);
  $('nCount').textContent=ul.querySelectorAll('li:not(.empty)').length;
}
function toast(lvl,msg){
  var box=$('toasts');
  var t=document.createElement('div');t.className='toast '+lvl;
  var i=document.createElement('i');t.appendChild(i);t.appendChild(document.createTextNode(msg));
  box.appendChild(t);
  while(box.children.length>3)box.removeChild(box.firstChild);
  setTimeout(function(){t.classList.add('out');setTimeout(function(){if(t.parentNode)t.parentNode.removeChild(t);},320);},3600);
}
function toastOnce(lvl,msg,gap){var n=Date.now();if(toastRecent[msg]&&n-toastRecent[msg]<(gap||2500))return;toastRecent[msg]=n;toast(lvl,msg);}
function notify(lvl,msg,opt){
  opt=opt||{};var n=Date.now();
  if(recent[msg]&&n-recent[msg]<8000)return; recent[msg]=n;
  addLog(lvl,msg); if(opt.toast!==false)toast(lvl,msg); if(opt.browser)browserNotify(msg);
}
function browserNotify(msg){
  try{
    if(!('Notification' in window)||Notification.permission!=='granted')return;
    new Notification('Smart Car Alert',{body:msg,tag:msg});
  }catch(e){}
}
function flash(){var f=$('flash');f.classList.remove('go');void f.offsetWidth;f.classList.add('go');}

/* ---------------- rendering ---------------- */
function chip(id,on){$(id).classList.toggle('on',!!on);}
function stateInfo(j){
  if(j.locked)return{cls:'bad',label:'ALCOHOL LOCK',tag:'r'};
  if(j.fire)return{cls:'bad',label:'FIRE WARNING',tag:'r'};
  if(!j.ready)return{cls:'info',label:'COUNTDOWN '+Math.ceil(j.countdownMs/1000)+'s',tag:'c'};
  if(j.max===127)return{cls:'warn',label:'SPEED LIMITED',tag:'a'};
  return{cls:'ok',label:'READY',tag:'g'};
}
function render(j){
  syncSiren(j);
  if(!j||typeof j.alcohol!=='number')return;
  S=j;
  var st=stateInfo(j);
  setPill($('pState'),st.cls,st.label);
  var tg=$('stTag');tg.textContent=st.label;tg.className='right tag '+st.tag;

  chip('chReady',j.ready&&!j.locked);
  chip('chCount',!j.ready);
  chip('chLimit',j.ready&&!j.locked&&j.max===127);
  chip('chLock',j.locked);
  chip('chFire',j.fire);

  var rem=Math.ceil(j.countdownMs/1000);
  $('cdBar').style.width=Math.max(0,Math.min(100,(j.startDelay-j.countdownMs)/j.startDelay*100))+'%';
  $('cdNum').textContent=j.ready?'READY':rem+'s';
  $('cdText').textContent=j.ready?'Startup complete — awaiting manual command (car never moves by itself)':'Startup countdown / sensor warm-up — controls unlock at 0 s';
  $('cdWrap').classList.toggle('done',j.ready);

  var canDrive=j.ready&&!j.locked;
  $('pad').classList.toggle('disabled',!canDrive);
  var h=$('hint');
  if(!online){h.textContent='Not connected to ESP32';h.className='hint bad';}
  else if(j.locked){h.textContent='Locked: alcohol level HIGH — controls disabled';h.className='hint bad';}
  else if(!j.ready){h.textContent='Wait for the startup countdown to finish';h.className='hint warn';}
  else if(j.needPress&&j.movement==='STOP'&&pressDir===null){h.textContent='Ready — press and hold a direction (release to stop)';h.className='hint';}
  else if(j.max===127){h.textContent='Speed permanently limited to 127/255 until demo reset';h.className='hint warn';}
  else{h.textContent='Press and hold a direction. Release to stop.';h.className='hint';}

  var dt=$('dirTag');dt.textContent=DIRNAME[j.movement]||j.movement;dt.className='right tag '+(j.movement==='STOP'?'':'c');

  renderAlcohol(j);renderFire(j);renderSpeed(j);renderSys(j);renderBanners(j);transitions(j);
}
function renderAlcohol(j){
  var pct=Math.max(0,Math.min(1,j.alcohol/4095));
  var cls={LOW:'c',SAFE:'g',WARNING:'a',HIGH:'r'}[j.alc]||'c';
  var gv=$('gVal');gv.style.strokeDasharray=(pct*100).toFixed(2)+' 100';gv.setAttribute('class','g-val '+cls);
  $('needle').style.transform='rotate('+(-90+pct*180).toFixed(1)+'deg)';
  $('adcNum').textContent=j.alcohol;
  var lv=$('alcLvl');
  lv.textContent={LOW:'VERY LOW · CHECK SENSOR',SAFE:'SAFE',WARNING:'WARNING',HIGH:'HIGH'}[j.alc]||j.alc;
  lv.className='lvl '+cls;
  var at=$('alcTag');at.textContent=j.alc;at.className='right tag '+cls;
  var r;
  if(j.locked)r='Motors stopped & locked (max 0)';
  else if(!j.ready)r='Waiting for startup (max 0)';
  else if(j.max===127)r='Limited to 127 / 255 until restart';
  else r='Full speed allowed (255)';
  var rb=$('alcRestr');rb.textContent=r;rb.style.color=j.locked?'var(--red)':(j.max===127?'var(--amber)':(j.ready?'var(--green)':'var(--cyan)'));
  var idx={LOW:0,SAFE:1,WARNING:2,HIGH:3}[j.alc];
  for(var k=0;k<4;k++)$('thr'+k).classList.toggle('cur',k===idx);
}
function renderFire(j){
  $('fireCard').classList.toggle('danger',j.fire);
  $('fireSt').textContent=j.fire?'FIRE DETECTED':'NO FIRE';
  $('flameDO').textContent=j.flame+(j.flame?' (HIGH)':' (LOW)');
  var ft=$('fireTag');ft.textContent=j.fire?'ALERT':'CLEAR';ft.className='right tag '+(j.fire?'r':'g');
  $('buzSt').textContent=j.buzzer?'enabled':'disabled (pending driver check)';
}
function renderSpeed(j){
  $('vReq').textContent=reqSpeed;
  $('vApp').textContent=j.applied;
  $('vMax').textContent=j.max;
  $('lbAllow').style.width=(j.max/255*100)+'%';
  $('lbApp').style.width=(j.applied/255*100)+'%';
  $('lbReq').style.left=(reqSpeed/255*100)+'%';
  var c=$('capNote');
  if(j.max>0&&reqSpeed>j.max)c.textContent='Requested '+reqSpeed+' is capped to '+j.max+' by the alcohol speed limit';
  else if(j.max===0&&j.locked)c.textContent='Alcohol lock active — PWM forced to 0';
  else c.textContent='';
}
function renderSys(j){
  $('sSsid').textContent=j.ssid;$('sIp').textContent=j.ip;$('sCli').textContent=j.clients;
  $('sAdc').textContent=j.alcohol+' ('+j.alc+')';$('sFlame').textContent=j.flame;
  $('sDir').textContent=DIRNAME[j.movement]||j.movement;$('sPwm').textContent=j.applied+' / target '+j.target;
  $('sLock').textContent=j.locked?'LOCKED':'Unlocked';$('sLock').style.color=j.locked?'var(--red)':'var(--green)';
  $('sUp').textContent=fmtUp(j.uptime);$('sHeap').textContent=Math.round(j.heap/1024)+' KB';
  $('sLat').textContent=latency+' ms';
}
function locLine(container,prefix){
  container.textContent='';
  if(!loc){container.appendChild(document.createTextNode(prefix+'Location unavailable — set it in Live Location (GPS or manual).'));return;}
  container.appendChild(document.createTextNode(prefix+loc.lat.toFixed(6)+', '+loc.lng.toFixed(6)+(loc.acc?' (±'+Math.round(loc.acc)+' m)':'')+' · '));
  var a=document.createElement('a');a.href=mapsUrl();a.target='_blank';a.rel='noopener';a.textContent='Open map';
  container.appendChild(a);
}
function renderBanners(j){
  $('bnAlc').classList.toggle('show',!!j.locked);
  $('bnFire').classList.toggle('show',!!j.fire);
  $('bnAdc').textContent=j.alcohol;
}
function refreshLocLines(){locLine($('bnAlcLoc'),'Phone location: ');locLine($('bnFireLoc'),'Phone location: ');locLine($('fireLoc'),'Location: ');}
function locSuffix(){return loc?' @ '+loc.lat.toFixed(5)+', '+loc.lng.toFixed(5):' (location unavailable)';}
function transitions(j){
  if(!prev.init){
    if(j.locked){notify('bad','ALCOHOL LEVEL HIGH — VEHICLE LOCKED (ADC '+j.alcohol+')'+locSuffix(),{browser:true});flash();}
    else if(j.alc==='WARNING')notify('warn','Alcohol WARNING — speed limited to 127/255');
    if(j.fire){notify('bad','FIRE DETECTED — WARNING'+locSuffix(),{browser:true});flash();}
    if(j.alc==='LOW'&&j.ready)notify('info','MQ-3 reading very low — verify the sensor is connected',{toast:false});
  }else{
    if(j.locked&&!prev.locked){notify('bad','ALCOHOL LEVEL HIGH — VEHICLE LOCKED (ADC '+j.alcohol+')'+locSuffix(),{browser:true});flash();vibrate([250,120,250]);endPress(false);}
    // HIGH lock does not automatically release.
    if(j.alc!==prev.alc){
      if(j.alc==='WARNING'&&!j.locked)notify('warn','Alcohol WARNING (ADC '+j.alcohol+') — speed limited to 127/255',{browser:true});
      else if(j.alc==='SAFE'&&(prev.alc==='WARNING'||prev.alc==='HIGH'))notify('ok','Alcohol reading back to SAFE range');
      else if(j.alc==='LOW')notify('info','MQ-3 reading very low — verify the sensor is connected',{toast:false});
    }
    if(j.fire&&!prev.fire){notify('bad','FIRE DETECTED — WARNING'+locSuffix(),{browser:true});flash();vibrate([300,100,300,100,300]);}
    if(!j.fire&&prev.fire)notify('ok','Flame no longer detected');
    if(j.ready&&!prev.ready)notify('ok','Startup complete — vehicle READY for manual control');
    if(j.movement!==prev.dir)addLog('info','Motors: '+(DIRNAME[j.movement]||j.movement)+(j.movement==='STOP'?'':' (requested '+reqSpeed+', max '+j.max+')'));
  }
  prev={init:true,alc:j.alc,locked:j.locked,fire:j.fire,ready:j.ready,dir:j.movement};
}

/* ---------------- driving ---------------- */
var REJECT={STARTUP_COUNTDOWN:['warn','Startup countdown in progress — controls unlock at 0 s'],ALCOHOL_LOCK:['bad','Vehicle locked: alcohol level HIGH'],RELEASE_AND_PRESS_AGAIN:['warn','Release the button and press again to drive']};
function startPress(dir,btn){
  if(pressDir===dir)return;
  if(pressDir)endPress(false);
  pressDir=dir;pressBtn=btn;btn.classList.add('active');vibrate(12);
  sendMove(true);
  pressTimer=setInterval(function(){sendMove(false);},KEEPALIVE_MS);
}
function sendMove(isNew){
  if(!pressDir)return;
  if(!isNew&&busy)return; // drop a keep-alive if a request is still running
  var d=pressDir,b=pressBtn;
  send('/move?dir='+d+'&speed='+reqSpeed+'&n='+(isNew?1:0)).then(function(j){
    if(j&&j.ok===false){
      var r=REJECT[j.msg]||['warn','Command rejected: '+j.msg];
      toastOnce(r[0],r[1]);
      if(b){b.classList.remove('blocked');void b.offsetWidth;b.classList.add('blocked');}
      if(pressDir===d)endPress(true);
    }
  });
}
function endPress(sendStop){
  if(pressTimer){clearInterval(pressTimer);pressTimer=null;}
  if(pressBtn)pressBtn.classList.remove('active');
  var was=pressDir;pressDir=null;pressBtn=null;
  if(was&&sendStop!==false)send('/stop');
}
function emergencyStop(){
  endPress(false);
  var e=$('estop');e.classList.add('active');setTimeout(function(){e.classList.remove('active');},200);
  vibrate([60,40,60]);
  send('/stop?e=1');
  notify('warn','Emergency STOP pressed',{toast:true});
}
function bindPad(){
  var btns=document.querySelectorAll('[data-dir]');
  Array.prototype.forEach.call(btns,function(b){
    var d=b.getAttribute('data-dir');
    var up=function(){if(pressBtn===b)endPress(true);};
    if(window.PointerEvent){
      b.addEventListener('pointerdown',function(e){e.preventDefault();try{b.setPointerCapture(e.pointerId);}catch(x){}startPress(d,b);});
      b.addEventListener('pointerup',up);b.addEventListener('pointercancel',up);b.addEventListener('lostpointercapture',up);
    }else{
      b.addEventListener('touchstart',function(e){e.preventDefault();startPress(d,b);},{passive:false});
      b.addEventListener('touchend',up);b.addEventListener('touchcancel',up);
      b.addEventListener('mousedown',function(e){e.preventDefault();startPress(d,b);});
      b.addEventListener('mouseup',up);b.addEventListener('mouseleave',up);
    }
    b.addEventListener('contextmenu',function(e){e.preventDefault();});
  });
  var es=$('estop');
  es.addEventListener(window.PointerEvent?'pointerdown':'touchstart',function(e){e.preventDefault();emergencyStop();},{passive:false});
  if(!window.PointerEvent)es.addEventListener('mousedown',function(e){e.preventDefault();emergencyStop();});
  es.addEventListener('contextmenu',function(e){e.preventDefault();});

  var KEYS={ArrowUp:'FORWARD',KeyW:'FORWARD',ArrowDown:'BACKWARD',KeyS:'BACKWARD',ArrowLeft:'LEFT',KeyA:'LEFT',ArrowRight:'RIGHT',KeyD:'RIGHT'};
  document.addEventListener('keydown',function(e){
    var tag=(e.target&&e.target.tagName)||'';if(tag==='INPUT'||tag==='TEXTAREA')return;
    if(e.code==='Space'){e.preventDefault();emergencyStop();return;}
    var d=KEYS[e.code];if(!d)return;e.preventDefault();if(e.repeat)return;
    startPress(d,document.querySelector('[data-dir="'+d+'"]'));
  });
  document.addEventListener('keyup',function(e){var d=KEYS[e.code];if(d&&pressDir===d)endPress(true);});

  // Safety: stop whenever the page loses focus or is hidden
  window.addEventListener('blur',function(){endPress(true);});
  document.addEventListener('visibilitychange',function(){if(document.hidden)endPress(true);});
  window.addEventListener('pagehide',function(){endPress(true);});
}

/* ---------------- speed slider ---------------- */
var spdTimer=null;
function updSlider(){
  var sl=$('spd');sl.value=reqSpeed;sl.style.setProperty('--p',(reqSpeed/255*100)+'%');
  $('spdVal').textContent=reqSpeed;$('vReq').textContent=reqSpeed;$('lbReq').style.left=(reqSpeed/255*100)+'%';
  if(S)renderSpeed(S);
}
function setSpeed(v){
  reqSpeed=Math.max(0,Math.min(255,Math.round(v)));updSlider();LS.set('spd',reqSpeed);
  clearTimeout(spdTimer);spdTimer=setTimeout(function(){if(!pressDir)send('/speed?v='+reqSpeed);},120);
}
function bindSpeed(){
  $('spd').addEventListener('input',function(){setSpeed(+this.value);});
  Array.prototype.forEach.call(document.querySelectorAll('[data-p]'),function(b){b.addEventListener('click',function(){setSpeed(+b.getAttribute('data-p'));});});
  updSlider();
}

/* ---------------- location ---------------- */
function mapsUrl(){return loc?'https://www.google.com/maps/search/?api=1&query='+loc.lat.toFixed(6)+','+loc.lng.toFixed(6):'#';}
function gpsMsg(t,c){var g=$('gpsMsg');g.textContent=t;g.className='gmsg '+(c||'');}
function setLoc(lat,lng,acc,src){
  loc={lat:lat,lng:lng,acc:acc||null,src:src,t:Date.now()};LS.set('loc',loc);renderLoc();
  fetch('/location?lat='+encodeURIComponent(lat)+'&lng='+encodeURIComponent(lng),{cache:'no-store'}).catch(function(){});
  notify('ok','Location updated ('+src+'): '+lat.toFixed(5)+', '+lng.toFixed(5),{toast:false});
}
function renderLoc(){
  var has=!!loc;
  $('lat').textContent=has?loc.lat.toFixed(6):'—';
  $('lng').textContent=has?loc.lng.toFixed(6):'—';
  $('acc').textContent=has?(loc.acc?'±'+Math.round(loc.acc)+' m':'N/A (manual)'):'—';
  $('upd').textContent=has?clock(new Date(loc.t)):'—';
  var lt=$('locTag');lt.textContent=has?loc.src.toUpperCase():'NONE';lt.className='right tag '+(has?'c':'');
  var m=$('mapBtn');m.href=mapsUrl();m.setAttribute('aria-disabled',has?'false':'true');
  $('copyBtn').disabled=!has;
  refreshLocLines();
}
function useGPS(){
  if(!('geolocation' in navigator)){gpsMsg('This browser does not support geolocation. Use manual entry below.','bad');return;}
  if(!window.isSecureContext)gpsMsg('This page is plain HTTP, so most browsers block GPS here. Trying anyway…','warn');
  else gpsMsg('Requesting location…','');
  var b=$('gpsBtn');b.disabled=true;
  navigator.geolocation.getCurrentPosition(function(p){
    b.disabled=false;
    setLoc(p.coords.latitude,p.coords.longitude,p.coords.accuracy,'Phone GPS');
    gpsMsg('Location received from the phone (accuracy ±'+Math.round(p.coords.accuracy)+' m).','ok');
  },function(err){
    b.disabled=false;
    var m;
    if(err.code===1)m=window.isSecureContext?'Location permission denied. Allow location for this site in browser settings, or enter coordinates manually.':'Blocked: GPS needs a secure context (HTTPS). This page is served over HTTP from the ESP32. Enter coordinates manually, or see the README for HTTPS options.';
    else if(err.code===2)m='Position unavailable (no GPS fix / location services off). Enter coordinates manually.';
    else if(err.code===3)m='GPS timed out. Move to open sky and retry, or enter coordinates manually.';
    else m='Location error: '+(err.message||'unknown')+'. Enter coordinates manually.';
    gpsMsg(m,'bad');
    notify('warn','Phone GPS unavailable — use manual location entry',{toast:false});
  },{enableHighAccuracy:true,timeout:15000,maximumAge:10000});
}
function manualSet(){
  var la=parseFloat(($('mLat').value||'').replace(',','.')),ln=parseFloat(($('mLng').value||'').replace(',','.'));
  if(!isFinite(la)||la<-90||la>90){gpsMsg('Latitude must be a number between -90 and 90.','bad');return;}
  if(!isFinite(ln)||ln<-180||ln>180){gpsMsg('Longitude must be a number between -180 and 180.','bad');return;}
  setLoc(la,ln,null,'Manual');gpsMsg('Manual location saved.','ok');
}
function copyLoc(){
  if(!loc)return;
  var txt=loc.lat.toFixed(6)+', '+loc.lng.toFixed(6);
  var fallback=function(){
    var ta=document.createElement('textarea');ta.value=txt;ta.style.position='fixed';ta.style.opacity='0';document.body.appendChild(ta);ta.select();
    var ok=false;try{ok=document.execCommand('copy');}catch(e){}document.body.removeChild(ta);
    toast(ok?'ok':'warn',ok?'Coordinates copied':'Copy failed — coordinates: '+txt);
  };
  if(navigator.clipboard&&window.isSecureContext)navigator.clipboard.writeText(txt).then(function(){toast('ok','Coordinates copied');},fallback);
  else fallback();
}
function bindLoc(){
  $('gpsBtn').addEventListener('click',useGPS);
  $('mSet').addEventListener('click',manualSet);
  $('copyBtn').addEventListener('click',copyLoc);
  $('mapBtn').addEventListener('click',function(e){if(!loc)e.preventDefault();});
  if(loc&&typeof loc.lat==='number'){$('mLat').value=loc.lat;$('mLng').value=loc.lng;fetch('/location?lat='+encodeURIComponent(loc.lat)+'&lng='+encodeURIComponent(loc.lng)).catch(function(){});}else loc=null;
  renderLoc();
  if(!window.isSecureContext)gpsMsg('Note: HTTP page — automatic GPS will probably be blocked. Manual entry always works.','warn');
}

/* ---------------- misc ---------------- */
function bindMisc(){
  $('alarmEnable').addEventListener('click',enableSiren);
  $('alarmMute').addEventListener('click',function(){alarmMuted=true;stopSiren();toast('warn','Siren muted. Tap ENABLE PHONE SIREN to re-arm.');});

  $('resetSafety').addEventListener('click',function(){
    if(!confirm('Reset speed limit / alcohol lock for next demo? Car will remain stopped. If sensor is still above threshold, restriction will activate again.'))return;
    endPress(false);
    send('/resetSafety').then(function(j){if(j&&j.ok){toast('ok','Safety reset. Press direction again to drive.');syncSiren(j);}else toast('bad','Reset requires SAFE alcohol reading (below 500).');});
  });
  $('nClear').addEventListener('click',function(){$('nList').innerHTML='<li class="empty">No events yet</li>';$('nCount').textContent='0';recent={};});
  $('nPerm').addEventListener('click',function(){
    if(!('Notification' in window)){toast('warn','Browser notifications are not supported here');return;}
    if(!window.isSecureContext){toast('warn','Browser notifications need HTTPS — in-dashboard alerts are used instead');return;}
    Notification.requestPermission().then(function(p){toast(p==='granted'?'ok':'warn',p==='granted'?'Browser alerts enabled (only while this page is open)':'Browser alerts not allowed');});
  });
  setTimeout(function(){if(!everOnline)$('spMsg').innerHTML='Cannot reach the vehicle yet.<br>Connect to your phone hotspot and open the ESP32 IP shown in Arduino Serial Monitor. Retrying&hellip;';},6000);
}

bindPad();bindSpeed();bindLoc();bindMisc();setConn(false);poll();
})();
</script>
</body>
</html>
)rawliteral";

// =====================================
// WEB ROUTES
// =====================================

// Accepts "0".."255" only
bool parseSpeed(const String& text, uint8_t& out) {
  if (text.length() == 0 || text.length() > 3) {
    return false;
  }
  int value = 0;
  for (unsigned int i = 0; i < text.length(); i++) {
    char c = text[i];
    if (c < '0' || c > '9') {
      return false;
    }
    value = value * 10 + (c - '0');
  }
  if (value > 255) {
    return false;
  }
  out = (uint8_t)value;
  return true;
}

// Returns false for an unknown direction
bool parseDirection(String text, Direction& out) {
  text.toUpperCase();
  if (text == "FORWARD"  || text == "F") { out = DIR_FORWARD;  return true; }
  if (text == "BACKWARD" || text == "B") { out = DIR_BACKWARD; return true; }
  if (text == "LEFT"     || text == "L") { out = DIR_LEFT;     return true; }
  if (text == "RIGHT"    || text == "R") { out = DIR_RIGHT;    return true; }
  if (text == "STOP"     || text == "S") { out = DIR_STOP;     return true; }
  return false;
}

void sendStatus(int code, bool ok, const char* msg) {
  unsigned long now = millis();

  snprintf(jsonBuffer, sizeof(jsonBuffer),
    "{\"ok\":%s,\"msg\":\"%s\",\"state\":\"%s\","
    "\"ready\":%s,\"countdown\":%d,\"countdownMs\":%lu,\"startDelay\":%lu,"
    "\"alcohol\":%d,\"alc\":\"%s\",\"alcoholStatus\":\"%s\","
    "\"locked\":%s,\"carLocked\":%s,\"reason\":\"%s\",\"needPress\":%s,"
    "\"fire\":%s,\"flame\":%d,"
    "\"movement\":\"%s\",\"req\":%u,\"target\":%u,\"applied\":%u,\"max\":%u,"
    "\"uptime\":%lu,\"clients\":%d,\"ssid\":\"%s\",\"ip\":\"%s\","
    "\"heap\":%lu,\"buzzer\":%s}",
    ok ? "true" : "false", msg, stateName(),
    systemReady ? "true" : "false", countdown(),
    (unsigned long)countdownMs(), (unsigned long)START_DELAY,
    alcoholValue, alcoholCode(), alcoholStatus(),
    alcoholLock ? "true" : "false", carLocked() ? "true" : "false",
    lockReason(), needNewPress ? "true" : "false",
    fireDetected ? "true" : "false", flameValue,
    directionName(movement), requestedSpeed, targetSpeed,
    appliedSpeed, maxAllowedSpeed,
    (unsigned long)now, (internetMode ? (WiFi.status() == WL_CONNECTED ? 1 : 0) : WiFi.softAPgetStationNum()), internetMode ? PHONE_HOTSPOT_SSID : ssid, apIPText,
    (unsigned long)ESP.getFreeHeap(),
    BUZZER_DRIVER_VERIFIED ? "true" : "false");

  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", jsonBuffer);
}

// GPS coordinates are supplied by the dashboard (manual input or browser GPS
// when supported). They are not independent ESP32 GPS measurements.
void handleLocation() {
  if (!server.hasArg("lat") || !server.hasArg("lng")) {
    server.send(400, "text/plain", "Missing coordinates"); return;
  }
  String a = server.arg("lat"), b = server.arg("lng");
  if (a.length() > 18 || b.length() > 18) {
    server.send(400, "text/plain", "Invalid coordinates"); return;
  }
  double la = a.toDouble(), lo = b.toDouble();
  if (la < -90 || la > 90 || lo < -180 || lo > 180 ||
      (la == 0 && lo == 0)) {
    server.send(400, "text/plain", "Invalid coordinates"); return;
  }
  carLatitude = la; carLongitude = lo;
  carLocationValid = true; carLocationAt = millis();
  server.send(200, "application/json", "{\"ok\":true}");
}

// A single alert per new detection, with limited retries on connection errors.
// HTTPS uses the ESP32 root CA bundle when configured; here setInsecure is used
// for demo only (no certificate verification). Do not send secrets via this path.
void sendNtfyAlert(uint8_t kind) {
  if (!internetMode || WiFi.status() != WL_CONNECTED) return;
  String message = kind == 1 ? "HIGH ALCOHOL DETECTED - Car locked. ADC: " + String(alcoholValue)
                             : "FIRE DETECTED - Check Smart Car immediately.";
  if (carLocationValid && millis() - carLocationAt < 300000UL) {
    message += "\nPhone location (last shared): https://www.google.com/maps/search/?api=1&query=";
    message += String(carLatitude, 6) + "," + String(carLongitude, 6);
  } else {
    message += "\nLocation unavailable or stale. Open dashboard and update location.";
  }
  WiFiClientSecure client;
  client.setInsecure(); // Demo tradeoff: HTTPS encrypted, server identity not verified.
  client.setTimeout(1500);
  HTTPClient http;
  String url = "https://ntfy.sh/" + String(NTFY_TOPIC);
  if (!http.begin(client, url)) return;
  http.setTimeout(1500);
  http.addHeader("Content-Type", "text/plain; charset=utf-8");
  http.addHeader("Title", kind == 1 ? "SMART CAR - HIGH ALCOHOL" : "SMART CAR - FIRE ALERT");
  http.addHeader("Priority", "high");
  int code = http.POST(message);
  http.end();
  Serial.printf("[NTFY] type=%u HTTP=%d\n", kind, code);
  if (code >= 200 && code < 300) {
    pendingAlerts &= ~(kind == 1 ? 1 : 2);
    alertAttempts = 0;
  } else {
    alertAttempts++;
    if (alertAttempts >= 3) { pendingAlerts &= ~(kind == 1 ? 1 : 2); alertAttempts = 0; }
  }
}

void processAlerts() {
  bool highNow = (alcoholLevel == ALC_HIGH);
  if (highNow && !previousHighEvent) pendingAlerts |= 1;
  if (fireDetected && !previousFireEvent) pendingAlerts |= 2;
  previousHighEvent = highNow;
  previousFireEvent = fireDetected;
  if (pendingAlerts && millis() - lastAlertTry >= 2500UL &&
      internetMode && WiFi.status() == WL_CONNECTED) {
    lastAlertTry = millis();
    // Avoid motion while the HTTPS request may block the main loop.
    stopMotors("SENDING EMERGENCY NOTIFICATION");
    sendNtfyAlert((pendingAlerts & 1) ? 1 : 2);
  }
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html", webpage);
}

void handleStatus() {
  sendStatus(200, true, "OK");
}

// Demo reset: only clears latched software restrictions, never starts motors.
// If the MQ-3 reading remains elevated, the next safety update relatches.
void handleResetSafety() {
  readSensors();
  if (alcoholLevel != ALC_NORMAL) {
    stopMotors("RESET REJECTED - SENSOR NOT SAFE");
    sendStatus(409, false, "RESET_REQUIRES_SAFE_READING");
    return;
  }
  stopMotors("DEMO RESET");
  alcoholLock = false;
  warningLatched = false;
  needNewPress = true;
  readSensors();
  updateSafetyState();
  Serial.println("[DEMO] Reset pressed; restrictions recalculated from live sensor");
  sendStatus(200, true, "RESET_APPLIED");
}

// GET /move?dir=FORWARD|BACKWARD|LEFT|RIGHT|STOP&speed=0..255&n=1|0
//   n=1 -> new button press, n=0 -> keep-alive while held
void handleMove() {
  if (!server.hasArg("dir")) {
    sendStatus(400, false, "MISSING_DIR");
    return;
  }

  Direction direction;
  if (!parseDirection(server.arg("dir"), direction)) {
    Serial.printf("[CMD] Invalid direction '%s'\n", server.arg("dir").c_str());
    sendStatus(400, false, "INVALID_DIR");
    return;
  }

  if (direction == DIR_STOP) {
    stopMotors("USER STOP");
    sendStatus(200, true, "STOPPED");
    return;
  }

  if (server.hasArg("speed")) {
    uint8_t value;
    if (!parseSpeed(server.arg("speed"), value)) {
      sendStatus(400, false, "INVALID_SPEED");
      return;
    }
    requestedSpeed = value;
  }

  bool newPress = server.hasArg("n") && server.arg("n") == "1";

  if (!systemReady) {
    Serial.printf("[CMD] REJECTED %s - startup countdown\n", directionName(direction));
    sendStatus(409, false, "STARTUP_COUNTDOWN");
    return;
  }

  // The HIGH alcohol lock can never be bypassed from the dashboard.
  if (alcoholLock) {
    Serial.printf("[CMD] REJECTED %s - ALCOHOL LOCK (ADC=%d)\n",
                  directionName(direction), alcoholValue);
    sendStatus(423, false, "ALCOHOL_LOCK");
    return;
  }

  if (needNewPress && !newPress) {
    Serial.printf("[CMD] REJECTED %s keep-alive - new press required\n",
                  directionName(direction));
    sendStatus(409, false, "RELEASE_AND_PRESS_AGAIN");
    return;
  }

  needNewPress = false;
  lastCommandTime = millis();

  if (newPress || direction != movement) {
    movement = direction;
    Serial.printf("[CMD] move=%s newPress=%d requestedPWM=%u maxAllowed=%u -> target=%u | "
                  "alcohol=%d(%s) fire=%s lock=%s\n",
                  directionName(direction), newPress ? 1 : 0, requestedSpeed,
                  maxAllowedSpeed, allowedSpeed(), alcoholValue, alcoholCode(),
                  fireDetected ? "YES" : "NO", alcoholLock ? "LOCKED" : "NO");
    moveMotors();
  }

  sendStatus(200, true, "MOVING");
}

// GET /stop  (add e=1 for emergency stop)
void handleStop() {
  bool emergency = server.hasArg("e") && server.arg("e") == "1";
  if (emergency) {
    Serial.println("[CMD] EMERGENCY STOP from dashboard");
  }
  stopMotors(emergency ? "EMERGENCY STOP" : "BUTTON RELEASED");
  sendStatus(200, true, "STOPPED");
}

// GET /speed?v=0..255  (changes requested speed only, never starts motion)
void handleSpeed() {
  uint8_t value;
  if (!server.hasArg("v") || !parseSpeed(server.arg("v"), value)) {
    sendStatus(400, false, "INVALID_SPEED");
    return;
  }
  if (value != requestedSpeed) {
    requestedSpeed = value;
    Serial.printf("[CMD] Speed request=%u (maxAllowed=%u -> effective %u)\n",
                  requestedSpeed, maxAllowedSpeed, allowedSpeed());
  }
  sendStatus(200, true, "SPEED_SET");
}

void handleNotFound() {
  server.send(404, "application/json", "{\"ok\":false,\"msg\":\"NOT_FOUND\"}");
}

void onWiFiEvent(WiFiEvent_t event) {
  if (event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) {
    clientLeft = true;
  }
}

// =====================================
// SETUP
// =====================================

void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  setDirectionPins(DIR_STOP);

  pinMode(FLAME_PIN, INPUT);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  if (!ledcAttach(ENA, PWM_FREQ, PWM_RES)) {
    Serial.println("[ERROR] PWM attach failed on ENA (GPIO25)");
  }
  if (!ledcAttach(ENB, PWM_FREQ, PWM_RES)) {
    Serial.println("[ERROR] PWM attach failed on ENB (GPIO33)");
  }

  stopMotors();

  analogReadResolution(12);
  analogSetPinAttenuation(MQ3_PIN, ADC_11db);

  startTime = millis();

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  Serial.printf("[WIFI] Connecting to phone hotspot: %s\n", PHONE_HOTSPOT_SSID);
  WiFi.begin(PHONE_HOTSPOT_SSID, PHONE_HOTSPOT_PASSWORD);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 15000UL) {
    delay(200);
  }
  if (WiFi.status() == WL_CONNECTED) {
    internetMode = true;
    dashboardIP = WiFi.localIP().toString();
    Serial.printf("[WIFI] PHONE HOTSPOT CONNECTED. Dashboard: http://%s\n", dashboardIP.c_str());
  } else {
    Serial.println("[WIFI] Phone hotspot unavailable; fallback local AP, NO INTERNET / NTFY");
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(apIP, apIP, apMask);
    WiFi.softAP(ssid, password);
    dashboardIP = WiFi.softAPIP().toString();
  }
  WiFi.onEvent(onWiFiEvent);
  strncpy(apIPText, dashboardIP.c_str(), sizeof(apIPText) - 1);
  apIPText[sizeof(apIPText) - 1] = '\0';

  server.on("/", HTTP_GET, handleRoot);
  server.on("/move", HTTP_GET, handleMove);
  server.on("/stop", HTTP_GET, handleStop);
  server.on("/speed", HTTP_GET, handleSpeed);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/location", HTTP_GET, handleLocation);
  server.on("/resetSafety", HTTP_GET, handleResetSafety);
  server.onNotFound(handleNotFound);

  server.begin();

  Serial.println();
  Serial.println("ESP32 SMART CAR STARTED (PROTOTYPE / DEMO MODE)");
  Serial.printf("Dashboard URL: http://%s (mode: %s)\n", apIPText, internetMode ? "PHONE HOTSPOT" : "OFFLINE FALLBACK AP");
  Serial.println("Web Server Started");
  Serial.printf("[STATE] Startup countdown %lu s - the car will NOT move automatically\n",
                START_DELAY / 1000);
  Serial.printf("[INFO] Buzzer %s\n",
                BUZZER_DRIVER_VERIFIED ? "ENABLED" : "DISABLED (pending driver verification)");
}

// =====================================
// MAIN LOOP (no blocking delays)
// =====================================

void loop() {
  server.handleClient();

  unsigned long now = millis();
  if (now - lastSensorTime >= SENSOR_INTERVAL) {
    lastSensorTime = now;
    readSensors();
    updateSafetyState();
    updateBuzzer();
    processAlerts();
  }

  updateMotorSpeed();
  printStatus();

  // Repeat the actual dashboard address every 5 seconds so it is visible
  // even if the Serial Monitor was opened after boot.
  static unsigned long lastNetworkPrint = 0;
  static bool wasConnected = false;
  bool connected = internetMode && WiFi.status() == WL_CONNECTED;
  if (connected != wasConnected || millis() - lastNetworkPrint >= 5000UL) {
    lastNetworkPrint = millis();
    wasConnected = connected;
    if (connected) {
      String currentIP = WiFi.localIP().toString();
      dashboardIP = currentIP;
      strncpy(apIPText, currentIP.c_str(), sizeof(apIPText) - 1);
      apIPText[sizeof(apIPText) - 1] = '\0';
      Serial.printf("\n[NETWORK] PHONE HOTSPOT CONNECTED: %s\n", PHONE_HOTSPOT_SSID);
      Serial.printf("[NETWORK] OPEN DASHBOARD ON YOUR PHONE: http://%s\n\n", apIPText);
    } else if (internetMode) {
      Serial.println("[NETWORK] PHONE HOTSPOT DISCONNECTED - attempting reconnection");
      if (WiFi.status() != WL_CONNECTED) WiFi.reconnect();
    } else {
      Serial.printf("[NETWORK] OFFLINE ESP32 AP - dashboard http://%s (no ntfy internet)\n", WiFi.softAPIP().toString().c_str());
    }
  }
}
