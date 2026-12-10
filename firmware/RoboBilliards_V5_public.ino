/*
  ROBO / BILLIARDS — Competition controller v5 — radial joystick and motor compensation
  ESP32-C3 Super Mini + TC1508 + 2 x N20 + 1 x SG90 (either connector).
  Based on the board pinout and WebSocket approach of m112521/sumo-bots.
  Arduino-ESP32 core 2.x / 3.x; ArduinoJson 7; WebSockets (Markus Sattler).
  All HTML/CSS/JS is embedded here. Hardware PWM uses Arduino LEDC API.
  Motor channels and legacy Arduino calls follow the teacher sketch. Servo pulses remain identical to V3.
  GPIO20/21 are UART0: do not call Serial.begin().
*/
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <esp_arduino_version.h>
#include <math.h>

// ================= CONFIGURATION =================
constexpr char AP_SSID[] = "robocraft";
constexpr char AP_PASSWORD[] = "CHANGE_THIS_BEFORE_USE"; // Public placeholder; replace before operating the AP.
constexpr int AP_CHANNEL = 6;               // Select 1, 6 or 11 after checking RF conditions.
constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

// Mechanical calibration only: test WITHOUT the striker attached first.
constexpr int SERVO_REST_ANGLE = 35;
constexpr int SERVO_FIRE_ANGLE = 130;
constexpr int SERVO_MIN_US = 600;
constexpr int SERVO_MAX_US = 2400;
constexpr uint32_t FIRE_FORWARD_MS = 280; // Allow the full swing under modest load.
constexpr uint32_t FIRE_RETURN_MS = 280; // Do not re-fire until the arm can return.
constexpr uint32_t FIRE_COOLDOWN_MS = 30;
constexpr uint32_t SERVO_BOOT_MS = 400;

constexpr int MAX_PWM = 255;                 // No reduced-power mode.
constexpr uint32_t MOTOR_TIMEOUT_MS = 250;
constexpr uint32_t OWNER_TIMEOUT_MS = 1800;
constexpr uint32_t MOTOR_TICK_MS = 5;
constexpr int RAMP_UP_STEP = 16;              // 0 -> 255 in ~80 ms
constexpr int RAMP_DOWN_STEP = 30;            // 255 -> 0 in ~45 ms
constexpr uint32_t TELEMETRY_MS = 100;
constexpr float JOYSTICK_DEADZONE = 0.055f;  // Radial dead zone, independent of direction.
constexpr float WHEEL_DEADZONE = 0.015f;     // Keep the intended stationary wheel at zero.
constexpr float WHEEL_SOFT_KNEE = 0.035f;    // Blend in friction compensation near zero.
// Starting values: tune on the real robot, independently for each direction.
// A floor of 0 disables compensation for that direction.
constexpr int MIN_PWM_L_FORWARD = 80;
constexpr int MIN_PWM_L_REVERSE = 80;
constexpr int MIN_PWM_R_FORWARD = 80;
constexpr int MIN_PWM_R_REVERSE = 80;
constexpr int DEFAULT_TRIM = 100;
constexpr int DEFAULT_EXPO = 150;             // 1.50; 100 is linear.
// =================================================

constexpr uint8_t PIN_L_FWD = 21, PIN_L_REV = 20;
constexpr uint8_t PIN_R_FWD = 10, PIN_R_REV = 9;
constexpr uint8_t PIN_SERVO1 = 5, PIN_SERVO2 = 6;
constexpr uint8_t CH_SERVO1 = 0, CH_SERVO2 = 1;
constexpr uint8_t CH_L_FWD = 2, CH_L_REV = 3;
constexpr uint8_t CH_R_FWD = 4, CH_R_REV = 5;
constexpr uint8_t MOTOR_BITS = 8, SERVO_BITS = 14;
constexpr uint32_t MOTOR_FREQ = 5000, SERVO_FREQ = 50;
static_assert(SERVO_REST_ANGLE >= 0 && SERVO_REST_ANGLE <= 180, "Bad rest angle");
static_assert(SERVO_FIRE_ANGLE >= 0 && SERVO_FIRE_ANGLE <= 180, "Bad fire angle");
static_assert(SERVO_MIN_US >= 500 && SERVO_MAX_US <= 2500 && SERVO_MIN_US < SERVO_MAX_US, "Bad servo pulses");

WebServer server(80);
WebSocketsServer ws(81);
Preferences prefs;
bool prefsOK = false, hardwareOK = false;
int owner = -1;
bool armed = false;
uint32_t lastOwnerPacket = 0, lastDrivePacket = 0;
uint32_t lastMotorTick = 0, lastTelemetry = 0;
int trimL = DEFAULT_TRIM, trimR = DEFAULT_TRIM, expo = DEFAULT_EXPO;
int targetL = 0, targetR = 0, pwmL = 0, pwmR = 0;
enum ShotPhase : uint8_t { BOOTING, READY, FORWARD, RETURNING, COOLDOWN };
ShotPhase shot = BOOTING;
uint32_t shotSince = 0;

// Use the SAME Arduino LEDC motor backend as the teacher's working sketch
// on core 2.x, with an explicit pin-based adapter on core 3.x.
// Channels 0/1 = servo, 2/3 = left motor, 4/5 = right motor.
constexpr uint8_t pwmPins[6] = {PIN_SERVO1, PIN_SERVO2,
  PIN_L_FWD, PIN_L_REV, PIN_R_FWD, PIN_R_REV};
uint8_t pwmMask = 0;
int lastPwmError = 0; // 0=OK, 1=setup, 2=write
int lastNonzeroL = 0, lastNonzeroR = 0;
int lastDriveX = 0, lastDriveY = 0;
int peakDrive[4] = {0, 0, 0, 0}; // physical GPIO outputs: L+, L-, R+, R-


bool attachPWM(uint8_t pin, uint8_t ch, uint32_t freq, uint8_t bits) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttachChannel(pin, freq, bits, ch)) { lastPwmError = 1; return false; }
#else
  // Original teacher code: ledcSetup(channel...), ledcAttachPin(pin, channel).
  if (ledcSetup(ch, freq, bits) <= 0) { lastPwmError = 1; return false; }
  ledcAttachPin(pin, ch);
#endif
  pwmMask |= (1U << ch);
  return true;
}
void writePWM(uint8_t ch, uint32_t duty) {
  if (!(pwmMask & (1U << ch))) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  // On core 3.x ledcWrite takes a GPIO, NOT a channel number.
  if (!ledcWrite(pwmPins[ch], duty)) lastPwmError = 2;
#else
  ledcWrite(ch, duty);
#endif
}
uint32_t readPWM(uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcRead(pwmPins[ch]);
#else
  return ledcRead(ch);
#endif
}
uint32_t readPWMFreq(uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcReadFreq(pwmPins[ch]);
#else
  return ledcReadFreq(ch);
#endif
}
uint32_t servoPulse(int angle) {
  return map(constrain(angle, 0, 180), 0, 180, SERVO_MIN_US, SERVO_MAX_US);
}
void servoAngle(int angle) {
  const uint32_t duty = (servoPulse(angle) * (1UL << SERVO_BITS) + 10000UL) / 20000UL;
  // Only one physical servo is intended. Both connectors get identical pulses.
  writePWM(CH_SERVO1, duty);
  writePWM(CH_SERVO2, duty);
}
// Same signed duty / two independent bridge inputs as the teacher sketch.
// Turn off the opposite input first, including on a reversal.
struct Motor { uint8_t inA, inB; };
const Motor motorA = {CH_L_FWD, CH_L_REV};
const Motor motorB = {CH_R_FWD, CH_R_REV};
void driveMotorSigned(const Motor &m, int value) {
  const int v = constrain(value, -MAX_PWM, MAX_PWM);
  if (v > 0) { writePWM(m.inB, 0); writePWM(m.inA, v); }
  else if (v < 0) { writePWM(m.inA, 0); writePWM(m.inB, -v); }
  else { writePWM(m.inA, 0); writePWM(m.inB, 0); }
}
void applyMotors() {
  const int left = INVERT_LEFT_MOTOR ? -pwmL : pwmL;
  const int right = INVERT_RIGHT_MOTOR ? -pwmR : pwmR;
  driveMotorSigned(motorA, left);
  driveMotorSigned(motorB, right);
  if (pwmL || pwmR) { lastNonzeroL = pwmL; lastNonzeroR = pwmR; }
  peakDrive[0] = max(peakDrive[0], left);
  peakDrive[1] = max(peakDrive[1], -left);
  peakDrive[2] = max(peakDrive[2], right);
  peakDrive[3] = max(peakDrive[3], -right);
}
void stopMotors() {
  targetL = targetR = pwmL = pwmR = 0;
  // Zero every successfully attached output, even after a partial init failure.
  applyMotors();
}
int slew(int current, int target) {
  if (current == target) return current;
  const bool reverse = current && target && ((current > 0) != (target > 0));
  const int step = (reverse || abs(target) < abs(current)) ? RAMP_DOWN_STEP : RAMP_UP_STEP;
  if (reverse && abs(current) <= step) return 0; // At least one zero-output tick.
  return target > current ? min(current + step, target) : max(current - step, target);
}
void updateMotors(uint32_t now) {
  if (!hardwareOK || now - lastMotorTick < MOTOR_TICK_MS) return;
  lastMotorTick = now;
  if (pwmL == targetL && pwmR == targetR) return;
  pwmL = slew(pwmL, targetL);
  pwmR = slew(pwmR, targetR);
  applyMotors();
}
// Radial expo: the stick radius determines throttle, the angle determines
// the relative speeds of the two wheels. Full radius can always use full PWM.
// At +/-45 degrees one wheel is intentionally stationary; beyond that it
// changes direction continuously through zero (pivot and reverse arcs).
int wheelPWM(float value, int minForward, int minReverse) {
  const float a = fminf(1.0f, fabsf(value));
  if (a <= WHEEL_DEADZONE) return 0;
  const int floorPWM = constrain(value > 0 ? minForward : minReverse, 0, MAX_PWM);
  const float fraction = (a - WHEEL_DEADZONE) / (1.0f - WHEEL_DEADZONE);
  // Blend rather than jump to the friction floor, so crossing a diagonal
  // does not suddenly reverse the slower wheel at a large PWM value.
  const float blend = fminf(1.0f, fraction / WHEEL_SOFT_KNEE);
  const int duty = constrain((int)lroundf(floorPWM * blend + (MAX_PWM - floorPWM) * fraction), 0, MAX_PWM);
  return value > 0 ? duty : -duty;
}
void setDrive(int x, int y) {
  const float nx = constrain(x, -1000, 1000) / 1000.0f;
  const float ny = constrain(y, -1000, 1000) / 1000.0f;
  const float radius = hypotf(nx, ny);
  if (radius <= JOYSTICK_DEADZONE) { targetL = targetR = 0; return; }
  lastDriveX = x; lastDriveY = y;
  const float throttle = powf((fminf(radius, 1.0f) - JOYSTICK_DEADZONE) /
                               (1.0f - JOYSTICK_DEADZONE), expo / 100.0f);
  // y+x / y-x is the teacher's differential mixer. Normalize the angle
  // before applying throttle so every direction has the same radial range.
  const float left = ny + nx;
  const float right = ny - nx;
  const float peak = fmaxf(fabsf(left), fabsf(right)); // > 0 outside deadzone
  float l = throttle * left / peak * trimL / 100.0f;
  float r = throttle * right / peak * trimR / 100.0f;
  // Limit both together: preserves wheel ratio before friction compensation.
  const float scale = fmaxf(1.0f, fmaxf(fabsf(l), fabsf(r)));
  targetL = wheelPWM(l / scale, MIN_PWM_L_FORWARD, MIN_PWM_L_REVERSE);
  targetR = wheelPWM(r / scale, MIN_PWM_R_FORWARD, MIN_PWM_R_REVERSE);
}
const char* phaseName() {
  if (!hardwareOK) return "fault";
  switch (shot) {
    case READY: return "ready";
    case FORWARD: return "fire";
    case RETURNING: return "return";
    case COOLDOWN: return "cooldown";
    default: return "boot";
  }
}
void sendState() {
  if (owner < 0) return;
  JsonDocument d;
  d["type"] = "state";
  d["shot"] = phaseName();
  d["armed"] = armed;
  d["l"] = pwmL; d["r"] = pwmR;
  d["trimL"] = trimL; d["trimR"] = trimR; d["expo"] = expo;
  d["nvs"] = prefsOK;
  d["pwmMask"] = pwmMask;
  d["pwmError"] = (int)lastPwmError;
  String out; serializeJson(d, out); ws.sendTXT((uint8_t)owner, out);
}
void sendReply(uint8_t client, const char* type, int seq, bool ok) {
  JsonDocument d; d["type"] = type; d["seq"] = seq; d["ok"] = ok;
  String out; serializeJson(d, out); ws.sendTXT(client, out);
}
void cancelShot(uint32_t now) {
  if (hardwareOK && shot == FORWARD) {
    servoAngle(SERVO_REST_ANGLE);
    shot = RETURNING; shotSince = now;
  }
}
void safetyStop(uint32_t now) {
  stopMotors(); armed = false; cancelShot(now);
}
bool startShot(uint32_t now) {
  if (!hardwareOK || !armed || shot != READY) return false;
  stopMotors(); armed = false;
  servoAngle(SERVO_FIRE_ANGLE); // Immediate hardware PWM update; no delay().
  shot = FORWARD; shotSince = now;
  return true;
}
void updateShot(uint32_t now) {
  if (!hardwareOK) return;
  const uint32_t elapsed = now - shotSince;
  if (shot == BOOTING && elapsed >= SERVO_BOOT_MS) {
    shot = READY; armed = false; sendState();
  } else if (shot == FORWARD && elapsed >= FIRE_FORWARD_MS) {
    servoAngle(SERVO_REST_ANGLE);
    shot = RETURNING; shotSince = now; sendState();
  } else if (shot == RETURNING && elapsed >= FIRE_RETURN_MS) {
    shot = COOLDOWN; shotSince = now; sendState();
  } else if (shot == COOLDOWN && elapsed >= FIRE_COOLDOWN_MS) {
    shot = READY; armed = false; sendState();
  }
}

// ====================== WEB UI ======================
const char HTML_PAGE[] PROGMEM = R"ROBOHTML(
<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover,user-scalable=no">
<meta name="theme-color" content="#101318">
<title>Robo / Billiards</title>
<style>
:root{color-scheme:dark;--bg:#101318;--panel:#1b212a;--line:#35404e;--muted:#9ba7b6;--ink:#eef2f8;--blue:#77a9e9;--green:#63d6a1;--orange:#d8612c;--red:#ff8591;font-family:system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;font-variant-numeric:tabular-nums}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;width:100%;height:100%;overflow:hidden;overscroll-behavior:none;background:var(--bg);color:var(--ink)}
body{padding: max(8px,env(safe-area-inset-top)) max(12px,env(safe-area-inset-right)) max(8px,env(safe-area-inset-bottom)) max(12px,env(safe-area-inset-left));user-select:none;-webkit-user-select:none;touch-action:manipulation}
button,input{font:inherit}button{color:inherit;cursor:pointer;touch-action:manipulation;border:0;background:none}button:focus-visible{outline:2px solid var(--blue);outline-offset:3px}button:disabled{cursor:default}
.app{height:100%;max-width:1100px;margin:auto;display:grid;grid-template-rows:auto minmax(0,1fr);gap:10px}
.top{display:flex;align-items:center;gap:12px;padding:2px 3px 9px;border-bottom:1px solid #30353f;min-height:40px}
.brand{font-size:clamp(13px,2.4vw,20px);font-weight:750;letter-spacing:.09em;white-space:nowrap}.brand span{color:#657589;padding:0 2px}
.link{margin-left:auto;display:flex;align-items:center;gap:7px;white-space:nowrap;color:var(--muted);font-size:clamp(11px,1.8vw,14px)}.link.online{color:var(--green)}.link.bad{color:var(--red)}.icon{width:21px;height:21px;display:block;flex-shrink:0}.gear{display:grid;place-items:center;width:42px;height:36px;border-radius:8px;color:#a6afbd}.gear:active{background:var(--panel)}
.main{min-height:0;display:grid;grid-template-columns:minmax(0,1.35fr) minmax(82px,.6fr) minmax(0,1.15fr);align-items:center;gap:clamp(8px,2.2vw,24px);padding:4px 5px 8px}
.drive,.power,.actions{min-width:0;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:clamp(8px,2vh,16px)}
.joy{position:relative;width:min(100%,52vh,340px);aspect-ratio:1;border:1.5px solid #465262;border-radius:50%;background:radial-gradient(circle at 50% 50%,#222c39,#1b212a 72%);box-shadow:inset 0 0 24px #0003;touch-action:none;user-select:none;overflow:hidden}
.joy:before{content:"";position:absolute;inset:20%;border:1px dashed #465161;border-radius:50%}.cross{position:absolute;inset:4%;width:92%;height:92%;pointer-events:none;color:#35404e}.knob{position:absolute;left:50%;top:50%;width:41%;height:41%;border-radius:50%;background:#333e4e;border:1.5px solid #8294ac;box-shadow:0 4px 16px #0008;transform:translate(-50%,-50%);pointer-events:none;display:grid;place-items:center}.knob:after{content:"";width:65%;height:65%;background:#46566b;border-radius:50%;box-shadow:inset 0 2px 3px #ffffff12}.joy.active .knob{border-color:var(--blue)}.joy.disabled{opacity:.52}
.label{font-size:10px;letter-spacing:.19em;color:var(--muted);font-weight:650;white-space:nowrap}.power{gap:7px}.percent{font-size:clamp(24px,4.2vw,45px);line-height:1;font-weight:780;letter-spacing:-.05em}.meters{display:flex;gap:clamp(12px,3vw,30px);justify-content:center;margin-top:8px}.meter{text-align:center}.track{position:relative;width:9px;height:clamp(45px,15vh,95px);border-radius:6px;background:#252c36;overflow:hidden;margin:0 auto 6px}.track:after{content:"";position:absolute;top:50%;left:0;right:0;height:1px;background:#536173}.fill{position:absolute;left:0;right:0;background:var(--blue);top:50%;height:0;border-radius:3px}.fill.reverse{background:#d6a373}.motorlabel{font-size:10px;color:var(--muted);letter-spacing:.14em}.motorvalue{font-size:10px;color:#a7bad1;margin-top:4px;white-space:nowrap}.motorvalue::after{content:"%"}
.actions{gap:clamp(10px,2.6vh,22px)}.fire{width:min(100%,40vh,216px);aspect-ratio:1;border-radius:50%;background:#2b211f;border:1px solid #74452e;padding:8px;display:grid;place-items:center;touch-action:none}.fire-inner{width:100%;height:100%;border-radius:50%;background:var(--orange);box-shadow:inset 0 1px 0 #ffffff28,0 3px 12px #0003;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:4px}.fire b{font-size:clamp(21px,4.1vw,40px);letter-spacing:.03em;line-height:1}.fire small{font-size:clamp(8px,1.4vw,11px);font-weight:700;letter-spacing:.17em;color:#ffe2cb}.fire:active:not(:disabled) .fire-inner{transform:scale(.94);background:#bb4c1e}.fire:disabled{opacity:.57}.stop{width:min(100%,185px);height:clamp(37px,9vh,54px);border:1px solid #8a3d4b;border-radius:9px;background:#372029;color:var(--red);font-weight:800;font-size:clamp(12px,2vw,16px);letter-spacing:.1em;touch-action:none}.stop:active{background:#76313e}
.dialog{position:fixed;inset:0;display:none;place-items:center;background:#000a;padding:12px;z-index:5;touch-action:auto}.dialog.open{display:grid}.sheet{width:min(100%,440px);max-height:100%;overflow:auto;background:#1b212a;border:1px solid #3c4656;border-radius:15px;padding:17px;user-select:auto}.sheet h2{margin:0 0 14px;font-size:17px}.sheet label{display:flex;justify-content:space-between;font-size:13px;margin:12px 0 4px;color:#c3d0e1}.sheet input{width:100%;accent-color:var(--blue);touch-action:auto}.sheet p{color:var(--muted);font-size:12px;line-height:1.45;margin:12px 0}.sheet footer{display:flex;gap:8px;margin-top:12px}.sheet footer button{flex:1;background:#303b49;border-radius:8px;padding:11px;font-weight:650}.sheet footer button.save{background:#3566a6}.sheet footer button:disabled{opacity:.45}.result{min-height:16px;color:#a6c8f2;font-size:12px}
@media (orientation:portrait){.main{grid-template-columns:minmax(0,1fr) minmax(65px,.35fr);grid-template-rows:minmax(0,1.15fr) minmax(0,.8fr);gap:9px}.drive{grid-column:1;grid-row:1}.joy{width:min(100%,42vh,310px)}.power{grid-column:2;grid-row:1/3;align-self:center}.actions{grid-column:1;grid-row:2;gap:12px}.fire{width:min(100%,25vh,160px)}.stop{height:42px}.percent{font-size:30px}.top{gap:6px}.gear{width:32px}.link{gap:4px}}
@media (orientation:landscape) and (max-height:330px){.top{min-height:30px;padding-bottom:4px}.app{gap:2px}.gear{height:30px}.main{padding:0;gap:8px}.joy{width:min(100%,55vh)}.fire{width:min(100%,40vh)}.drive,.actions{gap:5px}.label{font-size:9px}.stop{min-height:32px}.power{gap:3px}.meters{margin-top:4px}}
</style>
</head>
<body>
<main class="app">
<header class="top">
  <div class="brand">ROBO <span>/</span> BILLIARDS</div>
  <div class="link" id="link" role="status" aria-live="polite"><svg class="icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"><path d="M2 8a16 16 0 0 1 20 0M5 11a11 11 0 0 1 14 0m-11 3a6 6 0 0 1 8 0m-5 3a1.5 1.5 0 0 1 2 0"/><circle cx="12" cy="20" r=".8" fill="currentColor"/></svg><span id="latency">CONNECTING</span></div>
  <button class="gear" id="settings" aria-label="Настройки"><svg class="icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="M12 8.5a3.5 3.5 0 1 0 0 7 3.5 3.5 0 0 0 0-7Z"/><path d="m9 3-.8 2.4-2.2 1.3-2.5-.5-2 3.4 1.7 1.9v2.6l-1.7 1.9 2 3.4 2.5-.5 2.2 1.3L9 22h4l.8-2.4 2.2-1.3 2.5.5 2-3.4-1.7-1.9v-2.6l1.7-1.9-2-3.4-2.5.5-2.2-1.3L13 3Z" transform="translate(1 0) scale(.96)"/></svg></button>
</header>
<section class="main">
  <div class="drive"><div id="joystick" class="joy disabled" aria-label="Джойстик управления"><svg class="cross" viewBox="0 0 100 100" fill="none" stroke="currentColor" stroke-width=".6"><path d="M50 0V100M0 50H100"/></svg><div id="knob" class="knob"></div></div><div class="label">DRIVE</div></div>
  <div class="power"><div class="label">POWER</div><div class="percent">100%</div><div class="meters"><div class="meter"><div class="track"><div class="fill" id="barL"></div></div><div class="motorlabel">L</div><div class="motorvalue" id="valueL">0</div></div><div class="meter"><div class="track"><div class="fill" id="barR"></div></div><div class="motorlabel">R</div><div class="motorvalue" id="valueR">0</div></div></div></div>
  <div class="actions"><button class="fire" id="fire" disabled aria-label="Удар"><span class="fire-inner"><b>FIRE</b><small id="fireState">OFFLINE</small></span></button><button class="stop" id="stop" aria-label="Аварийная остановка">STOP</button></div>
</section>
</main>
<div class="dialog" id="dialog" role="dialog" aria-modal="true" aria-label="Настройки управления"><div class="sheet"><h2>Настройки управления</h2><label for="trimL">Левый двигатель <strong id="labelL">100%</strong></label><input id="trimL" type="range" min="70" max="130" value="100"><label for="trimR">Правый двигатель <strong id="labelR">100%</strong></label><input id="trimR" type="range" min="70" max="130" value="100"><label for="expo">Плавность джойстика <strong id="labelExpo">1.50</strong></label><input id="expo" type="range" min="100" max="220" step="5" value="150"><p>1.00 — линейная чувствительность. Чем больше значение, тем мягче управление около центра. Моторы остановлены, пока открыто меню.</p><div class="result" id="result" role="status"></div><footer><button id="cancel">Закрыть</button><button class="save" id="save" disabled>Сохранить</button></footer></div></div>
<script>
(()=>{"use strict";
const $=id=>document.getElementById(id);
const joy=$("joystick"), knob=$("knob"), fire=$("fire"), dialog=$("dialog");
const link=$("link"), latency=$("latency"), fireState=$("fireState");
let socket=null, online=false, armed=false, phase="boot", blocked=false;
let ptr=null, x=0, y=0, settingsOpen=false, saving=false;
let seq=0, firePending=0, fireAt=0, savePending=0, saveAt=0;
let pingId=0,pingAt=0, lastState=0, reconnectTimer=0;
let config={trimL:100,trimR:100,expo:150,nvs:false};
function send(m){
  if(!socket||socket.readyState!==WebSocket.OPEN)return false;
  // Refuse to queue stale motion or a delayed shot on a congested link.
  if(socket.bufferedAmount>512){socket.close();return false}
  try{socket.send(JSON.stringify(m));return true}catch(e){return false}
}
function showLink(text,kind="") {latency.textContent=text;link.className="link"+(kind?" "+kind:"")}
function usable(){return online&&armed&&phase==="ready"&&!settingsOpen&&!firePending}
function updateControls(){
  const ok=usable();joy.classList.toggle("disabled",!ok);fire.disabled=!ok;
  fireState.textContent=!online?"OFFLINE":phase==="fault"?"FAULT":firePending||phase==="fire"?"FIRING":phase==="return"||phase==="cooldown"?"RETURNING":phase==="boot"?"WAIT":armed?"READY":"WAIT";
  $("save").disabled=!online||!config.nvs||saving||phase!=="ready";
}
function meter(bar,value,n){
  const pct=Math.max(-100,Math.min(100,Math.round(Number(n||0)*100/255)));
  $(bar).style.top=(pct>=0?50-pct/2:50)+"%";
  $(bar).style.height=Math.abs(pct)/2+"%";$(bar).classList.toggle("reverse",pct<0);
  $(value).textContent=(pct>0?"+":"")+pct;
}
function resetStick(){
  const old=ptr;ptr=null;x=y=0;joy.classList.remove("active");knob.style.transform="translate(-50%,-50%)";
  if(old!==null&&joy.hasPointerCapture(old))joy.releasePointerCapture(old);
}
function drive(){return send({cmd:"drive",x:ptr===null?0:x,y:ptr===null?0:y})}
function release(){resetStick();if(online)drive()}
function stop(){resetStick();if(online)send({cmd:"stop"});armed=false;updateControls()}
function lose(){online=false;armed=false;phase="boot";firePending=savePending=0;saving=false;pingId=0;resetStick();meter("barL","valueL",0);meter("barR","valueR",0);showLink(blocked?"BUSY":"RECONNECTING","bad");updateControls()}
function connect(){
  if(reconnectTimer){clearTimeout(reconnectTimer);reconnectTimer=0}
  blocked=false;showLink("CONNECTING");
  const s=new WebSocket((location.protocol==="https:"?"wss:":"ws:")+"//"+location.hostname+":81/");socket=s;
  s.onopen=()=>{if(socket!==s)return;lastState=performance.now();showLink("SYNC");send({cmd:"sync"})};
  s.onerror=()=>{if(socket===s)s.close()};
  s.onclose=()=>{if(socket!==s)return;lose();reconnectTimer=setTimeout(connect,blocked?1500:450)};
  s.onmessage=e=>{
    if(socket!==s)return;let m;try{m=JSON.parse(e.data)}catch{return}
    if(m.type==="busy"){blocked=true;showLink("BUSY","bad");return}
    if(m.type==="state"){
      lastState=performance.now();const first=!online;online=true;armed=!!m.armed;phase=m.shot;
      if(!armed||phase!=="ready"||settingsOpen)resetStick();
      config={trimL:m.trimL,trimR:m.trimR,expo:m.expo,nvs:!!m.nvs};
      if(first){showLink("LINK","online");if(settingsOpen)loadSettings();drive();ping()}
      if(m.shot==="fault")showLink("PWM FAULT","bad");
      meter("barL","valueL",m.l);meter("barR","valueR",m.r);updateControls();
    }else if(m.type==="pong"&&m.seq===pingId){
      const ms=Math.round(performance.now()-pingAt);pingId=0;if(phase!=="fault")showLink(ms+" ms",ms>150?"bad":"online");
    }else if(m.type==="fireAck"&&m.seq===firePending){
      firePending=0;if(m.ok){armed=false;phase="fire";resetStick();if(navigator.vibrate)navigator.vibrate(12)}updateControls();
    }else if(m.type==="saved"&&m.seq===savePending){
      savePending=0;saving=false;$("result").textContent=m.ok?"Сохранено в памяти робота.":"Не удалось сохранить. Проверьте связь и состояние робота.";updateControls();
    }
  };
}
function ping(){if(!online||pingId)return;pingId=++seq;pingAt=performance.now();if(!send({cmd:"ping",seq:pingId}))pingId=0}
function position(e){
  const r=joy.getBoundingClientRect(),radius=r.width*.285;
  let dx=e.clientX-r.left-r.width/2,dy=e.clientY-r.top-r.height/2;
  const d=Math.hypot(dx,dy);if(d>radius){dx*=radius/d;dy*=radius/d}
  x=Math.round(dx/radius*1000);y=Math.round(-dy/radius*1000);
  knob.style.transform=`translate(calc(-50% + ${dx}px),calc(-50% + ${dy}px))`;
}
joy.addEventListener("pointerdown",e=>{if(!usable()||ptr!==null||e.button!==0)return;e.preventDefault();ptr=e.pointerId;joy.setPointerCapture(ptr);joy.classList.add("active");position(e);drive()});
joy.addEventListener("pointermove",e=>{if(e.pointerId===ptr){e.preventDefault();position(e)}});
for(const ev of ["pointerup","pointercancel","lostpointercapture"])joy.addEventListener(ev,e=>{if(e.pointerId===ptr)release()});
function triggerFire(){
  if(!usable())return;resetStick();firePending=++seq;fireAt=performance.now();
  // FIRE is its own stop-and-strike command; no extra round trip.
  if(!send({cmd:"fire",seq:firePending}))firePending=0;
  updateControls();
}
fire.addEventListener("pointerdown",e=>{if(e.button!==0)return;e.preventDefault();triggerFire()});
fire.addEventListener("click",e=>{if(e.detail===0)triggerFire()});
$("stop").addEventListener("pointerdown",e=>{if(e.button!==0)return;e.preventDefault();stop()});
$("stop").addEventListener("click",e=>{if(e.detail===0)stop()});
window.addEventListener("blur",stop);window.addEventListener("pagehide",stop);
document.addEventListener("visibilitychange",()=>{if(document.hidden)stop()});
window.addEventListener("resize",release);
// Fixed-rate drive frames: stationary finger is not interpreted as loss of link.
setInterval(()=>{if(online)drive()},20);
setInterval(()=>{
  const now=performance.now();
  if(socket&&socket.readyState===WebSocket.OPEN){
    if(now-lastState>1100||(firePending&&now-fireAt>700)||(pingId&&now-pingAt>1200)){socket.close();return}
    if(savePending&&now-saveAt>1800){savePending=0;saving=false;$("result").textContent="Нет подтверждения сохранения.";updateControls()}
    ping();
  }
},500);
function labels(){ $("labelL").textContent=$("trimL").value+"%";$("labelR").textContent=$("trimR").value+"%";$("labelExpo").textContent=(Number($("expo").value)/100).toFixed(2) }
function loadSettings(){for(const id of ["trimL","trimR","expo"])$(id).value=config[id];labels();$("result").textContent=config.nvs?"":"Память настроек недоступна."}
for(const id of ["trimL","trimR","expo"])$(id).addEventListener("input",labels);
$("settings").onclick=()=>{stop();settingsOpen=true;loadSettings();dialog.classList.add("open");updateControls()};
$("cancel").onclick=()=>{settingsOpen=false;dialog.classList.remove("open");release();updateControls()};
$("save").onclick=()=>{if(!online||saving)return;saving=true;savePending=++seq;saveAt=performance.now();$("result").textContent="Сохранение…";if(!send({cmd:"settings",seq:savePending,trimL:Number($("trimL").value),trimR:Number($("trimR").value),expo:Number($("expo").value)})){saving=false;savePending=0;$("result").textContent="Нет связи."}updateControls()};
connect();
})();
</script>
</body>
</html>
)ROBOHTML";

// ==================== PROTOCOL =====================
void onWebSocketEvent(uint8_t client, WStype_t type, uint8_t* payload, size_t length) {
  const uint32_t now = millis();
  if (type == WStype_CONNECTED) {
    if (owner >= 0 && owner != client) {
      ws.sendTXT(client, "{\"type\":\"busy\"}");
      ws.disconnect(client); return;
    }
    owner = client; lastOwnerPacket = lastDrivePacket = now;
    safetyStop(now); sendState(); return;
  }
  if (type == WStype_DISCONNECTED || type == WStype_ERROR) {
    if (owner == client) { owner = -1; safetyStop(now); }
    return;
  }
  if (owner != client || type != WStype_TEXT || length > 256) return;
  JsonDocument d;
  if (deserializeJson(d, payload, length)) return;
  const char* cmd = d["cmd"] | "";
  if (!strcmp(cmd, "drive")) {
    if (!d["x"].is<int>() || !d["y"].is<int>()) return;
    const int x = constrain(d["x"].as<int>(), -1000, 1000);
    const int y = constrain(d["y"].as<int>(), -1000, 1000);
    lastOwnerPacket = lastDrivePacket = now;
    if (!hardwareOK || shot != READY) return;
    if (!armed) {
      if (x != 0 || y != 0) return; // A neutral frame must precede any new motion.
      armed = true; sendState();
    }
    setDrive(x,y);
  } else if (!strcmp(cmd,"fire")) {
    lastOwnerPacket = now;
    const bool accepted = startShot(now);
    sendReply(client,"fireAck",d["seq"] | 0,accepted); sendState();
  } else if (!strcmp(cmd,"stop")) {
    lastOwnerPacket = now; safetyStop(now); sendState();
  } else if (!strcmp(cmd,"ping")) {
    lastOwnerPacket = now;
    JsonDocument pong; pong["type"] = "pong"; pong["seq"] = d["seq"] | 0;
    String out; serializeJson(pong,out); ws.sendTXT(client,out);
  } else if (!strcmp(cmd,"sync")) {
    lastOwnerPacket = now; sendState();
  } else if (!strcmp(cmd,"settings")) {
    lastOwnerPacket = now;
    bool ok = false;
    if (prefsOK && shot == READY && !pwmL && !pwmR && !targetL && !targetR &&
        d["trimL"].is<int>() && d["trimR"].is<int>() && d["expo"].is<int>()) {
      const int l = constrain(d["trimL"].as<int>(),70,130);
      const int r = constrain(d["trimR"].as<int>(),70,130);
      const int e = constrain(d["expo"].as<int>(),100,220);
      // Single packed value: one NVS update, only when explicitly saved.
      const uint32_t packed = ((uint32_t)e << 16) | ((uint32_t)r << 8) | (uint32_t)l;
      ok = prefs.putUInt("cal",packed) == sizeof(uint32_t);
      if (ok) { trimL=l; trimR=r; expo=e; }
    }
    sendReply(client,"saved",d["seq"] | 0,ok); sendState();
  }
}
void setup() {
  // GPIO20/21 are UART0 motor outputs: do not call Serial.begin().
  // The teacher initializes the four motor channels before the servo channels.
  attachPWM(PIN_L_FWD, CH_L_FWD, MOTOR_FREQ, MOTOR_BITS);
  attachPWM(PIN_L_REV, CH_L_REV, MOTOR_FREQ, MOTOR_BITS);
  attachPWM(PIN_R_FWD, CH_R_FWD, MOTOR_FREQ, MOTOR_BITS);
  attachPWM(PIN_R_REV, CH_R_REV, MOTOR_FREQ, MOTOR_BITS);
  stopMotors();
  attachPWM(PIN_SERVO1, CH_SERVO1, SERVO_FREQ, SERVO_BITS);
  attachPWM(PIN_SERVO2, CH_SERVO2, SERVO_FREQ, SERVO_BITS);
  hardwareOK = (pwmMask == 0x3F && lastPwmError == 0);
  stopMotors();
  if (hardwareOK) servoAngle(SERVO_REST_ANGLE);
  shotSince = millis();
  prefsOK = prefs.begin("robo-v2",false);
  if (prefsOK) {
    const uint32_t initial = ((uint32_t)DEFAULT_EXPO << 16) | ((uint32_t)DEFAULT_TRIM << 8) | DEFAULT_TRIM;
    const uint32_t v = prefs.getUInt("cal",initial);
    trimL=constrain((int)(v&255),70,130); trimR=constrain((int)((v>>8)&255),70,130); expo=constrain((int)(v>>16),100,220);
  }
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(AP_SSID,AP_PASSWORD,AP_CHANNEL,0,4);
  server.on("/",HTTP_GET,[]{server.sendHeader("Cache-Control","no-store");server.send_P(200,"text/html; charset=utf-8",HTML_PAGE);});
  server.on("/diag",HTTP_GET,[]{
    JsonDocument d;
    d["version"]="5"; d["hardwareOK"]=hardwareOK; d["pwmMask"]=pwmMask;
    d["arduinoCoreMajor"]=ESP_ARDUINO_VERSION_MAJOR;
    d["lastPwmError"]=lastPwmError;
    d["servoHz"]=readPWMFreq(CH_SERVO1);
    d["motorLHz"]=readPWMFreq(CH_L_FWD);
    d["motorRHz"]=readPWMFreq(CH_R_FWD);
    d["shot"]=phaseName(); d["pwmL"]=pwmL; d["pwmR"]=pwmR;
    d["targetL"]=targetL; d["targetR"]=targetR;
    d["lastNonzeroL"]=lastNonzeroL; d["lastNonzeroR"]=lastNonzeroR;
    d["lastDriveX"]=lastDriveX; d["lastDriveY"]=lastDriveY;
    d["trimL"]=trimL; d["trimR"]=trimR; d["expo"]=expo;
    JsonArray peaks=d["peakCommandByMotorGPIO"].to<JsonArray>();
    for (int i=0;i<4;i++) peaks.add(peakDrive[i]); // GPIO 21,20,10,9; reset on reboot.
    JsonArray a=d["duties"].to<JsonArray>();
    JsonArray pins=d["gpioByChannel"].to<JsonArray>();
    JsonArray freqs=d["freqByChannel"].to<JsonArray>();
    for(uint8_t ch=0;ch<6;++ch) {
      pins.add(pwmPins[ch]);
      a.add((pwmMask&(1U<<ch)) ? (int)readPWM(ch) : -1);
      freqs.add((pwmMask&(1U<<ch)) ? (int)readPWMFreq(ch) : -1);
    }
    String out; serializeJson(d,out); server.sendHeader("Cache-Control","no-store"); server.send(200,"application/json",out);
  });
  server.onNotFound([](){server.send(404,"text/plain","Not found");});
  server.begin(); ws.begin(); ws.onEvent(onWebSocketEvent);
}
void loop() {
  ws.loop(); server.handleClient();
  const uint32_t now=millis();
  if (owner>=0 && now-lastDrivePacket>MOTOR_TIMEOUT_MS && (armed || shot==FORWARD || pwmL || pwmR)) {
    safetyStop(now); sendState();
  }
  if (owner>=0 && now-lastOwnerPacket>OWNER_TIMEOUT_MS) {
    const uint8_t expired=(uint8_t)owner; owner=-1; safetyStop(now); ws.disconnect(expired);
  }
  if (hardwareOK && lastPwmError != 0) {
    hardwareOK = false; armed = false; stopMotors();
    servoAngle(SERVO_REST_ANGLE); sendState();
  }
  updateShot(now); updateMotors(now);
  if (owner>=0 && now-lastTelemetry>=TELEMETRY_MS) {lastTelemetry=now;sendState();}
}
