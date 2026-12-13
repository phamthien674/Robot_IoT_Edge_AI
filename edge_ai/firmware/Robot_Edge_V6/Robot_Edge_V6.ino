/*
  ESP32-S3 + MKE-M18 I2C + 2 GA25-370 12V 280 RPM
  Based on ESP32_MKE_M18_WiFi_Controller_CAR(1).ino.
  STA only: connects directly to Windows Mobile Hotspot (no robot SoftAP).
  Built-in web GUI at / (laptop only), hold-to-run with separate POST endpoints.
  Control from laptop: http://<ESP32 DHCP IP>/F? /S? /B? /L? /R?
  Additional endpoints: /ENC (read-only JSON); /ZERO (idle only).
  Telemetry goes to laptop hotspot gateway:8765/api/raw.
  Movement and ZERO restricted to the laptop IP; private bench use only.
  For private bench use only. Keep existing credentials private.
  Board: ESP32S3 Dev Module (check the actual board pinout).
  Library: https://github.com/Khuuxuanngoc/MKE_I2C_MotorDriver_lib
  Each click runs at most 550 ms; repeated identical commands refresh timeout.
  Keep wheels lifted for first tests. Use independent physical motor power cut.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <MKE_I2C_MotorDriver.h>
#include <math.h>
#include <HTTPClient.h>
#include "edge_model.h"
#include "edge_features.h"
#include "edge_config.h"
#include "secrets.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <cstring>
#include <esp_system.h>
#include "robot_gui.h"

// ===== Network: STA only, Windows Mobile Hotspot =====
static const char *HOTSPOT_SSID = EDGE_HOTSPOT_SSID;
static const char *HOTSPOT_PASSWORD = EDGE_HOTSPOT_PASSWORD; // change locally if hotspot password changes
// Windows Mobile Hotspot normally gives the laptop hotspot IP as DHCP gateway.
// Leave empty for automatic gateway; set to verified laptop hotspot IP if needed.
static const char *HOTSPOT_HOST_OVERRIDE = EDGE_HOST_OVERRIDE;
static const IPAddress ZERO_IP(0, 0, 0, 0);

// Gateway is normally the laptop's hotspot IP, not the ESP32 IP.
static IPAddress laptopHost() {
  if (WiFi.status() != WL_CONNECTED || WiFi.localIP() == ZERO_IP) return ZERO_IP;
  IPAddress host = WiFi.gatewayIP();
  if (HOTSPOT_HOST_OVERRIDE[0] != '\0' && !host.fromString(HOTSPOT_HOST_OVERRIDE)) return ZERO_IP;
  if (host == WiFi.localIP()) return ZERO_IP;
  return host;
}
static bool isLaptopClient(const IPAddress &peer) {
  IPAddress host = laptopHost();
  return host != ZERO_IP && peer == host;
}

// ===== Hardware: ESP32-S3, edit to match YOUR wiring =====
constexpr int SDA_GPIO = 8;
constexpr int SCL_GPIO = 9;
constexpr uint8_t MOTOR_DRIVER_I2C_ADDR = 0x40;
constexpr int ESTOP_GPIO = 10; // optional NO switch between GPIO10 and GND
constexpr int ENC_A_LEFT = 4, ENC_B_LEFT = 5;
constexpr int ENC_A_RIGHT = 6, ENC_B_RIGHT = 7;

// ===== Wheel calibration: x4 counts per OUTPUT wheel revolution =====
// 937.2 is a theoretical starting value (11 * 21.3 * 4), NOT measured.
// Lift robot, /ZERO, turn each wheel forward exactly 10 revolutions,
// /ENC: use abs(ticks_left)/10 and abs(ticks_right)/10 respectively.
// Edit separately; re-upload. Do not reuse CPR from x1 or x2 counting.
constexpr float CPR_LEFT = 937.2f;
constexpr float CPR_RIGHT = 937.2f;
// For forward manual rotation, raw ticks should be positive after applying sign.
// If not, change corresponding sign to -1. Speed PI uses magnitude, so these
// signs affect signed telemetry only; physical direction uses REVERSE_MOTOR.
constexpr int ENCODER_SIGN_LEFT = 1;
constexpr int ENCODER_SIGN_RIGHT = 1;

// ===== Motor bench settings =====
constexpr uint8_t MOTOR_PWM = 70; // original starting/feedforward PWM
constexpr uint8_t PWM_MAX = 120; // conservative output limit (0..255)
constexpr float TARGET_RPM = 50.0f; // change after bench validation
constexpr uint32_t SOFT_TIMEOUT_MS = 550;
constexpr uint32_t DRIVER_RUN_MS = 200; // refresh short hardware-timed command
constexpr uint32_t CONTROL_MS = 50;
constexpr uint32_t ENCODER_TIMEOUT_MS = 300;
constexpr uint32_t REVERSE_PAUSE_MS = 120;
constexpr bool REVERSE_MOTOR_A = false; // left, retained
constexpr bool REVERSE_MOTOR_B = true;  // right, retained
// PI gains: PWM/RPM and PWM/(RPM*s). Initial guesses; tune experimentally.
constexpr float KP_LEFT = 0.7f, KI_LEFT = 1.0f;
constexpr float KP_RIGHT = 0.7f, KI_RIGHT = 1.0f;
static_assert(CPR_LEFT > 0 && CPR_RIGHT > 0, "CPR must be positive");
static_assert(TARGET_RPM > 0 && TARGET_RPM <= 70, "Bench target must be 0..70 RPM");
static_assert((ENCODER_SIGN_LEFT == 1 || ENCODER_SIGN_LEFT == -1) &&
              (ENCODER_SIGN_RIGHT == 1 || ENCODER_SIGN_RIGHT == -1), "Encoder sign must be +/-1");

WebServer server(80);
MKE_I2C_MotorDriver motors;
bool driverReady = false, networkReady = false;
bool moving = false, estopLatched = false, waitingDirection = false;
uint32_t lastMoveMs = 0, lastControlMs = 0, lastReportMs = 0;
uint32_t lastStopMs = 0, lastPulseL = 0, lastPulseR = 0;
char activeCmd = 'S';
uint32_t guiEpoch = 1; // invalidate outstanding GUI movement requests after every stop
const char *statusText = "BOOT";
bool forwardL = true, forwardR = true;

// ===== Encoder quadrature x4, concurrent interrupt-safe counters =====
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t rawL = 0, rawR = 0;
volatile uint32_t invalidL = 0, invalidR = 0;
volatile uint8_t prevABL = 0, prevABR = 0;
// DRAM table: avoid flash table access in ISR.
DRAM_ATTR static const int8_t QUAD[16] = {
   0, -1,  1,  0,  1,  0,  0, -1,
  -1,  0,  0,  1,  0,  1, -1,  0
};
void IRAM_ATTR encoderLeftISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  uint8_t ab = (digitalRead(ENC_A_LEFT) << 1) | digitalRead(ENC_B_LEFT);
  if ((prevABL ^ ab) == 3) ++invalidL;
  rawL += QUAD[(prevABL << 2) | ab];
  prevABL = ab;
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void IRAM_ATTR encoderRightISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  uint8_t ab = (digitalRead(ENC_A_RIGHT) << 1) | digitalRead(ENC_B_RIGHT);
  if ((prevABR ^ ab) == 3) ++invalidR;
  rawR += QUAD[(prevABR << 2) | ab];
  prevABR = ab;
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void readCounts(uint32_t &l, uint32_t &r, uint32_t &badL, uint32_t &badR) {
  portENTER_CRITICAL(&encoderMux);
  l = rawL; r = rawR; badL = invalidL; badR = invalidR;
  portEXIT_CRITICAL(&encoderMux);
}
uint32_t previousL = 0, previousR = 0, zeroL = 0, zeroR = 0;
float rpmL = 0, rpmR = 0; // signed, filtered
float integralL = 0, integralR = 0;
uint8_t pwmL = 0, pwmR = 0;

bool i2cConnected() {
  Wire.beginTransmission(MOTOR_DRIVER_I2C_ADDR);
  return Wire.endTransmission() == 0;
}

void stopMotors() {
  ++guiEpoch;
  if (driverReady) motors.stopAll();
  moving = false;
  waitingDirection = false;
  activeCmd = 'S';
  pwmL = pwmR = 0;
  integralL = integralR = 0;
  lastStopMs = millis();
}

void setMotorA(bool forward, uint8_t pwm, uint32_t duration) {
  bool cw = forward != REVERSE_MOTOR_A;
  if (cw) motors.motorA_CW(pwm, duration);
  else    motors.motorA_CCW(pwm, duration);
}
void setMotorB(bool forward, uint8_t pwm, uint32_t duration) {
  bool cw = forward != REVERSE_MOTOR_B;
  if (cw) motors.motorB_CW(pwm, duration);
  else    motors.motorB_CCW(pwm, duration);
}

// ===== Independent speed PI controllers with feedforward + anti-windup =====
uint8_t speedPI(float measured, float kp, float ki, float &integral, float dt) {
  float error = TARGET_RPM - fabsf(measured);
  float candidate = constrain(integral + ki * error * dt, -float(MOTOR_PWM), float(PWM_MAX));
  float proposed = MOTOR_PWM + kp * error + candidate;
  // Do not integrate further into saturation; allow unwinding.
  if ((proposed >= 0 && proposed <= PWM_MAX) ||
      (proposed > PWM_MAX && error < 0) || (proposed < 0 && error > 0)) {
    integral = candidate;
  }
  return uint8_t(lroundf(constrain(MOTOR_PWM + kp * error + integral, 0.0f, float(PWM_MAX))));
}

void applyOutputs() {
  if (!moving || waitingDirection || estopLatched) return;
  uint32_t elapsed = millis() - lastMoveMs;
  if (elapsed >= SOFT_TIMEOUT_MS) {
    stopMotors(); statusText = "TIMEOUT"; return;
  }
  if (!i2cConnected()) {
    stopMotors(); driverReady = false; statusText = "I2C_FAULT"; return;
  }
  // Do not let refreshing hardware timer extend the original command window.
  uint32_t remaining = SOFT_TIMEOUT_MS - elapsed;
  uint32_t duration = remaining < DRIVER_RUN_MS ? remaining : DRIVER_RUN_MS;
  setMotorA(forwardL, pwmL, duration);
  setMotorB(forwardR, pwmR, duration);
}

void controlTick() {
  uint32_t now = millis();
  uint32_t elapsed = now - lastControlMs;
  if (elapsed < CONTROL_MS) return;
  lastControlMs = now;
  float dt = elapsed / 1000.0f;
  uint32_t l, r, badL, badR;
  readCounts(l, r, badL, badR);
  int32_t dl = int32_t(l - previousL), dr = int32_t(r - previousR);
  previousL = l; previousR = r;
  float instantL = float(dl) * ENCODER_SIGN_LEFT * 60.0f / (CPR_LEFT * dt);
  float instantR = float(dr) * ENCODER_SIGN_RIGHT * 60.0f / (CPR_RIGHT * dt);
  // First-order low-pass, time-aware; ~50 ms time constant.
  float alpha = dt / (0.05f + dt);
  rpmL += alpha * (instantL - rpmL);
  rpmR += alpha * (instantR - rpmR);
  if (!moving || waitingDirection) return;
  if (dl != 0) lastPulseL = now;
  if (dr != 0) lastPulseR = now;
  if (now - lastPulseL >= ENCODER_TIMEOUT_MS || now - lastPulseR >= ENCODER_TIMEOUT_MS) {
    stopMotors(); statusText = "ENCODER_NO_PULSE"; return;
  }
  // If loop was delayed too far, do not resume an expired motor burst.
  if (elapsed > DRIVER_RUN_MS) {
    stopMotors(); statusText = "CONTROL_DELAY"; return;
  }
  pwmL = speedPI(rpmL, KP_LEFT, KI_LEFT, integralL, dt);
  pwmR = speedPI(rpmR, KP_RIGHT, KI_RIGHT, integralR, dt);
  applyOutputs();
}

void response(const String &s, int statusCode = 200) {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.send(statusCode, "text/plain; charset=utf-8", s);
}

void receiveCommand(char cmd) {
  Serial.printf("HTTP GET /%c? from %s\n", cmd, server.client().remoteIP().toString().c_str());
  if (cmd == 'S') {
    stopMotors(); statusText = estopLatched ? "E_STOP" : "STOP";
    response("STOP"); return;
  }
  if (server.client().localIP() != WiFi.localIP() || !isLaptopClient(server.client().remoteIP())) {
    response("ERROR: movement commands require laptop hotspot host", 403); return;
  }
  if (!driverReady || !networkReady) {
    response("ERROR: driver or network not ready", 503); return;
  }
  if (estopLatched || digitalRead(ESTOP_GPIO) == LOW) {
    estopLatched = true; stopMotors(); statusText = "E_STOP";
    response("ERROR: E-STOP latched. Release switch and restart ESP32", 423); return;
  }
  if (cmd != 'F' && cmd != 'B' && cmd != 'L' && cmd != 'R') {
    response("ERROR: Invalid direction", 400); return;
  }
  // Same command refreshes watchdog without restarting PI.
  if (moving && activeCmd == cmd && millis() - lastMoveMs < SOFT_TIMEOUT_MS) {
    lastMoveMs = millis(); response(String("OK ") + cmd); return;
  }
  bool wasMoving = moving;
  if (wasMoving) stopMotors();
  forwardL = (cmd == 'F' || cmd == 'R');
  forwardR = (cmd == 'F' || cmd == 'L');
  activeCmd = cmd;
  lastMoveMs = millis();
  moving = true;
  waitingDirection = wasMoving || (lastMoveMs - lastStopMs < REVERSE_PAUSE_MS);
  statusText = waitingDirection ? "DIRECTION_PAUSE" : "RUN";
  lastPulseL = lastPulseR = millis();
  integralL = integralR = 0;
  pwmL = pwmR = MOTOR_PWM;
  if (!waitingDirection) applyOutputs();
  if (!moving) { response("ERROR: motor start failed", 503); return; }
  response(String("OK ") + cmd);
}

// ===== New monitoring endpoints; five original endpoints unchanged =====
void encoderStatus() {
  uint32_t l, r, badL, badR; readCounts(l, r, badL, badR);
  long ticksL = long(int32_t(l - zeroL));
  long ticksR = long(int32_t(r - zeroR));
  char json[640];
  snprintf(json, sizeof(json),
    "{\"ticks_left\":%ld,\"ticks_right\":%ld,\"cpr_left\":%.3f,\"cpr_right\":%.3f,"
    "\"rpm_left\":%.2f,\"rpm_right\":%.2f,\"target_left\":%.2f,\"target_right\":%.2f,"
    "\"pwm_left\":%u,\"pwm_right\":%u,\"invalid_left\":%lu,\"invalid_right\":%lu,"
    "\"moving\":%s,\"state\":\"%s\",\"gui_epoch\":%lu,"
    "\"driver_ready\":%s,\"network_ready\":%s,\"estop_latched\":%s}",
    ticksL, ticksR, CPR_LEFT, CPR_RIGHT, rpmL, rpmR,
    moving && !waitingDirection ? (forwardL ? TARGET_RPM : -TARGET_RPM) : 0.0f,
    moving && !waitingDirection ? (forwardR ? TARGET_RPM : -TARGET_RPM) : 0.0f,
    unsigned(pwmL), unsigned(pwmR), (unsigned long)badL, (unsigned long)badR,
    moving ? "true" : "false", statusText, (unsigned long)guiEpoch,
    driverReady ? "true" : "false", networkReady ? "true" : "false",
    estopLatched ? "true" : "false");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// ===== Built-in laptop-only controller; no external assets =====
// GUI_HTML is defined in robot_gui.h to avoid Arduino auto-prototype generation inside JavaScript.


static bool guiClientAllowed() {
  return networkReady && server.client().localIP() == WiFi.localIP() &&
         isLaptopClient(server.client().remoteIP());
}
static bool guiPostAllowed() {
  if (!guiClientAllowed() || server.header("X-Robot-GUI") != "1") {
    response("ERROR: GUI requires laptop and same-origin request", 403);
    return false;
  }
  return true;
}
static void guiMove() {
  if (!guiPostAllowed()) return;
  String cmd = server.arg("cmd"), phase = server.arg("phase");
  if (server.arg("epoch") != String(guiEpoch)) {
    response("ERROR: stale GUI command; release and press again", 409); return;
  }
  if (cmd.length() != 1 || strchr("FBLR", cmd[0]) == nullptr) {
    response("ERROR: invalid direction", 400); return;
  }
  if (phase == "hold") {
    // A renewal can NEVER restart a stopped motor after a fault or timeout.
    if (!moving || activeCmd != cmd[0] || millis() - lastMoveMs >= SOFT_TIMEOUT_MS) {
      if (moving && millis() - lastMoveMs >= SOFT_TIMEOUT_MS) {
        stopMotors(); statusText = "TIMEOUT";
      }
      response("ERROR: movement expired/stopped; release and press again", 409); return;
    }
  } else if (phase == "start") {
    if (moving) { response("ERROR: release previous movement first", 409); return; }
  } else { response("ERROR: invalid phase", 400); return; }
  receiveCommand(cmd[0]); // original permissions, PI, driver checks, E-STOP and watchdog
}
static void guiStop() {
  if (!guiPostAllowed()) return;
  receiveCommand('S');
}
static void guiPage() {
  if (!guiClientAllowed()) { response("ERROR: open from laptop hotspot host", 403); return; }
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", GUI_HTML);
}

// ===== Added: left motor MPU6500 acquisition / telemetry =====
// Only the motor MPU at 0x68 is read.
// Use only on a trusted private hotspot. Edit token locally; never share it.
// Telemetry URL is constructed from the connected hotspot gateway for every window.
static const char *IOT_TOKEN = EDGE_IOT_TOKEN;
constexpr uint8_t VIB_ADDR = 0x68;
constexpr char VIB_AXIS = 'z'; // provisional; keep fixed during dataset collection
constexpr unsigned VIB_N = 400;
constexpr unsigned VIB_HOP = 200; // 50% overlap, nominal 1 s update
static_assert(VIB_N == 2 * VIB_HOP, "Expected half-window hop");
constexpr uint32_t VIB_MAX_QUEUE_AGE_MS = 900;
constexpr float VIB_SCALE = 9.80665f / 8192.0f; // +/-4 g
static_assert(VIB_AXIS == 'x' || VIB_AXIS == 'y' || VIB_AXIS == 'z', "Invalid axis");
struct VibWindow {
  float samples[VIB_N];
  uint32_t seq;
  uint32_t spanMs;
  uint32_t endMs;
  float rpmLeft, rpmRight;
  float features[3];
  double confidence;
  uint32_t featureUs, inferenceUs;
  int prediction;
};
static QueueHandle_t vibQueue = nullptr, edgeQueue = nullptr;
static uint32_t edgeStartL=0, edgeStartR=0, edgeMidL=0, edgeMidR=0;
static VibWindow vibWindow;
static bool vibReady = false, vibClippedFirst = false, vibClippedSecond = false;
static unsigned vibIndex = 0;
static uint32_t vibSeq = 0, vibStartMs = 0, vibMidMs = 0, vibLastPoll = 0, vibLastData = 0;
static uint32_t vibBootId = 0;

// All I2C accesses stay in setup/loop, alongside the motor driver.
static bool vibWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(VIB_ADDR);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
static bool vibRead(uint8_t reg, uint8_t *data, uint8_t len) {
  Wire.beginTransmission(VIB_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(VIB_ADDR, len) != len) return false;
  for (unsigned i = 0; i < len; ++i) data[i] = uint8_t(Wire.read());
  return true;
}
static bool vibInit() {
  uint8_t id = 0;
  if (!vibRead(0x75, &id, 1) || id != 0x70) return false;
  // Reset only the vibration MPU; configure nominal 1 kHz / (1+4).
  if (!vibWrite(0x6B, 0x80)) return false;
  delay(100);
  if (!vibWrite(0x6B, 0x01) || !vibWrite(0x6C, 0x00)) return false;
  delay(100);
  if (!vibWrite(0x1A, 0x43) || !vibWrite(0x1B, 0x00) ||
      !vibWrite(0x19, 4) || !vibWrite(0x1C, 0x08) ||
      !vibWrite(0x1D, 0x03)) return false; // accel DLPF 41 Hz
  delay(100);
  // FIFO stop-on-full; accel XYZ only, six bytes per frame.
  if (!vibWrite(0x23, 0) || !vibWrite(0x6A, 0) || !vibWrite(0x6A, 0x04) ||
      !vibWrite(0x38, 0x10)) return false;
  uint8_t status;
  if (!vibRead(0x3A, &status, 1)) return false;
  return vibWrite(0x6A, 0x40) && vibWrite(0x23, 0x08);
}


// Edge inference is independent of Wi-Fi and never accesses Wire or motor control.
static void edgeTask(void *) {
  VibWindow item;
  for (;;) {
    if (xQueueReceive(edgeQueue, &item, portMAX_DELAY) != pdTRUE) continue;
    uint32_t start=micros();
    edgeFeatures(item.samples,item.features);
    item.featureUs=micros()-start;
    double probs[3]; start=micros();
    item.prediction=edgePredict(item.features,probs);
    item.inferenceUs=micros()-start;
    item.confidence=probs[item.prediction];
    Serial.printf("EDGE #%lu %s rms=%.6f peak=%.6f hz=%.2f rpmL=%.2f DSP=%luus ML=%luus\n",
      (unsigned long)item.seq,EDGE_LABELS[item.prediction],item.features[0],item.features[1],item.features[2],
      item.rpmLeft,(unsigned long)item.featureUs,(unsigned long)item.inferenceUs);
    if (vibQueue) xQueueOverwrite(vibQueue,&item);
  }
}
// Network worker never touches Wire, driver, or motor-control variables.
static void vibSendTask(void *) {
  VibWindow item;
  for (;;) {
    if (xQueueReceive(vibQueue, &item, portMAX_DELAY) != pdTRUE) continue;
    if (millis() - item.endMs > VIB_MAX_QUEUE_AGE_MS) {
      Serial.printf("VIB DROP #%lu: expired queued window\n", (unsigned long)item.seq);
      continue;
    }
    if (WiFi.status() != WL_CONNECTED || WiFi.localIP() == ZERO_IP) {
      Serial.printf("VIB DROP #%lu: laptop hotspot not connected\n", (unsigned long)item.seq);
      continue;
    }
    IPAddress host = laptopHost();
    if (host == ZERO_IP) {
      Serial.println("VIB DROP: invalid laptop host or gateway");
      continue;
    }
    String iotURL = String("http://") + host.toString() + (EDGE_SEND_RAW ? ":8765/api/raw" : ":8765/api/edge");
    String body;
    if (!body.reserve(6500)) { Serial.println("VIB DROP: memory"); continue; }
    body = "{\"motor\":\"left\",\"axis\":\"";
    body += VIB_AXIS;
    body += "\",\"sampling_hz\":200,\"amplitude_unit\":\"m/s2\",\"hop_samples\":200,\"boot_id\":";
    body += String(vibBootId);
    body += ",\"window_seq\":"; body += String(item.seq);
    body += ",\"span_ms\":"; body += String(item.spanMs);
    body += ",\"end_uptime_ms\":"; body += String(item.endMs);
    body += ",\"rpm_left\":"; body += String(item.rpmLeft,6);
    body += ",\"rpm_right\":"; body += String(item.rpmRight,6);
    body += ",\"edge\":{\"model_id\":\""; body += EDGE_MODEL_ID;
    body += "\",\"prediction\":\""; body += EDGE_LABELS[item.prediction];
    body += "\",\"confidence\":"; body += String(item.confidence,8);
    body += ",\"rms\":"; body += String(item.features[0],8);
    body += ",\"peak\":"; body += String(item.features[1],8);
    body += ",\"dominant_hz\":"; body += String(item.features[2],4);
    body += ",\"feature_us\":"; body += String(item.featureUs);
    body += ",\"inference_us\":"; body += String(item.inferenceUs);
    body += "}";
    if (EDGE_SEND_RAW) {
      body += ",\"samples\":[";
      for (unsigned i=0;i<VIB_N;++i) {
        if(i) body += ',';
        body += String(item.samples[i],5);
      }
      body += "]";
    }
    body += "}";
    if (millis() - item.endMs > VIB_MAX_QUEUE_AGE_MS) {
      Serial.printf("VIB DROP #%lu: expired before POST\n", (unsigned long)item.seq);
      continue;
    }
    WiFiClient client;
    HTTPClient http;
    int code = -1;
    if (http.begin(client, iotURL)) {
      http.setConnectTimeout(700); http.setTimeout(1800);
      http.addHeader("Content-Type", "application/json");
      http.addHeader("X-IoT-Token", IOT_TOKEN);
      code = http.POST(body); // exactly one POST per window
      if (code >= 400) {
        String responseBody = http.getString();
        Serial.printf("HTTP ERROR %d: %s\n", code, responseBody.c_str());
      } else if (code < 0) {
        Serial.printf("HTTP transport error %d to %s\n", code, iotURL.c_str());
      }
      http.end();
    }
    Serial.printf("VIB #%lu | 400 samples | hop=200 | span=%lu ms | age=%lu ms | HTTP %d\n",
      (unsigned long)item.seq, (unsigned long)item.spanMs, (unsigned long)(millis()-item.endMs), code);
    // No retry: avoid duplicate windows after ambiguous network failures.
  }
}
static void vibBegin() {
  vibBootId=esp_random();
  edgeQueue=xQueueCreate(1,sizeof(VibWindow));
  if(!edgeQueue){Serial.println("EDGE queue failed");return;}
  vibQueue=xQueueCreate(1,sizeof(VibWindow));
  if(vibQueue && (strncmp(IOT_TOKEN,"CHANGE_ME",9)==0 || strlen(IOT_TOKEN)<16)){
    Serial.println("Telemetry disabled: set secrets.h; local Edge remains active");
    vQueueDelete(vibQueue);vibQueue=nullptr;
  }
  if(vibQueue && xTaskCreate(vibSendTask,"vib_http",8192,nullptr,1,nullptr)!=pdPASS){
    vQueueDelete(vibQueue);vibQueue=nullptr;Serial.println("HTTP task failed");
  }
  if(xTaskCreate(edgeTask,"edge_ai",12288,nullptr,1,nullptr)!=pdPASS){
    vQueueDelete(edgeQueue);edgeQueue=nullptr;Serial.println("EDGE task failed");return;
  }
  vibReady = vibInit();
  vibLastData = millis();
  if (vibReady) Serial.printf("VIB MPU 0x68 READY | nominal 200 Hz | hop=200 / 1 s | axis %c\n", VIB_AXIS);
  else Serial.println("VIB INIT FAILED");
}
static void vibFault(const char *reason) {
  vibReady = false; vibIndex = 0;
  // Do not repeatedly access a possibly faulty shared I2C bus.
  Serial.printf("VIB DISABLED: %s; stop robot and reset after checking wiring\n", reason);
}
static void vibTick() {
  if (!vibReady) return;
  uint32_t now = millis();
  if (now - vibLastPoll < 8) return;
  vibLastPoll = now;
  uint8_t status, count[2];
  if (!vibRead(0x3A, &status, 1) || !vibRead(0x72, count, 2)) { vibFault("I2C read"); return; }
  unsigned bytes = (unsigned(count[0] & 0x1F) << 8) | count[1];
  if ((status & 0x10) || bytes >= 500) { vibFault("FIFO overflow/backlog"); return; }
  unsigned frames = bytes / 6;
  if (!frames) {
    if (now - vibLastData > 100) vibFault("no FIFO samples");
    return;
  }
  if (frames > 4) frames = 4; // bounded I2C work per tick; motor control stays first
  uint8_t data[24];
  if (!vibRead(0x74, data, uint8_t(frames * 6))) { vibFault("FIFO read"); return; }
  // Verify no overflow happened during read, before accepting any of these frames.
  if (!vibRead(0x3A, &status, 1) || (status & 0x10)) { vibFault("FIFO status"); return; }
  vibLastData = millis();
  const unsigned offset = VIB_AXIS == 'x' ? 0 : VIB_AXIS == 'y' ? 2 : 4;
  for (unsigned f = 0; f < frames; ++f) {
    if (vibIndex == 0) { vibStartMs = now; vibClippedFirst = false; uint32_t b,c; readCounts(edgeStartL,edgeStartR,b,c); }
    if (vibIndex == VIB_HOP) { vibMidMs = now; vibClippedSecond = false; uint32_t b,c; readCounts(edgeMidL,edgeMidR,b,c); }
    unsigned i = f * 6 + offset;
    int16_t raw = int16_t((uint16_t(data[i]) << 8) | data[i+1]);
    if (raw <= -32760 || raw >= 32760) {
      if (vibIndex < VIB_HOP) vibClippedFirst = true;
      else vibClippedSecond = true;
    }
    vibWindow.samples[vibIndex++] = raw * VIB_SCALE;
    if (vibIndex == VIB_N) {
      vibWindow.seq = ++vibSeq;
      vibWindow.spanMs = now - vibStartMs; // same approximate FIFO drain-time guard as FIX01
      vibWindow.endMs = now;
      if (vibClippedFirst || vibClippedSecond || vibWindow.spanMs < 1850 || vibWindow.spanMs > 2150) {
        Serial.printf("VIB DROP #%lu: clipping or timing (%lu ms)\n", (unsigned long)vibSeq, (unsigned long)vibWindow.spanMs);
      } else {
        // Queue copies data before memmove; worker has its own snapshot.
        // A slow network may overwrite one pending window; sequence gaps reveal this.
        uint32_t endL,endR,b,c; readCounts(endL,endR,b,c);
        const float dt=vibWindow.spanMs/1000.0f;
        vibWindow.rpmLeft=float(int32_t(endL-edgeStartL))*ENCODER_SIGN_LEFT*60.0f/(CPR_LEFT*dt);
        vibWindow.rpmRight=float(int32_t(endR-edgeStartR))*ENCODER_SIGN_RIGHT*60.0f/(CPR_RIGHT*dt);
        xQueueOverwrite(edgeQueue, &vibWindow);
      }
      memmove(vibWindow.samples, vibWindow.samples + VIB_HOP, VIB_HOP * sizeof(float));
      vibIndex = VIB_HOP;
      vibStartMs = vibMidMs;
      edgeStartL=edgeMidL; edgeStartR=edgeMidR;
      vibClippedFirst = vibClippedSecond;
      vibClippedSecond = false;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(ESTOP_GPIO, INPUT_PULLUP);
  pinMode(ENC_A_LEFT, INPUT_PULLUP); pinMode(ENC_B_LEFT, INPUT_PULLUP);
  pinMode(ENC_A_RIGHT, INPUT_PULLUP); pinMode(ENC_B_RIGHT, INPUT_PULLUP);
  prevABL = (digitalRead(ENC_A_LEFT) << 1) | digitalRead(ENC_B_LEFT);
  prevABR = (digitalRead(ENC_A_RIGHT) << 1) | digitalRead(ENC_B_RIGHT);
  attachInterrupt(digitalPinToInterrupt(ENC_A_LEFT), encoderLeftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B_LEFT), encoderLeftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A_RIGHT), encoderRightISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B_RIGHT), encoderRightISR, CHANGE);
  Wire.begin(SDA_GPIO, SCL_GPIO);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  driverReady = i2cConnected();
  if (driverReady) {
    motors.begin(); motors.stopAll();
    Serial.println("MKE-M18 detected at 0x40, all motors stopped");
  } else {
    Serial.println("WARNING: MKE-M18 not detected. Motors disabled.");
  }
  WiFi.mode(WIFI_STA); // no separate robot AP
  networkReady = false;
  Serial.println("STA ONLY: connecting to laptop hotspot");
  // Start station association without waiting in the motor control loop.
  WiFi.setAutoReconnect(true);
  WiFi.begin(HOTSPOT_SSID, HOTSPOT_PASSWORD);
  Serial.print("Connecting to laptop hotspot: "); Serial.println(HOTSPOT_SSID);
  server.on("/F", HTTP_GET, []() { receiveCommand('F'); });
  server.on("/B", HTTP_GET, []() { receiveCommand('B'); });
  server.on("/L", HTTP_GET, []() { receiveCommand('L'); });
  server.on("/R", HTTP_GET, []() { receiveCommand('R'); });
  server.on("/S", HTTP_GET, []() { receiveCommand('S'); });
  server.on("/ENC", HTTP_GET, encoderStatus);
  server.on("/ZERO", HTTP_GET, []() {
    if (server.client().localIP() != WiFi.localIP() || !isLaptopClient(server.client().remoteIP())) {
      response("ERROR: use laptop hotspot host", 403); return;
    }
    if (moving) { response("ERROR: Stop before zeroing counts", 409); return; }
    uint32_t badL, badR; readCounts(zeroL, zeroR, badL, badR);
    response("OK ZERO");
  });
  const char *guiHeaders[] = {"X-Robot-GUI"};
  server.collectHeaders(guiHeaders, 1);
  server.on("/", HTTP_GET, guiPage);
  server.on("/gui/move", HTTP_POST, guiMove);
  server.on("/gui/stop", HTTP_POST, guiStop);
  server.onNotFound([]() { response("404 - Unknown command", 404); });
  // HTTP server starts after STA has a valid IP and laptop host.
  vibBegin();
  lastControlMs = lastStopMs = millis();
  statusText = !driverReady ? "I2C_FAULT" : "WIFI_WAIT";
  Serial.printf("CPR L=%.3f R=%.3f; target=%.1f RPM\n", CPR_LEFT, CPR_RIGHT, TARGET_RPM);
}

void safetyTick() {
  if (digitalRead(ESTOP_GPIO) == LOW) {
    estopLatched = true;
    if (moving) stopMotors();
    statusText = "E_STOP";
  }
  if (moving && (!networkReady || WiFi.status() != WL_CONNECTED)) {
    stopMotors(); statusText = "WIFI_LOST";
    Serial.println("AUTO STOP: hotspot disconnected");
  }
  if (moving && millis() - lastMoveMs >= SOFT_TIMEOUT_MS) {
    stopMotors(); statusText = "TIMEOUT";
    Serial.println("AUTO STOP: command timeout");
  }
}

static void hotspotReportTick() {
  static bool wasConnected = false;
  static uint32_t lastReport = 0;
  static IPAddress previousIP(0, 0, 0, 0);
  static IPAddress previousGateway(0, 0, 0, 0);
  static bool serverStarted = false;
  bool connected = WiFi.status() == WL_CONNECTED && WiFi.localIP() != ZERO_IP && laptopHost() != ZERO_IP;
  networkReady = connected;
  if (connected && !serverStarted) {
    server.begin();
    serverStarted = true;
  }
  if (!moving && !estopLatched && driverReady) {
    if (!connected) statusText = "WIFI_WAIT";
    else if (!wasConnected && strcmp(statusText, "WIFI_WAIT") == 0) statusText = "IDLE";
  }
  uint32_t now = millis();
  if (connected) {
    IPAddress ip = WiFi.localIP(), gw = WiFi.gatewayIP();
    if (!wasConnected || ip != previousIP || gw != previousGateway) {
      Serial.print("HOTSPOT CONNECTED | ESP32 IP: "); Serial.println(ip);
      Serial.print("LAPTOP GATEWAY: "); Serial.println(gw);
      Serial.print("IOT URL: http://");
      if (HOTSPOT_HOST_OVERRIDE[0]) Serial.print(HOTSPOT_HOST_OVERRIDE);
      else Serial.print(gw);
      Serial.println(":8765/api/raw");
      Serial.print("CONTROL URL: http://"); Serial.print(ip); Serial.println("/");
      previousIP = ip; previousGateway = gw;
    }
  } else if (wasConnected || now - lastReport >= 5000) {
    Serial.println("HOTSPOT WAITING: check laptop hotspot 2.4 GHz / credentials");
    lastReport = now;
  }
  wasConnected = connected;
}

void loop() {
  hotspotReportTick();
  safetyTick();
  controlTick();
  if (moving && waitingDirection && millis() - lastStopMs >= REVERSE_PAUSE_MS) {
    waitingDirection = false;
    lastPulseL = lastPulseR = millis();
    statusText = "RUN";
    applyOutputs();
  }
  if (networkReady) server.handleClient();
  safetyTick();
  vibTick();
  safetyTick();
  if (millis() - lastReportMs >= 250) {
    lastReportMs = millis();
    uint32_t l, r, badL, badR; readCounts(l, r, badL, badR);
    Serial.printf("L:%ld R:%ld | RPM L:%.2f R:%.2f | PWM L:%u R:%u | %s\n",
      long(int32_t(l-zeroL)), long(int32_t(r-zeroR)), rpmL, rpmR,
      unsigned(pwmL), unsigned(pwmR), statusText);
  }
  delay(1);
}
