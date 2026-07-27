/*
  protobot-wander v4 - autonomous wander, CodeCell + DriveCell only.
  See README.md for why the ProtoBot library is deliberately not linked, and for
  the measured sensor orientation this depends on.
*/

#include <CodeCell.h>
#include <DriveCell.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include "secrets.h"

CodeCell myCodeCell;

// ── fixed configuration ───────────────────────────────────────────────────
#define HZ             50
#define M1_FWD         true        // inverted-stance forward (vendor-derived)
#define M2_FWD         true
#define DUTY_MIN       52.0f       // H-bridge deadzone is ~50%
#define DUTY_MAX       90.0f
#define CLIFF_MIN_CAL  4000        // refuse to drive if the floor reads less
#define CONFIRM_N      3           // 60 ms at 50 Hz
#define CAL_TICKS      (2*HZ)
#define REV_TICKS      (HZ/2)
#define TURN_TIMEOUT   (3*HZ)
#define TURN_DONE_DEG  8.0f
#define VCNL4030_ADDR  0x51

// ── live-tunable (MQTT: "set kp=1.2") ─────────────────────────────────────
static float p_kp = 0.35f, p_kd = 0.05f;   // 0.9/0.15 saturated and spun
static float p_cruise = 70.0f, p_turn = 62.0f, p_rev = 60.0f;  // headroom above deadzone
static float p_cliff_ratio = 0.50f, p_tilt = 20.0f;
static uint16_t p_front_delta = 40;   // measured noise is +/-7; 200 never tripped
static float p_impact = 20.0f;   // measured: normal driving peaks ~10.8 m/s^2
                                 // (turns generate the most); 4.0 false-triggered constantly         // m/s^2 of linear accel = a bump
static float p_trim_max = 26.0f;   // max differential; 12 was far too little
static bool  enabled = true;       // MQTT "stop" / "go"
// manual drive: set by "drive <left> <right>" (-100..100), expires so a lost
// link cannot leave the robot driving.
static int8_t  man_l = 0, man_r = 0;
static uint32_t man_until = 0;

// ── state ─────────────────────────────────────────────────────────────────
enum St { IDLE_USB, WAIT_FLIP, CALIBRATE, CRUISE, ESCAPE_REV, ESCAPE_TURN };
static const char* ST_NAME[] = {"idle_usb","wait_flip","calibrate","cruise","escape_rev","escape_turn"};
static St st = IDLE_USB;
static uint32_t tick = 0, cal_sum = 0;
static uint16_t cal_n = 0, floor_cal = 0, cliff_thr = 0, front_base = 0;
static uint8_t  cliff_streak = 0, front_streak = 0;
static uint16_t phase_ticks = 0;
static bool     front_ok = false;
static float    cal_roll = 0, cal_pitch = 0, tgt_yaw = 0, prev_err = 0;
static float    last_impact = 0;   // linear-accel magnitude, for tuning

static WiFiClient wc;
static PubSubClient mqtt(wc);
static uint32_t last_net_try = 0, last_pub = 0;

static float angDiff(float a, float b) { return fmodf(a - b + 540.0f, 360.0f) - 180.0f; }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ── front (Eye-Light) sensor, driven directly ─────────────────────────────
static bool frontInit() {
  Wire.beginTransmission(VCNL4030_ADDR);
  Wire.write((uint8_t)0x03); Wire.write((uint8_t)0x0E); Wire.write((uint8_t)0x28);
  if (Wire.endTransmission(true) != 0) return false;
  Wire.beginTransmission(VCNL4030_ADDR);
  Wire.write((uint8_t)0x04); Wire.write((uint8_t)0x11); Wire.write((uint8_t)0x00);
  return (Wire.endTransmission(true) == 0);
}
static uint32_t front_bad = 0;
static int32_t frontReadRaw();
static int32_t frontRead() {
  int32_t v = frontReadRaw();
  if (v <= 0) {                       // 0 or bus error = sensor lost its config
    if (++front_bad >= 5) { front_bad = 0; front_ok = frontInit(); }
  } else front_bad = 0;
  return v;
}
static int32_t frontReadRaw() {
  Wire.beginTransmission(VCNL4030_ADDR);
  Wire.write((uint8_t)0x08);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)VCNL4030_ADDR, (uint8_t)2) != 2) return -1;
  uint16_t lo = Wire.read(), hi = Wire.read();
  return (int32_t)((hi << 8) | lo);
}

// ── motors ────────────────────────────────────────────────────────────────
static void motors(float d1, float d2, bool f1, bool f2) {
  myCodeCell.Drive1.Drive(f1, (uint8_t)(d1 < DUTY_MIN ? 0 : (d1 > DUTY_MAX ? DUTY_MAX : d1)));
  myCodeCell.Drive2.Drive(f2, (uint8_t)(d2 < DUTY_MIN ? 0 : (d2 > DUTY_MAX ? DUTY_MAX : d2)));
}
// Signed per-wheel drive: negative = reverse. Used by manual control.
static void motorsSigned(int l, int r) {
  myCodeCell.Drive1.Drive(l >= 0 ? M1_FWD : !M1_FWD, (uint8_t)(abs(l) < DUTY_MIN ? 0 : min(abs(l), (int)DUTY_MAX)));
  myCodeCell.Drive2.Drive(r >= 0 ? M2_FWD : !M2_FWD, (uint8_t)(abs(r) < DUTY_MIN ? 0 : min(abs(r), (int)DUTY_MAX)));
}
static void motorsStop() { motors(0, 0, M1_FWD, M2_FWD); }
static void enter(St s)  { st = s; phase_ticks = 0; prev_err = 0; }
static bool driving()    { return st == CRUISE || st == ESCAPE_REV || st == ESCAPE_TURN; }

// ── MQTT ──────────────────────────────────────────────────────────────────
static void pub(const char* topic, const char* payload, bool retain = false) {
  if (mqtt.connected()) mqtt.publish(topic, payload, retain);
}
static void pubEvent(const char* ev, uint16_t base, long front) {
  char b[112];
  snprintf(b, sizeof b, "{\"ev\":\"%s\",\"base\":%u,\"front\":%ld,\"t\":%lu}", ev, base, front, (unsigned long)tick);
  pub("protobot/event", b);          // NOT retained: a hazard is a moment, not a state
}
static bool setParam(const char* k, float v) {
  if      (!strcmp(k,"kp"))     p_kp = v;
  else if (!strcmp(k,"kd"))     p_kd = v;
  else if (!strcmp(k,"cruise")) p_cruise = clampf(v, DUTY_MIN, DUTY_MAX);
  else if (!strcmp(k,"turn"))   p_turn = clampf(v, DUTY_MIN, DUTY_MAX);
  else if (!strcmp(k,"rev"))    p_rev = clampf(v, DUTY_MIN, DUTY_MAX);
  else if (!strcmp(k,"cliff"))  p_cliff_ratio = clampf(v, 0.1f, 0.95f);
  else if (!strcmp(k,"front"))  p_front_delta = (uint16_t)v;
  else if (!strcmp(k,"tilt"))   p_tilt = v;
  else if (!strcmp(k,"trim"))   p_trim_max = clampf(v, 0.0f, 45.0f);
  else if (!strcmp(k,"impact")) p_impact = v;
  else return false;
  if (floor_cal) cliff_thr = (uint16_t)(floor_cal * p_cliff_ratio);
  return true;
}
static void pubStatus() {
  char b[220];
  snprintf(b, sizeof b,
    "{\"st\":\"%s\",\"en\":%d,\"kp\":%.2f,\"kd\":%.2f,\"cruise\":%.0f,\"turn\":%.0f,"
    "\"rev\":%.0f,\"cliff\":%.2f,\"front\":%u,\"tilt\":%.0f,\"floor\":%u,\"thr\":%u}",
    ST_NAME[st], enabled, p_kp, p_kd, p_cruise, p_turn, p_rev,
    p_cliff_ratio, p_front_delta, p_tilt, floor_cal, cliff_thr);
  pub("protobot/status", b, true);
}
static void onCmd(char* topic, byte* payload, unsigned int len) {
  char c[64];
  unsigned int n = len < sizeof(c) - 1 ? len : sizeof(c) - 1;
  memcpy(c, payload, n); c[n] = 0;
  if      (!strcmp(c, "stop")) { enabled = false; motorsStop(); }
  else if (!strcmp(c, "go"))   { enabled = true; }
  else if (!strcmp(c, "recal")){ cal_sum = 0; cal_n = 0; enter(CALIBRATE); }
  else if (!strncmp(c, "drive ", 6)) {
    int l = 0, r = 0;
    if (sscanf(c + 6, "%d %d", &l, &r) == 2) {
      man_l = (int8_t)constrain(l, -100, 100);
      man_r = (int8_t)constrain(r, -100, 100);
      man_until = millis() + 1500;   // dead-man: repeat to keep driving
    }
  }
  else if (!strncmp(c, "set ", 4)) {
    char* eq = strchr(c + 4, '=');
    if (eq) { *eq = 0; setParam(c + 4, atof(eq + 1)); }
  }
  pubStatus();
}
// Only ever attempt a (re)connect while stopped: PubSubClient::connect() blocks
// on TCP, and a stalled control loop while driving is how you lose the robot.
static void netPump(uint32_t now_ms) {
  if (WiFi.status() != WL_CONNECTED) {
    if (!driving() && now_ms - last_net_try > 5000) { last_net_try = now_ms; WiFi.begin(WIFI_SSID, WIFI_PASS); }
    return;
  }
  if (!mqtt.connected()) {
    if (!driving() && now_ms - last_net_try > 5000) {
      last_net_try = now_ms;
      if (mqtt.connect("protobot", MQTT_USER, MQTT_PW, "protobot/status", 0, true, "{\"st\":\"offline\"}")) {
        mqtt.subscribe("protobot/cmd");
        pubStatus();
      }
    }
    return;
  }
  mqtt.loop();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  myCodeCell.Init(LIGHT + MOTION_ROTATION + MOTION_LINEAR_ACC);
  myCodeCell.LED_SetBrightness(0);
  myCodeCell.Drive1.Init();
  myCodeCell.Drive2.Init();
  motorsStop();
  front_ok = frontInit();
  randomSeed(esp_random());
  WiFi.mode(WIFI_STA); WiFi.setSleep(true); WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setSocketTimeout(1);
  mqtt.setCallback(onCmd);
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  // Motors off for the duration of an update - an OTA reboot mid-drive is how
  // you find out where the robot ends up.
  ArduinoOTA.onStart([]() { enabled = false; motorsStop(); });
  ArduinoOTA.begin();
  Serial.printf(">> protobot-wander v4 | front sensor %s\n", front_ok ? "OK" : "FAILED");
}

void loop() {
  if (!myCodeCell.Run(HZ)) return;
  tick++;
  const uint32_t now_ms = millis();
  netPump(now_ms);
  if (WiFi.status() == WL_CONNECTED) ArduinoOTA.handle();

  const uint16_t base = myCodeCell.Light_ProximityRead();
  float roll = 0, pitch = 0, yaw = 0;
  myCodeCell.Motion_RotationRead(roll, pitch, yaw);

  // Manual drive overrides autonomy while the dead-man window is open.
  if (man_until && now_ms < man_until) {
    { float ax=0,ay=0,az=0; myCodeCell.Motion_LinearAccRead(ax,ay,az); last_impact = sqrtf(ax*ax+ay*ay+az*az); }
    motorsSigned(man_l, man_r);
    myCodeCell.LED(40, 0, 40);
    if (mqtt.connected() && (now_ms - last_pub) >= 500) {
      last_pub = now_ms;
      const int32_t fr = front_ok ? frontRead() : -1;
      char b[200];
      snprintf(b, sizeof b,
        "{\"st\":\"manual\",\"base\":%u,\"front\":%ld,\"roll\":%.1f,\"pitch\":%.1f,"
        "\"yaw\":%.1f,\"imp\":%.1f,\"l\":%d,\"r\":%d,\"batt\":%u,\"rssi\":%d}",
        base, (long)fr, roll, pitch, yaw, last_impact, man_l, man_r,
        myCodeCell.BatteryLevelRead(), WiFi.RSSI());
      mqtt.publish("protobot/telemetry", b);
    }
    return;
  } else if (man_until && now_ms >= man_until) {
    man_until = 0; man_l = man_r = 0; motorsStop();
  }

  const bool onBattery = (myCodeCell.PowerStateRead() == POWER_BAT_RUN);
  const bool inverted  = (fabsf(roll) > 150.0f);

  if (!onBattery && st != IDLE_USB)                                  { motorsStop(); enter(IDLE_USB); }
  else if (onBattery && !enabled && st != WAIT_FLIP && st != IDLE_USB){ motorsStop(); enter(WAIT_FLIP); }
  else if (onBattery && !inverted && st != WAIT_FLIP && st != IDLE_USB){ motorsStop(); enter(WAIT_FLIP); }

  switch (st) {
    case IDLE_USB:
      motorsStop(); myCodeCell.LED(0, 0, 40);
      if (onBattery) enter(WAIT_FLIP);
      break;

    case WAIT_FLIP:
      motorsStop(); myCodeCell.LED(40, 40, 0);
      if (inverted && enabled) { cal_sum = 0; cal_n = 0; enter(CALIBRATE); }
      break;

    case CALIBRATE:
      motorsStop(); myCodeCell.LED(0, 40, 40);
      cal_sum += base; cal_n++;
      if (cal_n >= CAL_TICKS) {
        floor_cal = cal_sum / cal_n;
        cliff_thr = (uint16_t)(floor_cal * p_cliff_ratio);
        { int32_t f = front_ok ? frontRead() : -1; front_base = (f > 0) ? (uint16_t)f : 0; }
        cal_roll = roll; cal_pitch = pitch;
        if (floor_cal < CLIFF_MIN_CAL) { pubEvent("cal_fail", floor_cal, 0); enter(WAIT_FLIP); }
        else { tgt_yaw = yaw; cliff_streak = front_streak = 0; pubStatus(); enter(CRUISE); }
      }
      break;

    case CRUISE: {
      myCodeCell.LED(0, 40, 0);
      const int32_t f = front_ok ? frontRead() : -1;
      const bool cliff = (base < cliff_thr);
      const bool obst  = (f >= 0) && ((uint32_t)f > front_base + p_front_delta);
      const bool tilt  = (fabsf(angDiff(roll, cal_roll)) > p_tilt) || (fabsf(angDiff(pitch, cal_pitch)) > p_tilt);
      cliff_streak = cliff ? cliff_streak + 1 : 0;
      front_streak = obst  ? front_streak + 1 : 0;

      float ax = 0, ay = 0, az = 0;
      myCodeCell.Motion_LinearAccRead(ax, ay, az);
      const float impact = sqrtf(ax*ax + ay*ay + az*az);
      last_impact = impact;
      if (tilt) { motorsStop(); pubEvent("tilt", base, (long)f); enter(WAIT_FLIP); break; }
      if (impact > p_impact) {
        motorsStop();
        pubEvent("impact", base, (long)f);
        enter(ESCAPE_REV);
        break;
      }
      if (cliff_streak >= CONFIRM_N || front_streak >= CONFIRM_N) {
        motorsStop();
        pubEvent(cliff_streak >= CONFIRM_N ? "cliff" : "obstacle", base, (long)f);
        enter(ESCAPE_REV);
        break;
      }
      const float err  = angDiff(tgt_yaw, yaw);
      const float trim_room = p_cruise - DUTY_MIN;          // keep the inner wheel turning
      const float trim_lim  = trim_room < p_trim_max ? trim_room : p_trim_max;
      const float trim = clampf(p_kp * err + p_kd * (err - prev_err) * HZ, -trim_lim, trim_lim);
      prev_err = err;
      motors(clampf(p_cruise + trim, DUTY_MIN, DUTY_MAX),
             clampf(p_cruise - trim, DUTY_MIN, DUTY_MAX), M1_FWD, M2_FWD);
      break;
    }

    case ESCAPE_REV:
      myCodeCell.LED(60, 20, 0);
      motors(p_rev, p_rev, !M1_FWD, !M2_FWD);
      if (++phase_ticks >= REV_TICKS) {
        motorsStop();
        const float d = (90.0f + (float)random(0, 80)) * (random(0, 2) ? 1.0f : -1.0f);
        tgt_yaw = fmodf(yaw + d + 360.0f, 360.0f);
        enter(ESCAPE_TURN);
      }
      break;

    case ESCAPE_TURN: {
      myCodeCell.LED(60, 20, 0);
      const float err = angDiff(tgt_yaw, yaw);
      if (fabsf(err) < TURN_DONE_DEG || ++phase_ticks >= TURN_TIMEOUT) {
        motorsStop();
        cliff_streak = front_streak = 0;
        if (base >= cliff_thr) { tgt_yaw = yaw; enter(CRUISE); }
        else { tgt_yaw = fmodf(yaw + 90.0f, 360.0f); phase_ticks = 0; }
      } else if (err > 0) motors(p_turn, p_turn, M1_FWD, !M2_FWD);
      else                motors(p_turn, p_turn, !M1_FWD, M2_FWD);
      break;
    }
  }

  if (mqtt.connected() && (now_ms - last_pub >= 500)) {
    last_pub = now_ms;
    const int32_t fr = front_ok ? frontRead() : -1;
    char b[240];
    snprintf(b, sizeof b,
      "{\"st\":\"%s\",\"base\":%u,\"front\":%ld,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,"
      "\"tgt\":%.1f,\"floor\":%u,\"thr\":%u,\"batt\":%u,\"bat_run\":%d,\"inv\":%d,\"en\":%d,\"rssi\":%d,\"fmargin\":%d,\"imp\":%.1f,\"ip\":\"%s\"}",
      ST_NAME[st], base, (long)fr, roll, pitch, yaw, tgt_yaw, floor_cal, cliff_thr,
      myCodeCell.BatteryLevelRead(), onBattery, inverted, enabled, WiFi.RSSI(),
      (int)((fr >= 0 && front_base) ? (long)fr - (long)front_base : 0), last_impact, WiFi.localIP().toString().c_str());
    mqtt.publish("protobot/telemetry", b);
  }
}
