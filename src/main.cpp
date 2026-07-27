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
#define CLIFF_MIN_CAL  12000       // a real floor reads ~19600; open air ~5300.
                                   // 4000 was useless - it let a garbage 8601
                                   // calibration through, which set the cliff
                                   // threshold to 6192 and blinded the robot.
#define CLIFF_ABS      11000       // HARD floor, independent of calibration. No
                                   // calibration, however wrong, can lower the
                                   // cliff trip below this. This is the failsafe
                                   // that was missing when it drove off the edge.
#define CAL_MAX_SPREAD 2500        // reject a calibration taken while moving
#define STANCE_ROLL    170.0f      // |roll| for "on its back". 150 accepted a
                                   // tumbling robot at 165/173/-156 as upright.
#define STANCE_STABLE  (HZ)        // and it must hold that stance for 1 s
#define CONFIRM_N      3           // obstacles: 60 ms at 50 Hz
#define CLIFF_CONFIRM  1           // cliffs: react immediately (20 ms)
#define CAL_TICKS      (2*HZ)
#define REV_TICKS      (HZ/2)
#define TURN_TIMEOUT   (3*HZ)
#define TURN_DONE_DEG  8.0f
#define VCNL4030_ADDR  0x51

// ── live-tunable (MQTT: "set kp=1.2") ─────────────────────────────────────
static float p_kp = 0.12f, p_kd = 0.02f;   // measured: 20 duty points of differential
                                           // swings yaw ~300 deg in 5 s. Steering authority
                                           // is huge; gains must be small.
static float p_cruise = 38.0f, p_turn = 62.0f, p_rev = 60.0f;
// Cruise 50, not 70, and this is the single most important number in the file.
// Measured on carpet: at duty 70 the chassis vibration reaches 11.3 m/s^2 and
// the floor reading swings 1,900 counts, which is what caused phantom impacts
// and twitchy cliff trips. At duty 45-50 vibration is ~0.1 m/s^2 and the floor
// reading is stable to +/-20 counts. Slow driving is what makes the sensors
// trustworthy; everything else was compensating for driving too fast.
static float p_cliff_ratio = 0.85f, p_tilt = 12.0f;
// 0.85, not 0.50: the floor reading is stable to ~33 counts, so tripping at 85%
// of it costs nothing in false positives and fires far earlier - while the
// sensor is only fractionally over the edge instead of fully in open air. The
// sensor sits behind the front wheels, so every millisecond of warning counts.
static uint16_t p_front_delta = 40;   // measured noise is +/-7; 200 never tripped
static float p_droprate = 2.2f;  // rad/s of pitch rate = the nose falling.
// The gyro is the fastest possible drop signal: angular VELOCITY needs no
// integration and no waiting for the angle to accumulate, and the front wheels
// lose support before the centrally-mounted floor sensor has cleared the edge.
// Published as "grate" so it can be set from a real measurement.
static float p_impact = 4.0f;    // viable again now cruise is 50: vibration at that
                                 // speed is ~0.1 m/s^2, so 4.0 is a 40x margin and
                                 // still catches a real collision. At duty 70 this
                                 // same value false-fired constantly.         // m/s^2 of linear accel = a bump
static float p_trim_max = 6.0f;    // 26 pivoted instead of steering (see p_kp)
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
static float    last_grate = 0;    // pitch-axis angular rate, rad/s
static uint16_t stance_ticks = 0;  // consecutive ticks held in a valid stance
static uint16_t cal_min = 0, cal_max = 0;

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
  else if (!strcmp(k,"droprate")) p_droprate = v;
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
// PubSubClient::connect() blocks on TCP, so a reconnect inside the 50 Hz control
// loop stalls steering. Original fix was "only reconnect while stopped" - but
// that meant a drop during a drive was PERMANENT: the robot kept driving, so it
// never became eligible to reconnect, and went silent for the rest of the run.
// Now: while driving, allow a reconnect but halt the motors for that attempt, so
// the blocking call cannot coincide with movement.
static uint32_t mqtt_down_since = 0;
static void netPump(uint32_t now_ms) {
  if (WiFi.status() != WL_CONNECTED) {
    if (now_ms - last_net_try > 5000) { last_net_try = now_ms; WiFi.begin(WIFI_SSID, WIFI_PASS); }
    return;
  }
  if (!mqtt.connected()) {
    if (!mqtt_down_since) mqtt_down_since = now_ms;
    const bool stale = (now_ms - mqtt_down_since) > 10000;   // driving and mute for 10 s
    if ((!driving() || stale) && now_ms - last_net_try > 5000) {
      if (driving()) motorsStop();      // never block the loop while wheels turn
      last_net_try = now_ms;
      if (mqtt.connect("protobot", MQTT_USER, MQTT_PW, "protobot/status", 0, true, "{\"st\":\"offline\"}")) {
        mqtt.subscribe("protobot/cmd");
        mqtt_down_since = 0;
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
  myCodeCell.Init(LIGHT + MOTION_ROTATION + MOTION_LINEAR_ACC + MOTION_GYRO);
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
  const bool roll_ok = (fabsf(roll) > STANCE_ROLL);
  if (roll_ok) { if (stance_ticks < STANCE_STABLE) stance_ticks++; } else stance_ticks = 0;
  const bool inverted = (stance_ticks >= STANCE_STABLE);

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
      if (cal_n == 0) { cal_min = cal_max = base; }
      if (base < cal_min) cal_min = base;
      if (base > cal_max) cal_max = base;
      cal_sum += base; cal_n++;
      if (cal_n >= CAL_TICKS) {
        floor_cal = cal_sum / cal_n;
        cliff_thr = (uint16_t)(floor_cal * p_cliff_ratio);
        { int32_t f = front_ok ? frontRead() : -1; front_base = (f > 0) ? (uint16_t)f : 0; }
        cal_roll = roll; cal_pitch = pitch;
        const uint16_t spread = cal_max - cal_min;
        if (floor_cal < CLIFF_MIN_CAL || spread > CAL_MAX_SPREAD) {
          // Implausible floor, or the robot was still moving. Refuse, and go
          // back to waiting rather than adopting a threshold that cannot see
          // an edge.
          pubEvent("cal_reject", floor_cal, spread);
          stance_ticks = 0;
          enter(WAIT_FLIP);
        }
        else { tgt_yaw = yaw; cliff_streak = front_streak = 0; pubStatus(); enter(CRUISE); }
      }
      break;

    case CRUISE: {
      myCodeCell.LED(0, 40, 0);
      const int32_t f = front_ok ? frontRead() : -1;
      const uint16_t trip = cliff_thr > CLIFF_ABS ? cliff_thr : CLIFF_ABS;
      const bool cliff = (base < trip);
      const bool obst  = (f >= 0) && ((uint32_t)f > front_base + p_front_delta);
      const bool tilt  = (fabsf(angDiff(roll, cal_roll)) > p_tilt) || (fabsf(angDiff(pitch, cal_pitch)) > p_tilt);
      cliff_streak = cliff ? cliff_streak + 1 : 0;
      front_streak = obst  ? front_streak + 1 : 0;

      float gx = 0, gy = 0, gz = 0;
      myCodeCell.Motion_GyroRead(gx, gy, gz);
      // Nose-drop rotates about a horizontal axis; take the larger of the two so
      // it works regardless of how the board is oriented in the chassis.
      const float grate = fabsf(gx) > fabsf(gy) ? fabsf(gx) : fabsf(gy);
      last_grate = grate;
      if (grate > p_droprate) {
        motors(p_rev, p_rev, !M1_FWD, !M2_FWD);   // reverse in the SAME tick
        pubEvent("drop", base, (long)grate);
        cliff_streak = front_streak = 0;
        enter(ESCAPE_REV);
        break;
      }
      float ax = 0, ay = 0, az = 0;
      myCodeCell.Motion_LinearAccRead(ax, ay, az);
      const float impact = sqrtf(ax*ax + ay*ay + az*az);
      last_impact = impact;
      if (tilt) { motorsStop(); pubEvent("tilt", base, (long)f); stance_ticks = 0; enter(WAIT_FLIP); break; }
      if (impact > p_impact) {
        motorsStop();
        pubEvent("impact", base, (long)f);
        enter(ESCAPE_REV);
        break;
      }
      if (cliff_streak >= CLIFF_CONFIRM || front_streak >= CONFIRM_N) {
        // Reverse immediately rather than stopping first: a stopped robot still
        // slides, and the wheels already past the edge have no grip to lose.
        if (cliff_streak >= CLIFF_CONFIRM) motors(p_rev, p_rev, !M1_FWD, !M2_FWD);
        else motorsStop();
        pubEvent(cliff_streak >= CLIFF_CONFIRM ? "cliff" : "obstacle", base, (long)f);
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
        if (base >= (cliff_thr > CLIFF_ABS ? cliff_thr : CLIFF_ABS)) { tgt_yaw = yaw; enter(CRUISE); }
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
      "\"tgt\":%.1f,\"floor\":%u,\"thr\":%u,\"batt\":%u,\"bat_run\":%d,\"inv\":%d,\"en\":%d,\"rssi\":%d,\"fmargin\":%d,\"imp\":%.1f,\"grate\":%.2f,\"trip\":%u,\"ip\":\"%s\"}",
      ST_NAME[st], base, (long)fr, roll, pitch, yaw, tgt_yaw, floor_cal, cliff_thr,
      myCodeCell.BatteryLevelRead(), onBattery, inverted, enabled, WiFi.RSSI(),
      (int)((fr >= 0 && front_base) ? (long)fr - (long)front_base : 0), last_impact, last_grate, (unsigned)(cliff_thr > CLIFF_ABS ? cliff_thr : CLIFF_ABS), WiFi.localIP().toString().c_str());
    mqtt.publish("protobot/telemetry", b);
  }
}
