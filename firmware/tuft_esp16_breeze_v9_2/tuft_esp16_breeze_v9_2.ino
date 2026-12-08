/*
 * PROJECT: Tuft (notwled servo console)
 * DEVICE:  one of three tufts on one board, each a 4x4 grid of SG92R servos
 *          straight off an ESP32-S3 SuperMini, perfboard, no PCA9685
 *
 * v9.2. No.3 was much noisier than no.1 and 6 and 9 still whipped forward:
 * no.3 now sways at no.1's pace (periods x1.00, was x0.70) and 6 and 9
 * drop to 0.4. Quicker sway was a first guess from rod length; on the
 * board it read as buzz rather than grass.
 *
 * v9.1. No.3's servos 6, 9 and 16 whipped too hard on their rods (seen
 * 10 Nov 2026, the first day all three tufts ran linked): their per-servo
 * angles drop to 0.6. Nothing else changes.
 *
 * v9.0. Three tufts, one wind. The same file runs all three; TUFT_ID picks
 * a profile for the grass that board carries:
 *   1  long (1.1 m rods), back right. Leads the wind. Moves exactly as v8.8.
 *   2  sparse, mixed lengths (about 1/2 to 2/3 of no.1). Quicker sway, and a
 *      whole-field bend plays as a wave: sparse grass has no field to bend.
 *   3  dense, 2/3 length in the middle down to 1/4 at the edges, front
 *      left. Quickest sway, edges a little smaller than the middle.
 *
 * No.1 runs the low / medium / high / display scripts as before and
 * broadcasts every step it starts over ESP-NOW (plus a repeat each second,
 * so a lost packet costs at most a second). No.2 and no.3 do not run their
 * own scripts while they hear it: each step arrives as a target (pattern,
 * depth, level) and they morph to it at their own speed, after a wind
 * delay, so a gust rolls from no.1 across the board to no.3. They read as
 * one weather passing through three kinds of grass rather than three
 * machines doing the same thing.
 *
 * If a follower hears nothing for LINK_TIMEOUT_MS it carries on alone on
 * its own display loop, and quietly falls back in when no.1 returns. Serial
 * commands typed into a linked follower are passed on to no.1, so any of
 * the three USB ports can steer the whole board.
 *
 * Gust direction: no.1 -> no.2 -> no.3, back right to front left, set by
 * each profile's windDelayMs. Blowing the other way would need no.3 to
 * lead, which this version does not do.
 *
 * Profile values for no.2 and no.3 are first guesses scaled from no.1
 * (a pendulum's period goes with the square root of its length). Check them
 * on the tuner once the rods are on.
 *
 * Earlier history (v8.x, low / medium / high, surge, limits found with the
 * tuner) is in tuft_esp16_breeze_v8_8. Limits still hold for no.1: centre
 * stays 90 (off vertical the held 1.1 m rods jitter), keep sways at +-12 deg
 * or under, +-10 deg faster than ~4 s is rough.
 *
 * CONFIGURATION:
 *   TUFT_ID: 1, 2 or 3, change per board before flashing
 *   PROFILES[]: per-board period scale, angle scale, bend, wind delay,
 *               per-servo angle
 *
 * PIN MAP (same perfboard on all three), servo N numbered bottom-left first:
 *      13 14 15 16    <- top row
 *       9 10 11 12
 *       5  6  7  8
 *       1  2  3  4    <- bottom row
 *   LEDC  : s1-s8  -> GPIO 1,3,4,5,6,7,8,9
 *   MCPWM : s9-s16 -> GPIO 10,11,12,13, 43 (TX), 44 (RX), 14, 15 (pads)
 * TX/RX are free because USB CDC On Boot puts Serial on native USB. The
 * boot ROM prints on GPIO43 at power-on, so s13 may twitch once.
 *
 * Servo power from the buck into the perfboard V+ row only, never the
 * SuperMini's 5V pin. Grounds joined.
 */

#include "driver/mcpwm_prelude.h"
#include "driver/ledc.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "wind_msg.h"

#define VERSION "9.2"
#ifndef TUFT_ID
#define TUFT_ID 1          // 1 long (leads), 2 sparse, 3 dense. Change per board,
#endif                     // or build with -DTUFT_ID=n

// ---------------- CONFIG ----------------

struct Profile {
  const char *name;
  float periodScale;       // every sway period x this; shorter grass swings quicker
  float ampScale;          // every sway angle x this
  bool  bends;             // false: a whole-field bend plays as a wave
  uint32_t windDelayMs;    // how long no.1's wind takes to reach this tuft
  float servoAngle[16];    // per-servo angle x this, bottom-left first
};

const Profile PROFILES[3] = {
  {"no.1 long, back right, leads the wind", 1.00, 1.0, true, 0,
   {1, 1, 1, 1,  1, 1, 1, 1,  1, 1, 1, 1,  1, 1, 1, 1}},
  {"no.2 sparse, mixed lengths", 0.78, 1.0, false, 1200,
   {1, 1, 1, 1,  1, 1, 1, 1,  1, 1, 1, 1,  1, 1, 1, 1}},
  {"no.3 dense, short edges, front left", 1.00, 1.0, true, 2400,
   {0.8, 0.9, 0.9, 0.8,  0.9, 0.4, 1, 0.9,  0.4, 1, 1, 0.9,  0.8, 0.9, 0.9, 0.6}},  // 6, 9, 16 whipped
};
const Profile &PROF = PROFILES[TUFT_ID - 1];
const bool LEADER = TUFT_ID == 1;

// --- link ---
const uint8_t  LINK_CHANNEL    = 1;
const uint32_t LINK_BEAT_MS    = 1000;   // leader repeats the current step this often
const uint32_t LINK_TIMEOUT_MS = 8000;   // follower goes it alone after this much quiet
const float    CATCHUP_MIN_S   = 2.0;    // a late morph still takes at least this long

const int ACTIVE_COUNT = 16;
const int GRID_COLS    = 4;

const int LEDC_COUNT = 8;
const int LEDC_PINS[LEDC_COUNT] = {1, 3, 4, 5, 6, 7, 8, 9};
const int MC_COUNT = 8;
const int MC_PINS[MC_COUNT] = {10, 11, 12, 13, 43, 44, 14, 15};

const int SERVO_HZ = 50;
const int RES_BITS = 14;
const int MIN_US   = 500;
const int MAX_US   = 2400;

const float REST_DEG = 90.0;     // keep at 90: off-vertical, the held rods make the servos jitter

// --- layers (no.1's values; other tufts scale them by their profile) ---
const float SCATTER_DEG = 6.0,  SCATTER_PERIOD_S = 6.0;
const float WAVE_DEG    = 10.0, WAVE_PERIOD_S    = 5.0;   // faster than ~4 s at this depth got rough
const float TURN_DEG    = 10.0, TURN_PERIOD_S    = 5.0;   // the wave on the other slant
const float BEND_DEG    = 8.0,  BEND_PERIOD_S    = 8.0;   // whole field in step, high only
const float LAG_COL = 0.9;       // rad of wave phase per column
const float LAG_ROW = 0.3;       // and per row, so waves cross on a slant

// --- scripts ---
const float FADE_S = 8.0;                         // any pattern morph; shorter = servos hurry more
const float CALM_MIN_S = 40, CALM_MAX_S = 90;     // low + medium
const int   GUST_MIN_WAVES = 2, GUST_MAX_WAVES = 4;
const int   LOW_GUST_PCT = 70;                    // low: else a settle
const float SETTLE_OUT_S = 5.0, SETTLE_IN_S = 8.0;
const float SETTLE_MIN_S = 8, SETTLE_MAX_S = 20;
const int   MED_GUSTS_MIN = 2, MED_GUSTS_MAX = 3;
const float MED_GAP_MIN_S = 10, MED_GAP_MAX_S = 20;
const float HIGH_BASE_MIN_S = 30, HIGH_BASE_MAX_S = 60;
const int   TURN_PCT = 50;                        // share of gusts that cross the other way
const int   BEND_MIN = 2, BEND_MAX = 3;
const int   HIGH_TURN_PCT = 33, HIGH_BEND_PCT = 33;   // else a surge
const float SURGE_DEG[] = {12, 6, 12, WAVE_DEG};    // depths the waves visit, in order
const int   DISPLAY_CYCLES_MIN = 2, DISPLAY_CYCLES_MAX = 3;

float angleTrim[16] = {0};

// --- startup ---
const int   WAKE_GAP_MS = 300;   // one servo at a time
const float FADE_IN_S   = 8.0;   // first level ramp 0 -> full

// -----------------------------------------

const uint32_t TICKS = 1UL << RES_BITS;
const uint32_t FRAME_US = 1000000UL / SERVO_HZ;
const uint32_t MC_RES_HZ = 1000000;   // 1 tick = 1us
const uint32_t MC_PERIOD = 20000;     // 20ms

int ledcCh[LEDC_COUNT];
bool servoOk[16], awake[16];

// MCPWM: one operator + one timer per pair of servos, 3 per group
static mcpwm_timer_handle_t mcTimer[4];
static mcpwm_oper_handle_t  mcOper[4];
static mcpwm_cmpr_handle_t  mcCmp[MC_COUNT];
static mcpwm_gen_handle_t   mcGen[MC_COUNT];

int pinOf(int i) { return i < LEDC_COUNT ? LEDC_PINS[i] : MC_PINS[i - LEDC_COUNT]; }
const char *busOf(int i) { return i < LEDC_COUNT ? "ledc" : "mcpwm"; }

float degToUs(float deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  return MIN_US + (deg / 180.0f) * (MAX_US - MIN_US);
}

// LEDC servo i pulses from hpoint i/16 of the frame; with 8 channels that
// spreads them over the first half, MCPWM pairs take the second half.
uint32_t ledcHpoint(int i) { return i * (TICKS / 16); }

void writeDeg(int i, float deg) {
  if (!servoOk[i] || !awake[i]) return;
  float us = degToUs(deg + angleTrim[i]);
  if (i < LEDC_COUNT) {
    uint32_t duty = (uint32_t)lroundf(us * (float)TICKS / FRAME_US);
    ledc_set_duty_with_hpoint(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ledcCh[i], duty, ledcHpoint(i));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ledcCh[i]);
  } else {
    mcpwm_comparator_set_compare_value(mcCmp[i - LEDC_COUNT], (uint32_t)lroundf(us));
  }
}

// first pulse for servo i: release it from forced-low and send REST
void wake(int i) {
  awake[i] = true;
  writeDeg(i, REST_DEG);
  if (i >= LEDC_COUNT) mcpwm_generator_set_force_level(mcGen[i - LEDC_COUNT], -1, true);
}

bool ledcServosInit() {
  bool ok = true;
  for (int i = 0; i < LEDC_COUNT; i++) {
    ledcCh[i] = i;
    servoOk[i] = ledcAttachChannel(LEDC_PINS[i], SERVO_HZ, RES_BITS, i);
    if (servoOk[i]) ledcWrite(LEDC_PINS[i], 0);   // no pulse until woken
    ok &= servoOk[i];
  }
  return ok;
}

bool mcpwmServosInit() {
  for (int p = 0; p < MC_COUNT / 2; p++) {
    int grp = p / 3;
    mcpwm_timer_config_t tcfg = {};
    tcfg.group_id = grp;
    tcfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
    tcfg.resolution_hz = MC_RES_HZ;
    tcfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
    tcfg.period_ticks = MC_PERIOD;
    if (mcpwm_new_timer(&tcfg, &mcTimer[p]) != ESP_OK) return false;

    mcpwm_operator_config_t ocfg = {};
    ocfg.group_id = grp;
    if (mcpwm_new_operator(&ocfg, &mcOper[p]) != ESP_OK) return false;
    if (mcpwm_operator_connect_timer(mcOper[p], mcTimer[p]) != ESP_OK) return false;

    for (int k = 0; k < 2; k++) {
      int n = p * 2 + k;
      mcpwm_comparator_config_t ccfg = {};
      ccfg.flags.update_cmp_on_tez = true;
      if (mcpwm_new_comparator(mcOper[p], &ccfg, &mcCmp[n]) != ESP_OK) return false;

      mcpwm_generator_config_t gcfg = {};
      gcfg.gen_gpio_num = MC_PINS[n];
      if (mcpwm_new_generator(mcOper[p], &gcfg, &mcGen[n]) != ESP_OK) return false;
      mcpwm_generator_set_force_level(mcGen[n], 0, true);   // limp until woken
      mcpwm_generator_set_action_on_timer_event(mcGen[n],
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                     MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
      mcpwm_generator_set_action_on_compare_event(mcGen[n],
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                       mcCmp[n], MCPWM_GEN_ACTION_LOW));
      mcpwm_comparator_set_compare_value(mcCmp[n], (uint32_t)lroundf(degToUs(REST_DEG)));
    }
    if (mcpwm_timer_enable(mcTimer[p]) != ESP_OK) return false;
  }
  // Start the four timers 2.5ms apart, filling the second half of the frame.
  // They share one clock, so the offsets hold for as long as it runs.
  for (int p = 0; p < MC_COUNT / 2; p++) {
    if (p) delayMicroseconds(2500);
    if (mcpwm_timer_start_stop(mcTimer[p], MCPWM_TIMER_START_NO_STOP) != ESP_OK) return false;
  }
  return true;
}

// ---------------- MOTION ----------------

const int SCATTER = 0, WAVE = 1, TURN = 2, BEND = 3, LAYERS = 4;
const float LAYER_DEG[LAYERS]    = {SCATTER_DEG, WAVE_DEG, TURN_DEG, BEND_DEG};
const char *LAYER_NAMES[LAYERS]  = {"scatter", "wave", "turn", "bend"};
const float LAYER_PERIOD[LAYERS] = {SCATTER_PERIOD_S, WAVE_PERIOD_S,
                                    TURN_PERIOD_S, BEND_PERIOD_S};

const int S_LOW = 1, S_MEDIUM = 2, S_HIGH = 3, DISPLAY_MODE = 0;   // plain LOW/HIGH are Arduino macros
const char *SETTING_NAMES[] = {"display", "low", "medium", "high"};

// this tuft's own speed and depth for each pattern
float layerFreq(int l) { return 2 * PI / (LAYER_PERIOD[l] * PROF.periodScale); }
float layerAmp(int l)  { return LAYER_DEG[l] * PROF.ampScale; }
int   mapLayer(int l)  { return (l == BEND && !PROF.bends) ? WAVE : l; }

// one shared oscillator; each servo sits at its own timing offset on it
float phase = 0;
float freq, freqFrom;   // rad/s
float amp, ampFrom;
int   layer = SCATTER;                              // pattern the grid is on, or heading to
float off[16], offFrom[16], offDelta[16];
float level = 0, fromLevel = 0;
float scatter[16];

// a script is a queue of steps; each morphs the pattern, eases the level, or holds.
// FOLLOW is a follower's step: morph to the state no.1 announced, then hold.
const int HOLD = 0, MIX = 1, LEVEL = 2, DEPTH = 3, FOLLOW = 4;   // DEPTH: target is degrees
struct Step { int kind; int target; float seconds; const char *name; };
Step script[16];
int scriptLen = 0, stepIdx = 0;
unsigned long stepStartMs = 0;

int pinned = DISPLAY_MODE;       // what the user asked for
int setting = S_LOW;             // what is playing now
int cyclesLeft = 0;              // display mode: cycles of this setting still to play

// ---------------- LINK STATE ----------------

const uint8_t WIND_MAGIC = 'T', WIND_PROTO = 1;
const uint8_t WIND_STEP = 1, WIND_COMMAND = 2;
const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// WindMsg, what no.1 says the wind is doing, is in wind_msg.h

bool linkOk = false;             // ESP-NOW came up
uint32_t windSeq = 0;            // leader: current step number
float stepAmpGoal = 0, stepLevelGoal = 0;

bool linked = false;             // follower: hearing no.1
unsigned long lastHeardMs = 0;
uint32_t appliedSeq = 0;
bool anyApplied = false;
float followAmp = 0, followLevel = 0;
char followName[24] = "following";

struct Pending { bool used; unsigned long releaseMs; float morphS; WindMsg m; };
Pending pend[4];

portMUX_TYPE windMux = portMUX_INITIALIZER_UNLOCKED;
WindMsg inbox[4];
volatile int inboxCount = 0;

float smooth(float k) {
  if (k < 0) k = 0;
  if (k > 1) k = 1;
  return k * k * (3 - 2 * k);
}

float randRange(float a, float b) { return a + (b - a) * random(0, 10001) / 10000.0f; }

void add(int kind, int target, float seconds, const char *name) {
  if (scriptLen < 16) script[scriptLen++] = {kind, target, seconds, name};
}

// a gust crosses either way, for variety
void addGustIn() {
  if (random(100) < TURN_PCT) add(MIX, TURN, FADE_S, "gust in (turned)");
  else                        add(MIX, WAVE, FADE_S, "gust in");
}

// where servo i sits on the shared oscillator for each pattern
float layerOffset(int l, int i) {
  int row = i / GRID_COLS, col = i % GRID_COLS;
  switch (l) {
    case SCATTER: return scatter[i];
    case WAVE:    return -(col * LAG_COL + row * LAG_ROW);
    case TURN:    return -(row * LAG_COL + (GRID_COLS - 1 - col) * LAG_ROW);   // bottom to top, other slant
    default:      return 0;                                                   // bend: all in step
  }
}

float wrapPi(float a) {
  a = fmodf(a + PI, 2 * PI);
  if (a < 0) a += 2 * PI;
  return a - PI;
}

int baseLayer(int s) { return s == S_HIGH ? WAVE : SCATTER; }

// the waves deepen, ease off, deepen, settle back; one wave per change and hold
void addSurge() {
  for (unsigned n = 0; n < sizeof(SURGE_DEG) / sizeof(SURGE_DEG[0]); n++) {
    add(DEPTH, (int)SURGE_DEG[n], WAVE_PERIOD_S, "surge");
    if (n + 1 < sizeof(SURGE_DEG) / sizeof(SURGE_DEG[0])) add(HOLD, 0, WAVE_PERIOD_S, "surge");
  }
}

void buildCycle(int s) {
  scriptLen = 0;
  // arrive from wherever the grid is: awake, and on this setting's base layer
  if (level < 1) add(LEVEL, 1, level == 0 ? FADE_IN_S : SETTLE_IN_S, "waking");
  if (layer != baseLayer(s)) add(MIX, baseLayer(s), FADE_S, "to base");

  if (s == S_LOW) {
    add(HOLD, 0, randRange(CALM_MIN_S, CALM_MAX_S), "calm");
    if (random(100) < LOW_GUST_PCT) {
      addGustIn();
      add(HOLD, 0, WAVE_PERIOD_S * random(GUST_MIN_WAVES, GUST_MAX_WAVES + 1), "gust");
      add(MIX, SCATTER, FADE_S, "gust out");
    } else {
      add(LEVEL, 0, SETTLE_OUT_S, "settling");
      add(HOLD, 0, randRange(SETTLE_MIN_S, SETTLE_MAX_S), "still");
      add(LEVEL, 1, SETTLE_IN_S, "waking");
    }
  } else if (s == S_MEDIUM) {
    add(HOLD, 0, randRange(CALM_MIN_S, CALM_MAX_S), "calm");
    int n = random(MED_GUSTS_MIN, MED_GUSTS_MAX + 1);
    for (int g = 0; g < n; g++) {
      if (g) add(HOLD, 0, randRange(MED_GAP_MIN_S, MED_GAP_MAX_S), "lull");
      addGustIn();
      add(HOLD, 0, WAVE_PERIOD_S * random(GUST_MIN_WAVES, GUST_MAX_WAVES + 1), "gust");
      add(MIX, SCATTER, FADE_S, "gust out");
    }
  } else {
    add(HOLD, 0, randRange(HIGH_BASE_MIN_S, HIGH_BASE_MAX_S), "waves");
    int r = random(100);
    if (r >= HIGH_TURN_PCT + HIGH_BEND_PCT) {
      addSurge();
    } else if (r < HIGH_TURN_PCT) {
      add(MIX, TURN, FADE_S, "turn in");
      add(HOLD, 0, TURN_PERIOD_S * random(GUST_MIN_WAVES, GUST_MAX_WAVES + 1), "turned");
      add(MIX, WAVE, FADE_S, "turn out");
    } else {
      add(MIX, BEND, FADE_S, "bend in");
      add(HOLD, 0, BEND_PERIOD_S * random(BEND_MIN, BEND_MAX + 1), "bend");
      add(MIX, WAVE, FADE_S, "bend out");
    }
  }
  stepIdx = -1;
}

// ---------------- WIND (ESP-NOW) ----------------

// leader: tell the others what the wind is doing now
void broadcastWind() {
  if (!linkOk || stepIdx < 0) return;
  WindMsg m = {};
  m.magic = WIND_MAGIC; m.proto = WIND_PROTO; m.type = WIND_STEP; m.from = TUFT_ID;
  m.seq = windSeq;
  m.elapsedMs = millis() - stepStartMs;
  m.seconds = script[stepIdx].seconds;
  m.ampGoal = stepAmpGoal;
  m.levelGoal = stepLevelGoal;
  m.kind = script[stepIdx].kind;
  m.layer = layer;
  m.setting = setting;
  m.pinned = pinned;
  strncpy(m.name, script[stepIdx].name, sizeof(m.name) - 1);
  esp_now_send(BCAST, (const uint8_t *)&m, sizeof(m));
}

// follower: hand a serial key on to the leader
void forwardCommand(char c) {
  WindMsg m = {};
  m.magic = WIND_MAGIC; m.proto = WIND_PROTO; m.type = WIND_COMMAND; m.from = TUFT_ID;
  m.cmd = c;
  esp_now_send(BCAST, (const uint8_t *)&m, sizeof(m));
}

// runs on the WiFi task: just park the message for loop() to read
void onWind(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(WindMsg)) return;
  const WindMsg *m = (const WindMsg *)data;
  if (m->magic != WIND_MAGIC || m->proto != WIND_PROTO || m->from == TUFT_ID) return;
  portENTER_CRITICAL(&windMux);
  if (inboxCount < 4) memcpy(&inbox[inboxCount++], data, sizeof(WindMsg));
  portEXIT_CRITICAL(&windMux);
}

bool windInit() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(LINK_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return false;
  esp_now_register_recv_cb(onWind);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = 0;          // whatever channel we are on
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// ---------------- STEPS ----------------

void startStep(int i) {
  stepIdx = i;
  stepStartMs = millis();
  fromLevel = level;
  ampFrom = amp;
  const Step &st = script[i];
  if (st.kind == MIX) {
    layer = mapLayer(st.target);
    freqFrom = freq;
    for (int n = 0; n < ACTIVE_COUNT; n++) {
      offFrom[n] = off[n];
      offDelta[n] = wrapPi(layerOffset(layer, n) - off[n]);   // the short way round
    }
  }
  if (LEADER) {
    // where this step leaves the wind, so a follower can head straight there
    windSeq++;
    stepAmpGoal   = st.kind == MIX ? LAYER_DEG[layer] : st.kind == DEPTH ? (float)st.target : amp / PROF.ampScale;
    stepLevelGoal = st.kind == LEVEL ? (float)st.target : level;
    broadcastWind();
  }
  Serial.printf("[%s%s] %s for %.0fs\n", SETTING_NAMES[setting],
                pinned == DISPLAY_MODE ? ", display" : "", st.name, st.seconds);
}

void nextCycle() {
  if (pinned != DISPLAY_MODE) {
    setting = pinned;
  } else if (cyclesLeft <= 0) {
    setting = setting == S_HIGH ? S_LOW : setting + 1;
    cyclesLeft = random(DISPLAY_CYCLES_MIN, DISPLAY_CYCLES_MAX + 1);
    Serial.printf("display: %s for %d cycles\n", SETTING_NAMES[setting], cyclesLeft);
  }
  if (pinned == DISPLAY_MODE) cyclesLeft--;
  buildCycle(setting);
  startStep(0);
}

// follower: morph from wherever this tuft is to the state no.1 announced
void followStep(const WindMsg &m, float morphS) {
  setting = m.setting;
  pinned = m.pinned;
  snprintf(followName, sizeof(followName), "%.19s", m.name);
  scriptLen = 1;
  script[0] = {FOLLOW, 0, morphS, followName};
  stepIdx = 0;
  stepStartMs = millis();
  fromLevel = level;
  ampFrom = amp;
  freqFrom = freq;
  layer = mapLayer(m.layer);
  followAmp = m.ampGoal * PROF.ampScale;
  followLevel = m.levelGoal;
  for (int n = 0; n < ACTIVE_COUNT; n++) {
    offFrom[n] = off[n];
    offDelta[n] = wrapPi(layerOffset(layer, n) - off[n]);
  }
  Serial.printf("[%s, from no.1] %s, %s over %.1fs\n",
                SETTING_NAMES[setting], followName, LAYER_NAMES[layer], morphS);
}

void updateScript() {
  if (stepIdx < 0 || stepIdx >= scriptLen) { nextCycle(); return; }
  const Step &st = script[stepIdx];
  float k = smooth((millis() - stepStartMs) / 1000.0f / st.seconds);
  if (st.kind == MIX || st.kind == FOLLOW) {
    amp = ampFrom + ((st.kind == MIX ? layerAmp(layer) : followAmp) - ampFrom) * k;
    freq = freqFrom + (layerFreq(layer) - freqFrom) * k;
    for (int n = 0; n < ACTIVE_COUNT; n++) off[n] = offFrom[n] + offDelta[n] * k;
    if (st.kind == FOLLOW) level = fromLevel + (followLevel - fromLevel) * k;
  }
  else if (st.kind == DEPTH)
    amp = ampFrom + (st.target * PROF.ampScale - ampFrom) * k;
  else if (st.kind == LEVEL)
    level = fromLevel + (st.target - fromLevel) * k;
  if (k >= 1) {
    if (st.kind == FOLLOW) return;   // hold here until no.1's next step arrives
    if (stepIdx + 1 < scriptLen) startStep(stepIdx + 1);
    else nextCycle();
  }
}

float swayOffset(int i) { return level * amp * PROF.servoAngle[i] * sinf(phase + off[i]); }

// pin high and go straight into a surge, then carry on with high
void surgeNow() {
  pinned = setting = S_HIGH;
  scriptLen = 0;
  if (level < 1) add(LEVEL, 1, SETTLE_IN_S, "waking");
  if (layer != WAVE) add(MIX, WAVE, FADE_S, "to base");
  addSurge();
  Serial.println("setting: high, surge now");
  startStep(0);
}

// a serial key, typed here or passed on by a follower
void handleCommand(char c) {
  if (c == 's') { surgeNow(); return; }
  if (c < '0' || c > '3') return;
  pinned = c - '0';
  cyclesLeft = 0;
  if (pinned == DISPLAY_MODE) setting = S_HIGH;   // display restarts at low
  Serial.printf("setting: %s\n", SETTING_NAMES[pinned]);
  nextCycle();
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c != 's' && (c < '0' || c > '3')) continue;
    if (!LEADER && linked) {
      forwardCommand(c);
      Serial.printf("passed '%c' on to no.1\n", c);
    } else {
      handleCommand(c);
    }
  }
}

// follower: queue what no.1 said, to land after this tuft's wind delay
void hearWind(const WindMsg &m) {
  if (m.type != WIND_STEP || m.from != 1) return;
  lastHeardMs = millis();
  if (!linked) {
    linked = true;
    Serial.println("hearing no.1, following its wind");
  }
  if (anyApplied && m.seq == appliedSeq) return;
  for (auto &p : pend) if (p.used && p.m.seq == m.seq) return;

  uint32_t late = m.elapsedMs;
  uint32_t wait = PROF.windDelayMs > late ? PROF.windDelayMs - late : 0;
  float behindS = late > PROF.windDelayMs ? (late - PROF.windDelayMs) / 1000.0f : 0;
  // a hold still gets a full fade, in case this tuft was somewhere else
  float morphS = m.kind == HOLD ? FADE_S : max(CATCHUP_MIN_S, m.seconds - behindS);
  for (auto &p : pend) {
    if (!p.used) { p = {true, millis() + wait, morphS, m}; return; }
  }
}

void runLink() {
  WindMsg got[4];
  int n;
  portENTER_CRITICAL(&windMux);
  n = inboxCount;
  memcpy(got, inbox, n * sizeof(WindMsg));
  inboxCount = 0;
  portEXIT_CRITICAL(&windMux);

  for (int i = 0; i < n; i++) {
    if (LEADER) {
      if (got[i].type == WIND_COMMAND) {
        Serial.printf("no.%d asked for '%c'\n", got[i].from, got[i].cmd);
        handleCommand(got[i].cmd);
      }
    } else {
      hearWind(got[i]);
    }
  }

  if (LEADER) {
    static unsigned long lastBeat = 0;
    if (millis() - lastBeat >= LINK_BEAT_MS) { lastBeat = millis(); broadcastWind(); }
    return;
  }

  // release queued steps in the order they were sent, once their wind arrives
  while (true) {
    Pending *next = nullptr;
    for (auto &p : pend)
      if (p.used && (!next || p.m.seq < next->m.seq)) next = &p;
    if (!next || (long)(millis() - next->releaseMs) < 0) break;
    followStep(next->m, next->morphS);
    appliedSeq = next->m.seq;
    anyApplied = true;
    next->used = false;
  }

  if (linked && millis() - lastHeardMs > LINK_TIMEOUT_MS) {
    linked = false;
    for (auto &p : pend) p.used = false;
    Serial.println("lost no.1, carrying on alone");
    nextCycle();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);      // never let printing stall the servos
  delay(2500);
  Serial.println();
  Serial.printf("=== Tuft direct-ESP breeze v" VERSION ", tuft %d ===\n", TUFT_ID);
  Serial.printf("%s: periods x%.2f, angles x%.2f, wind delay %lu ms\n", PROF.name,
                PROF.periodScale, PROF.ampScale, (unsigned long)PROF.windDelayMs);
  Serial.println("https://github.com/sui001/tuft/tree/master/firmware/tuft_esp16_breeze_v9_2");
  Serial.println("serial: 1 low, 2 medium, 3 high, 0 display, s surge now (any tuft steers all)");
  randomSeed(esp_random());
  for (int i = 0; i < ACTIVE_COUNT; i++) off[i] = scatter[i] = randRange(0, 2 * PI);
  freq = layerFreq(SCATTER);
  amp = layerAmp(SCATTER);

  bool lOk = ledcServosInit();
  bool mOk = mcpwmServosInit();
  for (int n = 0; n < MC_COUNT; n++) servoOk[LEDC_COUNT + n] = mOk;
  Serial.printf("LEDC %s, MCPWM %s\n", lOk ? "OK" : "FAILED", mOk ? "OK" : "FAILED");

  Serial.printf("WAKE one at a time to %.0f deg\n", REST_DEG);
  for (int i = 0; i < ACTIVE_COUNT; i++) {
    Serial.printf("  s%-2d GPIO%-2d %-5s %s\n", i + 1, pinOf(i), busOf(i),
                  servoOk[i] ? "" : "FAILED");
    if (servoOk[i]) wake(i);
    delay(WAKE_GAP_MS);
  }

  linkOk = windInit();
  Serial.printf("ESP-NOW %s, %s\n", linkOk ? "OK" : "FAILED, running alone",
                LEADER ? "leading the wind" : "listening for no.1");

  setting = S_HIGH;                // display steps round to low first
  nextCycle();                     // a follower plays its own loop until it hears no.1
}

void loop() {
  readSerial();
  if (linkOk) runLink();

  static unsigned long lastMs = millis();
  float dt = (millis() - lastMs) / 1000.0f;
  lastMs = millis();
  if (dt > 0.1f) dt = 0.1f;

  phase += freq * dt;
  if (phase > 2 * PI) phase -= 2 * PI;
  updateScript();

  for (int i = 0; i < ACTIVE_COUNT; i++) writeDeg(i, REST_DEG + swayOffset(i));

  static unsigned long lastReport = 0;
  if (millis() - lastReport > 6000) {
    lastReport = millis();
    int up = 0;
    for (int i = 0; i < ACTIVE_COUNT; i++) if (servoOk[i]) up++;
    const char *link = LEADER ? "leading" : linked ? "following no.1" : "alone";
    Serial.printf("v%s tuft %d %s, %s: %s, %d/%d up, level %.2f, %s +-%.1f deg, %.1f s\n",
                  VERSION, TUFT_ID, link, SETTING_NAMES[setting], script[stepIdx].name,
                  up, ACTIVE_COUNT, level, LAYER_NAMES[layer], amp, 2 * PI / freq);
  }

  delay(1000 / SERVO_HZ);
}

/*
 * FLASHING, per board (Arduino CLI, board left at the default S3 options
 * apart from USB CDC On Boot):
 *   1. Set TUFT_ID at the top: 1 for the long tuft (back right), 2 sparse,
 *      3 dense (front left).
 *   2. arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc .
 *   3. arduino-cli upload -p COMxx --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc .
 * Only one board may be TUFT_ID 1. Power-up order does not matter: a
 * follower plays alone until it hears no.1, then morphs into its wind.
 */
