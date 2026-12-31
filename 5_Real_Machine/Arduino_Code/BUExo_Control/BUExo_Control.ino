/* BU-Exo Control: safe start and walking of the NeuroGait lower-limb exoskeleton (ESP32 or Arduino Mega 2560, 4x Cytron MD10-POT)
   Author: Mahmoud Shamekh, Benha University, MAM 433.  Version 2.0, 2026-12-24. Replaces 1.9.
   Pins: Schematic_NeuroGait_PCB_ALL_2024-07-10 (github.com/morsy456). The control code is new.
   New in 2.0: less shaking in the walk. The real 1.9 walk was accurate (0.8 deg on average) but moved in small steps: stop, then jump. Three changes:
   the target curve is smooth in speed, the motor crosses the play around zero gradually, and the walk reacts sooner (KP_W, KI_W).
   Going to an angle (g) is unchanged. Taught angles stay saved.
   New in 1.9: smooth walking. The first real walk (Gentle, 1.8) had knee jumps up to 11 deg, because the full starting push came at every change of
   direction even when the joint was already ahead. Now the push grows only as the joint falls behind. Taught angles stay saved.
   New in 1.8: play between motor and leg (b3 6 = 6 deg on the right hip). The sensor sits on the motor side, and the weight of the leg
   always rests it on the side of the play nearer to hanging, so the leg angle = the motor side angle less the play.
   New in 1.7: the power limit grows with the measured angle, because a lifted leg weighs more on its motor (the real hip stopped at 13 of 25 deg).
   New in 1.6: a knee is measured while its own weight helps it, so each joint uses the larger starting power of its leg. n forgets all taught angles. A joint shows 0 until it is taught.
   New in 1.5: the power each real joint needs to start moving (measured by the test push) is added to its drive and its power limit.
   New in 1.4: the test pushes (m, +, -) start gently and grow until the sensor sees the joint move, then print the power it took.
   New in 1.3: the same file also runs on a classic ESP32 (ESP32 Dev Module). ESP32 inputs take 3.3 V at most.
   Since 1.2: works with one joint, one leg or both legs (j), goes to an angle and holds it (g), checks one motor before calibration (m).
   Since 1.1: works with the page BU-Exo_Site (Real machine), stops if the page or USB cable is lost,
   and allows more power and speed only after a clean 20 s walk at low power.

   EMPTY MACHINE ON ITS STAND ONLY. Nobody wears it. One hand on the motor power switch.
   Motor power is switched ON last and OFF first.

   Serial Monitor: 115200 baud, "Newline".  While anything moves, ANY key stops it.
     ?        status                          e        watch the encoders (motors off)
     z        this pose is zero (legs straight, hanging)
     c1 45    joint 1 was just turned by hand from zero to +45 deg: learn its scale (hip forward = +, knee bent = -)
     1+  1-   move joint 1 for 0.4 s, low power: learns the motor direction (knee: bend it 30 deg by hand first)
     m4+ m4-  check motor 4 before calibration: a short push that grows until the joint moves (1 s at most), then it prints how far the sensor counted
     j34      use only joints 3 and 4 (right leg). j12 = left leg, j1234 = both. After power-up: both
     g4 -30   go to -30 deg slowly (20 deg/s at most) and hold for 15 s, then motors off. Another g may follow while it holds
     p60      power limit, 30..100 of 255     a40      stride size 20..100 %      t12   seconds per stride 6..30
              after one clean 20 s walk since power-up: power up to 220, stride down to 4 s
     w        walk for 20 s (locked until every joint is calibrated and tested)
     n        forget all taught angles          b3 6     right hip has 6 deg of play
     s        save calibration                r        clear a fault
     .        heartbeat from the page while walking: once it starts, 1.5 s without it stops the walk
   Joints: 1 left knee, 2 left hip, 3 right hip, 4 right knee.                                              */
#include <Arduino.h>
#include <EEPROM.h>
#if defined(ESP32)
#include <freertos/FreeRTOS.h>
portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
#define LOCKED(code) { portENTER_CRITICAL(&lock_); code portEXIT_CRITICAL(&lock_); }
#define ISR_FN IRAM_ATTR
#else
#include <util/atomic.h>
#define LOCKED(code) ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { code }
#define ISR_FN
#endif
#include "gait_table.h"

const uint8_t N = 4;
const char* const NAME[N] = {"left knee", "left hip", "right hip", "right knee"};
#if defined(ESP32)
const uint8_t PWM_PIN[N] = {33, 27, 25, 26}, DIR_PIN[N] = {19, 18, 16, 17}, ENC_A[N] = {32, 23, 21, 22}, ENC_B[N] = {5, 4, 13, 14};
void pwmWrite(uint8_t i, int v) { ledcWrite(i, v); }                 // 8 bit, 1 kHz
#else
const uint8_t PWM_PIN[N] = {6, 7, 8, 9}, DIR_PIN[N] = {17, 16, 4, 5}, ENC_A[N] = {19, 18, 2, 3}, ENC_B[N] = {10, 11, 12, 13};
void pwmWrite(uint8_t i, int v) { analogWrite(PWM_PIN[i], v); }
#endif
const bool KNEE[N] = {true, false, false, true}, LEFT[N] = {true, true, false, false};
const float LO[N] = {-75, -28, -28, -75}, HI[N] = {5, 32, 32, 5};     // deg, inside the walking curve + margin

const float KP = 9.0, KD = 0.25, KV = 1.25, KF = 14, KFR = 0.7, KI_MOVE = 18, LIFT_HIP = 240, LIFT_KNEE = 100, I_MAX = 40, KP_W = 14, KI_W = 10, XW = 2;   // PWM per deg, deg.s, deg/s; _W = in the walk; XW = deg around zero over which the play is crossed; KF = friction push (PWM) until it is measured, then KFR x the measured starting power
const uint8_t JOG_PWM = 20, JOG_MAX = 100, FR_FREE = 21; const uint16_t JOG_MS = 1000;   // a test push starts at 20 and grows to 100 of 255 until the sensor sees the joint move (the direction test, with its sensor already proven, up to 160)
const float WALK_S = 20, RAMP_S = 4;

struct Cal { uint32_t magic; float degPerCount[N]; int8_t motorSign[N]; uint8_t ok; uint8_t fr[N]; float play[N]; } cal;   // fr = starting power, 0 = not measured
const uint32_t MAGIC = 0x4E470108UL;

#if defined(ESP32)
void commit() { EEPROM.commit(); }
#else
void commit() {}
#endif
volatile long cnt[N];
float ang[N], vel[N], prevAng[N], integ[N], ref_[N], refV[N], tErr[N], tStall[N], tAway[N], xm[N], xr_[N];   // xm = motor side angle, xr_ = its target in the walk
int pwm_[N];
enum State : uint8_t { IDLE, WATCH, JOG, WALK, FAULT, MOVE } state = IDLE;
uint8_t mask = 15, act = 0, proven = 0, jogJ, zeroed = 0, powerCap = 60, amp = 40; int8_t jogDir; float strideS = 12, tWalk = 0, phase = 0;
long jogStart; uint32_t beat = 0, jogT0, lastCtl, lastTel;
float from_[N], goal[N], tGo[N], dur[N], tHold = 0; bool rawJog = false, told = true; uint16_t jogMv = 0; uint8_t jogP = JOG_PWM;   // g: smooth move from from_ to goal in dur seconds
const float MOVE_V = 20, HOLD_S = 15, KNEE_GO[2] = {-65, 0}, HIP_GO[2] = {-20, 25};
char buf[16]; uint8_t len = 0;

uint8_t lastA[N];
template <uint8_t I> void ISR_FN isr() {                              // a slow or noisy edge can fire twice: count only a real change of A
#if defined(ESP32)
  portENTER_CRITICAL_ISR(&lock_);
#endif
  uint8_t a = digitalRead(ENC_A[I]); if (a != lastA[I]) { lastA[I] = a; if (a == digitalRead(ENC_B[I])) cnt[I] = cnt[I] - 1; else cnt[I] = cnt[I] + 1; }
#if defined(ESP32)
  portEXIT_CRITICAL_ISR(&lock_);
#endif
}
float legOf(uint8_t i, float x) { float s = KNEE[i] ? -1 : 1, y = s * x; return y > cal.play[i] ? x - s * cal.play[i] : y < 0 ? x : 0; }   // x = motor side, taught while a hand lifts the leg
long count(uint8_t i) { long c; LOCKED(c = cnt[i];) return c; }

int frOf(uint8_t i) { uint8_t a = cal.fr[i], b = cal.fr[i ^ 1]; return !a ? 0 : a > b ? a : b; }   // i ^ 1 = the other joint of the same leg
int capOf(uint8_t i) { int f = frOf(i); return min(220, (int)powerCap + (f > FR_FREE ? f - FR_FREE + (int)((KNEE[i] ? LIFT_KNEE : LIFT_HIP) * sin(min((float)fabs(ang[i]), 90.0f) * 0.01745f)) : 0)); }   // same useful force on a stiff joint
void drive(uint8_t i, int u) {                                       // u in the joint's own + direction
  int cap = capOf(i); u = constrain(u, -cap, cap); pwm_[i] = u;
  int m = u * cal.motorSign[i]; digitalWrite(DIR_PIN[i], m < 0 ? HIGH : LOW); pwmWrite(i, abs(m));
}
void allOff() { for (uint8_t i = 0; i < N; i++) { pwmWrite(i, 0); pwm_[i] = 0; integ[i] = 0; } }
void fault(uint8_t i, const __FlashStringHelper* why) { allOff(); state = FAULT; proven = 0; Serial.print(F("# FAULT ")); Serial.print(NAME[i]); Serial.print(F(": ")); Serial.print(why); Serial.println(F(". Motors off. Fix it, then r")); }

float table(const int16_t* t, float u) {                              // cubic B-spline: the target speed never jumps from one table point to the next
  u -= floor(u); float x = u * 50; uint8_t i = (uint8_t)x; if (i > 49) i = 49; float f = x - i, g = 1 - f, f2 = f * f, f3 = f2 * f;
  float p0 = (int16_t)pgm_read_word(&t[(i + 49) % 50]), p1 = (int16_t)pgm_read_word(&t[i]), p2 = (int16_t)pgm_read_word(&t[(i + 1) % 50]), p3 = (int16_t)pgm_read_word(&t[(i + 2) % 50]);
  return (g * g * g * p0 + (3 * f3 - 6 * f2 + 4) * p1 + (-3 * f3 + 3 * f2 + 3 * f + 1) * p2 + f3 * p3) / 60;
}
float motorOf(uint8_t i, float r) {                                   // where the motor side must stand for the leg to be at r: it crosses the play smoothly around zero
  float s = KNEE[i] ? -1 : 1, u = constrain((s * r + XW) / (2 * XW), 0.0f, 1.0f); return r + s * cal.play[i] * u * u * (3 - 2 * u);
}

bool ready(bool say) {
  bool good = true;
  for (uint8_t i = 0; i < N; i++) {
    if (!(mask & (1 << i))) continue;
    bool z = zeroed, c = cal.ok & (1 << i), j = cal.ok & (16 << i), p = fabs(ang[i]) < 8;
    if (z && c && j && p) continue; good = false; if (!say) continue;
    Serial.print(F("# not ready: ")); Serial.print(NAME[i]); if (!z) Serial.print(F(", zero (z)")); if (!c) Serial.print(F(", scale (c)")); if (!j) Serial.print(F(", direction (+)")); if (z && c && !p) Serial.print(F(", not near zero")); Serial.println();
  }
  return good;
}
void status() {
  Serial.print(F("# state ")); Serial.print(state); Serial.print(F("  power ")); Serial.print(powerCap); Serial.print(F("/255  size ")); Serial.print(amp); Serial.print(F(" %  stride ")); Serial.print(strideS, 1); Serial.print(F(" s  proven ")); Serial.print(proven);
  Serial.print(F("  joints ")); for (uint8_t i = 0; i < N; i++) if (mask & (1 << i)) Serial.print(i + 1); Serial.println();
  for (uint8_t i = 0; i < N; i++) { Serial.print(F("#  ")); Serial.print(i + 1); Serial.print(' '); Serial.print(NAME[i]); Serial.print(F("  count ")); Serial.print(count(i)); Serial.print(F("  deg/count ")); Serial.print(cal.degPerCount[i], 5); Serial.print(F("  angle ")); Serial.print(ang[i], 1); Serial.print(F("  starts at power ")); Serial.println(cal.fr[i]); }
  if (ready(true)) Serial.println(F("# READY: w walks for 20 s"));
}
void limits() { powerCap = constrain(powerCap, 30, proven ? 220 : 100); strideS = constrain(strideS, proven ? 4.0f : 6.0f, 30.0f); }
void stopAll(const __FlashStringHelper* why) { allOff(); if (state != FAULT) state = IDLE; Serial.print(F("# STOP: ")); Serial.println(why); }

void go(int k, float a, bool given) {
  if (k < 0 || k >= N || !given) { Serial.println(F("# need: g4 -30")); return; }
  const float* L = KNEE[k] ? KNEE_GO : HIP_GO;
  if (!(mask & (1 << k))) { Serial.println(F("# this joint is not in use, see j")); return; }
  if (!zeroed || !(cal.ok & (1 << k)) || !(cal.ok & (16 << k))) { Serial.print(F("# not ready: ")); Serial.print(NAME[k]); Serial.println(F(", needs zero (z), scale (c) and direction (+)")); return; }
  if (a < L[0] || a > L[1]) { Serial.print(F("# angle refused: ")); Serial.print(NAME[k]); Serial.print(F(" goes from ")); Serial.print(L[0], 0); Serial.print(F(" to ")); Serial.println(L[1], 0); return; }
  if (ang[k] < LO[k] || ang[k] > HI[k]) { Serial.println(F("# this joint is past its limit, bring it back by hand first")); return; }
  if (state != MOVE) { act = 0; beat = 0; state = MOVE; }
  if (!(act & (1 << k))) { act |= 1 << k; ref_[k] = ang[k]; integ[k] = tErr[k] = tStall[k] = tAway[k] = 0; }
  from_[k] = ref_[k]; goal[k] = a; tGo[k] = 0; dur[k] = constrain(1.875f * (float)fabs(a - ref_[k]) / MOVE_V, 1.0f, 30.0f); tHold = 0; told = false;
  Serial.print(F("# GO ")); Serial.print(NAME[k]); Serial.print(F(" to ")); Serial.println(a, 1);
}

void command(char* s) {
  char c = s[0]; int j = c - '1';
  if (state == FAULT && c != 'r' && c != '?' && c != 'e' && c != 'j') { Serial.println(F("# in FAULT, send r first")); return; }
  if (j >= 0 && j < N && (s[1] == '+' || s[1] == '-')) {
    if (!zeroed) { Serial.println(F("# zero first (z)")); return; }
    if (!(cal.ok & (1 << j))) { Serial.println(F("# scale first (c)")); return; }
    if (KNEE[j] ? (ang[j] > -14 || ang[j] < -55) : fabs(ang[j]) > 15) { Serial.println(KNEE[j] ? F("# bend this knee about 30 deg by hand first, away from its stop") : F("# bring this hip near zero first")); return; }
    jogJ = j; jogDir = s[1] == '+' ? 1 : -1; jogStart = count(j); jogT0 = millis(); jogMv = 0; jogP = JOG_PWM; rawJog = false; state = JOG; return;
  }
  switch (c) {
    case '?': status(); break;
    case 'b': { int k = s[1] - '1'; float d = atof(s + 2); if (k < 0 || k >= N || d < 0 || d > 12) { Serial.println(F("# need: b3 6 (play in degrees, 0 to 12)")); break; } cal.play[k] = d; Serial.print(F("# ")); Serial.print(NAME[k]); Serial.print(F(" play ")); Serial.println(d, 1); break; }
    case 'n': allOff(); state = IDLE; zeroed = 0; cal.ok = 0; for (uint8_t i = 0; i < N; i++) { cal.motorSign[i] = 1; cal.fr[i] = 0; } cal.magic = MAGIC; EEPROM.put(0, cal); commit(); Serial.println(F("# forgot all taught angles")); break;
    case 'e': state = state == FAULT ? FAULT : WATCH; Serial.println(F("# turn the joints by hand, motors are off")); break;
    case 'z': LOCKED(for (uint8_t i = 0; i < N; i++) cnt[i] = 0;) for (uint8_t i = 0; i < N; i++) { prevAng[i] = ang[i] = 0; vel[i] = 0; } zeroed = 1; Serial.println(F("# zero set")); break;
    case 'c': { int k = s[1] - '1'; float d = atof(s + 2); long n = (k >= 0 && k < N) ? count(k) : 0;
      if (!zeroed || k < 0 || k >= N || fabs(d) < 15 || fabs(d) > 120 || labs(n) < 40) { Serial.println(F("# need: z first, then turn the joint 15..120 deg by hand, then c1 45")); break; }
      cal.degPerCount[k] = d / n; cal.ok |= (1 << k); cal.ok &= ~(16 << k); prevAng[k] = d; ang[k] = legOf(k, d); vel[k] = 0; Serial.print(F("# ")); Serial.print(NAME[k]); Serial.print(F(" deg/count = ")); Serial.println(cal.degPerCount[k], 5); break; }
    case 'm': { int k = s[1] - '1'; if (k < 0 || k >= N || (s[2] != '+' && s[2] != '-')) { Serial.println(F("# need: m4+ or m4-")); break; }
      jogJ = k; jogDir = s[2] == '+' ? 1 : -1; jogStart = count(k); jogT0 = millis(); jogMv = 0; jogP = JOG_PWM; rawJog = true; state = JOG; break; }
    case 'j': { uint8_t m = 0; for (char* q = s + 1; *q; q++) if (*q >= '1' && *q <= '4') m |= 1 << (*q - '1'); if (!m) { Serial.println(F("# need: j34, j12 or j1234")); break; }
      if (m != mask) proven = 0; mask = m; limits(); break; }
    case 'g': go(s[1] - '1', atof(s + 2), s[1] && s[2] == ' ' && s[3]); break;
    case 'p': powerCap = constrain(atoi(s + 1), 30, 220); limits(); status(); break;
    case 'a': amp = constrain(atoi(s + 1), 20, 100); status(); break;
    case 't': strideS = atof(s + 1); limits(); status(); break;
    case 's': cal.magic = MAGIC; EEPROM.put(0, cal); commit(); Serial.println(F("# saved (zero is never saved: send z after every power-up)")); break;
    case 'r': allOff(); state = IDLE; for (uint8_t i = 0; i < N; i++) tErr[i] = tStall[i] = tAway[i] = 0; Serial.println(F("# cleared")); break;
    case 'w': if (!ready(true)) break; if (amp > 60 && powerCap < 90) { Serial.println(F("# size above 60 % needs power 90 (p90)")); break; } if (strideS < 6 && powerCap < 180) { Serial.println(F("# a stride under 6 s needs power 180 (p180)")); break; } tWalk = 0; for (uint8_t i = 0; i < N; i++) { integ[i] = tErr[i] = tStall[i] = tAway[i] = 0; } beat = 0; state = WALK; Serial.println(F("# WALK 20 s. Any key stops.")); break;
    default: allOff(); state = IDLE; Serial.println(F("# stopped. ? for status"));
  }
}

bool track(uint8_t i, float r, float rv, float dt) {                  // one joint follows r; false = it stopped itself
  ref_[i] = r; float e = r - ang[i];
  if (state == WALK) { float q = motorOf(i, r); rv = tWalk <= dt * 1.5 ? 0 : (q - xr_[i]) / dt; xr_[i] = q; e = q - xm[i]; }   // the walk is followed on the motor side, so the play never opens a sudden error
  refV[i] = rv; float im = state == MOVE ? 0.7f * capOf(i) : max((float)I_MAX, 0.5f * capOf(i)); if (rv != 0 || fabs(e) > 0.7 || !cal.fr[i]) integ[i] = constrain(integ[i] + (state == MOVE ? KI_MOVE : KI_W) * e * dt, -im, im);   // holding a leg up needs a larger steady push
  // the starting push grows as the joint falls behind (none when it is 1 deg ahead, full when 2 deg behind)
  int u = (int)((state == MOVE ? KP : KP_W) * e + integ[i] + (cal.fr[i] ? KFR * frOf(i) * constrain(((rv > 0 ? e : -e) + 1) * 0.33f, 0.0f, 1.0f) : KF) * constrain(rv * 0.5, -1, 1) + KV * rv + KD * (rv - vel[i])); drive(i, u); u = pwm_[i];
  tErr[i] = fabs(e) > 20 ? tErr[i] + dt : 0;
  tStall[i] = (abs(u) >= 0.7 * capOf(i) && fabs(vel[i]) < 1.5 && (state == WALK || fabs(e) > 3)) ? tStall[i] + dt : 0;
  tAway[i] = (abs(u) > 20 && fabs(vel[i]) > 12 && (u > 0) != (vel[i] > 0) && fabs(e) > 4) ? tAway[i] + dt : 0;
  if (ang[i] < LO[i] - 3 || ang[i] > HI[i] + 3) { fault(i, F("outside its angle limits")); return false; }
  if (tErr[i] > 0.2) { fault(i, F("more than 20 deg from the target")); return false; }
  if (tStall[i] > (state == MOVE ? 0.3f : 0.5f)) { fault(i, F("pushed but did not move: jammed, or its encoder is unplugged")); return false; }
  if (tAway[i] > 0.12) { fault(i, F("moves against its command")); return false; }
  return true;
}

void control(float dt) {
  for (uint8_t i = 0; i < N; i++) { float x = xm[i] = cal.ok & (1 << i) ? count(i) * cal.degPerCount[i] : 0; ang[i] = legOf(i, x); float v = (x - prevAng[i]) / dt; prevAng[i] = x; vel[i] += 0.3 * (v - vel[i]); }
  if (state == JOG) {
    uint8_t i = jogJ; long moved = count(i) - jogStart; float d = moved * cal.degPerCount[i];
    uint16_t el = millis() - jogT0; if (!jogMv && labs(moved) >= 4) { jogMv = el ? el : 1; cal.fr[i] = jogP; }
    if (!jogMv) jogP = constrain(JOG_PWM + (int)(el * 2 / 25), (int)JOG_PWM, rawJog ? (int)JOG_MAX : 160);           // still stuck: push a little harder
    if ((jogMv ? el - jogMv < (rawJog ? 150 : 250) : el < (rawJog ? JOG_MS : 1800)) && (rawJog || fabs(d) < 12)) { int m = jogDir * jogP * (rawJog ? 1 : cal.motorSign[i]); pwm_[i] = m; digitalWrite(DIR_PIN[i], m < 0 ? HIGH : LOW); pwmWrite(i, abs(m)); return; }
    allOff(); state = IDLE;
    if (rawJog) { Serial.print(F("# check ")); Serial.print(NAME[i]); Serial.print(F(": the sensor counted ")); Serial.print(moved); Serial.print(F(" at power ")); Serial.println(jogP); if (labs(moved) < 4) Serial.println(F("# the sensor saw nothing. If the joint moved: sensor wiring. If it did not: driver, fuse, red button or motor wiring")); return; }
    Serial.print(F("# ")); Serial.print(NAME[i]); Serial.print(F(" moved ")); Serial.print(d, 1); Serial.print(F(" deg at power ")); Serial.println(jogP);
    if (fabs(d) < 1) { cal.ok &= ~(16 << i); Serial.println(F("# it did not move, or its encoder is not connected")); return; }
    if (d * jogDir < 0) { cal.motorSign[i] = -cal.motorSign[i]; Serial.println(F("# motor direction flipped in software, test it again")); cal.ok &= ~(16 << i); return; }
    cal.ok |= (16 << i); Serial.println(F("# direction is right")); return;
  }
  if (state != WALK && state != MOVE) return;
  if (beat && millis() - beat > 1500) { stopAll(F("lost the page or the USB cable")); return; }
  if (state == MOVE) {
    bool there = true;
    for (uint8_t i = 0; i < N; i++) { if (!(act & (1 << i))) { ref_[i] = ang[i]; continue; }
      tGo[i] += dt; float u = constrain(tGo[i] / dur[i], 0.0f, 1.0f), r = from_[i] + (goal[i] - from_[i]) * u * u * u * (10 - 15 * u + 6 * u * u);
      if (!track(i, r, (r - ref_[i]) / dt, dt)) return; if (tGo[i] < dur[i] + 3) there = false; }
    if (there && !told) { told = true; for (uint8_t i = 0; i < N; i++) if (act & (1 << i)) { Serial.print(F("# AT ")); Serial.print(NAME[i]); Serial.print(F(" target ")); Serial.print(goal[i], 1); Serial.print(F(" measured ")); Serial.println(ang[i], 1); } }
    if (there && (tHold += dt) > HOLD_S) stopAll(F("hold finished"));
    return;
  }
  tWalk += dt; float k = tWalk < RAMP_S ? tWalk / RAMP_S : tWalk > WALK_S - RAMP_S ? (WALK_S - tWalk) / RAMP_S : 1; k = constrain(k, 0, 1); k = k * k * (3 - 2 * k) * amp * 0.01;
  if (tWalk > WALK_S) { proven = 1; stopAll(F("walk finished")); return; }
  phase += dt / strideS; phase -= floor(phase);
  for (uint8_t i = 0; i < N; i++) { if (!(mask & (1 << i))) { ref_[i] = ang[i]; continue; }
    float r = k * table(KNEE[i] ? KNEE_T : HIP_T, phase + (LEFT[i] ? 0.5 : 0)); if (!track(i, r, tWalk <= dt * 1.5 ? 0 : (r - ref_[i]) / dt, dt)) return; }
}

void telemetry() {   // first 13 fields = right leg in the Studio V2.4 format (field 13 is 0: this machine has no current sensor)
  if (state == IDLE || state == FAULT) return;
  Serial.print(F("RIG,")); Serial.print(millis()); Serial.print(state == WALK ? F(",P,") : state == MOVE ? F(",G,") : F(",S,")); Serial.print(phase, 3);
  const float v[6] = {ref_[2], ref_[3], ref_[2], ref_[3], ang[2], ang[3]};
  for (uint8_t i = 0; i < 6; i++) { Serial.print(','); Serial.print(v[i], 1); if (i == 3) Serial.print(F(",0,0")); }
  Serial.print(F(",0,N")); const float L[4] = {ref_[1], ref_[0], ang[1], ang[0]}; for (uint8_t i = 0; i < 4; i++) { Serial.print(','); Serial.print(L[i], 1); }
  for (uint8_t i = 0; i < N; i++) { Serial.print(','); Serial.print(pwm_[i]); }
  if (state == WATCH) for (uint8_t i = 0; i < N; i++) { Serial.print(','); Serial.print(count(i)); }
  Serial.println();
}

#if defined(ESP32)
void pwmInit(uint8_t i) { ledcSetup(i, 1000, 8); ledcAttachPin(PWM_PIN[i], i); ledcWrite(i, 0); }
#else
void pwmInit(uint8_t) {}
#endif
void setup() {
  for (uint8_t i = 0; i < N; i++) { digitalWrite(PWM_PIN[i], LOW); pinMode(PWM_PIN[i], OUTPUT); pwmInit(i); pinMode(DIR_PIN[i], OUTPUT); pinMode(ENC_A[i], INPUT_PULLUP); pinMode(ENC_B[i], INPUT_PULLUP); lastA[i] = digitalRead(ENC_A[i]); }
  Serial.begin(115200);
#if defined(ESP32)
  EEPROM.begin(sizeof(cal));
#endif
  EEPROM.get(0, cal);
  if (cal.magic != MAGIC) { cal.ok = 0; for (uint8_t i = 0; i < N; i++) { cal.degPerCount[i] = 0.1; cal.motorSign[i] = 1; cal.fr[i] = 0; cal.play[i] = 0; } }
  attachInterrupt(digitalPinToInterrupt(ENC_A[0]), isr<0>, CHANGE); attachInterrupt(digitalPinToInterrupt(ENC_A[1]), isr<1>, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[2]), isr<2>, CHANGE); attachInterrupt(digitalPinToInterrupt(ENC_A[3]), isr<3>, CHANGE);
  Serial.println(F("# BU-Exo Control 2.0. Motors are OFF. Send ? for status")); lastCtl = micros();
}
void loop() {
  while (Serial.available()) { char c = Serial.read();
    if (c == '.' && !len) { if (state == WALK || state == MOVE) beat = millis(); continue; }
    if (state == MOVE && (len ? buf[0] == 'g' : c == 'g' || c == '\n' || c == '\r')) {}          // a new target is the only input that does not stop a move
    else if (state == WALK || state == JOG || state == MOVE) { stopAll(F("key pressed")); delay(5); while (Serial.available()) Serial.read(); len = 0; break; }
    if (c == '\n' || c == '\r') { if (len) { buf[len] = 0; len = 0; command(buf); } } else if (len < sizeof(buf) - 1) buf[len++] = c; }
  uint32_t t = micros(); if (t - lastCtl >= 10000UL) { float dt = (t - lastCtl) * 1e-6; lastCtl = t; control(constrain(dt, 0.005, 0.05)); }
  if (millis() - lastTel >= 50) { lastTel = millis(); telemetry(); }
}
