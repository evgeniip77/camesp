// Camera Platform Controller V4.8-24V — the same V4.8 control system for 24 V motors.
// 24V: motors 5840-31ZY worm gear DC 24 V 7 RPM, drivers BTS7960 (one per motor), Nano, Pi and RC unchanged.
//      Control logic is identical to V4.8. Differences:
//       - all motor power levels come from one block (MOTOR 24V SETTINGS below) and scale with SPEED_SCALE;
//       - PWM is capped at PWM_LIMIT;
//       - Motor.rawMin/rawMax are marked for the new sensors: measure them (Sensor_Calibration_24V) and enter them;
//       - zero must be written to EEPROM once with Sensor_Calibration_24V (this firmware never writes EEPROM).
//      Hardware: BTS7960 VCC (B+) max 27 V: use a 24 V supply set no higher than 25 V. Do NOT feed 24 V into
//      Nano VIN (its regulator overheats/fails) - power the Nano from a 24->5 V (or 24->9 V for VIN) buck.
//      Common GND between supply, BTS7960s, Nano and Pi. Fuse the 24 V line.
// V4.8: (1) MANUAL speed follows stick deflection (MANUAL_PWM_MIN..MANUAL_PWM_MAX, with expo) and has a
//           soft start / soft stop (MANUAL_RAMP_UP_MS / MANUAL_RAMP_DOWN_MS). Limits, faults, mode change,
//           reversal still stop at once.
//       (3) Short RC dropouts / switch transition pulses (< RC_LOSS_MS) no longer disarm: motors stop at
//           once, the mode is kept when the same mode comes back. Longer RC loss disarms, but no 'C' is
//           needed: STOP + centred sticks for RC_REARM_MS makes the platform ready again.
//           STOP -> AUTO through a short invalid pulse now starts AUTO as intended.
//       (4) No-progress (stall) check runs for TILT and PAN separately (V4.1+ AUTO moves both at once;
//           V4.7 only watched one axis).
//       Sensor check: PAN seam margin 35 (was 15); a sensor fault needs 3 bad loops in a row.
//       Pi PWM: an out-of-range pulse is ignored; PI PWM LOST only after PI_LOSS_US (300 ms) without a good pulse.
//       TILT sync at rest: resync only above SYNC_IDLE_FAULT (8 deg) lasting SYNC_IDLE_CONFIRM_MS (1.5 s).
//       AUTO ignores the RC sticks (V4.7 stopped AUTO on any stick deflection). Telemetry shows RC=mode/tilt/pan us.
//       Telemetry: compact line by default (does not stall the loop); 'V' over USB toggles the full line.
//       (5) AUTO: an axis that stalls within AUTO_RESTART_TOL of its target is treated as arrived
//           (stopped, HOLD) instead of a FAULT. It moves again on a new target / larger error.
// V4.7: TILT desync never needs a restart. Any confirmed desync (any size) stops MANUAL/AUTO and is fixed
//       in place (slow drive of one TILT motor to the other); HOME only if that resync fails. When sync is
//       back, control returns by itself (re-armed, AUTO resumes) if the platform was armed before - no STOP
//       toggle, no 'C'. Feedback line gets a 5th field: "S,<auto>,<tilt*10>,<pan*10>,<sync>\n", sync = 1
//       while desync is detected / being fixed (the Pi shows SYNC on screen).
// V4.6: feedback line to the Pi on D13 (9600 baud, 8N1, software TX with interrupts ON, one byte per
//       loop pass): "S,<auto>,<tilt*10>,<pan*10>\n" 10x per second. auto = 1 only while AUTO is active
//       (armed, no fault, no HOME/resync). D13 -> 1k -> Pi GPIO15 (pin 10), 2k from GPIO15 to GND.
// V4.5: AUTO TILT arrival uses the AVERAGE of the two TILT sensors (tolerance AUTO_TILT_ARRIVAL_TOL),
//       not "both sensors within AUTO_TOL": with the ~1.7 deg standing L/R offset the old rule stopped TILT
//       up to ~2 deg short and only restarted it once the target moved far, so TILT reacted late.
// V4.4: AUTO reversal pause per axis: a PAN reversal no longer stops TILT (and vice versa), and the other
//       axis keeps its soft-start ramp, so TILT moves at the same time as PAN.
// V4.3: TILT sync noise filter + in-place resync. A sync error over SYNC_FAULT counts only after it has
//       lasted SYNC_CONFIRM_MS (single-reading sensor spikes are ignored). A confirmed desync up to SYNC_HOME
//       is fixed in place: one TILT drive is held, the other moves slowly to it, then AUTO/MANUAL continue
//       without re-arming. Larger desync, or a resync that makes no progress -> HOME as before.
// V4.1: AUTO drives TILT and PAN at the same time (V4.0 moved one axis at a time).
// V4.2: AUTO soft start / soft stop: power ramps up from the start and slows down near the target,
//       so the camera does not wobble. Tune AUTO_PWM_MIN / AUTO_RAMP_MS / AUTO_SLOW_DEG below.
// Default configuration: independent TILT drives. Do not use this configuration with linked drives.
// Revalidate alignment and use linked configuration before mechanically coupling.
// HOME to 0/0 on power-up and on TILT desync (independent TILT only). No EEPROM writes.
// WARNING: the platform moves on power-up without RC. Keep the travel area clear.
// Mechanical alignment and safety functions must be verified before powered operation.
#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

struct Motor {
    uint8_t sensor, upPWM, downPWM;
    int rawMin, rawMax;
    int8_t sensorDir;
    int raw;
    float zero, pos;
};
// 24V: NEW sensors. rawMin/rawMax below are the V4.8 values; replace them with the numbers measured by
// Sensor_Calibration_24V for each new sensor (command 'M'), then write the zero with that sketch.
Motor tiltL = {A0, 5, 3, 100, 949, 1, 0, 0, 0};
Motor tiltR = {A1, 6, 9, 103, 952, -1, 0, 0, 0};
Motor pan   = {A2, 10, 11, 104, 952, 1, 0, 0, 0};

// R4 measured hits: TILT L/R min -31.378/-31.378, max 66.572/67.420;
// PAN min -63.679, max 89.151. Work limits rounded inward >= 3 deg.
// Hard limits are separate provisional fault thresholds, not travel permissions.
constexpr float TILT_MIN = -28.0f, TILT_MAX = 63.0f;
constexpr float PAN_MIN = -60.0f, PAN_MAX = 86.0f;
constexpr float TILT_HARD_MIN = -33.0f, TILT_HARD_MAX = 69.0f;
constexpr float PAN_HARD_MIN = -65.0f, PAN_HARD_MAX = 90.0f;
static_assert(TILT_HARD_MIN < TILT_MIN && TILT_MAX < TILT_HARD_MAX, "TILT bounds");
static_assert(PAN_HARD_MIN < PAN_MIN && PAN_MAX < PAN_HARD_MAX, "PAN bounds");
// Provisional bench threshold; verify actual mechanical clearance before use.
// Set false BEFORE mechanically linking the two TILT outputs.
constexpr bool TILT_INDEPENDENT = true;
constexpr float SYNC_NORMAL = 2.0f, SYNC_CORRECT = 3.0f;
constexpr float SYNC_FAULT = TILT_INDEPENDENT ? 5.0f : 3.0f;
int8_t syncPause = 0; // 1 = L held, -1 = R held, 0 = both enabled
// V4.3 sync filter / resync
constexpr unsigned long SYNC_CONFIRM_MS = 400UL; // sync error must last this long to count
// V4.8: at rest (TILT not driven) backlash rocks the two sensors by several degrees; fix only a larger,
// longer error there. While TILT moves, SYNC_FAULT / SYNC_CONFIRM_MS apply as before.
constexpr float SYNC_IDLE_FAULT = TILT_INDEPENDENT ? 8.0f : SYNC_FAULT;
constexpr unsigned long SYNC_IDLE_CONFIRM_MS = TILT_INDEPENDENT ? 1500UL : SYNC_CONFIRM_MS;
constexpr float SYNC_HOME = 60.0f;               // V4.7: resync in place at any real size (HOME only on failure)
constexpr float SYNC_GROW = 6.0f;                // resync fails if the error grows this much over its start
float resyncStartErr = 0;
bool syncRecover = false;                        // V4.7: was armed when the desync hit -> re-arm when fixed
// ===== MOTOR 24V SETTINGS =====================================================================
// V4.8 power levels (tuned on the first platform) x SPEED_SCALE. 1.0 = same duty cycle as V4.8, i.e. the
// same speed if the old motors had the same rated RPM at their rated voltage. If the new axis is too fast
// lower it (e.g. 0.8), if it is slow or stalls at low speed raise it. Check AUTO_PWM_MIN separately:
// the axis must still turn at it.
constexpr float SPEED_SCALE = 1.0f;
constexpr uint8_t PWM_LIMIT = 230;              // hard cap of any PWM (BTS7960 + 24 V: keep some margin)
constexpr uint8_t scalePwm(float base) {
    return (base * SPEED_SCALE + 0.5f) > PWM_LIMIT ? PWM_LIMIT : (uint8_t)(base * SPEED_SCALE + 0.5f);
}
const uint8_t RESYNC_PWM = scalePwm(55);
unsigned long syncOverSince = 0;                 // 0 = sync error currently within SYNC_FAULT
bool syncConfirmed = false;                      // sync error over SYNC_FAULT for SYNC_CONFIRM_MS
bool resyncing = false, resyncMoveL = false;
unsigned long resyncProgStart = 0;
float resyncProgPos = 0;
int8_t syncDirection = 0;
constexpr uint8_t JOG_PWM = scalePwm(140);          // full speed: MANUAL max, AUTO, HOME
// AUTO soft start / stop (V4.2)
constexpr uint8_t AUTO_PWM_MIN = scalePwm(45);          // lowest power that still turns each axis; raise if it stalls near target
constexpr unsigned long AUTO_RAMP_MS = 400UL;   // time to go from AUTO_PWM_MIN to JOG_PWM after a start
constexpr float AUTO_SLOW_DEG = 6.0f;           // closer than this to the target -> power falls to AUTO_PWM_MIN
unsigned long tiltStartMs = 0, panStartMs = 0;
uint8_t autoPwm(float err, unsigned long startMs, unsigned long now) {
    float k = fabsf(err) / AUTO_SLOW_DEG;                    // slow down near the target
    float r = (float)(now - startMs) / (float)AUTO_RAMP_MS;  // speed up after a start
    float f = constrain(min(k, r), 0.0f, 1.0f);
    return (uint8_t)(AUTO_PWM_MIN + (JOG_PWM - AUTO_PWM_MIN) * f + 0.5f);
}
// V4.8 MANUAL proportional speed + soft start / stop
constexpr uint8_t MANUAL_PWM_MIN = AUTO_PWM_MIN;          // small stick deflection (must still turn the axis)
constexpr uint8_t MANUAL_PWM_MAX = JOG_PWM;               // full stick deflection (V4.8: 140)
constexpr float MANUAL_EXPO = 0.5f;                       // 0 = linear, 1 = cubic (finer near centre)
constexpr unsigned long MANUAL_RAMP_UP_MS = 400UL;        // MIN -> MAX power
constexpr unsigned long MANUAL_RAMP_DOWN_MS = 150UL;      // MAX -> stop after the stick is released
float manualLevel = 0;                                    // signed current MANUAL power of the moving axis
unsigned long manualLastMs = 0;
// No elapsed-time cap in MANUAL; STOP, RC loss, limits and faults remain active.
const int EEPROM_BASE = 32;
const uint8_t RECORD_SIZE = 12, RECORD_VERSION = 1;
bool zeroValid = false, armed = false, fault = false;
// Boot readiness is permitted only after STOP + neutral. Fault/RC loss/X
// inhibit readiness until explicit C (existing clear checks remain).
bool readyInhibited = false, readyTiming = false;
unsigned long readyStart = 0;
constexpr unsigned long READY_MS = 500UL;
bool tiltRunning = false, panRunning = false;
// ATmega328P Nano: D2/D4/D7 are all on PORTD (PCINT2).
const uint8_t RC_MASK = _BV(PD2) | _BV(PD4) | _BV(PD7);
const uint8_t RC_BITS[3] = {_BV(PD2), _BV(PD4), _BV(PD7)};
const uint16_t RC_MIN = 1000, RC_CENTER = 1500, RC_MAX = 2000;
const uint16_t RC_DEAD = 40;
const uint32_t RC_TIMEOUT_US = 100000UL;
const unsigned long NEUTRAL_MS = 200;
// V4.8 RC dropout filter
constexpr unsigned long RC_LOSS_MS = 300UL;     // invalid RC longer than this -> disarm
constexpr unsigned long RC_REARM_MS = 2000UL;   // after RC loss: STOP + neutral this long -> ready
unsigned long rcInvalidSince = 0;
bool rcLossRearm = false;                       // disarmed by RC loss; re-arm by STOP neutral, no 'C'
// Positive mechanical TILT = up; positive PAN = left (V2 convention).
// Verify actual stick direction with the motor supply disconnected.
const int8_t TILT_RC_DIR = 1, PAN_RC_DIR = -1;
volatile uint8_t rcLastPort = 0, rcRiseSeen = 0;
volatile uint32_t rcRise[3] = {}, rcStamp[3] = {};
volatile uint16_t rcWidth[3] = {};
uint16_t rc[3] = {};

// Raspberry Pi PWM inputs: D8=PB0, D12=PB4 (PCINT0).
const uint8_t PI_MASK = _BV(PB0) | _BV(PB4);
const uint8_t PI_BITS[2] = {_BV(PB0), _BV(PB4)};
volatile uint8_t piLastPort = 0, piRiseSeen = 0;
volatile uint32_t piRise[2] = {}, piStamp[2] = {};
volatile uint16_t piWidth[2] = {};
uint16_t pi[2] = {};          // raw last pulse, us (telemetry)
uint16_t piF[2] = {};         // median of last PI_HIST pulses, us (control)
bool piValid = false;
// ISR latency (timer0, RC PCINT) + 4 us micros() step give +/-1..2 deg of jitter
// on single pulses. Median rejects spikes; target deadband rejects the rest.
constexpr uint8_t PI_HIST = 9;
uint16_t piHist[2][PI_HIST] = {};
uint8_t piHistN[2] = {}, piHistI[2] = {};
uint32_t piSeenStamp[2] = {};
constexpr uint32_t PI_LOSS_US = 300000UL;  // V4.8: no good Pi pulse this long -> PI PWM LOST (was 100 ms)
constexpr float AUTO_TARGET_DEAD = 2.5f; // deg; was 0.8 (= 4.4 us, below jitter)
// Continuous absolute angle commands. Both channels: 1000/1500/2000 us = -90/0/+90 deg.
// Valid pulse reception is not a software heartbeat: Pi hardware PWM may outlive its process.
enum AutoState : uint8_t { AUTO_WAIT_STOP, AUTO_WAIT_INPUT, AUTO_ACTIVE };
AutoState autoState = AUTO_WAIT_STOP;
constexpr float AUTO_TOL = 2.0f, AUTO_PAN_ARRIVAL_TOL = 1.5f;
constexpr float AUTO_RESTART_TOL = 4.0f;
constexpr float AUTO_TILT_ARRIVAL_TOL = 1.0f;   // V4.5: TILT arrived when |average error| <= this
constexpr unsigned long AUTO_STABLE_MS = 500UL, REVERSAL_PAUSE_MS = 200UL;
unsigned long autoStableStart = 0, autoPauseStart = 0;
bool autoTiming = false, autoPausing = false;
// V4.4: separate reversal pause per axis (autoPausing above is kept only as the "reset all" flag)
bool tiltPausing = false, panPausing = false;
unsigned long tiltPauseStart = 0, panPauseStart = 0;
bool autoTiltDone = false, autoPanDone = false;
float targetT = 0, targetP = 0, candidateT = 0, candidateP = 0;
// Stop on lack of measured progress, not elapsed travel time. Applies to both modes.
constexpr unsigned long STALL_MS = 1500UL;
constexpr float PROGRESS_DEG = 0.85f;
// V4.8: separate watchdog per axis
unsigned long progressStartT = 0, progressStartP = 0;
float progressL = 0, progressR = 0, progressP = 0;
int8_t progressDirT = 0, progressDirP = 0;
// HOME: each TILT drive to 0 by its own sensor, then PAN to 0. Paused while RC
// selects MANUAL/AUTO; aborted by X, faults, sensor/position errors, no progress.
constexpr float HOME_TOL = 1.5f;
bool homing = false;
bool homeFromSync = false; // desync HOME: never runs in STOP, runs in MANUAL/AUTO
uint8_t homePhase = 0; // 0 = TILT, 1 = PAN
bool homeDoneL = false, homeDoneR = false, homeDoneP = false;
int8_t homeLastL = 0, homeLastR = 0, homeLastP = 0;
unsigned long homeProgStart = 0;
float homeProgL = 0, homeProgR = 0, homeProgP = 0;


enum Mode : uint8_t { RC_INVALID, RC_MANUAL, RC_STOP, RC_AUTO };
Mode mode = RC_INVALID;
bool manualReady = false, neutralTiming = false;
unsigned long neutralStart = 0;
int16_t tiltCmd = 0, panCmd = 0;

// Four normally-closed switches, each with its own external 4.7k pull-up
// to Nano 5V. Open/high (including a disconnected wire) blocks the direction.
// A6 is analog only: all four inputs are read as analog channels.
const uint8_t LIMIT_PINS[4] = {A3, A4, A5, A6};
const uint8_t LT_MAX = 1, LT_MIN = 2, LP_MAX = 4, LP_MIN = 8;
const int LIMIT_CLOSED_MAX = 200;
const unsigned long LIMIT_RELEASE_MS = 50UL;
uint8_t limitActive = 15, limitHeld = 15, limitReleaseTiming = 0;
unsigned long limitReleaseStart[4] = {};
int limitRaw[4] = {};

void readLimits() {
    const unsigned long now = millis();
    for (uint8_t i = 0; i < 4; ++i) {
        const uint8_t bit = 1U << i;
        analogRead(LIMIT_PINS[i]); // discard first ADC conversion after mux change
        limitRaw[i] = analogRead(LIMIT_PINS[i]);
        if (limitRaw[i] > LIMIT_CLOSED_MAX) {
            limitActive |= bit; // assert without waiting for debounce
            limitHeld |= bit;
            limitReleaseTiming &= ~bit;
        } else if (limitActive & bit) {
            if (!(limitReleaseTiming & bit)) {
                limitReleaseTiming |= bit;
                limitReleaseStart[i] = now;
            } else if (now - limitReleaseStart[i] >= LIMIT_RELEASE_MS) {
                limitActive &= ~bit;
                limitReleaseTiming &= ~bit;
            }
        }
    }
}

// Release a stale direction command only with a closed switch and neutral
// or opposite command. Holding the old stick direction cannot restart motion.
void releaseLimitHold(int16_t t, int16_t p) {
    if (!(limitActive & LT_MAX) && t <= 0) limitHeld &= ~LT_MAX;
    if (!(limitActive & LT_MIN) && t >= 0) limitHeld &= ~LT_MIN;
    if (!(limitActive & LP_MAX) && p <= 0) limitHeld &= ~LP_MAX;
    if (!(limitActive & LP_MIN) && p >= 0) limitHeld &= ~LP_MIN;
}

bool limitBlocks(bool isTilt, int8_t dir, uint8_t mask) {
    if (!dir) return false;
    const uint8_t bit = isTilt ? (dir > 0 ? LT_MAX : LT_MIN)
                               : (dir > 0 ? LP_MAX : LP_MIN);
    return (mask & bit) != 0;
}


ISR(PCINT2_vect) {
    uint8_t port = PIND & RC_MASK;
    uint8_t changed = port ^ rcLastPort;
    rcLastPort = port;
    uint32_t now = micros();
    for (uint8_t i = 0; i < 3; ++i) {
        uint8_t bit = RC_BITS[i];
        if (!(changed & bit)) continue;
        if (port & bit) { rcRise[i] = now; rcRiseSeen |= bit; }
        else if (rcRiseSeen & bit) {
            rcRiseSeen &= ~bit;
            uint32_t width = now - rcRise[i];
            rcWidth[i] = (width >= 900 && width <= 2100) ? (uint16_t)width : 0;
            rcStamp[i] = now;
        }
    }
}
ISR(PCINT0_vect) {
    const uint8_t port = PINB & PI_MASK;
    const uint8_t changed = port ^ piLastPort;
    piLastPort = port;
    const uint32_t now = micros();
    for (uint8_t i = 0; i < 2; ++i) {
        const uint8_t bit = PI_BITS[i];
        if (!(changed & bit)) continue;
        if (port & bit) { piRise[i] = now; piRiseSeen |= bit; }
        else if (piRiseSeen & bit) {
            piRiseSeen &= ~bit;
            const uint32_t width = now - piRise[i];
            if (width >= 900 && width <= 2100) {   // V4.8: a bad pulse is ignored, last good one stays
                piWidth[i] = (uint16_t)width;
                piStamp[i] = now;
            }
        }
    }
}
void initPi() {
    pinMode(8, INPUT); pinMode(12, INPUT);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        piLastPort = PINB & PI_MASK;
        PCMSK0 = PI_MASK;
        PCIFR = _BV(PCIF0);
        PCICR |= _BV(PCIE0);
    }
}
void readPi() {
    uint32_t stamps[2];
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        for (uint8_t i = 0; i < 2; ++i) {
            pi[i] = piWidth[i]; stamps[i] = piStamp[i];
        }
    }
    const uint32_t now = micros();
    for (uint8_t i = 0; i < 2; ++i)
        if (now - stamps[i] >= PI_LOSS_US) pi[i] = 0;
    for (uint8_t i = 0; i < 2; ++i) {
        if (!pi[i]) { piHistN[i] = 0; piF[i] = 0; continue; }
        if (stamps[i] == piSeenStamp[i]) continue; // same pulse as last loop
        piSeenStamp[i] = stamps[i];
        piHist[i][piHistI[i]] = pi[i];
        piHistI[i] = (piHistI[i] + 1) % PI_HIST;
        if (piHistN[i] < PI_HIST) ++piHistN[i];
        uint16_t t[PI_HIST];
        const uint8_t n = piHistN[i];
        for (uint8_t a = 0; a < n; ++a) {
            uint16_t v = piHist[i][a]; int8_t b = a - 1;
            while (b >= 0 && t[b] > v) { t[b + 1] = t[b]; --b; }
            t[b + 1] = v;
        }
        piF[i] = t[n / 2];
    }
    piValid = piF[0] != 0 && piF[1] != 0;
}
void initRC() {
    pinMode(2, INPUT); pinMode(4, INPUT); pinMode(7, INPUT);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        rcLastPort = PIND & RC_MASK;
        PCMSK2 |= RC_MASK;
        PCIFR = _BV(PCIF2);
        PCICR |= _BV(PCIE2);
    }
}
void readRC() {
    uint32_t stamps[3];
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        for (uint8_t i = 0; i < 3; ++i) {
            rc[i] = rcWidth[i]; stamps[i] = rcStamp[i];
        }
    }
    uint32_t now = micros();
    for (uint8_t i = 0; i < 3; ++i)
        if (now - stamps[i] >= RC_TIMEOUT_US) rc[i] = 0;
    mode = RC_INVALID;
    if (!rc[0] || !rc[1] || !rc[2]) return;
    if (rc[0] >= 900 && rc[0] <= 1150) mode = RC_MANUAL;
    else if (rc[0] >= 1350 && rc[0] <= 1650) mode = RC_STOP;
    else if (rc[0] >= 1850 && rc[0] <= 2100) mode = RC_AUTO;
}
bool sticksCentered() {
    return rc[1] && rc[2] && abs((int)rc[1] - (int)RC_CENTER) <= (int)RC_DEAD &&
           abs((int)rc[2] - (int)RC_CENTER) <= (int)RC_DEAD;
}
void resetManual() { manualReady = false; neutralTiming = false; tiltCmd = panCmd = 0; manualLevel = 0; }
const __FlashStringHelper *modeName() {
    switch (mode) {
        case RC_MANUAL: return F("MANUAL");
        case RC_STOP: return F("STOP");
        case RC_AUTO: return F("AUTO");
        default: return F("INVALID");
    }
}

int readMedian(uint8_t pin) {
    int v[9];
    analogRead(pin);
    for (uint8_t i = 0; i < 9; ++i) v[i] = analogRead(pin);
    for (uint8_t i = 0; i < 8; ++i)
        for (uint8_t j = i + 1; j < 9; ++j)
            if (v[j] < v[i]) { int t = v[i]; v[i] = v[j]; v[j] = t; }
    return v[4];
}
// V4.8: PAN reads down to ~86 in its 0/360 seam (inside the PAN travel), so it gets a wider margin.
// A broken wire (RAW near 0 or 1023) is still caught.
constexpr int SENSOR_MARGIN_TILT = 15, SENSOR_MARGIN_PAN = 35;
constexpr uint8_t SENSOR_BAD_LOOPS = 3;   // invalid this many loops in a row -> sensor fault
uint8_t sensorBadLoops = 0;
bool sensorValid(const Motor &m) {
    const int margin = (&m == &pan) ? SENSOR_MARGIN_PAN : SENSOR_MARGIN_TILT;
    return m.raw >= m.rawMin - margin && m.raw <= m.rawMax + margin;
}
bool zeroRawValid(const Motor &m, int raw) {
    return raw >= m.rawMin && raw <= m.rawMax;
}
float rawToAngle(const Motor &m, int raw) {
    raw = constrain(raw, m.rawMin, m.rawMax);
    return (raw - m.rawMin) * 360.0f / (m.rawMax - m.rawMin);
}
float angleDelta(float a, float z) {
    float d = a - z;
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}
void readMotor(Motor &m) {
    m.raw = readMedian(m.sensor);
    m.pos = angleDelta(rawToAngle(m, m.raw), m.zero) * m.sensorDir;
}
void readSensors() {
    readMotor(tiltL); readMotor(tiltR); readMotor(pan);
    if (sensorValid(tiltL) && sensorValid(tiltR) && sensorValid(pan)) sensorBadLoops = 0;
    else if (sensorBadLoops < 255) ++sensorBadLoops;
}
// V4.8: a single bad reading does not count; SENSOR_BAD_LOOPS in a row do.
bool allSensorsValid() { return sensorBadLoops < SENSOR_BAD_LOOPS; }

void initMotor(const Motor &m) {
    digitalWrite(m.upPWM, LOW); digitalWrite(m.downPWM, LOW);
    pinMode(m.upPWM, OUTPUT); pinMode(m.downPWM, OUTPUT);
}
void stopMotor(const Motor &m) { analogWrite(m.upPWM, 0); analogWrite(m.downPWM, 0); }
void stopTilt() {
    stopMotor(tiltL); stopMotor(tiltR); tiltRunning = false;
    syncPause = syncDirection = 0;
}
void stopPan() { stopMotor(pan); panRunning = false; }
void stopAll() { stopTilt(); stopPan(); }
void flushInput() { while (Serial.available()) Serial.read(); }
void driveMotor(const Motor &m, int8_t dir, uint8_t pwm) {
    if (!pwm || !dir || limitBlocks(&m != &pan, dir, limitActive)) {
        stopMotor(m); return;
    }
    if (dir > 0) { analogWrite(m.downPWM, 0); analogWrite(m.upPWM, pwm); }
    else { analogWrite(m.upPWM, 0); analogWrite(m.downPWM, pwm); }
}
uint16_t crc16(const uint8_t *data, uint8_t size) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; ++bit)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
uint16_t get16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
void printZeros(const int l, const int r, const int p) {
    Serial.print(F("TILT L ZERO RAW = ")); Serial.println(l);
    Serial.print(F("TILT R ZERO RAW = ")); Serial.println(r);
    Serial.print(F("PAN ZERO RAW    = ")); Serial.println(p);
}
bool loadZero(bool report) {
    uint8_t b[RECORD_SIZE];
    for (uint8_t i = 0; i < RECORD_SIZE; ++i) b[i] = EEPROM.read(EEPROM_BASE + i);
    if (b[0] != 'C' || b[1] != 'P' || b[2] != '2' || b[3] != RECORD_VERSION ||
        crc16(b, 10) != get16(b + 10)) return false;
    uint16_t l = get16(b + 4), r = get16(b + 6), p = get16(b + 8);
    if (l > 1023 || r > 1023 || p > 1023 ||
        !zeroRawValid(tiltL, l) || !zeroRawValid(tiltR, r) || !zeroRawValid(pan, p)) return false;
    tiltL.zero = rawToAngle(tiltL, l);
    tiltR.zero = rawToAngle(tiltR, r);
    pan.zero = rawToAngle(pan, p);
    zeroValid = true;
    if (report) { Serial.println(F("EEPROM ZERO LOADED")); printZeros(l, r, p); }
    return true;
}

uint8_t previousLimits = 15;
void printPositions() {
    Serial.print(F(" POS="));
    Serial.print(tiltL.pos, 3); Serial.print('/');
    Serial.print(tiltR.pos, 3); Serial.print('/');
    Serial.print(pan.pos, 3);
    Serial.print(F(" RAW="));
    Serial.print(tiltL.raw); Serial.print('/');
    Serial.print(tiltR.raw); Serial.print('/'); Serial.print(pan.raw);
}
const __FlashStringHelper *limitName(uint8_t i) {
    switch(i) {
        case 0: return F("TILT_MAX");
        case 1: return F("TILT_MIN");
        case 2: return F("PAN_MAX");
        default: return F("PAN_MIN");
    }
}
void reportLimitEdges() {
    const uint8_t hits = limitActive & ~previousLimits;
    previousLimits = limitActive;
    if (!hits) return;
    const int16_t oldT = tiltRunning ? tiltCmd : 0;
    const int16_t oldP = panRunning ? panCmd : 0;
    const bool wasArmed = armed;
    // Stop BEFORE printing; require neutral again before any further motion.
    stopAll(); resetManual();
    autoState = AUTO_WAIT_STOP; autoTiming = false; autoPausing = false;
    for (uint8_t i = 0; i < 4; ++i) {
        if (!(hits & (1U << i))) continue;
        Serial.print(F("LIMIT HIT ")); Serial.print(limitName(i));
        printPositions();
        Serial.print(F(" INPUT=")); Serial.print(limitRaw[i]);
        Serial.print(F(" PRE_CMD=")); Serial.print(oldT); Serial.print('/'); Serial.print(oldP);
        Serial.print(F(" ARMED=")); Serial.print(wasArmed ? 1 : 0);
        Serial.print(F(" VALID=")); Serial.println(zeroValid && allSensorsValid() ? 1 : 0);
    }
}
bool positionSafe() {
    return zeroValid && allSensorsValid() &&
        tiltL.pos >= TILT_HARD_MIN && tiltL.pos <= TILT_HARD_MAX &&
        tiltR.pos >= TILT_HARD_MIN && tiltR.pos <= TILT_HARD_MAX &&
        pan.pos >= PAN_HARD_MIN && pan.pos <= PAN_HARD_MAX &&
        !syncConfirmed;
}
// V4.3: call once per loop after readSensors().
void updateSyncFilter() {
    const bool moving = tiltRunning;
    const float lim = moving ? SYNC_FAULT : SYNC_IDLE_FAULT;
    const unsigned long need = moving ? SYNC_CONFIRM_MS : SYNC_IDLE_CONFIRM_MS;
    if (fabsf(tiltL.pos - tiltR.pos) <= lim) { syncOverSince = 0; syncConfirmed = false; return; }
    const unsigned long now = millis();
    if (!syncOverSince) syncOverSince = now | 1UL;
    syncConfirmed = now - syncOverSince >= need;
}
bool conflictingLimits() {
    return (limitActive & (LT_MAX | LT_MIN)) == (LT_MAX | LT_MIN) ||
        (limitActive & (LP_MAX | LP_MIN)) == (LP_MAX | LP_MIN);
}
// V4.7: sync is fixed -> give control back if the platform was armed when the desync hit.
void syncRecovered() {
    if (!syncRecover) return;
    syncRecover = false;
    if (fault || mode == RC_INVALID || !positionSafe() || conflictingLimits()) {
        Serial.println(F("SYNC OK; NOT RE-ARMED (FAULT/POSITION/RC)")); return;
    }
    armed = true; readyInhibited = false; readyTiming = false;
    autoTiming = false; autoPausing = false;
    autoState = (mode == RC_AUTO) ? AUTO_WAIT_INPUT : AUTO_WAIT_STOP;
    Serial.println(F("SYNC OK; CONTROL RETURNED"));
}
void trip(const __FlashStringHelper *reason) {
    homing = false;
    stopAll(); resetManual(); armed = false;
    autoState = AUTO_WAIT_STOP; autoTiming = false; autoPausing = false;
    readyInhibited = true; readyTiming = false;
    if (!fault) {
        Serial.print(F("FAULT: ")); Serial.print(reason);
        printPositions();
        Serial.print(F(" SYNC=")); Serial.println(fabsf(tiltL.pos-tiltR.pos),3);
    }
    fault = true;
}
// No separate +/-60 degree arm window. The existing position envelope,
// sensor checks and conflicting-limit check still apply. Directional limit
// protection remains in manualJog() and driveMotor().
void updateReadiness() {
    if (armed || fault || readyInhibited || mode != RC_STOP ||
        !sticksCentered() || !positionSafe() || conflictingLimits()) {
        readyTiming = false; return;
    }
    if (!readyTiming) { readyTiming = true; readyStart = millis(); }
    if (millis() - readyStart < (rcLossRearm ? RC_REARM_MS : READY_MS)) return;
    stopAll(); resetManual();
    armed = true; readyTiming = false; rcLossRearm = false;
    Serial.println(F("CONTROLLER READY; MANUAL / AUTO"));
}
bool telemetryVerbose = false;   // V4.8: 'V' toggles full / compact telemetry
void commands() {
    if (!Serial.available()) return;
    char c = Serial.read(); if (c >= 'a' && c <= 'z') c -= 32;
    if (c == 'X' || c == 'S') {
        if (homing) { homing = false; Serial.println(F("HOME ABORTED")); }
        stopAll(); resetManual(); armed = false; flushInput();
        autoState = AUTO_WAIT_STOP; autoTiming = false; autoPausing = false;
        readyInhibited = true; readyTiming = false;
        Serial.println(F("DISARMED; C REQUIRED"));
    } else if (c == 'C') {
        stopAll(); resetManual(); armed = false;
        autoState = AUTO_WAIT_STOP; autoTiming = false; autoPausing = false;
        readyInhibited = true; readyTiming = false;
        if (mode == RC_STOP && sticksCentered() && positionSafe() && !conflictingLimits()) {
            fault = false; readyInhibited = false;
            Serial.println(F("FAULT CLEARED; WAIT STOP NEUTRAL"));
        } else Serial.println(F("CLEAR REJECTED"));
    } else if (c == 'V') {
        telemetryVerbose = !telemetryVerbose;
        Serial.println(telemetryVerbose ? F("TELEMETRY: FULL") : F("TELEMETRY: COMPACT"));
    } else if (c == 'A') {
        Serial.println(F("A NOT NEEDED; STOP NEUTRAL FOR READY"));
    }
}
// V4.8: signed PWM proportional to stick deflection (0 inside the deadband).
int16_t jogCommand(uint16_t us, int8_t direction) {
    const int d = (int)us - (int)RC_CENTER;
    if (abs(d) <= (int)RC_DEAD) return 0;
    float x = (float)(min(abs(d), 500) - (int)RC_DEAD) / (float)(500 - (int)RC_DEAD);   // 0..1
    x = MANUAL_EXPO * x * x * x + (1.0f - MANUAL_EXPO) * x;
    const int16_t pwm = (int16_t)lroundf(MANUAL_PWM_MIN + (MANUAL_PWM_MAX - MANUAL_PWM_MIN) * x);
    return (d > 0 ? pwm : -pwm) * direction;
}
// V4.8: move the current MANUAL power towards the stick demand (same direction or 0 only;
// reversal is handled by the caller). Starts at MANUAL_PWM_MIN, never below it while moving.
float manualRamp(float cur, int16_t want, unsigned long dt) {
    const float span = (float)(MANUAL_PWM_MAX - MANUAL_PWM_MIN);
    float a = fabsf(cur);
    const float w = (float)abs(want);
    const float s = want ? (want > 0 ? 1.0f : -1.0f) : (cur > 0 ? 1.0f : -1.0f);
    if (w > a) {
        if (a < MANUAL_PWM_MIN) a = MANUAL_PWM_MIN;
        else a += span * (float)dt / (float)MANUAL_RAMP_UP_MS;
        if (a > w) a = w;
    } else if (w < a) {
        a -= span * (float)dt / (float)MANUAL_RAMP_DOWN_MS;
        if (a < w) a = w;
        if (a < MANUAL_PWM_MIN) a = 0;
    }
    return s * a;
}
float room(const Motor &m, int8_t dir, float lo, float hi) {
    return dir > 0 ? hi-m.pos : m.pos-lo;
}
bool tiltAllowed(int8_t d) {
    return !limitBlocks(true,d,limitActive|limitHeld) &&
        min(room(tiltL,d,TILT_MIN,TILT_MAX),room(tiltR,d,TILT_MIN,TILT_MAX)) > 0.0f;
}
bool panAllowed(int8_t d) {
    return !limitBlocks(false,d,limitActive|limitHeld) && room(pan,d,PAN_MIN,PAN_MAX) > 0.0f;
}
// Correct only during a requested movement, never at rest or in STOP.
// Both drives retain the requested direction. Never increase PWM to catch up.
// With linked hardware, independent braking/correction is forbidden.
void driveTiltPair(int8_t d, uint8_t pwm) {
    if (!d || !pwm || !positionSafe() || !tiltAllowed(d)) { stopTilt(); return; }
    if (syncDirection != d) { syncPause = 0; syncDirection = d; }
    if (TILT_INDEPENDENT) {
        const float lead = d * (tiltL.pos - tiltR.pos);
        if (syncPause == 1 && lead <= SYNC_NORMAL) syncPause = 0;
        if (syncPause == -1 && lead >= -SYNC_NORMAL) syncPause = 0;
        if (lead >= SYNC_CORRECT) syncPause = 1;
        else if (lead <= -SYNC_CORRECT) syncPause = -1;
    } else syncPause = 0;
    driveMotor(tiltL,d,syncPause == 1 ? 0 : pwm);
    driveMotor(tiltR,d,syncPause == -1 ? 0 : pwm);
    tiltRunning = true;
}
void manualJog() {
    if (!armed || fault || mode != RC_MANUAL) {
        stopAll(); resetManual(); return;
    }
    if (!manualReady) {
        stopAll();
        if (!sticksCentered()) { neutralTiming = false; return; }
        if (!neutralTiming) { neutralTiming = true; neutralStart = millis(); }
        if (millis()-neutralStart < NEUTRAL_MS) return;
        manualReady = true; manualLevel = 0; manualLastMs = millis();
    }
    const unsigned long now = millis();
    unsigned long dt = now - manualLastMs; manualLastMs = now;
    if (dt > 50UL) dt = 50UL;
    int16_t t = jogCommand(rc[1], TILT_RC_DIR);
    int16_t p = jogCommand(rc[2], PAN_RC_DIR);
    releaseLimitHold(t,p);
    // Stop on direct reversal or simultaneous demand; require neutral.
    if ((t && tiltCmd && ((t > 0) != (tiltCmd > 0))) ||
        (p && panCmd && ((p > 0) != (panCmd > 0)))) {
        stopAll(); resetManual(); return;
    }
    // One axis only. Simultaneous demands stop and require neutral.
    if (t && p) { stopAll(); resetManual(); return; }
    // The other axis is requested while one is still soft-stopping: stop the old one at once.
    if (t && panCmd) { stopPan(); panCmd = 0; manualLevel = 0; }
    if (p && tiltCmd) { stopTilt(); tiltCmd = 0; manualLevel = 0; }
    if (t || tiltCmd) {
        stopPan(); panCmd = 0;
        manualLevel = manualRamp(manualLevel, t, dt);
        const int16_t cmd = (int16_t)lroundf(manualLevel);
        if (!cmd) { stopTilt(); tiltCmd = 0; manualLevel = 0; return; }
        const int8_t d = cmd > 0 ? 1 : -1;
        if (!tiltAllowed(d)) {
            stopAll(); resetManual(); return;
        }
        driveTiltPair(d, (uint8_t)abs(cmd));
        tiltCmd = cmd;
    } else if (p || panCmd) {
        stopTilt(); tiltCmd = 0;
        manualLevel = manualRamp(manualLevel, p, dt);
        const int16_t cmd = (int16_t)lroundf(manualLevel);
        if (!cmd) { stopPan(); panCmd = 0; manualLevel = 0; return; }
        const int8_t d = cmd > 0 ? 1 : -1;
        if (!panAllowed(d)) {
            stopAll(); resetManual(); return;
        }
        panRunning = true;
        driveMotor(pan, d, (uint8_t)abs(cmd)); panCmd = cmd;
    } else { stopAll(); tiltCmd = panCmd = 0; manualLevel = 0; }
}
float piAngle(uint16_t us) {
    return (constrain((int)us, 1000, 2000) - 1500) * (90.0f / 500.0f);
}
void autoStop(const __FlashStringHelper *reason) {
    stopAll(); resetManual(); autoTiming = false; autoPausing = false;
    if (autoState != AUTO_WAIT_STOP) {
        Serial.print(F("AUTO STOP: ")); Serial.println(reason);
    }
    autoState = AUTO_WAIT_STOP;
}
void controlAuto() {
    manualReady = false; neutralTiming = false;
    if (autoState == AUTO_WAIT_STOP) {
        stopAll(); tiltCmd = panCmd = 0; return;
    }
    if (!armed || fault || !positionSafe() || conflictingLimits()) {
        autoStop(F("INTERLOCK")); return;
    }
    if (!piValid) { autoStop(F("PI PWM LOST; SELECT STOP")); return; }
    // V4.8: RC sticks are ignored in AUTO (only the mode switch matters).
    const float t = constrain(piAngle(piF[0]), TILT_MIN, TILT_MAX);
    const float p = constrain(piAngle(piF[1]), PAN_MIN, PAN_MAX);
    const unsigned long now = millis();
    if (autoState == AUTO_WAIT_INPUT) {
        stopAll(); tiltCmd = panCmd = 0;
        if (!autoTiming || fabsf(t-candidateT) > 1.0f || fabsf(p-candidateP) > 1.0f) {
            candidateT = t; candidateP = p; autoStableStart = now; autoTiming = true;
        }
        if (now-autoStableStart < AUTO_STABLE_MS) return;
        targetT = candidateT; targetP = candidateP;
        autoTiltDone = autoPanDone = false; autoPausing = false;
        autoState = AUTO_ACTIVE;
        Serial.println(F("AUTO ACTIVE; CONTINUOUS TARGETS"));
        return;
    }
    // Input deadband suppresses PWM measurement jitter. New commands do not require STOP.
    // A new target does not force motion by itself: arrival hysteresis below decides.
    if (fabsf(t-targetT) > AUTO_TARGET_DEAD) {
        targetT = t;
        if (fabsf(targetT - (tiltL.pos+tiltR.pos)*0.5f) > AUTO_TILT_ARRIVAL_TOL) autoTiltDone = false;
    }
    if (fabsf(p-targetP) > AUTO_TARGET_DEAD) {
        targetP = p;
        if (fabsf(targetP-pan.pos) > AUTO_PAN_ARRIVAL_TOL) autoPanDone = false;
    }
    const float eL = targetT-tiltL.pos, eR = targetT-tiltR.pos, eP = targetP-pan.pos;
    const float eT = (eL+eR)*0.5f;
    // V4.5: arrival on the average of L/R (their standing offset is handled by the sync logic)
    if (fabsf(eT) <= AUTO_TILT_ARRIVAL_TOL) autoTiltDone = true;
    else if (fabsf(eT) > AUTO_RESTART_TOL) autoTiltDone = false;
    if (fabsf(eP) <= AUTO_PAN_ARRIVAL_TOL) autoPanDone = true;
    else if (fabsf(eP) > AUTO_RESTART_TOL) autoPanDone = false;
    // A target between separated drives may require opposite directions.
    // Do not use automatic differential reversal to resolve it.
    if (!autoTiltDone && (fabsf(eT) <= 0.25f ||
        (eL > AUTO_TOL && eR < -AUTO_TOL) ||
        (eR > AUTO_TOL && eL < -AUTO_TOL))) {
        autoStop(F("TILT POSITION MISMATCH")); return;
    }
    int16_t nextT = autoTiltDone ? 0 : (eT > 0 ? JOG_PWM : -JOG_PWM);
    int16_t nextP = autoPanDone ? 0 : (eP > 0 ? JOG_PWM : -JOG_PWM);
    releaseLimitHold(nextT,nextP);
    // TILT and PAN run together; TILT correction uses the same requested direction.
    if (nextT && !tiltAllowed(nextT > 0 ? 1 : -1)) {
        autoStop(F("TILT LIMIT; SELECT STOP")); return;
    }
    if (nextP && !panAllowed(nextP > 0 ? 1 : -1)) {
        autoStop(F("PAN LIMIT; SELECT STOP")); return;
    }
    // Stop before a reversal, per axis (V4.4): only the reversing axis pauses, the other keeps moving.
    if (autoPausing) { tiltPausing = panPausing = false; autoPausing = false; }   // reset from elsewhere
    if (tiltCmd && nextT && ((tiltCmd > 0) != (nextT > 0))) {
        stopTilt(); tiltCmd = 0; tiltPausing = true; tiltPauseStart = now;
    }
    if (panCmd && nextP && ((panCmd > 0) != (nextP > 0))) {
        stopPan(); panCmd = 0; panPausing = true; panPauseStart = now;
    }
    if (tiltPausing && now - tiltPauseStart >= REVERSAL_PAUSE_MS) tiltPausing = false;
    if (panPausing && now - panPauseStart >= REVERSAL_PAUSE_MS) panPausing = false;
    if (tiltPausing) { nextT = 0; tiltCmd = 0; }
    if (panPausing) { nextP = 0; panCmd = 0; }
    if (nextT && !tiltCmd) tiltStartMs = now;   // axis starts from standstill -> soft start
    if (nextP && !panCmd) panStartMs = now;
    if (nextT) { driveTiltPair(nextT > 0 ? 1 : -1,autoPwm(eT,tiltStartMs,now)); tiltCmd = nextT; }
    else { stopTilt(); tiltCmd = 0; }
    if (nextP) { panRunning = true; driveMotor(pan,nextP > 0 ? 1 : -1,autoPwm(eP,panStartMs,now)); panCmd = nextP; }
    else { stopPan(); panCmd = 0; }
}
bool homeSafe() {
    return zeroValid && allSensorsValid() && !conflictingLimits() &&
        tiltL.pos >= TILT_HARD_MIN && tiltL.pos <= TILT_HARD_MAX &&
        tiltR.pos >= TILT_HARD_MIN && tiltR.pos <= TILT_HARD_MAX &&
        pan.pos >= PAN_HARD_MIN && pan.pos <= PAN_HARD_MAX;
}
void homeResetProgress() {
    homeProgStart = millis();
    homeProgL = tiltL.pos; homeProgR = tiltR.pos; homeProgP = pan.pos;
}
void startHome(const __FlashStringHelper *reason) {
    stopAll(); resetManual(); armed = false; readyTiming = false;
    autoState = AUTO_WAIT_STOP; autoTiming = false; autoPausing = false;
    if (!homeSafe()) { trip(F("HOME BLOCKED")); return; }
    homing = true; homePhase = 0; homeFromSync = false;
    homeDoneL = homeDoneR = homeDoneP = false;
    homeLastL = homeLastR = homeLastP = 0;
    homeResetProgress();
    Serial.print(F("HOME START: ")); Serial.print(reason); printPositions(); Serial.println();
}
// Direction toward 0; latched done inside tolerance or when 0 is crossed.
int8_t homeDir(float pos, bool &done, int8_t &last) {
    if (done) return 0;
    const int8_t d = pos > 0 ? -1 : 1;
    if (fabsf(pos) <= HOME_TOL || (last && d != last)) { done = true; last = 0; return 0; }
    last = d; return d;
}
void finishHome() {
    stopAll(); homing = false;
    fault = false; readyInhibited = false; readyTiming = false; armed = false; rcLossRearm = false;
    // Arm immediately in STOP + neutral sticks (no extra 500 ms wait after HOME).
    if (mode == RC_STOP && sticksCentered() && positionSafe() && !conflictingLimits()) {
        armed = true;
        Serial.print(F("HOME DONE; STOP READY"));
    } else Serial.print(F("HOME DONE; SELECT STOP NEUTRAL FOR READY"));
    printPositions(); Serial.println();
    if (homeFromSync) syncRecovered();
}
void homeStep() {
    if (!homeSafe()) { trip(F("HOME SENSOR/POSITION")); return; }
    if (homeFromSync && mode == RC_STOP) { // STOP cancels desync HOME; restarts on leaving STOP
        homing = false; stopAll();
        Serial.println(F("HOME CANCELLED: STOP"));
        return;
    }
    if (!homeFromSync && (mode == RC_MANUAL || mode == RC_AUTO)) { // boot HOME paused by RC
        stopAll(); homeLastL = homeLastR = homeLastP = 0; homeResetProgress(); return;
    }
    bool advanced;
    if (homePhase == 0) {
        stopPan();
        const int8_t dL = homeDir(tiltL.pos, homeDoneL, homeLastL);
        const int8_t dR = homeDir(tiltR.pos, homeDoneR, homeLastR);
        if (!dL && !dR) { stopTilt(); homePhase = 1; homeResetProgress(); return; }
        driveMotor(tiltL, dL, dL ? JOG_PWM : 0);
        driveMotor(tiltR, dR, dR ? JOG_PWM : 0);
        advanced = (!dL || dL * (tiltL.pos - homeProgL) >= PROGRESS_DEG) &&
                   (!dR || dR * (tiltR.pos - homeProgR) >= PROGRESS_DEG);
    } else {
        stopTilt();
        const int8_t dP = homeDir(pan.pos, homeDoneP, homeLastP);
        if (!dP) { finishHome(); return; }
        driveMotor(pan, dP, JOG_PWM);
        advanced = dP * (pan.pos - homeProgP) >= PROGRESS_DEG;
    }
    if (advanced) homeResetProgress();
    else if (millis() - homeProgStart >= STALL_MS) trip(F("HOME NO PROGRESS"));
}
// No total movement duration limit. A stopped, disconnected or reversed motor
// must not remain energised indefinitely. Require progress in commanded direction.
// Conservative: both TILT sensors must advance within each watchdog window,
// even during a differential hold. A long correction therefore trips safely.
// V4.8: TILT and PAN are watched separately (AUTO moves both at once).
// AUTO: an axis that stalls within AUTO_RESTART_TOL of its target is taken as arrived (HOLD), not a FAULT.
bool autoNearStall(bool isTilt) {
    if (mode != RC_AUTO || autoState != AUTO_ACTIVE) return false;
    const float err = isTilt ? targetT - (tiltL.pos + tiltR.pos) * 0.5f : targetP - pan.pos;
    if (fabsf(err) > AUTO_RESTART_TOL) return false;
    if (isTilt) { stopTilt(); tiltCmd = 0; autoTiltDone = true; progressDirT = 0; }
    else { stopPan(); panCmd = 0; autoPanDone = true; progressDirP = 0; }
    Serial.print(isTilt ? F("AUTO TILT") : F("AUTO PAN"));
    Serial.print(F(" STALL NEAR TARGET; HOLD ERR=")); Serial.println(err, 2);
    return true;
}
void checkProgress() {
    const unsigned long now = millis();
    const int8_t dT = (tiltRunning && tiltCmd) ? (tiltCmd > 0 ? 1 : -1) : 0;
    if (!dT) progressDirT = 0;
    else if (dT != progressDirT) {
        progressDirT = dT; progressStartT = now; progressL = tiltL.pos; progressR = tiltR.pos;
    } else if (dT*(tiltL.pos-progressL) >= PROGRESS_DEG && dT*(tiltR.pos-progressR) >= PROGRESS_DEG) {
        progressStartT = now; progressL = tiltL.pos; progressR = tiltR.pos;
    } else if (now-progressStartT >= STALL_MS) {
        progressDirT = 0;
        if (!autoNearStall(true)) { trip(F("TILT NO PROGRESS")); progressDirP = 0; return; }
    }
    const int8_t dP = (panRunning && panCmd) ? (panCmd > 0 ? 1 : -1) : 0;
    if (!dP) progressDirP = 0;
    else if (dP != progressDirP) {
        progressDirP = dP; progressStartP = now; progressP = pan.pos;
    } else if (dP*(pan.pos-progressP) >= PROGRESS_DEG) {
        progressStartP = now; progressP = pan.pos;
    } else if (now-progressStartP >= STALL_MS) {
        progressDirP = 0;
        if (!autoNearStall(false)) { trip(F("PAN NO PROGRESS")); progressDirT = 0; }
    }
}
// ---- V4.6 feedback to the Pi on D13 (PB5) ----
constexpr uint16_t FB_BIT_US = 104;        // 9600 baud
constexpr uint16_t FB_PERIOD_MS = 100;
char fbBuf[28];
uint8_t fbLen = 0, fbIdx = 0;
inline void fbOut(bool high) { if (high) PORTB |= _BV(PB5); else PORTB &= ~_BV(PB5); }
void fbWait(uint32_t t) { while ((int32_t)(micros() - t) < 0) {} }
void fbSendByte(uint8_t b) {
    // absolute timing: an interrupt can delay one edge by a few us, it never accumulates
    const uint32_t t0 = micros();
    fbOut(false);
    for (uint8_t i = 0; i < 8; ++i) { fbWait(t0 + (uint32_t)(i + 1) * FB_BIT_US); fbOut(b & (1U << i)); }
    fbWait(t0 + 9UL * FB_BIT_US); fbOut(true);
    fbWait(t0 + 10UL * FB_BIT_US);
}
void feedbackStep() {
    static unsigned long last = 0;
    if (fbIdx >= fbLen && millis() - last >= FB_PERIOD_MS) {
        last = millis();
        const bool active = mode == RC_AUTO && autoState == AUTO_ACTIVE && armed && !fault && !homing && !resyncing;
        const int t10 = (int)lroundf((tiltL.pos + tiltR.pos) * 5.0f);
        const int p10 = (int)lroundf(pan.pos * 10.0f);
        const bool sync = resyncing || (homing && homeFromSync) || syncConfirmed;
        fbLen = (uint8_t)snprintf(fbBuf, sizeof(fbBuf), "S,%d,%d,%d,%d\n", active ? 1 : 0, t10, p10, sync ? 1 : 0);
        fbIdx = 0;
    }
    if (fbIdx < fbLen) fbSendByte((uint8_t)fbBuf[fbIdx++]);
}

// V4.8: why the platform is not ready (shared by both telemetry formats)
const __FlashStringHelper *waitReason() {
    if (readyInhibited) return F("CLEAR");
    if (!zeroValid) return F("EEPROM");
    if (!allSensorsValid()) return F("SENSOR");
    if (fabsf(tiltL.pos-tiltR.pos) > SYNC_FAULT) return F("TILT_SYNC");
    if (!positionSafe()) return F("POSITION");
    if (conflictingLimits()) return F("LIMIT_CONFLICT");
    if (mode != RC_STOP) return F("STOP");
    if (!sticksCentered()) return F("STICKS");
    return rcLossRearm ? F("RC_REARM_TIMER") : F("NEUTRAL_TIMER");
}
// V4.8: compact telemetry (default). One short line every 250 ms, so the 64-byte serial buffer
// almost never fills and the control loop is not held up. 'V' over USB toggles the full V4.7 line.
// Format: <MODE> <RDY|NR|FLT> [W=reason] [H=T|P] [RS] T=L/R P=pan S=sync C=tiltCmd/panCmd
//         RC=mode/tilt/pan PI=tilt/pan [A=WS|WI|MV|HD [tgtT/tgtP]]
void telemetryCompact() {
    switch (mode) {
        case RC_MANUAL: Serial.print(F("MAN")); break;
        case RC_STOP: Serial.print(F("STP")); break;
        case RC_AUTO: Serial.print(F("AUT")); break;
        default: Serial.print(F("INV"));
    }
    Serial.print(fault ? F(" FLT") : (armed ? F(" RDY") : F(" NR")));
    if (!armed && !fault) { Serial.print(F(" W=")); Serial.print(waitReason()); }
    if (homing) Serial.print(homePhase ? F(" H=P") : F(" H=T"));
    if (resyncing) Serial.print(F(" RS"));
    Serial.print(F(" T=")); Serial.print(tiltL.pos, 1); Serial.print('/'); Serial.print(tiltR.pos, 1);
    Serial.print(F(" P=")); Serial.print(pan.pos, 1);
    Serial.print(F(" S=")); Serial.print(fabsf(tiltL.pos - tiltR.pos), 1);
    Serial.print(F(" C=")); Serial.print(tiltCmd); Serial.print('/'); Serial.print(panCmd);
    Serial.print(F(" RC=")); Serial.print(rc[0]); Serial.print('/'); Serial.print(rc[1]); Serial.print('/'); Serial.print(rc[2]);
    Serial.print(F(" PI=")); Serial.print(piF[0]); Serial.print('/'); Serial.print(piF[1]);
    if (mode == RC_AUTO) {
        switch (autoState) {
            case AUTO_WAIT_STOP: Serial.print(F(" A=WS")); break;
            case AUTO_WAIT_INPUT: Serial.print(F(" A=WI")); break;
            case AUTO_ACTIVE:
                Serial.print((tiltCmd || panCmd) ? F(" A=MV ") : F(" A=HD "));
                Serial.print(targetT, 1); Serial.print('/'); Serial.print(targetP, 1);
                break;
        }
    }
    Serial.println();
}
void telemetry() {
    static unsigned long last = 0;
    if (millis()-last < 250) return;
    last = millis();
    if (!telemetryVerbose) { telemetryCompact(); return; }
    Serial.print(modeName()); Serial.print(armed ? F(" READY") : F(" NOT READY"));
    if (!armed && !fault) {
        Serial.print(F(" WAIT=")); Serial.print(waitReason());
    }
    if (fault) Serial.print(F(" FAULT"));
    if (homing) Serial.print(homePhase ? F(" HOME=PAN") : F(" HOME=TILT"));
    printPositions();
    const float syncError = fabsf(tiltL.pos - tiltR.pos);
    Serial.print(F(" SYNC=")); Serial.print(syncError,3);
    Serial.print(F(" SYNC_STATE="));
    if (syncError > SYNC_FAULT) Serial.print(F("OVER"));
    else if (syncError >= SYNC_CORRECT) Serial.print(F("WARN"));
    else if (syncError > SYNC_NORMAL) Serial.print(F("PLAY"));
    else Serial.print(F("OK"));
    Serial.print(F(" CORR="));
    if (syncPause == 1) Serial.print(F("HOLD_L"));
    else if (syncPause == -1) Serial.print(F("HOLD_R"));
    else Serial.print(F("NONE"));
    Serial.print(F(" LIM="));
    for (uint8_t i=0;i<4;++i) { if (i) Serial.print('/'); Serial.print((limitActive>>i)&1); }
    Serial.print(F(" LR="));
    for (uint8_t i=0;i<4;++i) { if (i) Serial.print('/'); Serial.print(limitRaw[i]); }
    Serial.print(F(" CMD=")); Serial.print(tiltCmd); Serial.print('/'); Serial.print(panCmd);
    Serial.print(F(" RC=")); Serial.print(rc[0]); Serial.print('/'); Serial.print(rc[1]); Serial.print('/'); Serial.print(rc[2]);
    Serial.print(F(" PI=")); Serial.print(pi[0]); Serial.print('/'); Serial.print(pi[1]);
    Serial.print(F(" PIF=")); Serial.print(piF[0]); Serial.print('/'); Serial.print(piF[1]);
    if (mode == RC_AUTO) {
        Serial.print(F(" AUTO="));
        switch (autoState) {
            case AUTO_WAIT_STOP: Serial.print(F("WAIT_STOP")); break;
            case AUTO_WAIT_INPUT: Serial.print(F("WAIT_INPUT")); break;
            case AUTO_ACTIVE: Serial.print((tiltCmd || panCmd) ? F("MOVING") : F("HOLD")); break;
        }
        if (autoState == AUTO_ACTIVE) {
            Serial.print(F(" TARGET=")); Serial.print(targetT,2); Serial.print('/'); Serial.print(targetP,2);
        }
    }
    Serial.println();
}
void setup() {
    initMotor(tiltL); initMotor(tiltR); initMotor(pan); stopAll();
    pinMode(13, OUTPUT); fbOut(true);   // V4.6 feedback TX idles high
    initRC(); initPi(); pinMode(A3,INPUT); pinMode(A4,INPUT); pinMode(A5,INPUT);
    Serial.begin(115200);
    zeroValid = loadZero(true);
    // Settle NC inputs without enabling motion.
    for (uint8_t i=0;i<12;++i) { readLimits(); delay(10); }
    previousLimits = limitActive; limitHeld = limitActive;
    Serial.println(F("CAMERA PLATFORM V4.8-24V - MANUAL / AUTO; PI FEEDBACK D13 9600; SYNC AUTO-RECOVER"));
    Serial.println(F("TILT SYNC: NOISE FILTER 400MS; RESYNC IN PLACE; HOME ONLY IF RESYNC FAILS; AUTO RE-ARM"));
    if (TILT_INDEPENDENT) Serial.println(F("TILT SEPARATE ONLY; CORRECT 3/2 DEG; FAULT ABOVE 5 DEG"));
    else Serial.println(F("TILT LINKED; NO DIFFERENTIAL CORRECTION; FAULT ABOVE 3 DEG"));
    Serial.println(F("HOME 0/0 ON BOOT AND TILT DESYNC; EEPROM WRITE DISABLED"));
    Serial.println(F("STOP NEUTRAL 500MS=READY; X=DISARM; C=CLEAR; V=FULL/COMPACT LOG; RC LOSS >300MS: STOP NEUTRAL 2S=READY"));
    Serial.println(F("LIM T+/T-/P+/P-; NC; 1=OPEN/BLOCK"));
    Serial.print(F("MANUAL PWM ")); Serial.print(MANUAL_PWM_MIN); Serial.print(F("..")); Serial.print(MANUAL_PWM_MAX);
    Serial.println(F(" PROPORTIONAL, SOFT START/STOP; NO JOG TIMER; PAN -60/+86; TILT -28/+63"));
    Serial.println(F("HARD TRIP PAN -65/+90 TILT -33/+69; AUTO PWM +/-90 SCALE"));
    Serial.println(F("AUTO CONTINUOUS; NO TRAVEL TIMER; STALL TRIP 1500MS PER AXIS; NEAR-TARGET STALL=HOLD"));
    if (!zeroValid) Serial.println(F("NO VALID ZERO; MOTION BLOCKED"));
    else { readSensors(); startHome(F("BOOT")); }
}
void startResync() {
    if (armed) syncRecover = true;
    stopAll(); tiltCmd = panCmd = 0; autoPausing = false;
    resyncStartErr = fabsf(tiltL.pos - tiltR.pos);
    // Move the drive that is further from the current TILT target; hold the other.
    resyncMoveL = fabsf(tiltL.pos - targetT) > fabsf(tiltR.pos - targetT);
    resyncing = true;
    resyncProgStart = millis();
    resyncProgPos = resyncMoveL ? tiltL.pos : tiltR.pos;
    Serial.print(F("RESYNC START: MOVE ")); Serial.print(resyncMoveL ? F("L") : F("R"));
    Serial.print(F(" SYNC=")); Serial.print(fabsf(tiltL.pos - tiltR.pos), 3);
    printPositions(); Serial.println();
}
void resyncFallbackHome(const __FlashStringHelper *why) {
    if (armed) syncRecover = true;
    stopTilt(); resyncing = false;
    Serial.print(F("RESYNC FAILED: ")); Serial.println(why);
    startHome(F("TILT SYNC"));
    if (homing) homeFromSync = true;
}
void resyncStep() {
    if (mode == RC_STOP || mode == RC_INVALID || fault) {
        stopTilt(); resyncing = false; Serial.println(F("RESYNC CANCELLED")); return;
    }
    if (!zeroValid || !allSensorsValid()) { resyncFallbackHome(F("SENSOR")); return; }
    const float diff = tiltL.pos - tiltR.pos;
    if (fabsf(diff) <= SYNC_NORMAL) {
        stopTilt(); resyncing = false; syncOverSince = 0; syncConfirmed = false;
        Serial.print(F("RESYNC DONE")); printPositions(); Serial.println();
        if (!armed) syncRecovered();
        else syncRecover = false;
        return;
    }
    if (fabsf(diff) > SYNC_HOME || fabsf(diff) > resyncStartErr + SYNC_GROW) { resyncFallbackHome(F("SYNC GREW")); return; }
    const Motor &m = resyncMoveL ? tiltL : tiltR;
    const Motor &o = resyncMoveL ? tiltR : tiltL;
    const int8_t d = o.pos > m.pos ? 1 : -1;
    stopPan(); stopMotor(o);
    if (limitBlocks(true, d, limitActive)) { resyncFallbackHome(F("LIMIT")); return; }
    driveMotor(m, d, RESYNC_PWM);
    tiltRunning = true;
    if (d * (m.pos - resyncProgPos) >= PROGRESS_DEG) { resyncProgStart = millis(); resyncProgPos = m.pos; }
    else if (millis() - resyncProgStart >= STALL_MS) resyncFallbackHome(F("NO PROGRESS"));
}
void loop() {
    readSensors(); readRC(); readPi(); readLimits();
    updateSyncFilter();
    feedbackStep();
    // Stop immediately at mode transitions; no old command survives them.
    // V4.8: a short invalid RC gap (< RC_LOSS_MS) stops the motors but keeps the mode state when the
    // same mode comes back; STOP -> (short gap) -> AUTO still counts as STOP -> AUTO.
    static Mode previousMode = RC_INVALID, previousValid = RC_INVALID;
    if (mode != previousMode) {
        stopAll(); tiltCmd = panCmd = 0; manualLevel = 0;
        if (mode == RC_INVALID) rcInvalidSince = millis() | 1UL;
        else {
            const bool shortGap = previousMode != RC_INVALID ||
                (rcInvalidSince && millis() - rcInvalidSince < RC_LOSS_MS);
            const bool glitch = previousMode == RC_INVALID && shortGap && mode == previousValid;
            if (!glitch) {
                resetManual(); autoTiming = false;
                if (mode != RC_AUTO || previousValid != RC_STOP || !shortGap) autoState = AUTO_WAIT_STOP;
            }
            previousValid = mode;
        }
        previousMode = mode;
    }
    if (mode != RC_MANUAL && mode != RC_AUTO) stopAll();
    reportLimitEdges();
    if (armed && mode == RC_INVALID && millis() - rcInvalidSince >= RC_LOSS_MS) {
        stopAll(); resetManual(); armed = false;
        rcLossRearm = true; readyTiming = false;   // V4.8: no 'C'; STOP + neutral RC_REARM_MS re-arms
        autoState = AUTO_WAIT_STOP; autoTiming = false; autoPausing = false;
        Serial.println(F("RC LOST; DISARMED; STOP NEUTRAL 2S FOR READY"));
    }
    // Independent TILT: desync -> HOME instead of a fault. Linked TILT keeps the trip.
    // Not in STOP: STOP means no motion, desync is only reported (WAIT=TILT_SYNC).
    // V4.3: only a confirmed desync counts (noise ignored); up to SYNC_HOME it is fixed in place.
    if (TILT_INDEPENDENT && !homing && !resyncing && !fault && mode != RC_STOP && zeroValid &&
        allSensorsValid() && syncConfirmed) {
        if (fabsf(tiltL.pos-tiltR.pos) <= SYNC_HOME) startResync();
        else {
            if (armed) syncRecover = true;
            startHome(F("TILT SYNC"));
            if (homing) homeFromSync = true;
        }
    }
    if (armed && !resyncing && !positionSafe()) {
        if (!zeroValid || !allSensorsValid()) trip(F("SENSOR/EEPROM"));
        else if (syncConfirmed) {
            if (TILT_INDEPENDENT && mode == RC_STOP) { // no fault: HOME follows on leaving STOP
                syncRecover = true;                   // V4.7: re-armed by itself once sync is fixed
                stopAll(); resetManual(); armed = false; readyTiming = false;
                Serial.println(F("TILT SYNC IN STOP; NOT READY; NO HOME"));
            } else trip(F("TILT SYNC"));
        }
        else trip(F("POSITION"));
    }
    if (armed && conflictingLimits()) trip(F("CONFLICTING LIMITS"));
    commands();
    if (homing) { homeStep(); telemetry(); delay(5); return; }
    if (resyncing) { resyncStep(); telemetry(); delay(5); return; }
    if (mode == RC_STOP && sticksCentered()) releaseLimitHold(0,0);
    updateReadiness();
    if (mode == RC_STOP) {
        stopAll(); resetManual(); autoTiming = false;
        autoState = (armed && !fault && sticksCentered()) ? AUTO_WAIT_INPUT : AUTO_WAIT_STOP;
    } else if (mode == RC_AUTO) {
        controlAuto();
    } else if (mode == RC_MANUAL) {
        autoState = AUTO_WAIT_STOP; autoTiming = false; autoPausing = false;
        manualJog();
    } else {
        stopAll();   // V4.8: RC_INVALID - motors off; mode state kept for a short dropout
    }
    checkProgress(); telemetry(); delay(5);
}
