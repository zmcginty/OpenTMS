/*
  ===========================================================================
  OpenTMS Charge_Control_PWM -- Teensy 4.1  (also builds unchanged for a Teensy 4.0)
  ===========================================================================

  WHAT THIS DOES
    Watches the voltage on a capacitor bank (through an HV differential probe into an
    ADS8699) and charges it to a setpoint by driving a microwave inverter's power-command
    input with a 220 Hz PWM signal. Duty cycle = power command. Never more than DUTY_MAX
    (80 %).

    The controller chases a ramped TARGET, not the setpoint directly: the target creeps up
    at rampVps (V/s) and never more than rampLeadV ahead of the measured voltage, so the
    first charge-up can't run away and overshoot. Lowering the setpoint is immediate.

    Two control laws (CMD_SET_CTRL_MODE, default PI):
      PI         duty = Kp*err + Ki*integral(err), clamped to [0, chargeDuty], with
                 anti-windup (optional gain scheduling by voltage, off by default). Settles at the steady duty that
                 balances the load, so the inverter keeps running instead of restarting
                 every cycle -- that restart delay is what makes bang-bang ripple.
      Bang-bang  on at chargeDuty below target - hysteresis, off at target.
    chargeDuty (CMD_SET_DUTY) is the bang-bang on-duty and the PI output ceiling.

    The setpoint is set over USB with CMD_SET_SETPOINT. It is always 0 V (output off)
    after boot.

  DIFFERENCES FROM Charge_Control (DAC + comparator version)
    - No AD5683 DAC / comparator (METHOD 1 is gone) and no Teensy internal ADCs.
      Telemetry fields for those are still sent, filled with 0, so the existing plotter
      keeps working.
    - Because there is no longer a hardware comparator that works when the firmware hangs,
      a DEADMAN timer interrupt forces the PWM pin LOW if loop() stops running (section 5).
    - Latched faults: deadman, absolute overvoltage, and "output on but the voltage isn't
      rising" (catches an unplugged/dead probe, which would otherwise read 0 V and charge
      forever). Cleared only by CMD_CHARGE_OFF.
    - Each ADS8699 batch is checked (parity errors, RVS timeouts, negative clipping); a
      failing batch holds the output at 0 % for that pass. Samples are still never
      discarded from the average -- the batch is just not trusted for control.

  HARDWARE
    Chip         Bus / pins                        Measures / does
    -----------  --------------------------------  -----------------------------------------
    ADS8699      SPI  (11 MOSI, 12 MISO, 13 SCK)   probe output, 18-bit, fast.
                 CS/CONVST 10, RVS 6, RST 9
    PWM output   pin 5                             inverter power command, 220 Hz, 0..80 %
                                                   !! Put a 10k pull-down on this pin: during
                                                   reset/programming the pin floats. And make
                                                   sure LOW really means "inverter off". !!

  HOW loop() RUNS  (no RTOS, nothing blocks)
      1. ads8699_readBatch()  NUM_AVG conversions back-to-back (~7 us each).
      2. control_update()     data checks, fault checks, bang-bang, write PWM duty.
      3. telemetry_service()  send any telemetry packets that are due.
      4. slow services        config readback, commands. Each returns immediately unless due.
      5. heartbeat            tells the deadman interrupt loop() is still alive.
    Reaction time is about one batch (~3.5 ms at NUM_AVG = 500). In practice the inverter's
    own input filtering / soft start will dominate -- measure it.

  SAFETY DESIGN
    - PWM pin driven LOW before anything else; 0 % duty until a setpoint is set AND the
      ADS8699 config is confirmed by readback.
    - ADS8699 range + parity registers re-checked continuously; a mismatch forces 0 % and
      rewrites the register.
    - Deadman: IntervalTimer ISR (1 kHz) forces the PWM pin to a plain GPIO LOW if loop()
      hasn't completed a pass in DEADMAN_MS. Works as long as interrupts run. It does NOT
      replace a hardware overvoltage trip.
    - duty is clamped to DUTY_MAX in pwm_write(), the only function that touches the pin.

  BUILDING: Arduino IDE + Teensyduino, Tools > Board > Teensy 4.1, USB Type: Serial.
    Protocol.h must sit in the same folder as this file. Libraries: SPI only.
*/

#include <SPI.h>
#include <stdarg.h>
#include "Protocol.h"

using namespace proto;

// Set to 1 to hold the output at 0 % no matter what (e.g. while calibrating the ADC /
// probe against a meter). Telemetry keeps running.
const uint8_t CALIBRATION_MODE = 0;

///////////////////////////////////////////////////////////////////////////////
// 1. CONFIGURATION
///////////////////////////////////////////////////////////////////////////////

// ---------- Pins ----------
const uint8_t PIN_CS  = 10;  // ADS8699 CONVST/CS
const uint8_t PIN_RST = 9;   // ADS8699 RST
const uint8_t PIN_RVS = 6;   // ADS8699 RVS (conversion ready)
const uint8_t PIN_PWM = 2;   // inverter power command (FlexPWM2.1 on Teensy 4.x)

// ---------- ADS8699 ----------
const uint32_t SPI_CLOCK_HZ = 30000000; // datasheet allows up to 66.67 MHz
SPISettings adsSPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0);

const uint16_t T_CONV_US      = 7;   // >= 5 us tconv + margin (register access only)
const uint16_t RVS_TIMEOUT_US = 50;  // safety net for the RVS poll; real tconv ~5 us

// Input ranges (RANGE_SEL_REG bits 3:0). The firmware assumes ADS8699_RANGE below for
// every code -> volts conversion, which is why the register is continuously verified:
// if the chip silently fell back to its +-12.288 V default, readings would be ~42% low.
enum ADS8699_Range : uint8_t {
  RANGE_PM_3VREF     = 0b0000, // +-12.288 V  (power-on default)
  RANGE_PM_2p5VREF   = 0b0001, // +-10.24 V
  RANGE_PM_1p5VREF   = 0b0010, // +-6.144 V
  RANGE_PM_1p25VREF  = 0b0011, // +-5.12 V
  RANGE_PM_0p625VREF = 0b0100, // +-2.56 V
  RANGE_0_3VREF      = 0b1000, // 0 to 12.288 V
  RANGE_0_2p5VREF    = 0b1001, // 0 to 10.24 V
  RANGE_0_1p5VREF    = 0b1010, // 0 to 6.144 V
  RANGE_0_1p25VREF   = 0b1011  // 0 to 5.12 V
};
struct RangeInfo { float negFS; float posFS; };

const ADS8699_Range ADS8699_RANGE = RANGE_PM_1p25VREF;  // +-5.12 V
const bool ADS8699_USE_EXT_REF = false;

const uint8_t  ADS8699_REG_DATAOUT_CTL = 0x10;
const uint8_t  ADS8699_REG_RANGE_SEL   = 0x14;
const uint16_t DATAOUT_CTL_PAR_EN      = (1 << 3); // append ADC + frame parity bits

// Batch size: conversions averaged per loop pass. Changeable at runtime (CMD_SET_AVG).
// NUM_AVG_MAX is lower than in the DAC version so one pass always fits well inside
// DEADMAN_MS, even if every frame hits the RVS timeout (2048 x ~57 us = ~117 ms).
uint16_t NUM_AVG = 500;
const uint16_t NUM_AVG_MIN = 1;
const uint16_t NUM_AVG_MAX = 2048;

// A batch is not trusted for control if more than this fraction of its frames had a
// parity error or RVS timeout. (Samples are still all in the average and telemetry.)
const float BAD_FRAME_FRACTION_MAX = 0.02f;

// ---------- Calibration ----------
// Chain: ADC input volts -> ADS8699 channel cal -> x PROBE_MULTIPLIER -> probe cal -> cap V
//   meter_volts = *_CAL_SCALE * raw_volts + *_CAL_OFFSET
// New board + new probe: both start at identity. Fit them in the plotter's Calibration tab.
// (Old board's ADS8699 cal was SCALE 1.0008824, OFFSET 0.00071843493.)
const float ADS8699_CAL_OFFSET = 0.000f;
const float ADS8699_CAL_SCALE  = 1.000f;

// ---------- Probe ----------
const uint16_t PROBE_MULTIPLIER = 10;   // !! set to the new probe's attenuation !!
// Probe calibration (cap volts vs. meter), applied after the multiplier.
// (Old Micsig probe was SCALE 0.9854, OFFSET 0.127.)
const float VDIV_CAL_OFFSET = 0.000f;
const float VDIV_CAL_SCALE  = 1.000f;

// ---------- PWM output ----------
const float    PWM_FREQ_HZ   = 220.0f;
const uint8_t  PWM_RES_BITS  = 12;
const uint32_t PWM_MAX_COUNT = (1UL << PWM_RES_BITS) - 1;   // 4095
constexpr float DUTY_MAX     = 0.80f;    // hard ceiling, enforced in pwm_write()
constexpr float DUTY_DEFAULT = 0.20f;    // bang-bang "on" duty at boot (CMD_SET_DUTY changes it)
static_assert(DUTY_DEFAULT <= DUTY_MAX, "default duty above the ceiling");

// ---------- Control ----------
// Mode at boot. CMD_SET_CTRL_MODE switches at runtime (only while charging is off).
const uint8_t CTRL_MODE_DEFAULT = CTRL_PI;

// Bang-bang
const float HYSTERESIS_DEFAULT_V = 5.0f;  // turn back on below target - hysteresis
const float HYSTERESIS_MAX_V     = 200.0f;

// PI. Output is clamped to [0, chargeDuty] (chargeDuty = CMD_SET_DUTY, itself <= DUTY_MAX).
//   Kp = duty per volt of error        Ki = duty per volt-second of error
// Defaults are tuned for the low-power test setup (~700 V/s per unit duty at 20 V).
// They WILL need lowering at full power -- see "TUNING PI" at the end of this file.
const float KP_DEFAULT  = 0.05f;   // 10 V of error -> 50 % (clamped to chargeDuty)
const float KI_DEFAULT  = 0.10f;

// Optional gain scheduling: multiply Kp and Ki by max(V, GAIN_MIN_V) / GAIN_REF_V.
// Right if the inverter behaves as constant POWER (dV/dt per unit duty falls as 1/V);
// wrong -- loop gets hotter as V rises -- if it's current-limited (dV/dt independent of V).
// Measure dV/dt at a fixed duty at two voltages before turning this on. Off is the safe
// default: if it's wrong, the loop just gets slower at high voltage, not unstable.
const bool  GAIN_SCHEDULE = false;
const float GAIN_REF_V    = 100.0f;
const float GAIN_MIN_V    = 10.0f;
const float KP_MAX      = 10.0f;
const float KI_MAX      = 100.0f;
const float DT_MAX_S    = 0.05f;   // cap on the PI time step (after a stall, etc.)

// Setpoint ramp ("creep up"). The controller chases an internal target, not the setpoint:
//   - the target rises toward the setpoint at no more than rampVps volts per second, and
//   - never gets more than rampLeadV volts ahead of the measured voltage, so if the
//     inverter can't keep up the target waits for it instead of running away.
// Lowering the setpoint takes effect immediately (that's the safe direction).
const float RAMP_VPS_DEFAULT  = 50.0f;    // V/s
const float RAMP_LEAD_DEFAULT = 10.0f;    // V
const float RAMP_VPS_MAX      = 5000.0f;
const float RAMP_LEAD_MAX     = 200.0f;

// ---------- Setpoint ----------
constexpr float SETPOINT_MAX_V    = 1000.0f; // hard ceiling, enforced in firmware
const float SETPOINT_MIN_ACTIVE_V = 1.0f;    // below this = charging disabled
float chargeSetpointV = 0.0f;                // always 0 on boot

// ---------- Protection ----------
// Absolute overvoltage: latches a fault. Must be above SETPOINT_MAX_V plus the overshoot
// you expect from inverter turn-off lag, and below what the rectifier/cap can take.
constexpr float OV_TRIP_V = 1100.0f;
static_assert(OV_TRIP_V > SETPOINT_MAX_V, "OV trip must sit above the max setpoint");

// "No rise": while the voltage is well below the target (by more than NO_RISE_ERR_V) and
// the output is on (>= NO_RISE_MIN_DUTY), the cap voltage must rise by at least
// NO_RISE_MIN_V every NO_RISE_WINDOW_MS. Catches a dead/unplugged probe (reads ~0 V
// forever) or an open charge path. Not checked when sitting at the target -- PI holds a
// steady nonzero duty there against the load, and that's not a fault.
// NO_RISE_ERR_V must be below the ramp lead, or a dead probe could never trigger it.
const uint32_t NO_RISE_WINDOW_MS = 1000;
const float    NO_RISE_MIN_V     = 2.0f;
const float    NO_RISE_ERR_V     = 3.0f;
const float    NO_RISE_MIN_DUTY  = 0.02f;

// Deadman: if loop() hasn't finished a pass in this long, the timer ISR forces the PWM
// pin LOW and a FAULT_DEADMAN latches.
const uint32_t DEADMAN_MS        = 200;
const uint32_t DEADMAN_PERIOD_US = 1000;     // ISR rate

// ---------- Slow-task timing ----------
const uint32_t CFG_CHECK_MS = 20;   // one config item checked per interval (round-robin)

// ---------- Telemetry schedule ----------
struct TlmSchedule {
  uint8_t  id;
  uint16_t rateHz;
  uint32_t lastUs;   // scheduler bookkeeping
};
TlmSchedule tlmSchedule[] = {
  { TLM_FAST,   RATE_EVERY_BATCH, 0 },
  { TLM_RAW,    RATE_OFF,         0 },
  { TLM_STATUS, 10,               0 },
  { TLM_CAL,    RATE_OFF,         0 },   // the plotter turns this on in its Calibration tab
};
const uint8_t TLM_SCHED_N = sizeof(tlmSchedule) / sizeof(tlmSchedule[0]);

///////////////////////////////////////////////////////////////////////////////
// 2. SHARED STATE
///////////////////////////////////////////////////////////////////////////////

// One batch of raw ADS8699 conversions. All integer.
struct Ads8699Batch {
  int32_t  sum;           // sum of n 18-bit codes
  uint16_t n;
  int32_t  minCode;
  int32_t  maxCode;
  uint16_t parityErrors;  // frames whose parity didn't match (still included in sum)
  uint16_t rvsTimeouts;   // frames read after an RVS timeout (still included in sum)
  uint32_t tStartUs;
};

// ADS8699
bool ads8699RangeOk  = false;  // RANGE_SEL_REG confirmed by readback
bool ads8699ParityOk = false;  // DATAOUT_CTL_REG (parity) confirmed by readback
Ads8699Batch ads8699Last = {0, 1, 0, 0, 0, 0, 0};
uint32_t batchSeq = 0;
float vCapFast = 0.0f;            // latest batch mean, cap volts (drives control)
uint32_t totalParityErrors = 0;
uint32_t totalRvsTimeouts  = 0;
uint32_t totalCfgFaults    = 0;   // config mismatches found at runtime
uint32_t totalBadBatches   = 0;   // batches that failed batchDataOk()
bool lastBatchOk = false;

// PWM / control
float pwmDuty     = 0.0f;              // duty actually on the pin now (0..1)
float chargeDuty  = DUTY_DEFAULT;      // bang-bang "on" duty
float hysteresisV = HYSTERESIS_DEFAULT_V;
uint8_t ctrlMode  = CTRL_MODE_DEFAULT;
float kp          = KP_DEFAULT;
float ki          = KI_DEFAULT;
float rampVps     = RAMP_VPS_DEFAULT;
float rampLeadV   = RAMP_LEAD_DEFAULT;
float targetV     = 0.0f;       // ramped target the controller chases (cap V)
bool  controlActive = false;    // control ran last pass (target / integrator initialised)
uint8_t faultCode = FAULT_NONE;

// Deadman (shared with the ISR)
volatile uint32_t heartbeatMs   = 0;
volatile bool     deadmanArmed  = false;
volatile bool     outputTripped = false;  // ISR forced the pin LOW; pwm_write() won't touch it
IntervalTimer deadmanTimer;

// Link
uint8_t txSeq = 0;
uint32_t txDropped = 0;
uint32_t rxErrors = 0;
float loopHz = 0.0f;

///////////////////////////////////////////////////////////////////////////////
// 3. LINK OUTPUT
//   sendPacket()    telemetry: sent now or dropped (counted in tx_dropped).
//   sendReliable()  ACKs and logs: parked in `outbox` if USB is full, retried every pass.
///////////////////////////////////////////////////////////////////////////////

const size_t OUTBOX_N = 16;
FrameQueue<OUTBOX_N> outbox;

bool usbCanTake(size_t n) { return Serial.availableForWrite() >= (int)n; }

void flushOutbox() {
  while (!outbox.empty() && usbCanTake(outbox.frontLen())) {
    Serial.write(outbox.frontData(), outbox.frontLen());
    outbox.pop();
  }
}

bool sendPacket(uint8_t id, const void *payload, size_t len) {
  uint8_t frame[MAX_ENCODED];
  size_t n = buildFrame(id, txSeq++, payload, len, frame);
  if (n == 0) return false;
  flushOutbox();
  if (!outbox.empty() || !usbCanTake(n)) { txDropped++; return false; }
  Serial.write(frame, n);
  return true;
}

bool sendReliable(uint8_t id, const void *payload, size_t len) {
  uint8_t frame[MAX_ENCODED];
  size_t n = buildFrame(id, txSeq++, payload, len, frame);
  if (n == 0) return false;
  flushOutbox();
  if (outbox.empty() && usbCanTake(n)) {
    Serial.write(frame, n);
    return true;
  }
  if (outbox.push(frame, n)) return true;
  txDropped++;
  return false;
}

// Every command must get exactly one ACK (the host times out otherwise).
void sendAck(uint8_t cmdId, uint8_t cmdSeq, uint8_t status, float value, uint32_t aux) {
  TlmAck a;
  a.cmd_id = cmdId;
  a.cmd_seq = cmdSeq;
  a.status = status;
  a.value = value;
  a.aux = aux;
  sendReliable(TLM_ACK, &a, sizeof(a));
}

// printf-style TLM_LOG packet. For rare events, not per-loop data.
void logMsg(uint8_t level, const char *fmt, ...) {
  uint8_t buf[MAX_PAYLOAD];
  buf[0] = level;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf((char *)buf + 1, sizeof(buf) - 1, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  size_t textLen = ((size_t)n < sizeof(buf) - 2) ? (size_t)n : sizeof(buf) - 2;
  sendReliable(TLM_LOG, buf, 1 + textLen);
}

///////////////////////////////////////////////////////////////////////////////
// 4. ADS8699 (SPI)  -- unchanged from Charge_Control
//   L0 ads8699_readFrame()          raw 32-bit SPI frame
//   L1 ads8699_frameCode()          18-bit code (offset binary)
//      ads8699_frameParityOk()      parity check of one frame
//   L2 ads8699_readBatch()          N frames -> integer sum/min/max + error counts
//   L3 ads8699_codeToCapVolts()     code -> capacitor volts
// CONVST/CS share one pin: LOW->HIGH starts a conversion, HIGH->LOW opens the data frame.
///////////////////////////////////////////////////////////////////////////////

bool ads8699CfgOk() { return ads8699RangeOk && ads8699ParityOk; }

uint32_t spiTransfer32(uint32_t txWord) {
  uint32_t rx = 0;
  rx |= (uint32_t)SPI.transfer((txWord >> 24) & 0xFF) << 24;
  rx |= (uint32_t)SPI.transfer((txWord >> 16) & 0xFF) << 16;
  rx |= (uint32_t)SPI.transfer((txWord >> 8)  & 0xFF) << 8;
  rx |= (uint32_t)SPI.transfer( txWord        & 0xFF);
  return rx;
}

void ads8699_writeRegister16(uint8_t addr, uint16_t data16) {
  uint32_t cmd = 0;
  cmd |= (0b11010UL << 27);               // WRITE opcode
  cmd |= (0b00UL << 25);                  // full word
  cmd |= ((uint32_t)(addr & 0xFE) << 16); // 9-bit address, LSB 0
  cmd |= data16;

  digitalWrite(PIN_CS, LOW);
  SPI.beginTransaction(adsSPISettings);
  spiTransfer32(cmd);
  SPI.endTransaction();
  digitalWrite(PIN_CS, HIGH);             // command executes, conversion starts
  delayMicroseconds(T_CONV_US);

  digitalWrite(PIN_CS, LOW);
  SPI.beginTransaction(adsSPISettings);
  spiTransfer32(0x00000000);              // NOP, discard
  SPI.endTransaction();
}

uint32_t ads8699_readRegister16(uint8_t addr) {
  uint32_t cmd = 0;
  cmd |= (0b11001UL << 27);               // READ opcode
  cmd |= (0b00UL << 25);
  cmd |= ((uint32_t)(addr & 0xFE) << 16);

  digitalWrite(PIN_CS, LOW);
  SPI.beginTransaction(adsSPISettings);
  spiTransfer32(cmd);
  SPI.endTransaction();
  digitalWrite(PIN_CS, HIGH);
  delayMicroseconds(T_CONV_US);

  digitalWrite(PIN_CS, LOW);
  SPI.beginTransaction(adsSPISettings);
  uint32_t raw = spiTransfer32(0x00000000);
  SPI.endTransaction();
  return raw;
}

bool ads8699_registerMatches(uint32_t rb, uint16_t expected) {
  return ((uint16_t)(rb >> 16) == expected) || ((uint16_t)(rb & 0xFFFF) == expected);
}

bool ads8699_writeRegisterVerified(uint8_t addr, uint16_t data16, const char *regName,
                                   uint8_t maxAttempts = 5) {
  for (uint8_t attempt = 1; attempt <= maxAttempts; attempt++) {
    ads8699_writeRegister16(addr, data16);
    uint32_t rb = ads8699_readRegister16(addr);
    bool ok = ads8699_registerMatches(rb, data16);
    logMsg(ok ? LVL_INFO : LVL_WARN, "%s write %u: expected=0x%04X readback=0x%04X/0x%04X %s",
           regName, attempt, data16, (uint16_t)(rb >> 16), (uint16_t)(rb & 0xFFFF),
           ok ? "[OK]" : "[MISMATCH]");
    if (ok) return true;
    delay(5);
  }
  logMsg(LVL_ERROR, "%s could not be verified", regName);
  return false;
}

uint16_t ads8699_rangeRegValue() {
  uint16_t v = (uint16_t)ADS8699_RANGE;
  if (ADS8699_USE_EXT_REF) v |= (1 << 6);  // INTREF_DIS
  return v;
}

void ads8699_init() {
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, LOW);
  delayMicroseconds(1);         // >= 100 ns
  digitalWrite(PIN_RST, HIGH);
  delay(25);                    // tD_RST_POR = 20 ms max

  SPI.begin();
  ads8699RangeOk  = ads8699_writeRegisterVerified(ADS8699_REG_RANGE_SEL, ads8699_rangeRegValue(),
                                                  "RANGE_SEL_REG");
  ads8699ParityOk = ads8699_writeRegisterVerified(ADS8699_REG_DATAOUT_CTL, DATAOUT_CTL_PAR_EN,
                                                  "DATAOUT_CTL_REG");
  if (!ads8699CfgOk()) {
    logMsg(LVL_ERROR, "ADS8699 config not confirmed -- output held at 0%%");
  }
}

uint32_t ads8699_readFrame(bool *rvsTimedOut) {
  digitalWrite(PIN_CS, HIGH);
  uint32_t t0 = micros();
  bool timedOut = false;
  while (digitalRead(PIN_RVS) == LOW) {
    if ((uint32_t)(micros() - t0) > RVS_TIMEOUT_US) { timedOut = true; break; }
  }

  digitalWrite(PIN_CS, LOW);
  SPI.beginTransaction(adsSPISettings);
  uint32_t frame = spiTransfer32(0x00000000);
  SPI.endTransaction();

  if (rvsTimedOut) *rvsTimedOut = timedOut;
  return frame;
}

// 32-bit frame with parity on: [31:14] 18-bit code, [13] ADC parity, [12] frame parity.
int32_t ads8699_frameCode(uint32_t frame) {
  return (int32_t)((frame >> 14) & 0x3FFFFUL);   // 0 = negative full scale
}

uint8_t evenParityBit(uint32_t v) {
  v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
  return (uint8_t)(v & 0x1);
}

bool ads8699_frameParityOk(uint32_t frame) {
  uint8_t expected = evenParityBit((uint32_t)ads8699_frameCode(frame));
  return (((frame >> 13) & 0x1) == expected) && (((frame >> 12) & 0x1) == expected);
}

void ads8699_readBatch(uint16_t n, Ads8699Batch &b) {
  if (n < NUM_AVG_MIN) n = NUM_AVG_MIN;
  if (n > NUM_AVG_MAX) n = NUM_AVG_MAX;

  b.sum = 0;
  b.n = n;
  b.minCode = INT32_MAX;
  b.maxCode = INT32_MIN;
  b.parityErrors = 0;
  b.rvsTimeouts = 0;
  b.tStartUs = micros();

  const bool checkParity = ads8699ParityOk;
  for (uint16_t i = 0; i < n; i++) {
    bool timedOut;
    uint32_t frame = ads8699_readFrame(&timedOut);
    int32_t code = ads8699_frameCode(frame);

    if (timedOut) b.rvsTimeouts++;
    if (checkParity && !ads8699_frameParityOk(frame)) b.parityErrors++;

    b.sum += code;                       // every sample counts, error or not
    if (code < b.minCode) b.minCode = code;
    if (code > b.maxCode) b.maxCode = code;
  }
}

RangeInfo getRangeInfo(ADS8699_Range r) {
  switch (r) {
    case RANGE_PM_3VREF:     return { -12.288f, 12.288f };
    case RANGE_PM_2p5VREF:   return { -10.24f,  10.24f  };
    case RANGE_PM_1p5VREF:   return { -6.144f,  6.144f  };
    case RANGE_PM_1p25VREF:  return { -5.12f,   5.12f   };
    case RANGE_PM_0p625VREF: return { -2.56f,   2.56f   };
    case RANGE_0_3VREF:      return { 0.0f,     12.288f };
    case RANGE_0_2p5VREF:    return { 0.0f,     10.24f  };
    case RANGE_0_1p5VREF:    return { 0.0f,     6.144f  };
    case RANGE_0_1p25VREF:   return { 0.0f,     5.12f   };
    default:                 return { -12.288f, 12.288f };
  }
}

float ads8699_codeToAdcVolts(double code) {
  RangeInfo ri = getRangeInfo(ADS8699_RANGE);
  double lsb = (double)(ri.posFS - ri.negFS) / 262144.0;   // 2^18
  return (float)(ri.negFS + code * lsb);
}

double ads8699_batchMeanCode(const Ads8699Batch &b) {
  return (double)b.sum / (double)(b.n ? b.n : 1);
}

float probeVoltsToCapVolts(float vProbe) {
  return (vProbe * PROBE_MULTIPLIER * VDIV_CAL_SCALE) + VDIV_CAL_OFFSET;
}

float ads8699_calibrate(float v_adc) {
  return (v_adc * ADS8699_CAL_SCALE) + ADS8699_CAL_OFFSET;
}

float ads8699_adcVoltsToCapVolts(float v_adc) {
  return probeVoltsToCapVolts(ads8699_calibrate(v_adc));
}

float ads8699_codeToCapVolts(double code) {
  return ads8699_adcVoltsToCapVolts(ads8699_codeToAdcVolts(code));
}

// Is this batch trustworthy enough to control from?
//   - too many parity errors / RVS timeouts -> no
//   - any sample at negative full scale (code 0) -> probe or ADC input saturated/railed
//     (a railed-low reading would look like "cap empty" and keep charging) -> no
// Positive full scale isn't rejected: it reads far above any setpoint, so it turns the
// output off anyway (and trips OV).
bool batchDataOk(const Ads8699Batch &b) {
  uint32_t badFrames = (uint32_t)b.parityErrors + b.rvsTimeouts;
  if ((float)badFrames > BAD_FRAME_FRACTION_MAX * (float)b.n) return false;
  if (b.minCode <= 0) return false;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// 5. PWM OUTPUT + DEADMAN
//
// pwm_write() is the ONLY function that sets the duty. It clamps to DUTY_MAX and refuses
// to touch the pin while the deadman has tripped.
//
// The deadman ISR runs from an IntervalTimer, so it keeps running if loop() hangs (stuck
// SPI, infinite loop, etc.). When it trips it switches the pin from PWM to plain GPIO and
// drives it LOW -- the FlexPWM would otherwise keep outputting the last duty forever.
// It can't help if interrupts are disabled or the CPU itself is dead: hence the external
// pull-down, and a hardware OV trip on the inverter side.
///////////////////////////////////////////////////////////////////////////////

void deadmanIsr() {
  if (!deadmanArmed || outputTripped) return;
  if ((uint32_t)(millis() - heartbeatMs) > DEADMAN_MS) {
    outputTripped = true;
    pinMode(PIN_PWM, OUTPUT);          // FlexPWM mux -> GPIO
    digitalWriteFast(PIN_PWM, LOW);
  }
}

void heartbeat() { heartbeatMs = millis(); }

void pwm_write(float duty) {
  if (!(duty > 0.0f)) duty = 0.0f;               // also catches NaN
  if (duty > DUTY_MAX) duty = DUTY_MAX;
  uint32_t counts = (uint32_t)(duty * (float)PWM_MAX_COUNT + 0.5f);
  const uint32_t maxCounts = (uint32_t)(DUTY_MAX * (float)PWM_MAX_COUNT);
  if (counts > maxCounts) counts = maxCounts;    // belt and braces after rounding

  noInterrupts();                                // no race with the deadman ISR
  bool tripped = outputTripped;
  if (!tripped) analogWrite(PIN_PWM, counts);    // also restores the PWM pin mux
  interrupts();

  pwmDuty = tripped ? 0.0f : (float)counts / (float)PWM_MAX_COUNT;
}

void pwm_init() {
  digitalWrite(PIN_PWM, LOW);   // LOW before it becomes an output, so it never glitches high
  pinMode(PIN_PWM, OUTPUT);
  analogWriteResolution(PWM_RES_BITS);
  analogWriteFrequency(PIN_PWM, PWM_FREQ_HZ);
  pwm_write(0.0f);
}

// Starts the deadman. Call at the end of setup(), after anything slow.
void deadman_start() {
  heartbeat();
  deadmanArmed = true;
  deadmanTimer.begin(deadmanIsr, DEADMAN_PERIOD_US);
}

///////////////////////////////////////////////////////////////////////////////
// 6. RUNTIME CONFIG CHECKS
// One ADS8699 register checked every CFG_CHECK_MS, round-robin.
///////////////////////////////////////////////////////////////////////////////

bool ads8699_checkRegister(uint8_t addr, uint16_t expected, const char *name) {
  uint32_t rb = ads8699_readRegister16(addr);
  if (ads8699_registerMatches(rb, expected)) return true;

  totalCfgFaults++;
  pwm_write(0.0f);              // off BEFORE the (slow) rewrite
  logMsg(LVL_ERROR, "CFG FAULT %s readback 0x%04X/0x%04X expected 0x%04X -- rewriting",
         name, (uint16_t)(rb >> 16), (uint16_t)(rb & 0xFFFF), expected);
  bool ok = ads8699_writeRegisterVerified(addr, expected, name);
  heartbeat();                  // the rewrite can take a while; it's not a hang
  return ok;
}

const uint8_t CFG_CHECK_STEPS = 2;

void config_service() {
  static elapsedMillis since;
  static uint8_t step = 0;
  if (since < CFG_CHECK_MS) return;
  since = 0;

  switch (step) {
    case 0:
      ads8699RangeOk = ads8699_checkRegister(ADS8699_REG_RANGE_SEL, ads8699_rangeRegValue(),
                                             "RANGE_SEL_REG");
      break;
    case 1:
      ads8699ParityOk = ads8699_checkRegister(ADS8699_REG_DATAOUT_CTL, DATAOUT_CTL_PAR_EN,
                                              "DATAOUT_CTL_REG");
      break;
  }
  step = (step + 1) % CFG_CHECK_STEPS;
}

///////////////////////////////////////////////////////////////////////////////
// 7. SETPOINT, FAULTS AND CONTROL
///////////////////////////////////////////////////////////////////////////////

bool chargeEnabled() {
  return chargeSetpointV >= SETPOINT_MIN_ACTIVE_V;
}

bool faulted() { return faultCode != FAULT_NONE || outputTripped; }

void applySetpoint(float capVolts) {
  if (!(capVolts >= 0.0f)) capVolts = 0.0f;   // also catches NaN
  if (capVolts > SETPOINT_MAX_V) capVolts = SETPOINT_MAX_V;
  chargeSetpointV = capVolts;
}

const char *faultName(uint8_t f) {
  switch (f) {
    case FAULT_DEADMAN:  return "DEADMAN (loop stalled)";
    case FAULT_OVERVOLT: return "OVERVOLTAGE";
    case FAULT_NO_RISE:  return "NO RISE (output on, voltage not rising)";
    default:             return "none";
  }
}

// Latches the first fault; later ones don't overwrite it. Output is forced off by
// control_update() for as long as faultCode != FAULT_NONE.
void latchFault(uint8_t code, float vCap) {
  if (faultCode != FAULT_NONE) return;
  faultCode = code;
  logMsg(LVL_ERROR, "FAULT %s at %.1f V -- output off until CHARGE_OFF", faultName(code), vCap);
}

// Only way out of a fault: CMD_CHARGE_OFF. Leaves the setpoint at 0.
void clearFaults() {
  applySetpoint(0.0f);
  faultCode = FAULT_NONE;
  noInterrupts();
  heartbeatMs = millis();
  outputTripped = false;
  interrupts();
  pwm_write(0.0f);
}

// ---------- Control law ----------
// control_compute() returns the duty to apply (0..1) given a trusted voltage reading and
// the ramped target. Called only while charging is allowed. Everything around it
// (clamping, faults, data checks) is independent of which law is used.
bool  bbOn = false;        // bang-bang state
float piIntegral = 0.0f;   // PI integrator, in duty units, kept within [0, chargeDuty]

// Called whenever control stops (charging disabled, fault, bad data) so it restarts
// cleanly: integrator empty, target re-seeded from the measured voltage.
void control_reset() {
  bbOn = false;
  piIntegral = 0.0f;
  controlActive = false;
}

// Moves targetV toward the setpoint: rate-limited and lead-limited going up, immediate
// going down.
void ramp_update(float vCap, float dt) {
  if (!controlActive) {                    // (re)starting: begin from where the cap is
    targetV = vCap < 0.0f ? 0.0f : vCap;
  }
  if (chargeSetpointV <= targetV) {
    targetV = chargeSetpointV;
    return;
  }
  float next = targetV + rampVps * dt;
  float leadCap = vCap + rampLeadV;        // don't get too far ahead of the real voltage
  if (next > leadCap) next = (leadCap > targetV) ? leadCap : targetV;  // never step backwards
  if (next > chargeSetpointV) next = chargeSetpointV;
  targetV = next;
}

float gainScale(float vCap) {
  if (!GAIN_SCHEDULE) return 1.0f;
  float v = vCap > GAIN_MIN_V ? vCap : GAIN_MIN_V;
  return v / GAIN_REF_V;
}

float control_compute(float vCap, float dt) {
  if (ctrlMode == CTRL_BANG_BANG) {
    if (bbOn && vCap >= targetV)                      bbOn = false;
    else if (!bbOn && vCap < targetV - hysteresisV)   bbOn = true;
    return bbOn ? chargeDuty : 0.0f;
  }

  // PI with clamping anti-windup.
  float err   = targetV - vCap;
  float s     = gainScale(vCap);
  float p     = kp * s * err;
  float iNext = piIntegral + ki * s * err * dt;
  if (iNext < 0.0f)       iNext = 0.0f;
  if (iNext > chargeDuty) iNext = chargeDuty;

  float u = p + iNext;
  // Only let the integrator move if that doesn't push further into saturation.
  bool satHigh = u > chargeDuty;
  bool satLow  = u < 0.0f;
  if (!(satHigh && err > 0.0f) && !(satLow && err < 0.0f)) piIntegral = iNext;

  u = p + piIntegral;
  if (u < 0.0f)       u = 0.0f;
  if (u > chargeDuty) u = chargeDuty;
  return u;
}

// ---------- One control step per batch ----------
void control_update(const Ads8699Batch &b, float vCap) {
  static bool     checkingRise = false;
  static uint32_t riseStartMs = 0;
  static float    riseStartV = 0.0f;
  static uint32_t lastBatchUs = 0;

  // Time step from the batch timestamps (what the controller actually sees).
  float dt = (float)(uint32_t)(b.tStartUs - lastBatchUs) * 1e-6f;
  if (!(dt > 0.0f) || dt > DT_MAX_S) dt = DT_MAX_S;
  lastBatchUs = b.tStartUs;

  // Deadman tripped while loop() was stuck: record it now that we're running again.
  if (outputTripped && faultCode == FAULT_NONE) latchFault(FAULT_DEADMAN, vCap);

  bool dataOk = batchDataOk(b);
  if (!dataOk) totalBadBatches++;
  if (dataOk != lastBatchOk) {
    logMsg(dataOk ? LVL_INFO : LVL_WARN, "ADS8699 batch %s (parity %u, rvs timeouts %u, min code %ld)",
           dataOk ? "OK again" : "FAILED checks -- output off", b.parityErrors, b.rvsTimeouts,
           (long)b.minCode);
    lastBatchOk = dataOk;
  }

  // Absolute overvoltage: checked whenever the data is plausible, even with charging off.
  if (dataOk && ads8699CfgOk() && vCap > OV_TRIP_V) latchFault(FAULT_OVERVOLT, vCap);

  bool allowed = !CALIBRATION_MODE && chargeEnabled() && ads8699CfgOk() && dataOk && !faulted();

  float duty = 0.0f;
  if (allowed) {
    ramp_update(vCap, dt);
    controlActive = true;
    duty = control_compute(vCap, dt);
  } else {
    control_reset();
    targetV = 0.0f;
  }

  // No-rise check: while well below the target and driving, the voltage must go up.
  uint32_t now = millis();
  bool shouldRise = (duty >= NO_RISE_MIN_DUTY) && (targetV - vCap > NO_RISE_ERR_V);
  if (shouldRise) {
    if (!checkingRise) {
      riseStartMs = now;
      riseStartV  = vCap;
    } else if ((uint32_t)(now - riseStartMs) >= NO_RISE_WINDOW_MS) {
      if (vCap - riseStartV < NO_RISE_MIN_V) {
        latchFault(FAULT_NO_RISE, vCap);
        duty = 0.0f;
        control_reset();
      } else {
        riseStartMs = now;
        riseStartV  = vCap;
      }
    }
  }
  checkingRise = shouldRise;

  pwm_write(duty);
}

///////////////////////////////////////////////////////////////////////////////
// 8. TELEMETRY
// Same packets as Charge_Control. Fields for the removed DAC / Teensy ADCs are sent as 0
// so the existing plotter keeps parsing. New fields are appended at the end of FAST and
// STATUS (older hosts ignore them).
///////////////////////////////////////////////////////////////////////////////

TlmSchedule *findSchedule(uint8_t id) {   // looks up a packet's entry in tlmSchedule[]
  for (uint8_t i = 0; i < TLM_SCHED_N; i++) {
    if (tlmSchedule[i].id == id) return &tlmSchedule[i];
  }
  return nullptr;
}

uint16_t scheduleRate(uint8_t id) {
  TlmSchedule *s = findSchedule(id);
  return s ? s->rateHz : RATE_OFF;
}

void sendFast() {
  TlmFast t;
  t.batch_seq = batchSeq;
  t.t_us = ads8699Last.tStartUs;
  t.v_cap = vCapFast;
  t.v_cap_int = 0.0f;                         // no Teensy ADC on this board
  t.flags = (pwmDuty > 0.0f ? FF_CHG_PIN : 0) | (chargeEnabled() ? FF_CHARGE_ENABLED : 0) |
            (ads8699CfgOk() ? FF_ADS8699_CFG_OK : 0) | (faulted() ? FF_FAULT : 0);
  t.pwm_duty = pwmDuty;
  t.target_v = targetV;
  sendPacket(TLM_FAST, &t, sizeof(t));
}

void sendRaw() {
  const Ads8699Batch &b = ads8699Last;
  TlmRaw t;
  t.batch_seq = batchSeq;
  t.t_us = b.tStartUs;
  t.sum = b.sum;
  t.n = b.n;
  t.min_code = b.minCode;
  t.max_code = b.maxCode;
  t.parity_errors = b.parityErrors;
  t.rvs_timeouts = b.rvsTimeouts;
  t.cap_counts = 0;
  t.dac_counts = 0;
  t.int_fresh = 0;
  sendPacket(TLM_RAW, &t, sizeof(t));
}

void sendStatus() {
  const Ads8699Batch &b = ads8699Last;
  TlmStatus t;
  t.t_ms = millis();
  t.v_cap_int_avg = 0.0f;
  t.set_v = chargeSetpointV;
  t.dac_set_v = 0.0f;
  t.dac_int = 0.0f;
  t.dac_err_int = 0.0f;
  t.dac_threshold_cap_v = 0.0f;
  t.loop_hz = loopHz;
  t.pp_cap_v = ads8699_codeToCapVolts(b.maxCode) - ads8699_codeToCapVolts(b.minCode);
  t.n_avg = b.n;
  t.pp_codes = b.maxCode - b.minCode;
  t.parity_errors = totalParityErrors;
  t.rvs_timeouts = totalRvsTimeouts;
  t.cfg_faults = totalCfgFaults;
  t.intadc_errors = 0;
  t.tx_dropped = txDropped;
  t.rx_errors = rxErrors;
  uint16_t f = 0;
  if (chargeEnabled())                   f |= SF_CHARGE_ENABLED;
  if (pwmDuty > 0.0f)                    f |= SF_CHG_PIN;
  if (ads8699CfgOk())                    f |= SF_ADS8699_CFG_OK;
  if (scheduleRate(TLM_RAW) != RATE_OFF) f |= SF_RAW_ON;
  if (faulted())                         f |= SF_FAULT;
  if (!lastBatchOk)                      f |= SF_BAD_BATCH;
  t.flags = f;
  t.pwm_duty = pwmDuty;
  t.duty_setting = chargeDuty;
  t.hysteresis_v = hysteresisV;
  t.fault_code = outputTripped && faultCode == FAULT_NONE ? (uint8_t)FAULT_DEADMAN : faultCode;
  t.bad_batches = totalBadBatches;
  t.ctrl_mode = ctrlMode;
  sendPacket(TLM_STATUS, &t, sizeof(t));
}

// Input-level volts for calibration (no probe multiplier). Teensy A0/A4 fields are 0.
void sendCal() {
  const Ads8699Batch &b = ads8699Last;
  float adsRaw = ads8699_codeToAdcVolts(ads8699_batchMeanCode(b));
  TlmCal t;
  t.batch_seq = batchSeq;
  t.ads_raw_v = adsRaw;
  t.ads_cal_v = ads8699_calibrate(adsRaw);
  t.a0_raw_v  = 0.0f;
  t.a0_cal_v  = 0.0f;
  t.a4_raw_v  = 0.0f;
  t.a4_cal_v  = 0.0f;
  t.ads_pp_v  = ads8699_codeToAdcVolts(b.maxCode) - ads8699_codeToAdcVolts(b.minCode);
  t.int_fresh = 0;
  sendPacket(TLM_CAL, &t, sizeof(t));
}

void sendHello() {   // boot/identify packet: protocol version + limits
  TlmHello t;
  t.proto_version = PROTO_VERSION;
  t.reserved = 0;
  t.setpoint_max = SETPOINT_MAX_V;
  t.n_avg = NUM_AVG;
  t.n_avg_max = NUM_AVG_MAX;
  t.rate_fast = scheduleRate(TLM_FAST);
  t.rate_raw = scheduleRate(TLM_RAW);
  t.rate_status = scheduleRate(TLM_STATUS);
  sendPacket(TLM_HELLO, &t, sizeof(t));
}

bool sendTelem(uint8_t id) {
  switch (id) {
    case TLM_FAST:   sendFast();   return true;
    case TLM_RAW:    sendRaw();    return true;
    case TLM_STATUS: sendStatus(); return true;
    case TLM_HELLO:  sendHello();  return true;
    case TLM_CAL:    sendCal();    return true;
    default:         return false;
  }
}

bool tlmDue(TlmSchedule &s, uint32_t nowUs) {
  if (s.rateHz == RATE_OFF) return false;
  if (s.rateHz == RATE_EVERY_BATCH) return true;
  uint32_t period = 1000000UL / s.rateHz;
  if ((uint32_t)(nowUs - s.lastUs) < period) return false;
  s.lastUs += period;
  if ((uint32_t)(nowUs - s.lastUs) >= period) s.lastUs = nowUs;
  return true;
}

void telemetry_service() {
  flushOutbox();
  uint32_t now = micros();
  for (uint8_t i = 0; i < TLM_SCHED_N; i++) {
    if (tlmDue(tlmSchedule[i], now)) sendTelem(tlmSchedule[i].id);
  }
}

///////////////////////////////////////////////////////////////////////////////
// 9. COMMANDS
///////////////////////////////////////////////////////////////////////////////

#define NEED_PAYLOAD(T, var)                         \
  T var;                                             \
  if (!takePayload(pkt, var)) {                      \
    sendAck(pkt.id, pkt.seq, ACK_BAD_LEN, 0.0f, 0);  \
    return;                                          \
  }
#define NEED_EMPTY()                                 \
  if (pkt.len != 0) {                                \
    sendAck(pkt.id, pkt.seq, ACK_BAD_LEN, 0.0f, 0);  \
    return;                                          \
  }

void dispatchCommand(const Packet &pkt) {
  switch (pkt.id) {
    case CMD_PING: {
      NEED_PAYLOAD(CmdPing, c);
      sendAck(pkt.id, pkt.seq, ACK_OK, 0.0f, c.token);
      return;
    }
    case CMD_SET_SETPOINT: {
      NEED_PAYLOAD(CmdSetSetpoint, c);
      if (!isfinite(c.volts) || c.volts < 0.0f || c.volts > SETPOINT_MAX_V) {
        sendAck(pkt.id, pkt.seq, ACK_OUT_OF_RANGE, chargeSetpointV, 0);
        return;
      }
      if (faulted() && c.volts >= SETPOINT_MIN_ACTIVE_V) {   // must CHARGE_OFF first
        sendAck(pkt.id, pkt.seq, ACK_REFUSED, chargeSetpointV, faultCode);
        return;
      }
      applySetpoint(c.volts);
      sendAck(pkt.id, pkt.seq, ACK_OK, chargeSetpointV, 0);
      return;
    }
    case CMD_CHARGE_OFF: {           // also clears any latched fault
      NEED_EMPTY();
      bool hadFault = faulted();
      clearFaults();
      control_reset();
      if (hadFault) logMsg(LVL_WARN, "Faults cleared by CHARGE_OFF");
      sendAck(pkt.id, pkt.seq, ACK_OK, chargeSetpointV, 0);
      return;
    }
    case CMD_GET_SETPOINT: {
      NEED_EMPTY();
      sendAck(pkt.id, pkt.seq, ACK_OK, chargeSetpointV, 0);
      return;
    }
    case CMD_SET_AVG: {
      NEED_PAYLOAD(CmdSetAvg, c);
      if (c.n < NUM_AVG_MIN || c.n > NUM_AVG_MAX) {
        sendAck(pkt.id, pkt.seq, ACK_OUT_OF_RANGE, NUM_AVG, 0);
        return;
      }
      NUM_AVG = c.n;
      sendAck(pkt.id, pkt.seq, ACK_OK, NUM_AVG, 0);
      return;
    }
    case CMD_SET_TELEM_RATE: {
      NEED_PAYLOAD(CmdSetTelemRate, c);
      TlmSchedule *s = findSchedule(c.tlm_id);
      if (s == nullptr) {
        sendAck(pkt.id, pkt.seq, ACK_BAD_ARG, 0.0f, c.tlm_id);
        return;
      }
      s->rateHz = c.rate_hz;
      s->lastUs = micros();
      sendAck(pkt.id, pkt.seq, ACK_OK, s->rateHz, c.tlm_id);
      return;
    }
    case CMD_REQUEST_TELEM: {
      NEED_PAYLOAD(CmdRequestTelem, c);
      bool known = (c.tlm_id == TLM_FAST || c.tlm_id == TLM_RAW ||
                    c.tlm_id == TLM_STATUS || c.tlm_id == TLM_HELLO ||
                    c.tlm_id == TLM_CAL);
      sendAck(pkt.id, pkt.seq, known ? ACK_OK : ACK_BAD_ARG, 0.0f, c.tlm_id);
      if (known) sendTelem(c.tlm_id);
      return;
    }
    case CMD_SET_DAC_OVERRIDE: {     // no DAC on this board
      NEED_PAYLOAD(CmdSetDacOverride, c);
      (void)c;
      sendAck(pkt.id, pkt.seq, ACK_REFUSED, 0.0f, 0);
      return;
    }
    case CMD_SET_DUTY: {
      NEED_PAYLOAD(CmdSetDuty, c);
      if (!isfinite(c.duty) || c.duty < 0.0f || c.duty > DUTY_MAX) {
        sendAck(pkt.id, pkt.seq, ACK_OUT_OF_RANGE, chargeDuty, 0);
        return;
      }
      chargeDuty = c.duty;
      sendAck(pkt.id, pkt.seq, ACK_OK, chargeDuty, 0);
      return;
    }
    case CMD_SET_HYSTERESIS: {
      NEED_PAYLOAD(CmdSetHysteresis, c);
      if (!isfinite(c.volts) || c.volts < 0.0f || c.volts > HYSTERESIS_MAX_V) {
        sendAck(pkt.id, pkt.seq, ACK_OUT_OF_RANGE, hysteresisV, 0);
        return;
      }
      hysteresisV = c.volts;
      sendAck(pkt.id, pkt.seq, ACK_OK, hysteresisV, 0);
      return;
    }
    case CMD_SET_CTRL_MODE: {        // only while charging is off, so it can't jump mid-charge
      NEED_PAYLOAD(CmdSetCtrlMode, c);
      if (c.mode != CTRL_BANG_BANG && c.mode != CTRL_PI) {
        sendAck(pkt.id, pkt.seq, ACK_BAD_ARG, ctrlMode, 0);
        return;
      }
      if (chargeEnabled()) {
        sendAck(pkt.id, pkt.seq, ACK_REFUSED, ctrlMode, 0);
        return;
      }
      ctrlMode = c.mode;
      control_reset();
      logMsg(LVL_INFO, "Control mode: %s", ctrlMode == CTRL_PI ? "PI" : "bang-bang");
      sendAck(pkt.id, pkt.seq, ACK_OK, ctrlMode, 0);
      return;
    }
    case CMD_SET_GAINS: {            // ACK value = kp; logged as well
      NEED_PAYLOAD(CmdSetGains, c);
      if (!isfinite(c.kp) || !isfinite(c.ki) || c.kp < 0.0f || c.ki < 0.0f ||
          c.kp > KP_MAX || c.ki > KI_MAX) {
        sendAck(pkt.id, pkt.seq, ACK_OUT_OF_RANGE, kp, 0);
        return;
      }
      kp = c.kp;
      ki = c.ki;
      if (piIntegral > chargeDuty) piIntegral = chargeDuty;
      logMsg(LVL_INFO, "PI gains: Kp=%.4f Ki=%.4f", kp, ki);
      sendAck(pkt.id, pkt.seq, ACK_OK, kp, 0);
      return;
    }
    case CMD_SET_RAMP: {             // ACK value = V/s; logged as well
      NEED_PAYLOAD(CmdSetRamp, c);
      if (!isfinite(c.v_per_s) || !isfinite(c.lead_v) || c.v_per_s <= 0.0f ||
          c.v_per_s > RAMP_VPS_MAX || c.lead_v <= NO_RISE_ERR_V || c.lead_v > RAMP_LEAD_MAX) {
        sendAck(pkt.id, pkt.seq, ACK_OUT_OF_RANGE, rampVps, 0);
        return;
      }
      rampVps = c.v_per_s;
      rampLeadV = c.lead_v;
      logMsg(LVL_INFO, "Ramp: %.1f V/s, max lead %.1f V", rampVps, rampLeadV);
      sendAck(pkt.id, pkt.seq, ACK_OK, rampVps, 0);
      return;
    }
    default:
      sendAck(pkt.id, pkt.seq, ACK_UNKNOWN_CMD, 0.0f, 0);
      return;
  }
}

void handleFrame(const uint8_t *frame, size_t len) {
  uint8_t scratch[MAX_PACKET];
  Packet pkt;
  ParseResult r = parseFrame(frame, len, scratch, pkt);
  if (r == PARSE_BAD_FRAME) {
    rxErrors++;
    sendAck(0, 0, ACK_BAD_FRAME, 0.0f, 0);
    return;
  }
  if (r == PARSE_BAD_CRC) {
    rxErrors++;
    sendAck(pkt.id, pkt.seq, ACK_BAD_CRC, 0.0f, 0);
    return;
  }
  dispatchCommand(pkt);
}

void command_service() {
  static uint8_t buf[MAX_ENCODED];
  static size_t len = 0;
  static bool overflow = false;

  while (Serial.available() > 0) {
    uint8_t c = (uint8_t)Serial.read();
    if (c == 0x00) {
      if (overflow) {
        rxErrors++;
        sendAck(0, 0, ACK_BAD_FRAME, 0.0f, 0);
      } else if (len > 0) {
        handleFrame(buf, len);
      }
      len = 0;
      overflow = false;
    } else if (len < sizeof(buf)) {
      buf[len++] = c;
    } else {
      overflow = true;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// 10. SETUP / LOOP
///////////////////////////////////////////////////////////////////////////////

void setup() {
  pwm_init();             // first thing: pin LOW, 220 Hz, 0 %

  Serial.begin(115200);   // USB: baud is ignored
  while (!Serial && millis() < 3000) { }

  pinMode(PIN_CS, OUTPUT);
  pinMode(PIN_RVS, INPUT_PULLDOWN);
  digitalWrite(PIN_CS, LOW);   // idle low so the first HIGH is a clean rising edge

  ads8699_init();

  applySetpoint(0.0f);
  logMsg(LVL_INFO, "PWM %.0f Hz, max duty %.0f%%, duty limit %.0f%%, setpoint 0 V (max %.0f V), OV trip %.0f V",
         PWM_FREQ_HZ, DUTY_MAX * 100.0f, chargeDuty * 100.0f, SETPOINT_MAX_V, OV_TRIP_V);
  logMsg(LVL_INFO, "Control %s, Kp=%.4f Ki=%.4f%s, ramp %.1f V/s lead %.1f V",
         ctrlMode == CTRL_PI ? "PI" : "bang-bang", kp, ki, GAIN_SCHEDULE ? " (V-scheduled)" : "",
         rampVps, rampLeadV);
  sendHello();

  deadman_start();        // last: nothing slow after this
}

void loop() {
  static elapsedMillis rateWindow;
  static uint32_t loopCount = 0;

  // ===== FAST PATH =====
  ads8699_readBatch(NUM_AVG, ads8699Last);
  batchSeq++;
  totalParityErrors += ads8699Last.parityErrors;
  totalRvsTimeouts  += ads8699Last.rvsTimeouts;

  vCapFast = ads8699_codeToCapVolts(ads8699_batchMeanCode(ads8699Last));
  control_update(ads8699Last, vCapFast);

  telemetry_service();

  // ===== SLOW PATHS: non-blocking, each self-timed =====
  config_service();
  command_service();

  heartbeat();            // loop() completed a pass

  loopCount++;
  if (rateWindow >= 1000) {
    loopHz = loopCount * 1000.0f / (float)rateWindow;
    loopCount = 0;
    rateWindow = 0;
  }
}

/*
  ===========================================================================
  NEW COMMANDS (host side)
  ===========================================================================
    opentms_protocol.py:
      class Cmd:  SET_DUTY = 0x09,  SET_HYSTERESIS = 0x0A
      CMD_FORMATS: Cmd.SET_DUTY: "<f",  Cmd.SET_HYSTERESIS: "<f"
    Then:  link.send(Cmd.SET_DUTY, 0.30)        # 30 % on-duty
           link.send(Cmd.SET_HYSTERESIS, 10.0)  # 10 V

  APPENDED TELEMETRY FIELDS (optional to parse; older hosts ignore them)
    TLM_FAST   + "<ff"      pwm_duty, target_v                    (size 17 -> 25)
    TLM_STATUS + "<fffBIB"  pwm_duty, duty_setting, hysteresis_v,
                            fault_code, bad_batches, ctrl_mode    (size 68 -> 86)
    If the Python side asserts exact sizes in _EXPECTED_SIZES, update those to 25 / 86.
    Plot target_v next to v_cap: it shows the ramp, and the gap shows tracking error.

  MORE NEW COMMANDS
      class Cmd:  SET_CTRL_MODE = 0x0B, SET_GAINS = 0x0C, SET_RAMP = 0x0D
      CMD_FORMATS: Cmd.SET_CTRL_MODE: "<B", Cmd.SET_GAINS: "<ff", Cmd.SET_RAMP: "<ff"
      link.send(Cmd.SET_CTRL_MODE, 1)        # 0 bang-bang, 1 PI (only while charge is off)
      link.send(Cmd.SET_GAINS, 0.05, 0.10)   # Kp, Ki
      link.send(Cmd.SET_RAMP, 50.0, 10.0)    # 50 V/s, at most 10 V ahead of the cap

  TUNING PI
    The loop's speed is Kp x G, where G = plant gain = dV/dt per unit of duty (V/s).
    G depends on power level, capacitance and (maybe) voltage, so measure it:
      - bang-bang mode, known chargeDuty, read the rising slope of v_cap: G = slope / duty
        (add back the load's falling slope if there's a bleeder: G = (rise + fall) / duty)
      - low-power test from the plot: ~(70 + 70) V/s / 0.2 = ~700 V/s
    Then:  Kp ~= 10 / G     (closed loop settles in ~0.1 s; 0.014 for G = 700)
           Ki ~= 2 x Kp     (per second)
    Going faster than ~20 / G runs into the inverter + 220 Hz PWM delay and starts to ring.
    Re-measure G whenever you change the power level (variac, cap bank, real mains); at
    full power it can be 100x larger than on the test setup, so lower Kp to match BEFORE
    the first full-power run.
    Ramp: slow enough that v_cap tracks target_v closely (watch the gap between them).
*/
