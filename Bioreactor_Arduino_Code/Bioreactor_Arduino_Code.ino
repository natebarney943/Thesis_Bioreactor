// ======================= Wiring Diagram ===================================
// ===== pH Sensor wiring ======
// VCC → 5 V
// GND → GND
// TX → Arduino pin 19 (RX1)
// RX → Arduino pin 18 (TX1)
// ======= HX711 Pressure Sensors wiring (paired with Flow sensors) =======
// Pressure 1 (paired with Flow 1)
//   DAT → Arduino pin A0
//   CLK → Arduino pin A1
// Pressure 2 (paired with Flow 2)
//   DAT → Arduino pin A3
//   CLK → Arduino pin A4
// Pressure 3 (paired with Flow 3)
//   DAT → Arduino pin A6
//   CLK → Arduino pin A7
// Pressure 4 (paired with Flow 4)
//   DAT → Arduino pin A9
//   CLK → Arduino pin A10
// Pressure 5 (paired with Flow 5)
//   DAT → Arduino pin A12
//   CLK → Arduino pin A13
// Pressure 6 (paired with Flow 6)
//   DAT → Arduino pin A14
//   CLK → Arduino pin A15
// GND → GND
// VCC+VDD → 3.3 V
// ===== Stepper Motor wiring (TB6600) ======
// Actuator 1: STEP+ → 49, DIR+ → 51, EN+ → 53
// Actuator 2: STEP+ → 46, DIR+ → 48, EN+ → 50
// Actuator 3: STEP+ → 40, DIR+ → 42, EN+ → 44
// STEP-, DIR-, EN- → GND
// ======= Flow Sensor 1 wiring =======
// SLF3S-0600F Liquid Flow Sensor pin out left to right when looking at face with pins visible (1-6)
// Pin 1 (IRQn)         →	  Not connected       (Optional interrupt / address-change pin)
// Pin 2 (SDA)          →	  I2C Expander SD0    (I²C data (bidirectional)
// Pin 3 (VDD	Supply)   →	  Arduino 3.3 V       (VDD	Supply)
// Pin 4 (GND)          →	  Arduino GND         (Ground)
// Pin 5 (SCL)          →	  I2C Expander SC0    (I²C clock)
// Pin 6 (N/A)          →	  Not connected       (Nonfunctional)
// ======= Flow Sensor 2 wiring =======
// SLF3S-0600F Liquid Flow Sensor pin out left to right when looking at face with pins visible (1-6)
// Pin 1 (IRQn)         →	  Not connected        (Optional interrupt / address-change pin)
// Pin 2 (SDA)          →	  I2C Expander SD1     (I²C data (bidirectional)
// Pin 3 (VDD	Supply)   →	  Arduino 3.3 V        (VDD	Supply)
// Pin 4 (GND)          →	  Arduino GND          (Ground)
// Pin 5 (SCL)          →	  I2C Expander SC1     (I²C clock)
// Pin 6 (N/A)          →	  Not connected        (Nonfunctional)
// ======= Flow Sensor 3 wiring =======
// SLF3S-0600F Liquid Flow Sensor pin out left to right when looking at face with pins visible (1-6)
// Pin 1 (IRQn)         →	  Not connected        (Optional interrupt / address-change pin)
// Pin 2 (SDA)          →	  I2C Expander SD2     (I²C data (bidirectional)
// Pin 3 (VDD	Supply)   →	  Arduino 3.3 V        (VDD	Supply)
// Pin 4 (GND)          →	  Arduino GND          (Ground)
// Pin 5 (SCL)          →	  I2C Expander SC2     (I²C clock)
// Pin 6 (N/A)          →	  Not connected        (Nonfunctional)
// ======= Flow Sensor 4 wiring =======
// SLF3S-0600F Liquid Flow Sensor pin out left to right when looking at face with pins visible (1-6)
// Pin 1 (IRQn)         →	  Not connected        (Optional interrupt / address-change pin)
// Pin 2 (SDA)          →	  I2C Expander SD3     (I²C data (bidirectional)
// Pin 3 (VDD	Supply)   →	  Arduino 3.3 V        (VDD	Supply)
// Pin 4 (GND)          →	  Arduino GND          (Ground)
// Pin 5 (SCL)          →	  I2C Expander SC3     (I²C clock)
// Pin 6 (N/A)          →	  Not connected        (Nonfunctional)
// ======= Flow Sensor 5 wiring =======
// SLF3S-0600F Liquid Flow Sensor pin out left to right when looking at face with pins visible (1-6)
// Pin 1 (IRQn)         →	  Not connected        (Optional interrupt / address-change pin)
// Pin 2 (SDA)          →	  I2C Expander SD4     (I²C data (bidirectional)
// Pin 3 (VDD	Supply)   →	  Arduino 3.3 V        (VDD	Supply)
// Pin 4 (GND)          →	  Arduino GND          (Ground)
// Pin 5 (SCL)          →	  I2C Expander SC4     (I²C clock)
// Pin 6 (N/A)          →	  Not connected        (Nonfunctional)
// ======= Flow Sensor 6 wiring =======
// SLF3S-0600F Liquid Flow Sensor pin out left to right when looking at face with pins visible (1-6)
// Pin 1 (IRQn)         →	  Not connected        (Optional interrupt / address-change pin)
// Pin 2 (SDA)          →	  I2C Expander SD5     (I²C data (bidirectional)
// Pin 3 (VDD	Supply)   →	  Arduino 3.3 V        (VDD	Supply)
// Pin 4 (GND)          →	  Arduino GND          (Ground)
// Pin 5 (SCL)          →	  I2C Expander SC5     (I²C clock)
// Pin 6 (N/A)          →	  Not connected        (Nonfunctional)
// ======= I2C Expander =======
// VIN     →    Arduino 3.3 V
// GND     →    GND
// SDA	   →    Arduino pin 20
// SCL     →    Arduino pin 21
// A0      →    GND -|
// A1      →    GND -|----This makes address 0x70 (this is defauls so can be left not connected)
// A2      →    GND -|

// ---------------------------------------------------------------------------




// ========================= Includes & Globals =========================
#include <ctype.h>
#include <stdlib.h>
#include "Wire.h"
// ---- Flow Sensor via TCA9543A (SLF3x raw I2C) ----
#include <math.h>
#include "sensirion-lf.h"
#define MULTIPLEX_ADDR 0x70   // address for multiplexer
#define SENSOR_ADDR 0x08      // I2C address for SLF3x sensors

float flowReadings[8] = {NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN};
float windowTempC = NAN;

// Scale factors from SLF3S-0600F datasheet:
const float flowScaleFactor = 10.0;    // Flow Scale Factor: raw/10 = mL/min
const float tempScaleFactor = 200.0;   // Temperature Scale Factor: raw/200 = °C

// Flow/pressure cycle window (read all channels per window)
const uint16_t FLOW_PERIOD_MS  = 100;  // 10 Hz window
const uint32_t I2C_TIMEOUT_US = 25000; // Never let a bad sensor hold the loop forever
const uint8_t FLOW_SLOT_COUNT = 6;     // TCA channels exposed to the Python GUI
const uint32_t FLOW_RESCAN_PERIOD_MS = 5000;
const uint8_t FLOW_FAILURE_LIMIT = 3;

unsigned long now = 0;

uint8_t numFlowChannels = 0;
bool flowChannelActive[FLOW_SLOT_COUNT] = {false, false, false, false, false, false};
bool flowChannelSeen[FLOW_SLOT_COUNT] = {false, false, false, false, false, false};
uint8_t flowReadFailures[FLOW_SLOT_COUNT] = {0, 0, 0, 0, 0, 0};
uint32_t lastFlowRescanMs = 0;

void configureI2CBus() {
  Wire.begin();
  Wire.setClock(200000);
  // The AVR Wire implementation resets its TWI peripheral when this expires.
  Wire.setWireTimeout(I2C_TIMEOUT_US, true);
  Wire.clearWireTimeoutFlag();
}

void pulseI2CClockForRecovery() {
  // Release both lines, then provide up to nine clocks so a slave that stopped
  // mid-byte has a chance to finish and release SDA.
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(5);
  for (uint8_t i = 0; i < 9 && digitalRead(SDA) == LOW; ++i) {
    pinMode(SCL, OUTPUT);
    digitalWrite(SCL, LOW);
    delayMicroseconds(5);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(5);
  }

  // Generate a STOP condition (SDA low-to-high while SCL is high).
  pinMode(SDA, OUTPUT);
  digitalWrite(SDA, LOW);
  delayMicroseconds(5);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(5);
  pinMode(SDA, INPUT_PULLUP);
  delayMicroseconds(5);
}

bool recoverI2CIfTimedOut(const char *operation) {
  if (!Wire.getWireTimeoutFlag()) return false;

  Wire.clearWireTimeoutFlag();
  Serial.print("I2C timeout during ");
  Serial.print(operation);
  Serial.println("; recovering bus");

  Wire.end();
  pulseI2CClockForRecovery();
  configureI2CBus();
  return true;
}

// ========================= Stepper Motor Setup =========================
const uint8_t ACTUATOR_COUNT = 3;
const uint8_t STEP_PINS[ACTUATOR_COUNT] = {49, 41, 33};
const uint8_t DIR_PINS[ACTUATOR_COUNT]  = {51, 43, 35};
const uint8_t EN_PINS[ACTUATOR_COUNT]   = {53, 45, 37};
const uint16_t TIMER_BASE_US = 50;
const uint8_t DRIVER_ON = LOW;
const uint8_t DRIVER_OFF = HIGH;

// Declare motor control variables
int steps_in_mm = 1600;           // 1600 steps = 1 mm (your actuator)
int steps_to_move[ACTUATOR_COUNT] = {1600 / 4, 1600 / 4, 1600 / 4};   // default 0.25 mm pulse
float bpm[ACTUATOR_COUNT] = {30, 30, 30};
float speed_mm_s[ACTUATOR_COUNT] = {0.0, 0.0, 0.0};
bool pulse_cycle_enable[ACTUATOR_COUNT] = {false, false, false};
bool pulse_forward_phase[ACTUATOR_COUNT] = {true, true, true};
uint32_t pulse_steps_cached[ACTUATOR_COUNT] = {0, 0, 0};

// ========================= Pressure Sensor Setup =========================
#include "HX711.h"
const uint8_t PRESSURE_COUNT = 6;
HX711 pressureSensors[PRESSURE_COUNT];
const uint8_t PRESSURE_DATA_PINS[PRESSURE_COUNT] = {A0, A3, A6, A9, A12, A14};
const uint8_t PRESSURE_CLK_PINS[PRESSURE_COUNT]  = {A1, A4, A7, A10, A13, A15};
const float excitationVoltage = 3.3;
const float sensitivity = 0.1885;    // Sensor sensitivity in mV/psi per Volt excitation (datasheet = 0.2584)
float offsets[PRESSURE_COUNT] = {0, 0, 0, 0, 0, 0};
float pressureReadings[PRESSURE_COUNT] = {NAN, NAN, NAN, NAN, NAN, NAN};

// ========================= pH Sensor Setup =========================
//#include <Ezo_uart.h>
// pH sensor setup (EZO UART on Serial1: RX1=pin19, TX1=pin18)
// Ezo_uart ph(Serial1, "pH");
// char respBuf[32];
//const long pHinterval = 1000; // 1 second sampling interval




// ========================= Timer1-based Stepper Engine =========================
#include <avr/interrupt.h>
#include <util/atomic.h>

volatile bool      step_enable[ACTUATOR_COUNT] = {false, false, false};
volatile bool      step_pulse_mode[ACTUATOR_COUNT] = {false, false, false};
volatile uint32_t  step_target[ACTUATOR_COUNT] = {0, 0, 0};
volatile uint32_t  step_count[ACTUATOR_COUNT] = {0, 0, 0};
volatile uint16_t  step_half_ticks[ACTUATOR_COUNT] = {1, 1, 1};
volatile uint16_t  step_tick_countdown[ACTUATOR_COUNT] = {1, 1, 1};
volatile bool      step_state[ACTUATOR_COUNT] = {false, false, false};

void motor_timer_init() {
  for (uint8_t i = 0; i < ACTUATOR_COUNT; ++i) {
    pinMode(STEP_PINS[i], OUTPUT);
    pinMode(DIR_PINS[i], OUTPUT);
    pinMode(EN_PINS[i], OUTPUT);
    digitalWrite(EN_PINS[i], DRIVER_ON);
    digitalWrite(DIR_PINS[i], DRIVER_ON);
    digitalWrite(STEP_PINS[i], DRIVER_OFF);
  }

  // Timer1 CTC, prescaler 8 => 0.5 µs per tick
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS11);
  OCR1A  = (uint16_t)(TIMER_BASE_US * 2 - 1);
  TIMSK1 = _BV(OCIE1A);       // enable compare match A interrupt
}

ISR(TIMER1_COMPA_vect) {
  for (uint8_t i = 0; i < ACTUATOR_COUNT; ++i) {
    if (!step_enable[i]) continue;
    if (step_tick_countdown[i] > 0) {
      step_tick_countdown[i]--;
      continue;
    }
    if (!step_state[i]) {
      digitalWrite(STEP_PINS[i], DRIVER_ON);
      step_state[i] = true;
      step_count[i]++;
      if (step_pulse_mode[i] && step_count[i] >= step_target[i]) {
        step_enable[i] = false;
      }
    } else {
      digitalWrite(STEP_PINS[i], DRIVER_OFF);
      step_state[i] = false;
    }
    step_tick_countdown[i] = step_half_ticks[i];
  }
}

void motor_set_interval_us(uint8_t actuator, uint32_t us_per_step) {
  if (us_per_step < 4) us_per_step = 4;       // guard
  uint32_t half_period = us_per_step / 2;
  uint32_t ticks = half_period / TIMER_BASE_US;
  if (ticks < 1) ticks = 1;
  if (ticks > 65535) ticks = 65535;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    step_half_ticks[actuator] = (uint16_t)ticks;
    step_tick_countdown[actuator] = step_half_ticks[actuator];
  }
}

void motor_start_continuous(uint8_t actuator, bool dir_cw) {
  digitalWrite(EN_PINS[actuator], DRIVER_ON);
  digitalWrite(DIR_PINS[actuator], dir_cw ? DRIVER_ON : DRIVER_OFF);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    step_pulse_mode[actuator] = false;
    step_count[actuator] = 0;
    step_enable[actuator] = true;
    step_tick_countdown[actuator] = step_half_ticks[actuator];
  }
}

void motor_start_pulse(uint8_t actuator, bool dir_cw, uint32_t steps) {
  digitalWrite(EN_PINS[actuator], DRIVER_ON);
  digitalWrite(DIR_PINS[actuator], dir_cw ? DRIVER_ON : DRIVER_OFF);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    step_pulse_mode[actuator] = true;
    step_target[actuator] = steps;
    step_count[actuator]  = 0;
    step_enable[actuator] = true;
    step_tick_countdown[actuator] = step_half_ticks[actuator];
  }
}

void motor_stop(uint8_t actuator) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { step_enable[actuator] = false; }
  digitalWrite(EN_PINS[actuator], DRIVER_OFF);
}

void pulseCycleTick() {
  for (uint8_t i = 0; i < ACTUATOR_COUNT; ++i) {
    if (!pulse_cycle_enable[i]) continue;
    if (!step_enable[i]) {
      if (pulse_steps_cached[i] == 0) {
        pulse_steps_cached[i] = (uint32_t)steps_to_move[i];
      }
      motor_start_pulse(i, pulse_forward_phase[i], pulse_steps_cached[i]);
      pulse_forward_phase[i] = !pulse_forward_phase[i];
    }
  }
}


// ========================= Non-blocking Serial Parser =========================
// Replaces any Serial.parseFloat() usage.
// Accepts: C / F / B / S, and "D <mm>" / "H <bpm>"

void waitForSerialInput(const char* message) {
  // Clear any old serial input before waiting
  while (Serial.available() > 0) {
    Serial.read();
  }

  Serial.println(message);

  // Block here until something is received over Serial
  while (Serial.available() == 0) {
    delay(10);
  }

  // Give the full message/command time to arrive
  delay(50);

  // Clear the received input so it does not affect later serial commands
  while (Serial.available() > 0) {
    Serial.read();
  }
}

enum CmdState : uint8_t { CP_IDLE=0, CP_READING_D, CP_READING_H };
CmdState cp_state = CP_IDLE;
uint8_t cp_actuator = 0;
bool cp_actuator_pending = false;

char numBuf[24];
uint8_t numLen = 0;
unsigned long lastDigitMs = 0;
const unsigned long NUM_TIMEOUT_MS = 40;   // small idle timeout to finish numeric reads

// Helpers reused from v8
static void updateActuatorTiming(uint8_t actuator) {
  float steps_per_beat = 2.0f * steps_to_move[actuator];
  float step_rate = (bpm[actuator] * steps_per_beat) / 60.0f;   // steps/sec
  if (step_rate < 1.0f) step_rate = 1.0f;
  uint32_t us_per_step = (uint32_t)(1000000.0f / step_rate);
  motor_set_interval_us(actuator, us_per_step);
  speed_mm_s[actuator] = (step_rate / (float)steps_in_mm);
}

static void applyDistance(uint8_t actuator, float mm) {
  steps_to_move[actuator] = (int)(mm * steps_in_mm);
  Serial.print("Actuator ");
  Serial.print(actuator + 1);
  Serial.print(" pulse width set to ");
  Serial.print(mm, 3);
  Serial.println(" mm");

  // Recompute speed from current BPM
  updateActuatorTiming(actuator);
  Serial.print("Actuator ");
  Serial.print(actuator + 1);
  Serial.print(" speed set to ");
  Serial.print(speed_mm_s[actuator], 2);
  Serial.println(" mm/s");
  Serial.print("Actuator ");
  Serial.print(actuator + 1);
  Serial.print(" BPM: ");
  Serial.println(bpm[actuator], 2);
}

static void applyBpm(uint8_t actuator, float bpm_in) {
  bpm[actuator] = bpm_in;
  updateActuatorTiming(actuator);
  Serial.print("Actuator ");
  Serial.print(actuator + 1);
  Serial.print(" speed set to ");
  Serial.print(speed_mm_s[actuator], 2);
  Serial.println(" mm/s");
  Serial.print("Actuator ");
  Serial.print(actuator + 1);
  Serial.print(" BPM: ");
  Serial.println(bpm[actuator], 2);
}

static inline bool isNumChar(char c) {
  return (c>='0' && c<='9') || c=='+' || c=='-' || c=='.' || c=='e' || c=='E';
}

static void finishNumberIfAny() {
  if (cp_state == CP_IDLE) return;
  if (numLen == 0) { cp_state = CP_IDLE; return; }

  numBuf[numLen] = 0;
  float v = atof(numBuf);

  if (cp_state == CP_READING_D)      applyDistance(cp_actuator, v);
  else if (cp_state == CP_READING_H) applyBpm(cp_actuator, v);

  cp_state = CP_IDLE;
  numLen = 0;
}

// Call this frequently (every loop). It handles both immediate and line-based inputs.
void pollSerialCommands() {
  // If we're waiting on number chars, a small idle timeout will finalize the value.
  if (cp_state != CP_IDLE && numLen > 0) {
    if (millis() - lastDigitMs >= NUM_TIMEOUT_MS) {
      finishNumberIfAny();
    }
  }

  while (Serial.available()) {
    char c = (char)Serial.read();

    // Normalize CR/LF as terminators for any numeric read-in-progress.
    if (c == '\r' || c == '\n') {
      finishNumberIfAny();
      continue;
    }

    if (cp_actuator_pending) {
      if (c >= '1' && c <= '3') {
        cp_actuator = (uint8_t)(c - '1');
      } else {
        cp_actuator = 0;
      }
      cp_actuator_pending = false;
      continue;
    }

    // If reading a number, accept valid numeric characters; finish on space/comma/tab.
    if (cp_state == CP_READING_D || cp_state == CP_READING_H) {
      if (isNumChar(c)) {
        if (numLen < sizeof(numBuf)-1) numBuf[numLen++] = c;
        lastDigitMs = millis();
      } else if (c==' ' || c=='\t' || c==',') {
        finishNumberIfAny();
      } else if (c=='F' || c=='B' || c=='S' || c=='C' || c=='H' || c=='D' || c=='A' || c=='a') {
        // New command arrived without a newline — finalize previous, then handle new
        finishNumberIfAny();
        // fall through to handle the new command char immediately
      } else {
        // ignore unexpected char
      }
    }

    // If idle (or after finishing), handle new commands immediately.
    if (cp_state == CP_IDLE) {
      if (c=='A' || c=='a') {
        cp_actuator_pending = true;
        continue;
      }
      if (c=='F' || c=='f') {
        pulse_cycle_enable[cp_actuator] = false;              // leaving Pulse mode
        motor_start_continuous(cp_actuator, true);            // Forward (DIR HIGH)
      } else if (c=='B' || c=='b') {
        pulse_cycle_enable[cp_actuator] = false;
        motor_start_continuous(cp_actuator, false);           // Backward (DIR LOW)
      } else if (c=='S' || c=='s') {
        pulse_cycle_enable[cp_actuator] = false;              // stop continuous pulsing
        motor_stop(cp_actuator);
      } else if (c=='C' || c=='c') {
        // Enter (or re-enter) continuous Pulse mode.
        // We do NOT block; the state machine will run legs back-to-back.
        pulse_steps_cached[cp_actuator] = (uint32_t)steps_to_move[cp_actuator];  // snapshot current distance
        pulse_forward_phase[cp_actuator] = true;                    // start with forward leg
        pulse_cycle_enable[cp_actuator] = true;
        Serial.print("Actuator ");
        Serial.print(cp_actuator + 1);
        Serial.println(" pulse mode active");

        // If motor is idle right now, kick off the first leg immediately.
        if (!step_enable[cp_actuator]) {
          motor_start_pulse(cp_actuator, true, pulse_steps_cached[cp_actuator]);
        }
      } else if (c=='D' || c=='d') {
        cp_actuator = min(cp_actuator, (uint8_t)(ACTUATOR_COUNT - 1));
        cp_state = CP_READING_D; numLen = 0; lastDigitMs = millis();
      } else if (c=='H' || c=='h') {
        cp_actuator = min(cp_actuator, (uint8_t)(ACTUATOR_COUNT - 1));
        cp_state = CP_READING_H; numLen = 0; lastDigitMs = millis();
      } else {
        // ignore other chars
      }
    }
  }
}


// ===================== I2C Diagnostic Scanner Functions =====================

// Stores the TCA address if one is found.
// 0 means no TCA was detected.
byte detectedTCAAddress = 0;

// ---------- Small helper to print I2C addresses cleanly ----------
void printI2CAddress(byte address) {
  Serial.print("0x");
  if (address < 16) Serial.print("0");
  Serial.print(address, HEX);
}

// ---------- Checks whether a device responds at a given I2C address ----------
bool i2cDeviceResponds(byte address) {
  Wire.beginTransmission(address);
  byte error = Wire.endTransmission();
  if (recoverI2CIfTimedOut("I2C scan")) return false;
  return error == 0;
}

// ---------- Checks whether address is in normal TCA9548A address range ----------
bool isTCAAddress(byte address) {
  return (address >= 0x70 && address <= 0x77);
}

// ---------- Selects one TCA channel ----------
bool debugSelectTCAChannel(byte tcaAddress, uint8_t channel) {
  if (channel > 7) {
    Serial.println("Invalid TCA channel. Must be 0-7.");
    return false;
  }

  Wire.beginTransmission(tcaAddress);
  Wire.write(1 << channel);
  byte error = Wire.endTransmission();

  if (recoverI2CIfTimedOut("diagnostic mux select")) return false;

  if (error != 0) {
    Serial.print("Could not select TCA channel ");
    Serial.print(channel);
    Serial.print(". Error code: ");
    Serial.println(error);
    return false;
  }

  delay(5);  // small settling time after switching channels
  return true;
}

// ---------- Turns off all TCA channels ----------
void debugDisableAllTCAChannels(byte tcaAddress) {
  Wire.beginTransmission(tcaAddress);
  Wire.write(0x00);
  Wire.endTransmission();
  recoverI2CIfTimedOut("diagnostic mux disable");
  delay(5);
}

// ---------- Scans the main Arduino I2C bus ----------
byte debugScanMainI2CBus() {
  byte tcaAddressFound = 0;
  int deviceCount = 0;

  Serial.println();
  Serial.println("========== Main I2C Bus Scan ==========");

  for (byte address = 1; address < 127; address++) {
    if (i2cDeviceResponds(address)) {
      Serial.print("I2C device found at address ");
      printI2CAddress(address);

      if (isTCAAddress(address)) {
        Serial.print("  <-- possible TCA9548A multiplexer");
        tcaAddressFound = address;
      }

      Serial.println();
      deviceCount++;
    }
  }

  if (deviceCount == 0) {
    Serial.println("No I2C devices found on main bus.");
  } else {
    Serial.print("Main bus scan complete. Devices found: ");
    Serial.println(deviceCount);
  }

  if (tcaAddressFound == 0) {
    Serial.println("No TCA9548A detected on main bus.");
  } else {
    Serial.print("TCA9548A detected at address ");
    printI2CAddress(tcaAddressFound);
    Serial.println();
  }

  Serial.println("=======================================");
  Serial.println();

  return tcaAddressFound;
}

// ---------- Scans one selected TCA channel ----------
int debugScanOneTCAChannel(byte tcaAddress, uint8_t channel) {
  int deviceCount = 0;

  if (!debugSelectTCAChannel(tcaAddress, channel)) {
    return 0;
  }

  Serial.print("Scanning TCA channel ");
  Serial.print(channel);
  Serial.println("...");

  for (byte address = 1; address < 127; address++) {
    // Skip the TCA itself while scanning downstream channels
    if (address == tcaAddress) continue;

    if (i2cDeviceResponds(address)) {
      Serial.print("  I2C device found at address ");
      printI2CAddress(address);
      Serial.print(" on TCA channel ");
      Serial.println(channel);

      deviceCount++;
    }
  }

  if (deviceCount == 0) {
    Serial.print("  No I2C devices found on TCA channel ");
    Serial.println(channel);
  }

  return deviceCount;
}

// ---------- Scans all TCA channels ----------
void debugScanAllTCAChannels(byte tcaAddress) {
  int totalDevices = 0;

  Serial.println();
  Serial.println("========== TCA9548A Channel Scan ==========");

  for (uint8_t channel = 0; channel < 8; channel++) {
    totalDevices += debugScanOneTCAChannel(tcaAddress, channel);
    delay(100);
  }

  debugDisableAllTCAChannels(tcaAddress);

  Serial.print("TCA channel scan complete. Downstream devices found: ");
  Serial.println(totalDevices);
  Serial.println("===========================================");
  Serial.println();
}

// ---------- One function to run the full diagnostic ----------
void debugRunI2CScan() {
  detectedTCAAddress = debugScanMainI2CBus();

  if (detectedTCAAddress != 0) {
    debugScanAllTCAChannels(detectedTCAAddress);
  } else {
    Serial.println("No TCA9548A was detected.");
    Serial.println();
  }
}

// ===================== Flow Sensor Functions =====================


bool I2CSelect(uint8_t channel) {
  if (channel > 7) return false;      // limited channels
  Wire.beginTransmission(MULTIPLEX_ADDR);
  Wire.write(1 << channel);     // B0..B7 are CH0..CH7
  byte result = Wire.endTransmission();
  if (recoverI2CIfTimedOut("mux select")) return false;
  return result == 0;
}

bool resetI2C() {
  Wire.beginTransmission(MULTIPLEX_ADDR);
  Wire.write(0x00);             // all channels off to start
  byte result = Wire.endTransmission();
  if (recoverI2CIfTimedOut("mux reset")) return false;
  return result == 0;
}

bool startFlowSensorOnChannel(uint8_t ch, bool softResetFirst) {
  if (ch >= FLOW_SLOT_COUNT || !I2CSelect(ch)) return false;
  delayMicroseconds(300);

  if (softResetFirst) {
    Wire.beginTransmission(0x00);   // general call on selected mux channel
    Wire.write(0x06);               // soft reset
    Wire.endTransmission();
    if (recoverI2CIfTimedOut("flow sensor reset")) return false;
    delay(50);
  }

  Wire.beginTransmission(SENSOR_ADDR);
  Wire.write(0x36);
  Wire.write(0x08);
  byte result = Wire.endTransmission();
  if (recoverI2CIfTimedOut("start flow measurement")) return false;
  return result == 0;
}

void initializeFlowSensors() {
  resetI2C();
  numFlowChannels = 0;

  for (uint8_t ch = 0; ch < FLOW_SLOT_COUNT; ++ch) {
    flowChannelActive[ch] = startFlowSensorOnChannel(ch, true);
    flowChannelSeen[ch] = flowChannelActive[ch];
    flowReadFailures[ch] = 0;
    if (flowChannelActive[ch]) {
      numFlowChannels++;
      Serial.print("  SLF3x Flow sensor detected on channel ");
      Serial.println(ch);
    } else {
      Serial.print("  No flow sensor detected on channel ");
      Serial.println(ch);
    }
  }
  lastFlowRescanMs = millis();

  if (numFlowChannels == 0) {
    Serial.println("Flow: WARNING: no sensors found on any channel.");
  } else {
    Serial.print("Flow: total sensors found = ");
    Serial.println(numFlowChannels);
  }
}

void refreshFlowSensors() {
  uint32_t scanNow = millis();
  if (scanNow - lastFlowRescanMs < FLOW_RESCAN_PERIOD_MS) return;
  lastFlowRescanMs = scanNow;

  for (uint8_t ch = 0; ch < FLOW_SLOT_COUNT; ++ch) {
    if (flowChannelActive[ch]) continue;
    float probeFlow = NAN;
    float probeTemp = NAN;
    bool alreadyMeasuring = readFlowMuxChannel(ch, probeFlow, probeTemp);
    if (!alreadyMeasuring && !startFlowSensorOnChannel(ch, false)) continue;

    flowChannelActive[ch] = true;
    flowReadFailures[ch] = 0;
    numFlowChannels++;
    if (flowChannelSeen[ch]) {
      Serial.print("Flow sensor reconnected on channel ");
    } else {
      Serial.print("New flow sensor detected on channel ");
      flowChannelSeen[ch] = true;
    }
    Serial.println(ch);
  }
}

bool readFlowMuxChannel(uint8_t ch, float &flow_out, float &temp_out) {
  if (ch >= FLOW_SLOT_COUNT) return false;
  if (!I2CSelect(ch)) return false;
  delayMicroseconds(300); // short settle after mux switch

  // SLF3S-0600F: Flow + CRC + Temp + CRC = 6 bytes
  uint8_t received = Wire.requestFrom((uint8_t)SENSOR_ADDR, (uint8_t)6);
  if (recoverI2CIfTimedOut("flow sensor read")) return false;
  if (received < 6 || Wire.available() < 6) {
    while (Wire.available()) Wire.read();
    return false;
  }

  int16_t raw_flow = (Wire.read() << 8) | Wire.read(); (void)Wire.read(); // discard CRC
  int16_t raw_temp = (Wire.read() << 8) | Wire.read(); (void)Wire.read(); // discard CRC

  flow_out = (float)raw_flow / flowScaleFactor;   // uL/min
  temp_out = (float)raw_temp / tempScaleFactor;   // °C
  return true;
}

void readPressureSamples(float *out_pressures) {
  for (uint8_t i = 0; i < PRESSURE_COUNT; ++i) {
    if (pressureSensors[i].is_ready()) {
      long rawData = pressureSensors[i].read() - offsets[i];
      float voltage = (rawData * excitationVoltage) / (16777216.0 * 128);
      float pressurePsi = (voltage * 1000) / (sensitivity * excitationVoltage);
      out_pressures[i] = pressurePsi * 51.7149;
    } else {
      out_pressures[i] = NAN;
    }
  }
}

void readFlowSamples(float *out_flows, float &temp_out) {
  temp_out = NAN;
  float temp_sum = 0.0f;
  uint8_t valid_temp_count = 0;
  for (uint8_t ch = 0; ch < FLOW_SLOT_COUNT; ++ch) {
    float flow_val = NAN;
    float temp_val = NAN;
    if (flowChannelActive[ch] && readFlowMuxChannel(ch, flow_val, temp_val)) {
      flowReadFailures[ch] = 0;
      if (!isnan(temp_val)) {
        temp_sum += temp_val;
        valid_temp_count++;
      }
    } else if (flowChannelActive[ch]) {
      flowReadFailures[ch]++;
      if (flowReadFailures[ch] >= FLOW_FAILURE_LIMIT) {
        flowChannelActive[ch] = false;
        flowReadFailures[ch] = 0;
        if (numFlowChannels > 0) numFlowChannels--;
        Serial.print("Flow sensor disconnected from channel ");
        Serial.println(ch);
      }
    }
    out_flows[ch] = flow_val;
  }
  if (valid_temp_count > 0) {
    temp_out = temp_sum / valid_temp_count;
  }
}

void printWindowData(const float *flows, uint8_t flowCount, const float *pressures, uint8_t pressureCount, float tempC) {
  Serial.print("DATA:");
  bool first = true;

  // 1. Always output 6 flow slots to satisfy the Python script's expected count
  // This ensures len(values) >= expected is always true.
  for (uint8_t i = 0; i < 6; ++i) {
    if (!first) Serial.print(",");
    if (i < flowCount) {
      Serial.print(flows[i], 3);
    } else {
      // Preserve the six-column protocol without treating a missing sensor as
      // a real zero-flow reading in the GUI's active-sensor average.
      Serial.print("nan");
    }
    first = false;
  }

  // 2. Output the 6 pressure readings
  for (uint8_t i = 0; i < pressureCount; ++i) {
    if (!first) Serial.print(",");
    Serial.print(pressures[i], 3);
    first = false;
  }

  // 3. Append temperature if it exists
  if (!isnan(tempC)) {
    if (!first) Serial.print(",");
    Serial.print(tempC, 3);
  }
  Serial.println();
}

// Wrapper to run flow/pressure timing inside main loop (read all flows/pressures per window)
void sensorWindowTiming() {
  now = millis();
  refreshFlowSensors();
  static uint32_t lastWindow = 0;
  uint32_t window = now / FLOW_PERIOD_MS;
  if (window != lastWindow) {
    lastWindow = window;
    readFlowSamples(flowReadings, windowTempC);
    readPressureSamples(pressureReadings);
    printWindowData(flowReadings, FLOW_SLOT_COUNT, pressureReadings, PRESSURE_COUNT, windowTempC);
  }
}

void printPressurePinLabel(uint8_t pin) {
  if (pin >= A0 && pin <= A15) {
    Serial.print("A");
    Serial.print(pin - A0);
  } else {
    Serial.print(pin);
  }
}

void initializePressureSensor() {
  for (uint8_t i = 0; i < PRESSURE_COUNT; ++i) {
    pressureSensors[i].begin(PRESSURE_DATA_PINS[i], PRESSURE_CLK_PINS[i]);
    pressureSensors[i].set_gain(128);

  // while (Serial.available()) Serial.read(); // flush input
  // for (uint8_t i = 0; i < PRESSURE_COUNT; ++i) {
  //   pressureSensors[i].tare(20);
  //   offsets[i] = (float)pressureSensors[i].get_offset();

    offsets[i] = 0;  // No tare offset is created

    bool sensorFound = false;
    unsigned long startTime = millis();

    while (millis() - startTime < 500) {
      if (pressureSensors[i].is_ready()) {
        sensorFound = true;
        break;
      }
    }

    if (sensorFound) {
      Serial.print("Pressure Sensor ");
      Serial.print(i + 1);
      Serial.println(" initialized");
    } else {
      Serial.print("No Pressure Sensor found on pins DAT=");
      printPressurePinLabel(PRESSURE_DATA_PINS[i]);
      Serial.print(", CLK=");
      printPressurePinLabel(PRESSURE_CLK_PINS[i]);
      Serial.println();
    }

    delay(100);
  }
  Serial.println();
}

// ===================== Stepper Motor Functions =====================

void resetBEDPins() {
  for (uint8_t i = 0; i < ACTUATOR_COUNT; ++i) {
    digitalWrite(STEP_PINS[i], DRIVER_OFF);
    digitalWrite(DIR_PINS[i], DRIVER_ON);
    digitalWrite(EN_PINS[i], DRIVER_OFF);
  }
}

// Legacy stepMotor() no longer drives timing; ISR does
void stepMotor() {
  // no-op; retained for compatibility with existing structure
}

void pulseDistance(float distance_mm) {
  applyDistance(0, distance_mm);
}

void bpmStep(float bpm_in) {
  applyBpm(0, bpm_in);
}

// Updated: use ISR engine for pulse/continuous control
void pulseStep() {
  // Forward pulse
  motor_start_pulse(0, true, steps_to_move[0]);
  while (step_enable[0]) { sensorWindowTiming(); }

  // Backward pulse
  motor_start_pulse(0, false, steps_to_move[0]);
  while (step_enable[0]) { sensorWindowTiming(); }
}



// ========================= SETUP =========================
void setup() {
  // Stepper motor setup
  resetBEDPins();

  Serial.begin(115200);       // Raised baud for more headroom
  configureI2CBus();
  
  delay(1000);
  waitForSerialInput("Good to see you. Are you ready to begin?");

  debugRunI2CScan();

  waitForSerialInput("Press 'Stop' (Arduino) to initialize sensors");

  initializePressureSensor(); // Pressure sensor setup
  initializeFlowSensors();    // initialize flow sensors

  motor_timer_init();         // ISR step engine
  for (uint8_t i = 0; i < ACTUATOR_COUNT; ++i) {
    updateActuatorTiming(i);
  }

  // initPHSensor(); // pH sensor initialization
}



// ========================= LOOP =========================
void loop() {
  // Periodic sensor readings
  sensorWindowTiming();  // reads and prints flow/pressure per window

  pulseCycleTick();

  // Non-blocking serial command parser 
  pollSerialCommands();
}



// ===================== pH Sensor Functions =====================

// void initPHSensor() {
//   // Initialize hardware serial port for pH: RX1=pin19 (sensor TX), TX1=pin18 (sensor RX)
//   Serial1.begin(9600);  // EZO pH circuit on Mega Serial1
//   delay(100);
//   ph.send_cmd_no_resp("c,0");    //send the command to turn off continuous mode
//   delay(100);
//   ph.send_cmd_no_resp("*ok,0");  //send the command to turn off the *ok response
//   delay(100);
//   ph.flush_rx_buffer();  //clear all the characters that we received from the responses of the above commands
// }
//
// void readpH() {
//   static unsigned long lastPHMillis = 0;
//   unsigned long now = millis();
//   if (now - lastPHMillis >= pHinterval) {
//     lastPHMillis = now;
//     if (ph.send_read()) {                               //send_read() sends the read command to the module then converts the 
//       Serial.print(ph.get_name());                      //prints the module's name
//       Serial.print(": ");
//       Serial.println(ph.get_reading());                 //prints the reading we obtained
//     } 
//   }
// }
//
// void calibratePHPoint(const char* point, float value) {
//   Serial.print("→ Place probe in pH ");
//   Serial.print(value, 2);
//   Serial.println(" buffer, then press Start");
//
//   // Continuously print pH until user presses Enter
//   while (true) {
//     if (Serial.available() > 0 && Serial.read() == '\n') {
//       break;
//     }
//     readpH();
//   }
//   String cmd = String("Cal,") + point + "," + String(value, 2);
//   ph.send_cmd_no_resp(cmd);
//   delay(200);
//   ph.send_cmd("Cal,?", respBuf, sizeof(respBuf));
//   Serial.print("Calibration Response: ");
//   Serial.println(respBuf);
// }
//
// void calibratePH() {
//   ph.send_cmd_no_resp("Cal,clear");
//   calibratePHPoint("mid",  7.00);
//   calibratePHPoint("low",  4.00);
//   calibratePHPoint("high", 10.00);
// }
//
// // ------------------ pH Sensor Interaction within the Arduino IDE ------------------
//
// // const uint8_t bufferlen = 32;                         
// // char response_data[bufferlen];                        
// // String inputstring = "";                              
// //
// // void pH_interface() {                              
// //   Serial.read();
// //   while (Serial.available() == 0);
// //   if (Serial.available() > 0) {                       
// //     inputstring = Serial.readStringUntil(13);         
// //     if (inputstring != "") {                          
// //       ph.send_cmd(inputstring, response_data, bufferlen); 
// //       Serial.print("Response: ");
// //       Serial.println(response_data);                  
// //       response_data[0] = 0;                           
// //     } 
// //   }
// // }
