// ======================= Wiring Diagram ===================================
// ===== pH Sensor wiring ======
// VCC → 5 V
// GND → GND
// TX → Arduino pin 19 (RX1)
// RX → Arduino pin 18 (TX1)
// ======= HX711 Pressure Sensor 1 wiring =======
// DAT → Arduino pin A0
// CLK → Arduino pin A1
// GND → GND
// VCC+VDD → 3.3 V  
// ======= HX711 Pressure Sensor 2 wiring =======
// DAT → Arduino pin A3
// CLK → Arduino pin A4
// GND → GND
// VCC+VDD → 3.3 V  
// ===== Stepper Motor wiring ======
// STEP → Arduino pin 49
// DIR  → Arduino pin 51
// EN   → Arduino pin 53
// GND → GND (STEP-:DIR-:EN-)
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
// ---------------------------------------------------------------------------




// ========================= Includes & Globals =========================
#include <ctype.h>
#include <stdlib.h>
#include "Wire.h"
#include "HX711.h"

// ---- Flow Sensor via TCA9548A (SLF3x raw I2C) ----
#include "sensirion-lf.h"
#define MULTIPLEX_ADDR 0x70   // address for multiplexer
#define SENSOR_ADDR 0x08      // I2C address for SLF3x sensors

unsigned long lastFlowRead = 0;
const unsigned long flowInterval = 100;   // default = 100 ms
float current_flow = 0.0;
float current_temp = 0.0;

// Scale factors from SLF3S-0600F datasheet:
const float flowScaleFactor = 10.0;    // Flow Scale Factor: raw/10 = mL/min
const float tempScaleFactor = 200.0;   // Temperature Scale Factor: raw/200 = °C

// Print throttling (avoid serial congestion)
unsigned long lastPrint_ms = 0;
const uint16_t PRINT_PERIOD_MS = 50;   // ~20 Hz max

// Flow staggering
const uint16_t FLOW_PERIOD_MS  = 100;  // same as flowInterval (10 Hz window)
const uint16_t FLOW_STAGGER_MS = 50;   // Flow2 mid-window

unsigned long now = 0;
float flow = 0.0;
int activeChannels = 0;
uint8_t status = 0;

uint8_t flowChannels[8];
uint8_t numFlowChannels = 0;

// ========================= Stepper Motor Setup =========================
// Stepper motor pin declarations
#define stp 49
#define dir 51
#define EN 53

// Declare motor control variables
char user_input;
int x;
int y;
int state;
bool stopMotion = false;
bool continuousMove = false;
bool direction = HIGH;    // Forward = HIGH (per your convention)
float bpm = 30;           // initial default bpm
int speed = 100;          // (legacy) microseconds for 1 step (not used by ISR now)
float speed_mm_s = 0.0;
int steps_in_mm = 1600;           // 1600 steps = 1 mm (your actuator)
int steps_to_move = 1600 / 4;     // default 0.25 mm pulse

volatile bool pulse_cycle_enable = false;   // when true, we keep pulsing until Stop
bool pulse_forward_phase = true;            // next leg direction: true=forward(HIGH), false=backward(LOW)
uint32_t pulse_steps_cached = 0;            // cache of steps_to_move at the time Pulse started

// ========================= Pressure Sensor Setup =========================
#include "HX711.h"
HX711 pressureSensor1;
HX711 pressureSensor2;
const float excitationVoltage = 3.3;
const float sensitivity = 0.197;    // Sensor sensitivity in mV/psi per Volt excitation (datasheet = 0.2584)
float offset1 = 0.0;
float offset2 = 0.0;

// Timer variables for pressure reading
unsigned long previousMillis = 0;
const long pressinterval = 100; // 0.1 second sampling interval

// ========================= pH Sensor Setup =========================
//#include <Ezo_uart.h>
// pH sensor setup (EZO UART on Serial1: RX1=pin19, TX1=pin18)
// Ezo_uart ph(Serial1, "pH");
// char respBuf[32];
//const long pHinterval = 1000; // 1 second sampling interval




// ========================= Timer1-based Stepper Engine =========================
#include <avr/interrupt.h>
#include <util/atomic.h>

volatile bool      step_enable     = false;    // ISR active
volatile bool      step_pulse_mode = false;    // false=continuous, true=limited steps
volatile uint32_t  step_target     = 0;        // rising edges to emit in pulse mode
volatile uint32_t  step_count      = 0;
volatile uint16_t  ocr1a_reload    = 320;      // compare value (sets step timing)

// We toggle STEP on every ISR to get ~5–10 µs pulse width at motor speeds used.
// Desired time between rising edges = us_per_step.
// Because we toggle high/low each ISR, timer reload is HALF of us_per_step.
static inline void timer1_set_reload_us(uint32_t us_half_period) {
  // 16 MHz clock, prescaler 8 => 0.5 µs per tick; OCR1A = us/0.5 - 1
  uint32_t ticks = us_half_period * 2;
  if (ticks < 2) ticks = 2; // guard
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    ocr1a_reload = (uint16_t)(ticks - 1);
    OCR1A = ocr1a_reload;
  }
}

void motor_timer_init() {
  pinMode(stp, OUTPUT);
  pinMode(dir, OUTPUT);
  pinMode(EN,  OUTPUT);
  digitalWrite(EN, HIGH);     // disabled initially
  digitalWrite(dir, HIGH);    // Forward default

  // Timer1 CTC, prescaler 8
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS11);
  OCR1A  = ocr1a_reload;
  TIMSK1 = _BV(OCIE1A);       // enable compare match A interrupt
}

ISR(TIMER1_COMPA_vect) {
  if (!step_enable) return;

  // Toggle STEP: count only on rising edges
  static bool step_state = false;
  if (!step_state) {
    digitalWrite(stp, HIGH);   // rising edge
    step_state = true;
    step_count++;
    if (step_pulse_mode && step_count >= step_target) {
      step_enable = false;     // stop after target
    }
  } else {
    digitalWrite(stp, LOW);    // falling edge
    step_state = false;
  }
}

void motor_set_interval_us(uint32_t us_per_step) {
  if (us_per_step < 4) us_per_step = 4;       // guard
  timer1_set_reload_us(us_per_step / 2);      // half period (toggle high/low)
}

void motor_start_continuous(bool dir_cw) {
  digitalWrite(EN, LOW);
  digitalWrite(dir, dir_cw ? HIGH : LOW);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    step_pulse_mode = false;
    step_count = 0;
    step_enable = true;
  }
}

void motor_start_pulse(bool dir_cw, uint32_t steps) {
  digitalWrite(EN, LOW);
  digitalWrite(dir, dir_cw ? HIGH : LOW);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    step_pulse_mode = true;
    step_target = steps;
    step_count  = 0;
    step_enable = true;
  }
}

void motor_stop() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { step_enable = false; }
  digitalWrite(EN, HIGH);
}

void pulseCycleTick() {
  if (!pulse_cycle_enable) return;

  // If ISR is idle, start the next leg
  if (!step_enable) {
    if (pulse_steps_cached == 0) {
      pulse_steps_cached = (uint32_t)steps_to_move;   // capture current pulse width
    }
    motor_start_pulse(pulse_forward_phase, pulse_steps_cached);
    pulse_forward_phase = !pulse_forward_phase;       // alternate direction each leg
  }
}


// ========================= Non-blocking Serial Parser =========================
// Replaces any Serial.parseFloat() usage.
// Accepts: C / F / B / S, and "D <mm>" / "H <bpm>"

enum CmdState : uint8_t { CP_IDLE=0, CP_READING_D, CP_READING_H };
CmdState cp_state = CP_IDLE;

char numBuf[24];
uint8_t numLen = 0;
unsigned long lastDigitMs = 0;
const unsigned long NUM_TIMEOUT_MS = 40;   // small idle timeout to finish numeric reads

// Helpers reused from v8
static void applyDistance(float mm) {
  steps_to_move = (int)(mm * steps_in_mm);
  Serial.print("Pulse width set to ");
  Serial.print(mm, 3);
  Serial.println(" mm");

  // Recompute speed from current BPM
  float steps_per_beat = 2.0f * steps_to_move;
  float step_rate = (bpm * steps_per_beat) / 60.0f;   // steps/sec
  if (step_rate < 1.0f) step_rate = 1.0f;
  uint32_t us_per_step = (uint32_t)(1000000.0f / step_rate);
  motor_set_interval_us(us_per_step);

  speed_mm_s = (step_rate / (float)steps_in_mm);
  Serial.print("Speed set to ");
  Serial.print(speed_mm_s, 2);
  Serial.println(" mm/s");
  Serial.print("BPM: ");
  Serial.println(bpm, 2);
}

static void applyBpm(float bpm_in) {
  bpm = bpm_in;
  float steps_per_beat = 2.0f * steps_to_move;
  float step_rate = (bpm * steps_per_beat) / 60.0f;   // steps/sec
  if (step_rate < 1.0f) step_rate = 1.0f;
  uint32_t us_per_step = (uint32_t)(1000000.0f / step_rate);
  motor_set_interval_us(us_per_step);

  speed_mm_s = (step_rate / (float)steps_in_mm);
  Serial.print("Speed set to ");
  Serial.print(speed_mm_s, 2);
  Serial.println(" mm/s");
  Serial.print("BPM: ");
  Serial.println(bpm, 2);
}

static inline bool isNumChar(char c) {
  return (c>='0' && c<='9') || c=='+' || c=='-' || c=='.' || c=='e' || c=='E';
}

static void finishNumberIfAny() {
  if (cp_state == CP_IDLE) return;
  if (numLen == 0) { cp_state = CP_IDLE; return; }

  numBuf[numLen] = 0;
  float v = atof(numBuf);

  if (cp_state == CP_READING_D)      applyDistance(v);
  else if (cp_state == CP_READING_H) applyBpm(v);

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

    // If reading a number, accept valid numeric characters; finish on space/comma/tab.
    if (cp_state == CP_READING_D || cp_state == CP_READING_H) {
      if (isNumChar(c)) {
        if (numLen < sizeof(numBuf)-1) numBuf[numLen++] = c;
        lastDigitMs = millis();
      } else if (c==' ' || c=='\t' || c==',') {
        finishNumberIfAny();
      } else if (c=='F' || c=='B' || c=='S' || c=='C' || c=='H' || c=='D') {
        // New command arrived without a newline — finalize previous, then handle new
        finishNumberIfAny();
        // fall through to handle the new command char immediately
      } else {
        // ignore unexpected char
      }
    }

    // If idle (or after finishing), handle new commands immediately.
    if (cp_state == CP_IDLE) {
      if (c=='F' || c=='f') {
        pulse_cycle_enable = false;              // leaving Pulse mode
        motor_start_continuous(true);            // Forward (DIR HIGH)
      } else if (c=='B' || c=='b') {
        pulse_cycle_enable = false;
        motor_start_continuous(false);           // Backward (DIR LOW)
      } else if (c=='S' || c=='s') {
        pulse_cycle_enable = false;              // stop continuous pulsing
        motor_stop();
      } else if (c=='C' || c=='c') {
        // Enter (or re-enter) continuous Pulse mode.
        // We do NOT block; the state machine will run legs back-to-back.
        pulse_steps_cached = (uint32_t)steps_to_move;  // snapshot current distance
        pulse_forward_phase = true;                    // start with forward leg
        pulse_cycle_enable = true;

        // If motor is idle right now, kick off the first leg immediately.
        if (!step_enable) {
          motor_start_pulse(true, pulse_steps_cached);
        }
      } else if (c=='D' || c=='d') {
        cp_state = CP_READING_D; numLen = 0; lastDigitMs = millis();
      } else if (c=='H' || c=='h') {
        cp_state = CP_READING_H; numLen = 0; lastDigitMs = millis();
      } else {
        // ignore other chars
      }
    }
  }
}



// ===================== Flow Sensor Functions =====================

void I2CSelect(uint8_t channel) {
  if (channel > 7) return;      // limited channels
  Wire.beginTransmission(MULTIPLEX_ADDR);
  Wire.write(1 << channel);     // B0..B7 are CH0..CH7
  Wire.endTransmission();
}

void resetI2C() {
  Wire.beginTransmission(MULTIPLEX_ADDR);
  Wire.write(0x00);             // all channels off to start
  Wire.endTransmission();
}

void initializeFlowSensors() {
  resetI2C();
  numFlowChannels = 0;

  // Probe channels 0..7; add any sensor that ACKs start-continuous command
  for (uint8_t ch = 0; ch < 8; ++ch) {
    I2CSelect(ch);
    delay(5);

    Wire.beginTransmission(0x00);   // general call
    Wire.write(0x06);               // soft reset
    Wire.endTransmission();
    delay(50);

    // Start continuous measurement: 0x3608 for SLF3x H2O
    Wire.beginTransmission(SENSOR_ADDR);
    Wire.write(0x36);
    Wire.write(0x08);
    status = Wire.endTransmission();  // 0 = success

    if (status == 0) {
      Serial.print("  Flow sensor detected on channel ");
      Serial.println(ch);
      flowChannels[numFlowChannels++] = ch;
    } else {
      Serial.print("  No flow sensor detected on channel ");
      Serial.println(ch);
    }
  }

  if (numFlowChannels == 0) {
    Serial.println("Flow: WARNING: no sensors found on any channel.");
  } else {
    Serial.print("Flow: total sensors found = ");
    Serial.println(numFlowChannels);
  }
}

//read a single channel (logicalIndex = 0 → Flow1, 1 → Flow2)
void readFlowChannelIndex(uint8_t logicalIndex) {
  if (logicalIndex >= numFlowChannels) return;
  uint8_t ch = flowChannels[logicalIndex];
  I2CSelect(ch);
  delayMicroseconds(300); // short settle after mux switch

  // SLF3S-0600F: Flow + CRC + Temp + CRC = 6 bytes
  Wire.requestFrom(SENSOR_ADDR, 6);
  if (Wire.available() < 6) {
    while (Wire.available()) Wire.read();
    return;
  }

  int16_t raw_flow = (Wire.read() << 8) | Wire.read(); (void)Wire.read(); // discard CRC
  int16_t raw_temp = (Wire.read() << 8) | Wire.read(); (void)Wire.read(); // discard CRC

  current_flow = (float)raw_flow / flowScaleFactor;   // uL/min
  current_temp = (float)raw_temp / tempScaleFactor;   // °C

  // Throttle prints
  unsigned long nowp = millis();
  if (nowp - lastPrint_ms >= PRINT_PERIOD_MS) {
    if (logicalIndex == 0) {
      Serial.print("Flow1:");
      Serial.println(current_flow, 3); // uL/min
      Serial.print("Temperature1:");
      Serial.println(current_temp, 3);
    } else if (logicalIndex == 1) {
      Serial.print("Flow2:");
      Serial.println(current_flow, 3);
      // Note: Python side ignores Temperature2 (filtered in serial_worker)
      Serial.print("Temperature2:");
      Serial.println(current_temp, 3);
    }
    lastPrint_ms = nowp;
  }
}

// Wrapper to run flow timing inside main loop (stagger Flow1/Flow2)
void flowTiming() {
  now = millis();

  // Flow1 at start of each 100 ms window
  if ((now / FLOW_PERIOD_MS) != (lastFlowRead / FLOW_PERIOD_MS)) {
    readFlowChannelIndex(0);
  }
  // Flow2 midway through the window
  if ((now % FLOW_PERIOD_MS) >= FLOW_STAGGER_MS &&
      (lastFlowRead % FLOW_PERIOD_MS) < FLOW_STAGGER_MS) {
    readFlowChannelIndex(1);
  }

  lastFlowRead = now;
}

// ===================== Pressure Sensor Functions =====================

void initializePressureSensor() {
  pressureSensor1.begin(A0, A1);
  pressureSensor1.set_gain(128);
  pressureSensor2.begin(A3, A4);
  pressureSensor2.set_gain(128);
  delay(500);
  Serial.println("Set pressure to 0 and push 'Pulse'");
  while (Serial.available() == 0);
  while (Serial.available()) Serial.read(); // flush input
  pressureSensor1.tare(20);
  offset1 = (float)pressureSensor1.get_offset();
  Serial.println("Pressure Sensor 1 intialized.");
  delay(500);
  pressureSensor2.tare(20);
  offset2 = (float)pressureSensor2.get_offset();
  Serial.println("Pressure Sensor 2 intialized.");
  delay(500);
}

void pressureTiming() {
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= pressinterval) {
    previousMillis = currentMillis;
    readPressure();
  }
}

void readPressure() {
  if (pressureSensor1.is_ready()) {
    long rawData = pressureSensor1.read() - offset1;
    float voltage = (rawData * excitationVoltage) / (16777216.0 * 128);
    float pressurePsi = (voltage * 1000) / (sensitivity * excitationVoltage);
    float pressuremmHg = pressurePsi * 51.7149;
    Serial.print("Pressure1:");
    Serial.println(pressuremmHg);
  }
  if (pressureSensor2.is_ready()) {
    long rawData = pressureSensor2.read() - offset2;
    float voltage = (rawData * excitationVoltage) / (16777216.0 * 128);
    float pressurePsi = (voltage * 1000) / (sensitivity * excitationVoltage);
    float pressuremmHg = pressurePsi * 51.7149;
    Serial.print("Pressure2:");
    Serial.println(pressuremmHg);
  }
}



// ===================== Stepper Motor Functions =====================

void resetBEDPins() {
  digitalWrite(stp, LOW);
  digitalWrite(dir, HIGH);   // Forward default
  digitalWrite(EN, HIGH);
}

// Legacy stepMotor() no longer drives timing; ISR does
void stepMotor() {
  // no-op; retained for compatibility with existing structure
}

void pulseDistance(float distance_mm) {
  steps_to_move = distance_mm * steps_in_mm;
  Serial.print("Pulse width set to ");
  Serial.print(distance_mm, 3);
  Serial.println(" mm");

  // Recompute speed from current BPM
  float steps_per_beat = 2.0f * steps_to_move;
  float step_rate = (bpm * steps_per_beat) / 60.0f;   // steps/sec
  if (step_rate < 1.0f) step_rate = 1.0f;
  uint32_t us_per_step = (uint32_t)(1000000.0f / step_rate);
  motor_set_interval_us(us_per_step);

  speed_mm_s = (step_rate / (float)steps_in_mm);
  Serial.print("Speed set to ");
  Serial.print(speed_mm_s, 2);
  Serial.println(" mm/s");
  Serial.print("BPM: ");
  Serial.println(bpm, 2);
}

void bpmStep(float bpm_in) {
  bpm = bpm_in;
  float steps_per_beat = 2.0f * steps_to_move;
  float step_rate = (bpm * steps_per_beat) / 60.0f;   // steps/sec
  if (step_rate < 1.0f) step_rate = 1.0f;
  uint32_t us_per_step = (uint32_t)(1000000.0f / step_rate);
  motor_set_interval_us(us_per_step);

  speed_mm_s = (step_rate / (float)steps_in_mm);
  Serial.print("Speed set to ");
  Serial.print(speed_mm_s, 2);
  Serial.println(" mm/s");
  Serial.print("BPM: ");
  Serial.println(bpm, 2);
}

// Updated: use ISR engine for pulse/continuous control
void pulseStep() {
  // Forward pulse
  motor_start_pulse(true, steps_to_move);
  while (step_enable) { pressureTiming(); flowTiming(); }

  // Backward pulse
  motor_start_pulse(false, steps_to_move);
  while (step_enable) { pressureTiming(); flowTiming(); }
}



// ========================= SETUP =========================
void setup() {
  // Stepper motor setup
  pinMode(stp, OUTPUT);
  pinMode(dir, OUTPUT);
  pinMode(EN, OUTPUT);
  resetBEDPins();

  Serial.begin(115200);       // Raised baud for more headroom
  Wire.begin();
  Wire.setClock(200000);      // 200 kHz I2C

  initializePressureSensor(); // Pressure sensor setup
  initializeFlowSensors();    // initialize flow sensors

  motor_timer_init();         // ISR step engine

  // initPHSensor(); // pH sensor initialization
}



// ========================= LOOP =========================
void loop() {
  // Periodic sensor readings
  pressureTiming();  // reads and prints pressure every 'pressinterval'
  flowTiming();      // reads and prints flow (staggered within 100 ms window)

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
