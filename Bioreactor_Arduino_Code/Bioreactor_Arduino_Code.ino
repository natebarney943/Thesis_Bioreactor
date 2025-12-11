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
// Pin 1 (IRQn)         →	  Arduino pin 19      (Optional interrupt / address-change pin)
// Pin 2 (SDA)          →	  Arduino pin 20      (I²C data (bidirectional)
// Pin 3 (VDD	Supply)   →	  Arduino 3.3 V       (VDD	Supply)
// Pin 4 (GND)          →	  Arduino GND         (Ground)
// Pin 5 (SCL)          →	  Arduino pin 21      (I²C clock)
// Pin 6 (N/A)          →	  Not connected       (Nonfunctional)
// ======= Flow Sensor 2 wiring =======
// SLF3S-0600F Liquid Flow Sensor pin out left to right when looking at face with pins visible (1-6)
// Pin 1 (IRQn)         →	  Arduino pin 13      (Optional interrupt / address-change pin)
// Pin 2 (SDA)          →	  Arduino pin SDA     (I²C data (bidirectional)
// Pin 3 (VDD	Supply)   →	  Arduino 3.3 V       (VDD	Supply)
// Pin 4 (GND)          →	  Arduino GND         (Ground)
// Pin 5 (SCL)          →	  Arduino pin SCL     (I²C clock)
// Pin 6 (N/A)          →	  Not connected       (Nonfunctional)
// ---------------------------------------------------------------------------




// ========================= FLow Sensor Globals =========================
#include "sensirion-lf.h"   // flow sensor library (SLF3X)
#include "Wire.h"
#define MULTIPLEX_ADDR 0x70   // address for multiplexer
#define SENSOR_ADDR 0x08      // I2C address for SLF3x sensors

unsigned long lastFlowRead = 0;
const unsigned long flowInterval = 100;   // default = 100 ms
float current_flow = 0.0;
float current_temp = 0.0;

// Scale factors from SLF3S-0600F datasheet:
const float flowScaleFactor = 10.0;  // Flow Scale Factor: 10 (for ul/min)
const float tempScaleFactor = 200.0;   // Temperature Scale Factor: 200 (for degC)
const float flowSensitivity = 50.3; // calculated sensitivity for flow sensor from scale calibration

unsigned long now = 0;
float flow = 0.0;
int activeChannels = 0;
uint8_t status = 0;

uint8_t flowChannels[8];
uint8_t numFlowChannels = 0;

// const int FILTER_WINDOW_SIZE = 5;
// float flowBuffer[FILTER_WINDOW_SIZE] = {0};
// int filterIndex = 0;
// bool bufferFilled = false;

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
bool direction = HIGH;
float bpm = 30;   // initial default bpm
float updatedBPM = 30;
int speed = 100;   // microseconds for 1 motor step
float speed_mm_s = 0.0;
int steps_in_mm = 1600;   // number of steps per mm
int steps_to_move = steps_in_mm / 4; // default 0.25 mm pulse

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

// ---------------------------------------------------------------------------



// ========================= SETUP =========================
void setup() {
  // Stepper motor setup
  pinMode(stp, OUTPUT);
  pinMode(dir, OUTPUT);
  pinMode(EN, OUTPUT);
  resetBEDPins();
  Serial.begin(9600);   // Keep 9600 to match the existing GUI

  Wire.begin();

  initializePressureSensor(); // Pressure sensor setup

  initializeFlowSensors(); // initialize flow sensors

  // initPHSensor(); // pH sensor initialization
}


// ---------------------------------------------------------------------------



// ========================= LOOP =========================
void loop() {
  // Periodic sensor readings
  pressureTiming();  // reads and prints pressure every 'pressinterval'
  // readpH();               // reads and prints pH 
  flowTiming();  // reads and prints flow every 'flowInterval'


  // Handle serial commands for motor and calibration
  if (Serial.available()) {
    user_input = Serial.read();
    digitalWrite(EN, LOW);
    switch (user_input) {
      case 'C': pulseStep(); break;
      case 'F': continuousMove = true; digitalWrite(dir, HIGH); break;
      case 'B': continuousMove = true; digitalWrite(dir, LOW); break;
      case 'S': stopMotion = true; continuousMove = false; break;
      case 'D': pulseDistance(Serial.parseFloat()); break;
      case 'H': bpmStep(Serial.parseFloat()); break;
      // case 'Z': calibratePH(); break;
      // case 'P': pH_interface(); break;      /// This to interact with the pH sensor within the Arduino IDE
    }
  }

  // Handle continuous motion
  if (continuousMove) stepMotor();
  if (stopMotion) {
    digitalWrite(EN, HIGH);
    stopMotion = false;
  }
}

// ---------------------------------------------------------------------------



// ===================== Pressure Sensor Functions =====================

void initializePressureSensor() {
  pressureSensor1.begin(A0, A1);
  pressureSensor1.set_gain(128);
  pressureSensor2.begin(A3, A4);
  pressureSensor2.set_gain(128);
  delay(500);
  Serial.println("Set pressure to 0 and push 'Pulse'");
  while (Serial.available() == 0);
  Serial.read();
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
  digitalWrite(dir, HIGH);
  digitalWrite(EN, HIGH);
}

void pulseStep() {
  direction = HIGH;
  stopMotion = false;
  while (!stopMotion) {
    digitalWrite(dir, direction);
    for (x = 0; x < steps_to_move; x++) {
      stepMotor();
      if (Serial.available()) {
        char checkInput = Serial.read();
        if (checkInput == 'S') { stopMotion = true; return; }
        else if (checkInput == 'D') { float distance = Serial.parseFloat(); pulseDistance(distance); }
        else if (checkInput == 'H') { float newBpm = Serial.parseFloat(); bpmStep(newBpm); }
      }
      pressureTiming();
      flowTiming();
    }
    direction = (direction == LOW) ? HIGH : LOW;
  }
}

void stepMotor() {
  digitalWrite(stp, HIGH);
  delayMicroseconds(speed);
  digitalWrite(stp, LOW);
  delayMicroseconds(speed);
}

void pulseDistance(float distance_mm) {
  steps_to_move = distance_mm * steps_in_mm;
  Serial.print("Pulse width set to ");
  Serial.print(distance_mm);
  Serial.println(" mm");
  bpmStep(updatedBPM);
}

void bpmStep(float bpm) {
  updatedBPM = bpm;
  float micro_to_min = 60000000.0;
  speed = micro_to_min / (2 * steps_to_move * 2 * updatedBPM);
  speed_mm_s = (1000000.0 / (speed * 2) / steps_in_mm);
  Serial.print("Speed set to ");
  Serial.print(speed_mm_s);
  Serial.println(" mm/s");
  Serial.print("BPM: ");
  Serial.println(updatedBPM);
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
  Serial.println("Flow: TCA9548A reset (all channels off).");

  numFlowChannels = 0;

  // Change this list if your sensors are not on 0 and 1
  for (uint8_t ch = 0; ch < 8; ++ch) {
    I2CSelect(ch);
    delay(5);

    Serial.print("Flow: checking mux channel ");
    Serial.println(ch);

    // Optional: soft reset via general call, can also be removed if sketch hangs
    Wire.beginTransmission(0x00);   // general call
    Wire.write(0x06);               // soft reset
    Wire.endTransmission();
    delay(50);

    // Start continuous measurement on this channel
    Wire.beginTransmission(SENSOR_ADDR);
    Wire.write(0x36);
    Wire.write(0x08);
    status = Wire.endTransmission();  // 0 = success
    Serial.print("  endTransmission status = ");
    Serial.println(status);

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


void readFlow() {
  if (numFlowChannels == 0) return;

  for (uint8_t i = 0; i < numFlowChannels; i++) {
    uint8_t ch = flowChannels[i];
    I2CSelect(ch);
    delay(2);

    // SLF3S-0600F: Flow + CRC + Temp + CRC = 6 bytes
    Wire.requestFrom(SENSOR_ADDR, 6);

    if (Wire.available() < 6) {
      Serial.print("Flow: channel ");
      Serial.print(ch);
      Serial.println(" not enough bytes.");
      // flush any leftover bytes
      while (Wire.available()) Wire.read();
      continue;
    }

    int16_t raw_flow = (Wire.read() << 8) | Wire.read();
    uint8_t flow_crc = Wire.read();   // discard or implement CRC check

    int16_t raw_temp = (Wire.read() << 8) | Wire.read();
    uint8_t temp_crc = Wire.read();   // discard or implement CRC check

    current_flow = (float)raw_flow / flowScaleFactor;
    current_temp = (float)raw_temp / tempScaleFactor;

    Serial.print("Flow");
    Serial.print(i + 1);
    Serial.print(":");
    Serial.println(current_flow, 3);

    Serial.print("Temperature");
    Serial.print(i + 1);
    Serial.print(":");
    Serial.println(current_temp, 3);
  }
}




//// code for moving average filter if wanted in arduino

      // rawFlow = SLF3X.getFlow();
      // flowBuffer[filterIndex] = rawFlow;
 
    // else {
    //   flowBuffer[filterIndex] = flowBuffer[(filterIndex - 1 + FILTER_WINDOW_SIZE) % FILTER_WINDOW_SIZE];
    // }

    // int validSize = (bufferFilled || filterIndex > 0) ? (bufferFilled ? FILTER_WINDOW_SIZE : filterIndex) : 1;
    // float medianFlowBuffer[FILTER_WINDOW_SIZE];
    // memcpy(medianFlowBuffer, flowBuffer, sizeof(float) * validSize);
    // float medianFlow = median(medianFlowBuffer, validSize);
    // flow = movingAverage(medianFlowBuffer, validSize);


// Wrapper to run flow timing inside main loop
void flowTiming() {
  now = millis();
  if (now - lastFlowRead >= flowInterval) {
    readFlow();
    lastFlowRead = now;
  }
}

// const int FILTER_WINDOW_SIZE = 5;
// float flowBuffer[FILTER_WINDOW_SIZE] = {0};
// int filterIndex = 0;
// bool bufferFilled = false;

// float median(float* arr, int size) {
//   if (size <= 0) return 0.0;  // Safety check
//
//   float sorted[size];
//   memcpy(sorted, arr, sizeof(float) * size);
//   for (int i = 0; i < size - 1; i++) {
//     for (int j = i + 1; j < size; j++) {
//       if (sorted[j] < sorted[i]) {
//         float temp = sorted[i];
//         sorted[i] = sorted[j];
//         sorted[j] = temp;
//       }
//     }
//   }
//
//   if (size % 2 == 0)
//     return (sorted[size / 2 - 1] + sorted[size / 2]) / 2.0;
//   else
//     return sorted[size / 2];
// }
//
// float movingAverage(float* arr, int size) {
//   if (size <= 0) return 0.0;  // Safety check
//
//   float sum = 0.0;
//   for (int i = 0; i < size; i++) {
//     sum += arr[i];
//   }
//   return sum / size;
// }


// ===================== pH Sensor Functions =====================

// void initPHSensor() {
//   // Initialize hardware serial port for pH: RX1=pin19 (sensor TX), TX1=pin18 (sensor RX)
//   Serial1.begin(9600);  // EZO pH circuit on Mega Serial1
//   delay(100);
//   ph.send_cmd_no_resp("c,0");    //send the command to turn off continuous mode
//   delay(100);
//   ph.send_cmd_no_resp("*ok,0");             //send the command to turn off the *ok response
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
// //                                                      //answer to a float which can be retrieved with get_reading()
// //                                                      //it returns a bool indicating if the reading was obtained successfully
//       Serial.print(ph.get_name());                  //prints the module's name
//       Serial.print(": ");
//       Serial.println(ph.get_reading());             //prints the reading we obtained
//     } 
//     else {
//       //Serial.println("Error reading pH");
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
//
// // ------------------ pH Sensor Interaction within the Arduino IDE ------------------
//
// const uint8_t bufferlen = 32;                         //total buffer size for the response_data array
// char response_data[bufferlen];                        //character array to hold the response data from modules
// String inputstring = "";                              //a string to hold incoming data from the PC
//
//
// void pH_interface() {                               /// This to interact with the pH sensor within the Arduino IDE
//     Serial.read();
//     while (Serial.available() == 0);
//     if (Serial.available() > 0) {                       //if we get data from the computer
//       inputstring = Serial.readStringUntil(13);         //receive it until the carraige return delimiter
//    
//       if (inputstring != "") {                          //if we have a command for the modules
//         ph.send_cmd(inputstring, response_data, bufferlen); // send it to the module of the port we opened
//         Serial.print("Response: ");
//         Serial.println(response_data);                  //print the modules response
//         response_data[0] = 0;                           //clear the modules response
//       } 
//     }
// }
