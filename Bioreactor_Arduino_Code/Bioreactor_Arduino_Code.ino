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


// ========================= FLow Sensor Setup =========================
#include <Arduino.h>
#include <Wire.h>
#include <SensirionI2cSf06Lf.h>

#define IRQN_PIN_SENSOR_1 19      // IRQn pin for sensor 1
#define IRQN_PIN_SENSOR_2 13      // IRQn pin for sensor 2

// I2C Address changes for 2 flow sensors
#define FLOW1_I2C_ADDR   0x0A
#define FLOW2_I2C_ADDR   0x0B

#define DEFAULT_SLF3X_ADDR 0x08   // default flow sensor I2C address

SensirionI2cSf06Lf flow1;
SensirionI2cSf06Lf flow2;

static int16_t error1 = NO_ERROR;
static int16_t error2 = NO_ERROR;
static char errorMessage1[64];
static char errorMessage2[64];

unsigned long lastFlowRead = 0;
const unsigned long flowInterval = 100;   // default = 100 ms
unsigned long experimentStart;
bool sensorStreaming = true;
const float flowSensitivity = 50.3; // calculated sensitivity for flow sensor from scale calibration

unsigned long now = 0;
unsigned long elapsed = 0;
float flow = 0.0;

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
int speed = 100;   // microseconds for 1 motor step
float speed_mm_s = 0.0;
int steps_in_mm = 1600;   // number of steps per mm
int steps_to_move = steps_in_mm / 4; // default 0.25 mm pulse

// ========================= Pressure Sensor Setup =========================
#include "HX711.h"
HX711 pressureSensor1;
HX711 pressureSensor2;
const float excitationVoltage = 3.3;
const float pressureSensitivity1 = 0.197;    
const float pressureSensitivity2 = 0.197;    // Sensor sensitivity in mV/psi per Volt excitation (datasheet = 0.2584)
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

  initializePressureSensor(); // Pressure sensor setup

  initializeFlowSensors(); // initialize flow sensors
  experimentStart = millis();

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

// ============================= FUNCTIONS =============================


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
  pressureSensor2.tare(20);
  offset2 = (float)pressureSensor2.get_offset();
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
    float pressurePsi = (voltage * 1000) / (pressureSensitivity1 * excitationVoltage);
    float pressuremmHg = pressurePsi * 51.7149;
    Serial.print("Pressure1:");
    Serial.println(pressuremmHg);
  }
  if (pressureSensor2.is_ready()) {
    long rawData2 = pressureSensor2.read() - offset2;
    float voltage2 = (rawData2 * excitationVoltage) / (16777216.0 * 128);
    float pressurePsi2 = (voltage2 * 1000) / (pressureSensitivity2 * excitationVoltage);
    float pressuremmHg2 = pressurePsi2 * 51.7149;
    Serial.print("Pressure2:");
    Serial.println(pressuremmHg2);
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
  bpmStep(bpm);
}

void bpmStep(float bpm) {
  float micro_to_min = 60000000.0;
  speed = micro_to_min / (2 * steps_to_move * 2 * bpm);
  speed_mm_s = (1000000.0 / (speed * 2) / steps_in_mm);
  Serial.print("Speed set to ");
  Serial.print(speed_mm_s);
  Serial.println(" mm/s");
  Serial.print("BPM: ");
  Serial.println(bpm);
}

// ===================== Flow Sensor Functions =====================

void sf06SoftReset() {
    Wire.beginTransmission(0x00);  // General call
    Wire.write(0x06);              // Soft reset command
    Wire.endTransmission();
}

int16_t changeFlowSensorAddress(TwoWire& wire, uint8_t newI2cAddress, uint8_t sensorIrqPin) {
    uint8_t communication_buffer[5] = {0};
    uint8_t* buffer_ptr = communication_buffer;

    int16_t localError = NO_ERROR;

    SensirionI2CTxFrame txFrame =
        SensirionI2CTxFrame::createWithUInt16Command(
            0x3661, buffer_ptr, sizeof(communication_buffer));

    txFrame.addUInt16(newI2cAddress);

    localError = SensirionI2CCommunication::sendFrame(
        DEFAULT_SLF3X_ADDR, txFrame, wire);

    if (localError != NO_ERROR) {
        char msg[64];
        Serial.println("Error sending address change command");
        errorToString(localError, msg, sizeof(msg));
        Serial.println(msg);
        // Address change may still succeed despite this error.
    }

    // IRQn confirm pulse
    pinMode(sensorIrqPin, OUTPUT);
    digitalWrite(sensorIrqPin, HIGH);
    delayMicroseconds(500);
    digitalWrite(sensorIrqPin, LOW);

    pinMode(sensorIrqPin, INPUT);
    delayMicroseconds(2000);

    int confirmation = digitalRead(sensorIrqPin);
    if (confirmation != HIGH) {
        Serial.println("Did not see confirmation pulse on IRQ pin");
        return -1;
    }

    delayMicroseconds(300);
    pinMode(sensorIrqPin, INPUT);

    Serial.print("Sensor address changed to 0x");
    if (newI2cAddress < 0x10) Serial.print("0");
    Serial.println(newI2cAddress, HEX);

    return NO_ERROR;
}

void initializeFlowSensors() {
    Wire.begin();

    sf06SoftReset();
    delay(25);

    // Use local error here so error1/error2 are only for measurement / start
    int16_t addrErr;

    addrErr = changeFlowSensorAddress(Wire, FLOW1_I2C_ADDR, IRQN_PIN_SENSOR_1);
    if (addrErr != NO_ERROR) {
        Serial.println("Address change for sensor 1 failed");
    }

    addrErr = changeFlowSensorAddress(Wire, FLOW2_I2C_ADDR, IRQN_PIN_SENSOR_2);
    if (addrErr != NO_ERROR) {
        Serial.println("Address change for sensor 2 failed");
    }

    Serial.println("Initializing flow sensor 1");
    flow1.begin(Wire, FLOW1_I2C_ADDR);
    error1 = flow1.startH2oContinuousMeasurement();
    if (error1 != NO_ERROR) {
        Serial.print("Error starting continuous measurement on sensor 1: ");
        errorToString(error1, errorMessage1, sizeof(errorMessage1));
        Serial.println(errorMessage1);
    }

    Serial.println("Initializing flow sensor 2");
    flow2.begin(Wire, FLOW2_I2C_ADDR);
    error2 = flow2.startH2oContinuousMeasurement();
    if (error2 != NO_ERROR) {
        Serial.print("Error starting continuous measurement on sensor 2: ");
        errorToString(error2, errorMessage2, sizeof(errorMessage2));
        Serial.println(errorMessage2);
    }
}


void readFlow() {
    float flow1Value = 0.0f, flow2Value = 0.0f;
    float temp1 = 0.0f, temp2 = 0.0f;
    uint16_t flags1 = 0u, flags2 = 0u;

    // Sensor 1
    error1 = flow1.readMeasurementData(INV_FLOW_SCALE_FACTORS_SLF3S_0600F,
                                       flow1Value, temp1, flags1);
    if (error1 != NO_ERROR) {
        Serial.print("Error reading sensor 1: ");
        errorToString(error1, errorMessage1, sizeof(errorMessage1));
        Serial.println(errorMessage1);
    }

    // Sensor 2
    error2 = flow2.readMeasurementData(INV_FLOW_SCALE_FACTORS_SLF3S_0600F,
                                       flow2Value, temp2, flags2);
    if (error2 != NO_ERROR) {
        Serial.print("Error reading sensor 2: ");
        errorToString(error2, errorMessage2, sizeof(errorMessage2));
        Serial.println(errorMessage2);
    }

    // Only print good values; can relax this if want partial prints
    if (error1 == NO_ERROR) {
        Serial.print("Flow1: ");
        Serial.println(flow1Value, 3);
        Serial.print("Temperature1: ");
        Serial.println(temp1);
    }

    if (error2 == NO_ERROR) {
        Serial.print("Flow2: ");
        Serial.println(flow2Value, 3);
        // Serial.print("Temperature2: ");
        // Serial.println(temp2);
    }
}

// Wrapper to run flow timing inside main loop
void flowTiming() {
  now = millis();
  if (now - lastFlowRead >= flowInterval) {
    readFlow();
    lastFlowRead = now;
  }
}

// // const int FILTER_WINDOW_SIZE = 5;
// // float flowBuffer[FILTER_WINDOW_SIZE] = {0};
// // int filterIndex = 0;
// // bool bufferFilled = false;

// // float median(float* arr, int size) {
// //   if (size <= 0) return 0.0;  // Safety check
// //
// //   float sorted[size];
// //   memcpy(sorted, arr, sizeof(float) * size);
// //   for (int i = 0; i < size - 1; i++) {
// //     for (int j = i + 1; j < size; j++) {
// //       if (sorted[j] < sorted[i]) {
// //         float temp = sorted[i];
// //         sorted[i] = sorted[j];
// //         sorted[j] = temp;
// //       }
// //     }
// //   }
// //
// //   if (size % 2 == 0)
// //     return (sorted[size / 2 - 1] + sorted[size / 2]) / 2.0;
// //   else
// //     return sorted[size / 2];
// // }
// //
// // float movingAverage(float* arr, int size) {
// //   if (size <= 0) return 0.0;  // Safety check
// //
// //   float sum = 0.0;
// //   for (int i = 0; i < size; i++) {
// //     sum += arr[i];
// //   }
// //   return sum / size;
// // }

// void readFlow() {
//   elapsed = now - experimentStart;

//   if (SLF3X.readSample() == 0) {
//     flow = SLF3X.getFlow();
//     // rawFlow = SLF3X.getFlow();
//     // flowBuffer[filterIndex] = rawFlow;
//   } 
//   // else {
//   //   flowBuffer[filterIndex] = flowBuffer[(filterIndex - 1 + FILTER_WINDOW_SIZE) % FILTER_WINDOW_SIZE];
//   // }

//   // int validSize = (bufferFilled || filterIndex > 0) ? (bufferFilled ? FILTER_WINDOW_SIZE : filterIndex) : 1;
//   // float medianFlowBuffer[FILTER_WINDOW_SIZE];
//   // memcpy(medianFlowBuffer, flowBuffer, sizeof(float) * validSize);
//   // float medianFlow = median(medianFlowBuffer, validSize);
//   // flow = movingAverage(medianFlowBuffer, validSize);

//   Serial.print("Flow:");
//   Serial.println(flow * flowSensitivity, 3);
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






