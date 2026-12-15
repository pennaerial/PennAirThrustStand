
#include <HX711_ADC.h>
#include <ESP32Servo.h>
#include <ArduinoBLE.h>
#include <algorithm>
#include <math.h>

// ========================================================
// BLE UART SERVICE (Nordic UART Service UUIDs)
// ========================================================

BLEService uartService("6E400001-B5B3-F393-E0A9-E50E24DCCA9E");
// TX: Arduino -> Web app (notify)
BLECharacteristic txChar("6E400003-B5B3-F393-E0A9-E50E24DCCA9E",
                         BLERead | BLENotify, 128);
// RX: Web app -> Arduino (write)
BLECharacteristic rxChar("6E400002-B5B3-F393-E0A9-E50E24DCCA9E",
                         BLEWrite | BLEWriteWithoutResponse, 64);
// Internal BLE receive buffer - accumulates incoming bytes
String bleRxBuffer = "";

// ========================================================
// PINS
// ========================================================

const int HX711_DOUT  = 6;
const int HX711_SCK   = 7;
const int ESC_PIN     = 10;
const int VOLTAGE_PIN = 13; // formerly A2 on MKR 1010
// 12/10: current sensor rewired from A5 (GPIO12, ADC2) to A1 (GPIO2, ADC1).
// Use the A1 name so it is correct in either Nano ESP32 pin-numbering mode.
// The old STAND_DIAGNOSTIC_PIN (2) was this same pin and was floating, so the
// stand_voltage screen has been removed.
const int CURRENT_PIN = 2;

HX711_ADC LoadCell(HX711_DOUT, HX711_SCK);
Servo esc;

// ========================================================
// CALIBRATION VALUES
// ========================================================

float LOAD_SCALE      = 394.05;
float VOLTAGE_SCALE   = 14.2375;
float VOLTAGE_OFFSET  = 10.8410;
// Current: I = CURRENT_GAIN_A_PER_V * (pinV - CURRENT_ZERO_V)
// pinV is in volts from analogReadMilliVolts() (factory-calibrated).
// STARTER VALUES ONLY: replace the gain after one calibration run against the
// multimeter (menu 1 -> C lets you type it in without reflashing).
// The zero is re-measured automatically with the motor stopped (menu 1 -> Z,
// and at the start of every programmed mission).
float CURRENT_GAIN_A_PER_V = 112.0f;   // starter, from old voltmeter: ~8.9 mV/A with 50% divider
float CURRENT_ZERO_V       = 0.0f;     // overwritten by auto-zero
const float CURRENT_CLIP_V = 3.05f;    // 11 dB range tops out near 3.1 V

// ========================================================
// STATE OF CHARGE (SOC) COULOMB COUNTING VARIABLES
// ========================================================
float batteryCapacity_mAh = 2200.0;
float mAhConsumed         = 0.0;
float currentSOC          = 100.0;
unsigned long lastSOCUpdate = 0;

// ========================================================
// SYSTEM SETTINGS
// ========================================================

// FIX: this line used '#' as a comment, which is a compile error in C++.
const float ADC_REF  = 3.3; // could possibly be 5V (datasheet unclear)
const int   ADC_RES  = 1023;
const int   NUM_SAMPLES = 50;

// ========================================================
// LOGGING
// ========================================================

bool logging = false;
bool closingLog = false; // finish delivering captured rows before the CSV footer
unsigned long lastLog  = 0;
unsigned long startTime = 0;
const unsigned long LOG_INTERVAL = 200;
const char CSV_HEADER[] =
  "time,thrust,voltage,current,power,throttle,soc,stand_voltage,current_sense_V,current_status,current_20pct_A";

// ========================================================
// ESC
// ========================================================

const int ESC_MIN = 1000;
const int ESC_MAX = 2000;

float throttlePercent = 0.0;
bool  motorRunning    = false;
bool  inMission       = false;

// FIX: set when 'x' is pressed while the sketch is waiting for input, so a
// half-entered command is cancelled instead of continuing to prompt/start.
bool inputAborted = false;

// ========================================================
// MISSION
// ========================================================

const int MAX_STEPS = 20;
float         missionThrottles[MAX_STEPS];
unsigned long missionDurations[MAX_STEPS];
int           totalMissionSteps = 0;
int           currentStep       = 0;
unsigned long stepStartTime     = 0;
unsigned long currentStepDuration = 0;

// The fitted model uses the same 10-bit ADC conversion as the original CSVs.
const float MISSION_VOLTAGE_SCALE = 14.2375f;
const float OFFSET_PER_REFERENCE_VOLT = 28.3342f;
// The floating diagnostic input is logged at twice its indicated ADC voltage,
// matching the empirical 2 V screen used on the earlier runs.
const float CURRENT_BAND_WIDTH_A = 2.0f;
const unsigned long REFERENCE_MS = 3000;
const unsigned long SETTLE_MS = 600;
const int MAX_REFERENCE_SAMPLES = (REFERENCE_MS - SETTLE_MS) / LOG_INTERVAL;
bool addReferenceHold = false;       // part of the stored plan
bool collectingReference = false;   // fresh state for every run
bool missionVoltageReady = false;
float missionCurrentOffsetA = NAN;   // set once from the median screened pin voltage
float measuredCurrent20 = NAN;
float stableCurrentPinMinV, stableCurrentPinMaxV;
int stableCurrentCount = 0;
float missionOffset = 0;
float referenceSamples[MAX_REFERENCE_SAMPLES];
int referenceCount = 0;
float currentReferencePinV[MAX_REFERENCE_SAMPLES];
int currentReferenceCount = 0;

struct TelemetrySample {
  unsigned long elapsedMs, integrationMs;
  float thrust, adcVoltage, adcCurrent, throttle, standVoltage;
  bool publish, inCurrentWindow;
};
// Hold the opening rows until the run offset is known. Drain in timestamp order.
const int QUEUE_SIZE = REFERENCE_MS / LOG_INTERVAL + 2;
TelemetrySample pendingRows[QUEUE_SIZE];
int queueHead = 0;
int queueCount = 0;

// ========================================================
// FORWARD DECLARATIONS
// ========================================================

void emergencyStop();
void printMenu();
void sendTelemetry(const TelemetrySample& sample, float current, const char* status);
void sendNextRow();

// ========================================================
// BLE OUTPUT HELPERS
// ========================================================

void bleSend(const String& s) {
  if (!BLE.connected()) return;
  int len = s.length();
  int offset = 0;
  const int CHUNK = 20; // default ATT MTU (23) leaves 20 bytes of payload
  while (offset < len) {
    int remaining = len - offset;
    int chunkLen = (remaining < CHUNK) ? remaining : CHUNK;
    txChar.writeValue((const uint8_t*)(s.c_str() + offset), chunkLen);
    offset += chunkLen;
    // FIX: let the BLE stack flush each notification before queueing the
    // next one; back-to-back writes can drop chunks, which showed up as
    // garbled/missing lines in the web terminal.
    BLE.poll();
    delay(4);
  }
}

void blePrint(const String& s) {
  Serial.print(s);
  bleSend(s);
}

void blePrint(float v, int digits) {
  String s = String(v, digits);
  Serial.print(s);
  bleSend(s);
}

void blePrint(int v) {
  String s = String(v);
  Serial.print(s);
  bleSend(s);
}

void blePrint(char c) {
  Serial.print(c);
  bleSend(String(c));
}

void blePrintln(const String& s = "") {
  blePrint(s + "\n");
}

void blePrintln(float v, int digits) {
  blePrint(v, digits);
  blePrint("\n");
}

void blePrintln(int v) {
  blePrint(v);
  blePrint("\n");
}

// ========================================================
// BLE INPUT HELPERS
// ========================================================

void pollBLE() {
  BLE.poll();
  if (rxChar.written()) {
    int len = rxChar.valueLength();
    const uint8_t* data = rxChar.value();
    for (int i = 0; i < len; i++) {
      bleRxBuffer += (char)data[i];
    }
  }
}

bool inputAvailable() {
  pollBLE();
  return (Serial.available() > 0) || (bleRxBuffer.length() > 0);
}

char inputRead() {
  if (Serial.available() > 0) return (char)Serial.read();
  if (bleRxBuffer.length() > 0) {
    char c = bleRxBuffer[0];
    bleRxBuffer.remove(0, 1);
    return c;
  }
  return 0;
}

// ========================================================
// SMART, NON-BLOCKING SERIAL/BLE HELPERS
// ========================================================

void clearSerialBuffer() {
  delay(30);
  while (Serial.available() > 0) Serial.read();
  bleRxBuffer = "";
}

char waitForChar() {
  while (true) {
    LoadCell.update();
    pollBLE();

    if (inputAvailable()) {
      char c = inputRead();
      if (c == 'x' || c == 'X') {
        emergencyStop();
        inputAborted = true;
        return 'x';
      }
      if (c == '\n' || c == '\r') continue;

      clearSerialBuffer();
      return c;
    }
  }
}

float waitForFloat() {
  String inputString = "";
  while (true) {
    LoadCell.update();
    pollBLE();

    if (inputAvailable()) {
      char c = inputRead();
      if (c == 'x' || c == 'X') {
        emergencyStop();
        inputAborted = true;
        return 0.0;
      }
      if (c == '\n' || c == '\r') {
        if (inputString.length() > 0) {
          float val = inputString.toFloat();
          clearSerialBuffer();
          return val;
        }
      } else if (isDigit(c) || c == '.' || c == '-') {
        inputString += c;
      }
    }
  }
}

// ========================================================
// MOTOR & SENSOR FUNCTIONS
// ========================================================

void updateESC() {
  throttlePercent = constrain(throttlePercent, 0.0, 100.0);
  int signal = ESC_MIN;
  if (throttlePercent > 0.0) {
    signal = map((int)throttlePercent, 0, 100, ESC_MIN, ESC_MAX);
  }
  esc.writeMicroseconds(signal);
}

void emergencyStop() {
  throttlePercent = 0;
  updateESC();
  motorRunning = false;
  if (collectingReference) {
    queueCount = 0;
    blePrintln("20% hold interrupted. Opening samples discarded.");
  } else {
    while (queueCount) sendNextRow();
  }
  collectingReference = false;
  missionVoltageReady = false;
  missionCurrentOffsetA = NAN;
  measuredCurrent20 = NAN;
  closingLog   = false;
  inMission    = false;
  logging      = false;
  blePrintln("\n*** EMERGENCY STOP TRIGGERED! MOTOR STOPPED ***");
}

float readSenseAdc(int pin) {
  long sum = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) sum += analogRead(pin);
  return (sum / (float)NUM_SAMPLES) * ADC_REF / ADC_RES;
}

// Current pin: average factory-calibrated millivolts (ADC1, no BLE/WiFi clash).
float readCurrentPinV() {
  long sum = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) sum += analogReadMilliVolts(CURRENT_PIN);
  return (sum / (float)NUM_SAMPLES) / 1000.0f;
}

// Average the current pin for ~0.5 s with the motor stopped and use it as zero.
void zeroCurrentSensor() {
  float sum = 0; int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 500) { sum += readCurrentPinV(); ++n; LoadCell.update(); }
  CURRENT_ZERO_V = sum / n;
  blePrint("Current zero set to ");
  blePrint(CURRENT_ZERO_V, 4);
  blePrintln(" V (motor stopped).");
}

float readVoltage() {
  return readSenseAdc(VOLTAGE_PIN) * VOLTAGE_SCALE + VOLTAGE_OFFSET;
}

bool passesCurrentScreen(float pinV) {
  // Only reject readings at the top of the ADC range (clipped).
  return pinV < CURRENT_CLIP_V;
}

float calibratedCurrent(float pinV) {
  return CURRENT_GAIN_A_PER_V * (pinV - CURRENT_ZERO_V);
}

void updateSOC(float currentA, unsigned long durationMs) {
  // A blocking menu can span many missed samples; do not charge that gap at
  // the first current measured on return.
  if (!isfinite(currentA) || durationMs >= 2 * LOG_INTERVAL) return;
  mAhConsumed += currentA * (durationMs / 3600.0f);
  currentSOC = constrain(100.0f * (1.0f - mAhConsumed / batteryCapacity_mAh), 0.0f, 100.0f);
}

void printMenu() {
  blePrintln("\n--- MAIN MENU ---");
  blePrintln(" x = EMERGENCY STOP");
  blePrintln(" 1 = Calibration Menu");
  blePrintln(" 2 = Run Single Motor Command");
  blePrintln(" 3 = Program Mission Sequence");
  blePrintln(" 4 = Run Programmed Mission");
  blePrintln(" s = Start manual logging");
  blePrintln(" e = Stop manual logging");
}

// ========================================================
// CALIBRATION ROUTINES
// ========================================================

void calibrateMenu() {
  blePrintln("\n--- CALIBRATION MENU ---");
  blePrintln(" L = Load Cell");
  blePrintln(" V = Voltage");
  blePrintln(" C = Current gain (show / set)");
  blePrintln(" Z = Zero current sensor (motor stopped, battery connected)");
  blePrintln(" B = Battery Pack Capacity & SOC Setup");
  blePrintln(" E = ESC Limits");
  blePrintln(" O = Return to Main Menu");

  char choice = waitForChar();
  if (choice == 'L' || choice == 'l') {
    blePrintln("\n[LOAD CELL] Ensure tray is empty. Send 't' to tare.");
    while (waitForChar() != 't') {
      blePrintln("Invalid key. Send 't' to tare.");
    }

    blePrint("Taring...");
    LoadCell.tareNoDelay();
    while (!LoadCell.getTareStatus()) LoadCell.update();
    blePrintln(" Complete.");
    blePrintln("\nSelect Method:\n1 = Manual input calibration factor\n2 = Calibrate with known weight");
    int sub = 0;
    while (sub != 1 && sub != 2) {
      sub = (int)waitForFloat();
      if (sub != 1 && sub != 2) blePrintln("Invalid. Enter 1 or 2:");
    }

    if (sub == 1) {
      blePrintln("Enter known Load Cal Factor:");
      LOAD_SCALE = waitForFloat();
      LoadCell.setCalFactor(LOAD_SCALE);
    } else {
      blePrintln("Place weight. Enter its mass in grams (include mount weight if applicable):");
      float known_mass = waitForFloat();
      unsigned long stab = millis();
      while (millis() - stab < 1000) LoadCell.update();
      LoadCell.refreshDataSet();
      LOAD_SCALE = LoadCell.getNewCalibration(known_mass);
      LoadCell.setCalFactor(LOAD_SCALE);
    }
    blePrint("Load Cell Calibration Factor set to: ");
    blePrintln(LOAD_SCALE, 2);
  }
  else if (choice == 'V' || choice == 'v') {
    blePrintln("\n[VOLTAGE] Select Method:\n1 = Manual scale factor input\n2 = Compute from multi-meter reading");
    int sub = (int)waitForFloat();
    if (sub == 1) {
      blePrintln("Enter VOLTAGE_SCALE:");
      VOLTAGE_SCALE = waitForFloat();
    } else {
      blePrintln("Enter the exact voltage measured by your multi-meter:");
      float actualV = waitForFloat();
      float rawV = readVoltage() / VOLTAGE_SCALE;
      VOLTAGE_SCALE = actualV / rawV;
    }
    blePrint("Voltage Scale set to: ");
    blePrintln(VOLTAGE_SCALE, 4);
  }
  else if (choice == 'C' || choice == 'c') {
    blePrint("Current gain (A/V): ");
    blePrintln(CURRENT_GAIN_A_PER_V, 4);
    blePrint("Current zero (V): ");
    blePrintln(CURRENT_ZERO_V, 4);
    blePrint("Pin now (V): ");
    blePrintln(readCurrentPinV(), 4);
    blePrintln("Enter a new gain in A/V, or 0 to keep it:");
    float g = waitForFloat();
    if (g > 0.0f) {
      CURRENT_GAIN_A_PER_V = g;
      blePrint("Current gain set to ");
      blePrintln(CURRENT_GAIN_A_PER_V, 4);
    }
  }
  else if (choice == 'Z' || choice == 'z') {
    zeroCurrentSensor();
  }
  else if (choice == 'B' || choice == 'b') {
    blePrintln("\n[BATTERY CONFIG] Enter Battery Capacity in mAh:");
    float inputCap = waitForFloat();
    if (inputCap > 0.0) {
      batteryCapacity_mAh = inputCap;
      blePrint("Capacity registered: ");
      blePrint((int)batteryCapacity_mAh);
      blePrintln(" mAh");
    }
    blePrintln("Reset remaining State of Charge (SOC) to 100%? (y/n)");
    char confirm = waitForChar();
    if (confirm == 'y' || confirm == 'Y') {
      mAhConsumed = 0.0;
      currentSOC  = 100.0;
      lastSOCUpdate = millis();
      blePrintln("Coulomb counter reset. Battery calibrated to 100% SOC.");
    }
  }
  else if (choice == 'E' || choice == 'e') {
    blePrintln("\n[ESC CAL] !!! REMOVE PROPELLER FOR SAFETY !!!\nSend 'y' to confirm and begin throttle range programming.");
    if (waitForChar() == 'y') {
      blePrintln("Setting high signal (MAX). PLUG IN BATTERY NOW. Wait for double beep, then send 'd'.");
      esc.writeMicroseconds(ESC_MAX);
      while (waitForChar() != 'd');
      esc.writeMicroseconds(ESC_MIN);
      blePrintln("Setting low signal (MIN). Wait for operational initialization tones. Done.");
    }
  }

  inputAborted = false;
  printMenu();
}

// ========================================================
// MISSION PROGRAMMING
// ========================================================

bool startsWithReferenceStep() {
  return totalMissionSteps > 0 && missionThrottles[0] == 20.0f &&
         missionDurations[0] >= REFERENCE_MS;
}

bool enterMissionSteps() {
  blePrintln("The opening 20% hold sets the voltage and current offsets for this run.");
  blePrintln("The current offset uses the median stable current-sense pin voltage from 0.6 to 3 s.");
  blePrintln("How many phases in this mission? (Max 20)");
  totalMissionSteps = (int)waitForFloat();
  if (inputAborted || totalMissionSteps <= 0) return false;
  if (totalMissionSteps > MAX_STEPS) totalMissionSteps = MAX_STEPS;
  for (int i = 0; i < totalMissionSteps; i++) {
    blePrint("Step ");
    blePrint(i + 1);
    blePrintln(" - Enter Throttle % (0-100):");
    missionThrottles[i] = waitForFloat();
    if (inputAborted) return false;

    blePrint("Step ");
    blePrint(i + 1);
    blePrintln(" - Enter Duration (seconds):");
    float durationMs = waitForFloat() * 1000.0f;
    if (inputAborted) return false;
    if (!(durationMs >= 0.0f && durationMs < 4294967296.0f)) {
      blePrintln("Invalid phase duration.");
      return false;
    }
    missionDurations[i] = (unsigned long)durationMs;
  }
  if (startsWithReferenceStep()) {
    blePrintln("Step 1 supplies the 20% hold at its programmed duration.");
  } else {
    blePrintln("Add a 3 s motor hold at 20% BEFORE step 1 to calibrate voltage and current? (y/n)");
    blePrintln("Choose n for manual voltage calibration and the fixed current zero.");
    char answer;
    do {
      answer = waitForChar();
      if (inputAborted) return false;
    } while (answer != 'y' && answer != 'Y' && answer != 'n' && answer != 'N');
    addReferenceHold = (answer == 'y' || answer == 'Y');
  }
  return true;
}

void programMission() {
  inputAborted = false;
  addReferenceHold = false;
  if (enterMissionSteps()) {
    blePrintln("Mission successfully stored.");
  } else {
    totalMissionSteps = 0;
    inputAborted = false;
    blePrintln("Mission entry cancelled.");
  }
  printMenu();
}

// ========================================================
// MOTOR RUN TRIGGER
// ========================================================

void triggerMotorRun(float throttle, unsigned long durationMs, bool isMissionRun) {
  throttlePercent   = throttle;
  currentStepDuration = durationMs;
  motorRunning      = true;
  inMission         = isMissionRun;
  bool referenceOnly = isMissionRun && currentStep < 0;
  if (!logging && !referenceOnly) {
    logging   = true;
    blePrintln(CSV_HEADER);
    startTime = millis();
  }
  updateESC();
  stepStartTime = millis();
  lastLog = stepStartTime - LOG_INTERVAL;
}

void startProgrammedMission() {
  queueHead = queueCount = referenceCount = 0;
  currentReferenceCount = 0;
  missionCurrentOffsetA = NAN;
  measuredCurrent20 = NAN;
  stableCurrentCount = 0;
  missionVoltageReady = false;
  collectingReference = addReferenceHold || startsWithReferenceStep();
  if (collectingReference) {
    blePrintln("Using the first 3 s at 20% to calibrate voltage and current.");
  } else {
    blePrintln("Using manual voltage calibration and the fixed current zero.");
  }
  zeroCurrentSensor();   // motor is still stopped here
  currentStep = addReferenceHold ? -1 : 0;
  if (addReferenceHold) triggerMotorRun(20.0f, REFERENCE_MS, true);
  else triggerMotorRun(missionThrottles[0], missionDurations[0], true);
}

float referenceMedian(float samples[], int count) {
  if (count < 3) return NAN;
  std::sort(samples, samples + count);
  return 0.5f * (samples[(count - 1) / 2] + samples[count / 2]);
}

void finishMissionReference() {
  collectingReference = false;
  missionOffset = OFFSET_PER_REFERENCE_VOLT * referenceMedian(referenceSamples, referenceCount);
  missionVoltageReady = isfinite(missionOffset);
  // Find the unique largest group whose full span is at most 2 A.
  std::sort(currentReferencePinV, currentReferencePinV + currentReferenceCount);
  int first = 0, bestFirst = 0, bestCount = 0;
  bool tied = false;
  for (int last = 0; last < currentReferenceCount; ++last) {
    while (CURRENT_GAIN_A_PER_V * (currentReferencePinV[last] - currentReferencePinV[first]) > CURRENT_BAND_WIDTH_A)
      ++first;
    int count = last - first + 1;
    if (count > bestCount) {
      bestFirst = first;
      bestCount = count;
      tied = false;
    } else if (count == bestCount) {
      tied = true;
    }
  }
  if (tied || bestCount < 3 || 2 * bestCount <= currentReferenceCount) return;
  const float* group = currentReferencePinV + bestFirst;
  stableCurrentPinMinV = group[0];
  stableCurrentPinMaxV = group[bestCount - 1];
  const float medianPinV = 0.5f * (group[(bestCount - 1) / 2] + group[bestCount / 2]);
  missionCurrentOffsetA = 0.0f;   // kept only as a "20% current found" flag
  measuredCurrent20 = calibratedCurrent(medianPinV);
  stableCurrentCount = bestCount;
}

void reportMissionReference() {
  if (missionVoltageReady) {
    blePrint("Mission voltage calibrated. Run offset = ");
    blePrint(missionOffset, 4);
    blePrintln(" V.");
  } else {
    blePrintln("Warning: insufficient valid 20% samples. Using manual voltage calibration for this run.");
  }
  if (isfinite(measuredCurrent20)) {
    blePrint("Measured motor current at 20%: ");
    blePrint(measuredCurrent20, 3);
    blePrint(" A. Stable samples: ");
    blePrint(stableCurrentCount);
    blePrint("/");
    blePrintln(currentReferenceCount);
  } else {
    blePrintln("20% motor current unavailable: insufficient or ambiguous stable readings. Using the fixed current zero.");
  }
}

void sendTelemetry(const TelemetrySample& sample, float current, const char* status) {
  float voltage = missionVoltageReady
                    ? sample.adcVoltage * MISSION_VOLTAGE_SCALE + missionOffset
                    : sample.adcVoltage * VOLTAGE_SCALE + VOLTAGE_OFFSET;
  String row = String(sample.elapsedMs / 1000.0f, 2) + "," +
               String(sample.thrust, 3) + "," + String(voltage, 3) + "," +
               (isfinite(current) ? String(current, 3) : String("")) + "," +
               (isfinite(current) ? String(voltage * current, 3) : String("")) + "," +
               String(sample.throttle, 1) + "," + String(currentSOC, 1) + "," +
               (isfinite(sample.standVoltage) ? String(sample.standVoltage, 4) : String("")) + "," + String(sample.adcCurrent, 6) + "," +
               status + "," + (isfinite(measuredCurrent20) ? String(measuredCurrent20, 3) : String(""));
  blePrintln(row);
}

void sendNextRow() {
  const TelemetrySample& sample = pendingRows[queueHead];
  float current = passesCurrentScreen(sample.adcCurrent)
                    ? calibratedCurrent(sample.adcCurrent) : NAN;
  if (current < 0.0f) current = 0.0f;   // small negative = noise around zero
  const char* status = isfinite(current) ? "ok" : "clipped";
  updateSOC(current, sample.integrationMs);
  if (sample.publish) sendTelemetry(sample, current, status);
  queueHead = (queueHead + 1) % QUEUE_SIZE;
  --queueCount;
}

void sampleAndLog() {
  unsigned long now = millis();
  if (now - lastLog >= LOG_INTERVAL) {
    lastLog = now;
    bool publish = logging && !(inMission && currentStep < 0);
    float adc = (publish || collectingReference) ? readSenseAdc(VOLTAGE_PIN) : 0.0f;
    float adcCurrent = readCurrentPinV();
    float standVoltage = NAN;   // diagnostic pin removed
    unsigned long elapsed = now - stepStartTime;
    bool inCurrentWindow = collectingReference && elapsed >= SETTLE_MS && elapsed < REFERENCE_MS;
    if (inCurrentWindow) {
      if (referenceCount < MAX_REFERENCE_SAMPLES && adc > 0.0f && adc < ADC_REF)
        referenceSamples[referenceCount++] = adc;
      if (currentReferenceCount < MAX_REFERENCE_SAMPLES && passesCurrentScreen(adcCurrent))
        currentReferencePinV[currentReferenceCount++] = adcCurrent;
    }
    // Keep the original integration interval when replaying opening samples.
    unsigned long dt = lastSOCUpdate ? now - lastSOCUpdate : 0;
    lastSOCUpdate = now;
    int tail = (queueHead + queueCount) % QUEUE_SIZE;
    pendingRows[tail] = {now - startTime, dt, publish ? LoadCell.getData() : 0.0f,
                         adc, adcCurrent, throttlePercent, standVoltage, publish, inCurrentWindow};
    ++queueCount;
  }
  // At most 15 opening rows can accrue. Return to loop() between notifications
  // so command handling and phase timing continue while the display catches up.
  if (!collectingReference && queueCount) sendNextRow();
  if (closingLog && !queueCount) {
    closingLog = false;
    blePrintln("Logging stopped. Output saved.");
    if (!motorRunning) printMenu();
  }
}

// ========================================================
// BLE CONNECTION EVENTS
// ========================================================

void onBleConnected(BLEDevice central) {
  Serial.print("BLE connected: ");
  Serial.println(central.address());
  bleRxBuffer = "";
}

void onBleDisconnected(BLEDevice central) {
  Serial.print("BLE disconnected: ");
  Serial.println(central.address());
  // FIX: make sure we are discoverable again so the web app can reconnect
  // without resetting the board.
  BLE.advertise();
}

// ========================================================
// SETUP
// ========================================================

void setup() {
  Serial.begin(115200);
  unsigned long serialWait = millis();
  while (!Serial && millis() - serialWait < 3000);

  // FIX: the voltage/current maths assume a 10-bit ADC (ADC_RES = 1023).
  // Some boards (e.g. Nano ESP32) default to 12 bits, which would give
  // readings 4x too high.
  analogReadResolution(10);

  // Explicitly configure the analog sense pins as inputs (no pull-ups,
  // which would bias the voltage dividers / current sensor output).
  pinMode(VOLTAGE_PIN, INPUT);
  pinMode(CURRENT_PIN, INPUT);
  gpio_num_t g = (gpio_num_t)digitalPinToGPIONumber(CURRENT_PIN);
  gpio_pullup_dis(g);
  gpio_pulldown_dis(g);

#if defined(ARDUINO_ARCH_ESP32)
  // ESP32: use 11 dB attenuation so each pin can read roughly 0-3.1 V,
  // matching ADC_REF = 3.3. (This is usually the default, but set it
  // explicitly so the range doesn't depend on the core version.)
  analogSetPinAttenuation(VOLTAGE_PIN, ADC_11db);
  analogSetPinAttenuation(CURRENT_PIN, ADC_11db);
#endif

  LoadCell.begin();
  LoadCell.start(2000, true);
  if (LoadCell.getTareTimeoutFlag() || LoadCell.getSignalTimeoutFlag()) {
    Serial.println("HX711 Error: Check data/clock wire connections.");
    while (true) {
      delay(1000);
      }
  }
  LoadCell.setCalFactor(LOAD_SCALE);
  esc.setPeriodHertz(50);
  esc.attach(ESC_PIN, ESC_MIN, ESC_MAX);
  esc.writeMicroseconds(ESC_MIN);
  Serial.println("Arming ESC...");
  delay(3000);
  if (!BLE.begin()) {
    Serial.println("BLE init failed! Check board.");
    while (true) {
      delay(1000);
      }
  }

  BLE.setLocalName("ThrustStand");
  BLE.setDeviceName("ThrustStand");
  BLE.setAdvertisedService(uartService);
  uartService.addCharacteristic(txChar);
  uartService.addCharacteristic(rxChar);
  BLE.addService(uartService);
  BLE.setEventHandler(BLEConnected, onBleConnected);
  BLE.setEventHandler(BLEDisconnected, onBleDisconnected);
  BLE.advertise();

  Serial.println("BLE advertising as 'ThrustStand'.");
  Serial.println("SYSTEM INITIALIZATION SUCCESSFUL.");
  zeroCurrentSensor();   // re-run with menu 1 -> Z once the battery is connected
  printMenu();
}

// ========================================================
// LOOP
// ========================================================

void loop() {
  delay(1);  // Give ESP32 background tasks time to run
  LoadCell.update();
  pollBLE();

  // FIX: the menu used to be printed once in setup(), before any web page
  // was connected, so the web terminal started out blank. Re-print it as
  // soon as a client has subscribed to notifications.
  static bool wasSubscribed = false;
  bool isSubscribed = BLE.connected() && txChar.subscribed();
  if (isSubscribed && !wasSubscribed) {
    delay(200);
    printMenu();
  }
  wasSubscribed = isSubscribed;

  if (inputAvailable()) {
    char cmd = inputRead();
    if (cmd == 'x' || cmd == 'X') {
      emergencyStop();
      clearSerialBuffer();
    }
    else if (cmd == '1' && !motorRunning) {
      clearSerialBuffer();
      calibrateMenu();
    }
    else if (cmd == '2' && !motorRunning) {
      clearSerialBuffer();
      inputAborted = false;
      blePrintln("Enter Throttle %:");
      float t = waitForFloat();
      if (inputAborted) { inputAborted = false; printMenu(); return; }
      blePrintln("Enter Duration (seconds):");
      float d = waitForFloat() * 1000;
      // FIX: previously, pressing 'x' at the duration prompt still started
      // the motor for 0 ms at the throttle you had entered.
      if (inputAborted) { inputAborted = false; printMenu(); return; }
      if (d <= 0) {
        blePrintln("Error: duration must be > 0.");
        printMenu();
        return;
      }
      blePrintln("Starting Motor...");
      triggerMotorRun(t, (unsigned long)d, false);
    }
    else if (cmd == '3' && !motorRunning) {
      clearSerialBuffer();
      programMission();
    }
    else if (cmd == '4' && !motorRunning) {
      clearSerialBuffer();
      if (totalMissionSteps > 0) {
        blePrintln("Starting Mission Sequence...");
        startProgrammedMission();
      } else {
        blePrintln("Error: No mission profile data programmed yet.");
      }
    }
    else if ((cmd == 's' || cmd == 'S') && !logging && !closingLog &&
             !(inMission && currentStep < 0)) {
      clearSerialBuffer();
      logging   = true;
      startTime = millis();
      blePrintln(CSV_HEADER);
    }
    else if ((cmd == 'e' || cmd == 'E') && logging) {
      clearSerialBuffer();
      logging = false;
      if (collectingReference) {
        // Finish this CSV now; keep the samples for charge counting once the
        // reference resolves. A later log must not inherit these earlier rows.
        for (int i = 0; i < queueCount; ++i)
          pendingRows[(queueHead + i) % QUEUE_SIZE].publish = false;
        blePrintln("Logging stopped before calibration. Opening rows omitted.");
      } else {
        closingLog = true;
      }
    }
  }

  if (motorRunning) {
    unsigned long elapsed = millis() - stepStartTime;
    bool referenceEnded = collectingReference && elapsed >= REFERENCE_MS;
    if (referenceEnded) finishMissionReference();
    if (elapsed >= currentStepDuration) {
      if (inMission) {
        currentStep++;
        if (currentStep >= totalMissionSteps) {
          throttlePercent = 0;
          updateESC();
          motorRunning = false;
          inMission    = false;
          logging      = false;
          if (referenceEnded) reportMissionReference();
          while (queueCount) sendNextRow();
          closingLog = false;
          missionVoltageReady = false;
          missionCurrentOffsetA = NAN;
          measuredCurrent20 = NAN;
          blePrintln("\nMission Complete. Operational limits safe.");
          printMenu();
          return;
        } else if (currentStep == 0) {
          // The separate calibration hold has ended. Mission CSV time starts here.
          triggerMotorRun(missionThrottles[0], missionDurations[0], true);
        } else {
          throttlePercent     = missionThrottles[currentStep];
          currentStepDuration = missionDurations[currentStep];
          updateESC();
          stepStartTime = millis();
        }
      } else {
        throttlePercent = 0;
        updateESC();
        motorRunning = false;
        logging      = false;
        blePrintln("\nMotor Run Complete.");
        printMenu();
      }
    }
    if (referenceEnded) reportMissionReference();
  }

  sampleAndLog();
}
