
#include <HX711_ADC.h>
#include <ESP32Servo.h>
#include <ArduinoBLE.h>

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
const int CURRENT_PIN = 12; // formerly A1 on MKR 1010
// FIX: this pin was commented out but readBatteryVoltage() still used it,
// which is a compile error. A1 is a placeholder - set it to whatever pin
// the "stand" voltage is actually wired to.
const int BATT_VOLTAGE_PIN = 2;

HX711_ADC LoadCell(HX711_DOUT, HX711_SCK);
Servo esc;

// ========================================================
// CALIBRATION VALUES
// ========================================================

float LOAD_SCALE      = 394.05;
float VOLTAGE_SCALE   = 14.2375;
float VOLTAGE_OFFSET  = 10.8410;
float CURRENT_SCALE   = 1082.96;
float CURRENT_OFFSET  = 0.036564;

// ========================================================
// STATE OF CHARGE (SOC) COULOMB COUNTING VARIABLES
// ========================================================
float batteryCapacity_mAh = 2200.0;
float mAhConsumed         = 0.0;
float currentSOC          = 100.0;
unsigned long lastSOCUpdate = 0;
const unsigned long SOC_UPDATE_INTERVAL = 200;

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
unsigned long lastLog  = 0;
unsigned long startTime = 0;
const unsigned long LOG_INTERVAL = 200;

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

// ========================================================
// FORWARD DECLARATIONS
// ========================================================

void emergencyStop();
void printMenu();
float readCurrent();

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
  inMission    = false;
  logging      = false;
  blePrintln("\n*** EMERGENCY STOP TRIGGERED! MOTOR STOPPED ***");
}

float readVoltage() {
  long sum = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) sum += analogRead(VOLTAGE_PIN);
  float vAdc = (sum / (float)NUM_SAMPLES) * ADC_REF / ADC_RES;
  return (vAdc * VOLTAGE_SCALE) + VOLTAGE_OFFSET;
}

float readCurrent() {
  long sum = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) sum += analogRead(CURRENT_PIN);
  float iAdc = (sum / (float)NUM_SAMPLES) * ADC_REF / ADC_RES;
  return ((iAdc - CURRENT_OFFSET) * CURRENT_SCALE);
}

float readBatteryVoltage() {
  long sum = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) sum += analogRead(BATT_VOLTAGE_PIN);
  float vAdc = (sum / (float)NUM_SAMPLES) * ADC_REF / ADC_RES;
  return vAdc * 2.0;
}

// COULOMB COUNTING CURRENT INTEGRATION METHOD
void updateSOC() {
  unsigned long currentTime = millis();
  if (lastSOCUpdate == 0) {
    lastSOCUpdate = currentTime;
    return;
  }

  unsigned long durationMs = currentTime - lastSOCUpdate;
  if (durationMs >= SOC_UPDATE_INTERVAL) {
    lastSOCUpdate = currentTime;
    float currentA = readCurrent();

    if (currentA < 0.0) currentA = 0.0;

    float mA = currentA * 1000.0;
    float hours = (float)durationMs / 3600000.0;
    mAhConsumed += (mA * hours);

    currentSOC = 100.0 - ((mAhConsumed / batteryCapacity_mAh) * 100.0);
    currentSOC = constrain(currentSOC, 0.0, 100.0);
  }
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
  blePrintln(" C = Current");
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
    blePrintln("\n[CURRENT] Ensure motor is OFF. Taring resting current...");
    long sum = 0;
    for (int i = 0; i < 100; i++) {
      sum += analogRead(CURRENT_PIN);
      delay(2);
    }
    CURRENT_OFFSET = (sum / 100.0) * ADC_REF / ADC_RES;
    blePrint("Resting Current offset set to: ");
    blePrintln(CURRENT_OFFSET, 4);

    blePrintln("\nSelect Method:\n1 = Manual current scale input\n2 = Calibrate using steady running load");
    int sub = (int)waitForFloat();
    if (sub == 1) {
      blePrintln("Enter CURRENT_SCALE:");
      CURRENT_SCALE = waitForFloat();
    } else {
      blePrintln("Run steady load. Enter measured current value in Amps:");
      float actualI = waitForFloat();
      float rawI = (analogRead(CURRENT_PIN) * ADC_REF / ADC_RES) - CURRENT_OFFSET;
      if (rawI == 0) rawI = 0.001;
      CURRENT_SCALE = actualI / rawI;
    }
    blePrint("Current Scale set to: ");
    blePrintln(CURRENT_SCALE, 4);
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

void programMission() {
  inputAborted = false;
  blePrintln("How many phases in this mission? (Max 20)");
  totalMissionSteps = (int)waitForFloat();
  if (totalMissionSteps > MAX_STEPS) totalMissionSteps = MAX_STEPS;
  if (totalMissionSteps < 0) totalMissionSteps = 0;
  for (int i = 0; i < totalMissionSteps; i++) {
    blePrint("Step ");
    blePrint(i + 1);
    blePrintln(" - Enter Throttle % (0-100):");
    missionThrottles[i] = waitForFloat();

    blePrint("Step ");
    blePrint(i + 1);
    blePrintln(" - Enter Duration (seconds):");
    missionDurations[i] = (unsigned long)(waitForFloat() * 1000);

    if (inputAborted) {
      inputAborted = false;
      totalMissionSteps = 0;
      blePrintln("Mission entry cancelled.");
      printMenu();
      return;
    }
  }
  blePrintln("Mission successfully stored.");
  printMenu();
}

// ========================================================
// MOTOR RUN TRIGGER
// ========================================================

void triggerMotorRun(float throttle, unsigned long durationMs, bool isMissionRun) {
  throttlePercent   = throttle;
  currentStepDuration = durationMs;
  stepStartTime     = millis();
  motorRunning      = true;
  inMission         = isMissionRun;
  if (!logging) {
    logging   = true;
    startTime = millis();
    blePrintln("time,thrust,voltage,current,power,throttle,soc,stand");
  }
  updateESC();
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
  pinMode(VOLTAGE_PIN,      INPUT);
  pinMode(CURRENT_PIN,      INPUT);
  pinMode(BATT_VOLTAGE_PIN, INPUT);

#if defined(ARDUINO_ARCH_ESP32)
  // ESP32: use 11 dB attenuation so each pin can read roughly 0-3.1 V,
  // matching ADC_REF = 3.3. (This is usually the default, but set it
  // explicitly so the range doesn't depend on the core version.)
  analogSetPinAttenuation(VOLTAGE_PIN,      ADC_11db);
  analogSetPinAttenuation(CURRENT_PIN,      ADC_11db);
  analogSetPinAttenuation(BATT_VOLTAGE_PIN, ADC_11db);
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
  printMenu();
}

// ========================================================
// LOOP
// ========================================================

void loop() {
  delay(1);  // Give ESP32 background tasks time to run
  LoadCell.update();
  pollBLE();
  updateSOC(); // Non-blocking capacity tracker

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
        currentStep = 0;
        triggerMotorRun(missionThrottles[0], missionDurations[0], true);
      } else {
        blePrintln("Error: No mission profile data programmed yet.");
      }
    }
    else if ((cmd == 's' || cmd == 'S') && !logging) {
      clearSerialBuffer();
      logging   = true;
      startTime = millis();
      blePrintln("time,thrust,voltage,current,power,throttle,soc,stand");
    }
    else if ((cmd == 'e' || cmd == 'E') && logging) {
      clearSerialBuffer();
      logging = false;
      blePrintln("Logging stopped. Output saved.");
      printMenu();
    }
  }

  if (motorRunning) {
    if (millis() - stepStartTime >= currentStepDuration) {
      if (inMission) {
        currentStep++;
        if (currentStep >= totalMissionSteps) {
          throttlePercent = 0;
          updateESC();
          motorRunning = false;
          inMission    = false;
          logging      = false;
          blePrintln("\nMission Complete. Operational limits safe.");
          printMenu();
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
  }

  if (logging && (millis() - lastLog >= LOG_INTERVAL)) {
    lastLog = millis();
    float thrust  = LoadCell.getData();
    float voltage = readVoltage();
    float current = readCurrent();
    float power   = voltage * current;
    float battVoltage = readBatteryVoltage();
    float t       = (millis() - startTime) / 1000.0;

    // 8 columns, in this order: time,thrust,voltage,current,power,throttle,soc,stand
    String row = String(t, 2) + "," +
                 String(thrust, 3) + "," +
                 String(voltage, 3) + "," +
                 String(current, 3) + "," +
                 String(power, 3) + "," +
                 String(throttlePercent, 1) + "," +
                 String(currentSOC, 1) + "," +
                 String(battVoltage, 2);

    blePrintln(row);
  }
}
