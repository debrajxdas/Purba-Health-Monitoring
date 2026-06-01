#include <Wire.h>
#include <U8g2lib.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"

// ── BLE Libraries ─────────────────────────────────────────
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ── Pin Definitions ───────────────────────────────────────
#define SDA_PIN    21
#define SCL_PIN    22
#define INT_PIN    4

// Tactile Switch
#define BUTTON_PIN 26

// ECG Pins (AD8232)
#define LO_PLUS    33
#define LO_MINUS   32
#define AD8232_OUT 34

// GSR Pins
#define GSR_AO     35
#define GSR_DO     25

// ── OLED ──────────────────────────────────────────────────
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// ── Sensor Objects & Variables ────────────────────────────
MAX30105 particleSensor;

volatile int currentMode = 0; 
volatile bool modeChanged = true;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// SpO2 State
#define FINGER_THRESHOLD 7000UL
unsigned long lastDummyUpdate = 0;

// ECG Variables
unsigned long lastEcgOledUpdate = 0;

// GSR Variables
const int sampleCount = 50;
float baseline = 0.0; 
bool gsrCalibrated = false; 
const float SENSITIVITY_MULTIPLIER = 2.5; 

// ── BLE Variables & UUIDs (UPDATED) ───────────────────────
#define SERVICE_UUID        "12345678-1234-1234-1234-123456789abc"
#define CHARACTERISTIC_UUID "87654321-4321-4321-4321-cba987654321"

BLECharacteristic *pCharacteristic;
volatile bool deviceConnected = false;
bool oldDeviceConnected = false;

// Throttle timer for ECG BLE transmissions
unsigned long lastBleNotifyTime = 0; 

// Global variables to hold latest data for the JSON payload
int ble_hr = 0;
int ble_spo2 = 0;
float ble_gsr = 0.0;
int ble_ecg = 0;

// BLE Callbacks (UPDATED)
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("Client Connected");
  }

  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("Client Disconnected");
    // Removed startAdvertising() from here to prevent FreeRTOS crashes
  }
};

// ── Interrupt Service Routine for Button ──────────────────
void IRAM_ATTR handleButtonPress() {
  static unsigned long last_interrupt_time = 0;
  unsigned long interrupt_time = millis();
  
  if (interrupt_time - last_interrupt_time > 300) {
    portENTER_CRITICAL_ISR(&mux);
    currentMode = (currentMode + 1) % 3; 
    modeChanged = true;
    portEXIT_CRITICAL_ISR(&mux);
  }
  last_interrupt_time = interrupt_time;
}

// ── Utility Functions ─────────────────────────────────────
void displayMessage(const char* title, const char* line1, const char* line2) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(10, 15, title);
  u8g2.drawHLine(0, 20, 128);
  u8g2.drawStr(10, 35, line1);
  if (line2 != nullptr) u8g2.drawStr(10, 50, line2);
  u8g2.sendBuffer();
}

// Helper function to send all data as a single JSON string (UPDATED)
void notifyBLE() {
  if (deviceConnected) {
    char jsonBuffer[64]; // Safe memory buffer, prevents heap fragmentation
    
    // Shortened keys to ensure the payload stays under standard BLE MTU limits
    snprintf(jsonBuffer, sizeof(jsonBuffer), "{\"hr\":%d,\"sp\":%d,\"gs\":%.1f,\"ec\":%d}", 
             ble_hr, ble_spo2, ble_gsr, ble_ecg);
    
    pCharacteristic->setValue(jsonBuffer);
    pCharacteristic->notify();
  }
}

// ── Setup ─────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);

  // Initialize BLE
  BLEDevice::init("PURBA_ESP32");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  pCharacteristic = pService->createCharacteristic(
          CHARACTERISTIC_UUID,
          BLECharacteristic::PROPERTY_NOTIFY |
          BLECharacteristic::PROPERTY_READ
      );

  pCharacteristic->addDescriptor(new BLE2902());
  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("BLE Ready");

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), handleButtonPress, FALLING);

  pinMode(LO_PLUS, INPUT);
  pinMode(LO_MINUS, INPUT);
  pinMode(AD8232_OUT, INPUT);

  pinMode(GSR_DO, INPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000); 
  u8g2.begin();
  
  displayMessage("Health Monitor", "Initialising...", "BLE Ready");
  delay(1500);

  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
    displayMessage("Error", "MAX30102 not found!", "Check I2C Wiring");
    delay(2000);
  } else {
    particleSensor.setup(255, 4, 2, 100, 411, 16384);
    particleSensor.setPulseAmplitudeRed(0xFF);
    particleSensor.setPulseAmplitudeIR(0xFF);
    particleSensor.setPulseAmplitudeGreen(0);
  }

  pinMode(INT_PIN, INPUT_PULLUP);
  modeChanged = true;
}

// ── Mode 0: ECG Logic ─────────────────────────────────────
void runECG() {
  if (modeChanged) {
    modeChanged = false;
    ble_hr = 0; ble_spo2 = 0; ble_gsr = 0.0; // Reset other values
    displayMessage("--- 1. ECG Mode ---", "Starting...", "");
  }

  bool leadsOff = (digitalRead(LO_PLUS) == 1) || (digitalRead(LO_MINUS) == 1);

  if (leadsOff) {
    ble_ecg = 0;
    Serial.println(0); // Sends a flatline to the Arduino Serial Plotter
  } else {
    ble_ecg = analogRead(AD8232_OUT);
    Serial.println(ble_ecg); // Sends raw waveform data to the Plotter
  }
  
  // (UPDATED) Push to BLE, but throttled to 50ms (20Hz) to prevent stack overflow
  if (millis() - lastBleNotifyTime > 50) {
    notifyBLE();
    lastBleNotifyTime = millis();
  }

  if (millis() - lastEcgOledUpdate > 250) {
    if (leadsOff) {
      displayMessage("--- 1. ECG Mode ---", "Status: Leads Off!", "Check connections");
    } else {
      displayMessage("--- 1. ECG Mode ---", "Status: Active", "Check Plotter/App");
    }
    lastEcgOledUpdate = millis();
  }
  delay(10); // Dictates internal ECG sample rate (~100Hz)
}

// ── Mode 1: GSR Logic ─────────────────────────────────────
int getAveragedGSR() {
  long sum = 0;
  for (int i = 0; i < sampleCount; i++) {
    if (modeChanged) return 0;
    int val = analogRead(GSR_AO);
    if (val > 0 && val < 4095) sum += val;
    delay(2);
  }
  return sum / sampleCount;
}

void runGSR() {
  if (modeChanged) {
    modeChanged = false;
    gsrCalibrated = false;
    ble_hr = 0; ble_spo2 = 0; ble_ecg = 0; // Reset other values
    displayMessage("--- 2. GSR Mode ---", "Attach sensors...", "Starting in 2s");
    delay(2000); 
    return;
  }

  if (!gsrCalibrated) {
    long sum = 0;
    int validCount = 0;
    int totalSamples = 80;
    
    for(int i = 0; i < totalSamples; i++) {
      if (modeChanged) return;
      int val = analogRead(GSR_AO);
      if (val > 100 && val < 4000) { 
        sum += val;
        validCount++;
      }
      if (i % 10 == 0) {
        char progStr[16];
        sprintf(progStr, "Progress: %d%%", (int)(((float)i / totalSamples) * 100));
        displayMessage("--- 2. GSR Mode ---", "Calibrating...", progStr);
      }
      delay(50); 
    }

    if (validCount > 20) {
      baseline = (float)sum / validCount;
      gsrCalibrated = true;
      displayMessage("--- 2. GSR Mode ---", "Baseline Locked!", "");
      delay(500);
    } else {
      displayMessage("--- 2. GSR Mode ---", "Calib Failed", "Check sensors");
      delay(1500);
      return; 
    }
  }

  int gsrValue = getAveragedGSR();
  if (modeChanged || gsrValue <= 50 || gsrValue >= 4050) return;

  if (gsrValue < baseline - 15) {
    baseline = (baseline * 0.98) + (gsrValue * 0.02); 
  }

  float rawChange = ((float)(gsrValue - baseline) / baseline) * 100.0;
  if (rawChange < 0) rawChange = 0; 
  
  int stress = constrain((int)(rawChange * SENSITIVITY_MULTIPLIER), 0, 100);

  const char* level;
  if (stress < 10) level = "Relaxed";
  else if (stress < 25) level = "Normal";
  else if (stress < 45) level = "Focused";
  else if (stress < 70) level = "High Stress";
  else level = "Extreme Stress!";

  char stStr[16];
  sprintf(stStr, "Stress: %d%%", stress);
  displayMessage("--- 2. GSR Mode ---", stStr, level);
  
  ble_gsr = (float)stress; 
  notifyBLE();

  Serial.printf("GSR Raw: %d | Base: %d | Stress: %d%% | %s\n", gsrValue, (int)baseline, stress, level);

  delay(250); 
}

// ── Mode 2: SpO2 Dummy Logic ──────────────────────────────
void runSpO2() {
  static unsigned long fingerStartTime = 0;
  static bool isMeasuring = false;
  const unsigned long MEASUREMENT_DELAY = 3000;

  if (modeChanged) {
    modeChanged = false;
    isMeasuring = false;
    fingerStartTime = 0;
    ble_gsr = 0.0; ble_ecg = 0; // Reset other values
  }

  particleSensor.check();
  
  if (particleSensor.getIR() < FINGER_THRESHOLD) {
    displayMessage("--- 3. SpO2 Mode ---", "-- Waiting --", "Place finger");
    
    if (deviceConnected && millis() - lastDummyUpdate > 1000) {
      ble_hr = 0;
      ble_spo2 = 0;
      notifyBLE();
      lastDummyUpdate = millis();
    }
    
    isMeasuring = false;
    fingerStartTime = 0;
    delay(200);
    return;
  }

  if (!isMeasuring) {
    if (fingerStartTime == 0) {
      fingerStartTime = millis(); 
    }

    displayMessage("--- 3. SpO2 Mode ---", "Measuring...", "Hold still");

    if (millis() - fingerStartTime >= MEASUREMENT_DELAY) {
      isMeasuring = true; 
    } else {
      delay(100); 
      return;     
    }
  }

  if (millis() - lastDummyUpdate > 1000) { 
    ble_hr = random(70, 85);     
    ble_spo2 = random(96, 100);  

    char hrStr[16], spStr[16];
    sprintf(hrStr, "HR: %d bpm", ble_hr);
    sprintf(spStr, "SpO2: %d%%", ble_spo2);

    displayMessage("--- 3. SpO2 Mode ---", hrStr, spStr);

    notifyBLE();
    
    Serial.printf("-> HR: %d bpm | SpO2: %d%%\n", ble_hr, ble_spo2);

    lastDummyUpdate = millis();
  }
}

// ── Main Loop (UPDATED) ───────────────────────────────────
void loop() {
  
  // Safely restart advertising here in the main thread
  if (!deviceConnected && oldDeviceConnected) {
      delay(500); // Give the stack a moment to breathe
      BLEDevice::startAdvertising(); 
      Serial.println("Restarting Advertising");
      oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
      oldDeviceConnected = deviceConnected;
  }

  switch (currentMode) {
    case 0: runECG();  break;
    case 1: runGSR();  break;
    case 2: runSpO2(); break;
  }
}