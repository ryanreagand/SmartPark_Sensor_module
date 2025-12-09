#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <HardwareSerial.h> 

VL53L0X tofSensor;
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ===== PIN DEFINITIONS (ESP32-C3 Supermini) =====
// RS485 Pins
#define RX_PIN 20   // MAX485 RO
#define TX_PIN 21   // MAX485 DI
#define DE_PIN 10   // MAX485 DE/RE (Safe on C3)

// LED Output Pins (MOSFET Drivers)
#define RED_LED_PIN   0  // Occupied
#define GREEN_LED_PIN 1  // Vacant

// Sensors & Inputs
#define OUT_PIN 4   // LD2410 Radar OUT
#define SDA_PIN 8   // I2C
#define SCL_PIN 9   // I2C
#define CLK_PIN 5   // Encoder
#define DT_PIN  6   // Encoder
#define SW_PIN  7   // Encoder Button
#define TRIG_PIN 2  // Ultrasonic
#define ECHO_PIN 3  // Ultrasonic

// Thresholds and timing
#define TOF_THRESHOLD 750        // mm
#define ULTRASONIC_THRESHOLD 750 // mm
#define VERIFICATION_CHECKS 5
#define MIN_DELAY 1000
#define MAX_DELAY 2000
#define ULTRASONIC_TIMEOUT 30000
#define MIN_VALID_DISTANCE 20
#define MAX_VALID_DISTANCE 4000
#define BUTTON_DEBOUNCE 50
#define RADAR_DEBOUNCE_TIME 3000

// RS485 Configuration
#define RS485_BAUD 9600
#define RECEIVE_MODE LOW
#define TRANSMIT_MODE HIGH

// Spot ID configuration
char spotID[5] = "A10 "; 
bool setupComplete = false;
int editPosition = 0;
int charIndex = 0;
const char charSet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 ";
const int charSetSize = 37;

// Sensor status
bool tofInitialized = false;
bool ultrasonicInitialized = false;

// Occupancy status
bool OCCUPIED = false;

// Timing variables
volatile int lastCLK = HIGH;
volatile unsigned long lastEncoderTime = 0;
unsigned long lastButtonPress = 0;
bool lastButtonState = HIGH;
unsigned long lastRadarDetection = 0;

// RS485 Serial
HardwareSerial RS485Serial(1);

// ===== FUNCTION PROTOTYPES =====
void displaySpotID();
void displaySetupMode();
int findCharIndex(char c);
void checkSetupButton();
void readSetupEncoder();
bool verifyWithToF();
long readUltrasonic();
bool verifyWithUltrasonic();
void setRS485Mode(bool mode);
void handleRS485Communication();
void sendRS485Response();
void updateStatusLEDs();

// ===== LED CONTROL FUNCTION =====
void updateStatusLEDs() {
  if (OCCUPIED) {
    digitalWrite(RED_LED_PIN, HIGH);   // Turn RED ON
    digitalWrite(GREEN_LED_PIN, LOW);  // Turn GREEN OFF
  } else {
    digitalWrite(RED_LED_PIN, LOW);    // Turn RED OFF
    digitalWrite(GREEN_LED_PIN, HIGH); // Turn GREEN ON
  }
}

// ===== RS485 FUNCTIONS =====
void setRS485Mode(bool mode) {
  digitalWrite(DE_PIN, mode);
  delayMicroseconds(50); 
}

void sendRS485Response() {
  String currentID = String(spotID);
  currentID.trim();
  String response = currentID + ":" + (OCCUPIED ? "OCCUPIED" : "VACANT");
  
  setRS485Mode(TRANSMIT_MODE);
  RS485Serial.println(response);
  RS485Serial.flush(); 
  setRS485Mode(RECEIVE_MODE);
}

void handleRS485Communication() {
  if (RS485Serial.available()) {
    String received = RS485Serial.readStringUntil('\n');
    received.trim(); 
    String myCurrentID = String(spotID);
    myCurrentID.trim();

    if (received.equals(myCurrentID)) {
      sendRS485Response();
    }
  }
}

// ===== UTILITY & DISPLAY =====
int findCharIndex(char c) {
  for (int i = 0; i < charSetSize; i++) if (charSet[i] == c) return i;
  return 0;
}

void displaySpotID() {
  display.clearDisplay();
  display.setTextSize(3);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(20, 5);
  display.println(spotID);
  display.display();
}

void displaySetupMode() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(15, 0);
  display.println("SET SPOT ID");
  display.setTextSize(3);
  display.setCursor(20, 10);
  for (int i = 0; i < 4; i++) {
    if (i == editPosition) {
      display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
      display.print(spotID[i]);
      display.setTextColor(SSD1306_WHITE);
    } else {
      display.print(spotID[i]);
    }
  }
  display.display();
}

void checkSetupButton() {
  bool currentButtonState = digitalRead(SW_PIN);
  if (currentButtonState == LOW && lastButtonState == HIGH) {
    if (millis() - lastButtonPress > BUTTON_DEBOUNCE) {
      lastButtonPress = millis();
      editPosition++;
      if (editPosition >= 4) {
        setupComplete = true;
        display.clearDisplay();
        display.setTextSize(2);
        display.setCursor(20, 8);
        display.println("SAVED!");
        display.display();
        delay(1000);
        return;
      } else {
        charIndex = findCharIndex(spotID[editPosition]);
        displaySetupMode();
      }
      while(digitalRead(SW_PIN) == LOW) delay(10);
      return;
    }
  }
  lastButtonState = currentButtonState;
}

void readSetupEncoder() {
  int currentCLK = digitalRead(CLK_PIN);
  if (currentCLK != lastCLK && currentCLK == LOW) {
    if (millis() - lastEncoderTime > 5) {
      int dtValue = digitalRead(DT_PIN);
      if (dtValue == HIGH) {
        charIndex++;
        if (charIndex >= charSetSize) charIndex = 0;
      } else {
        charIndex--;
        if (charIndex < 0) charIndex = charSetSize - 1;
      }
      spotID[editPosition] = charSet[charIndex];
      displaySetupMode();
      lastEncoderTime = millis();
    }
  }
  lastCLK = currentCLK;
}

// ===== SENSOR FUNCTIONS =====
long readUltrasonic() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT);
  if (duration == 0) return -1;
  long distance = (duration * 343L) / 2000L;
  if (distance < MIN_VALID_DISTANCE || distance > MAX_VALID_DISTANCE) return -1;
  return distance;
}

bool verifyWithUltrasonic() {
  if (!ultrasonicInitialized) return false;
  int validReadings = 0;
  int detectedCount = 0;
  for (int i = 0; i < VERIFICATION_CHECKS; i++) {
    long distance = readUltrasonic();
    if (distance != -1) {
      validReadings++;
      if (distance < ULTRASONIC_THRESHOLD) detectedCount++;
    }
    delay(50);
  }
  return (validReadings >= 3 && detectedCount >= (validReadings - 1));
}

bool verifyWithToF() {
  if (!tofInitialized) return false;
  int validReadings = 0;
  int detectedCount = 0;
  for (int i = 0; i < VERIFICATION_CHECKS; i++) {
    uint16_t distance = tofSensor.readRangeSingleMillimeters();
    if (!tofSensor.timeoutOccurred()) {
      validReadings++;
      if (distance < TOF_THRESHOLD) detectedCount++;
    }
    delay(50);
  }
  return (validReadings >= 3 && detectedCount >= (validReadings - 1));
}

// ===== SETUP =====
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  // RS485 Setup
  pinMode(DE_PIN, OUTPUT);
  setRS485Mode(RECEIVE_MODE);
  RS485Serial.begin(RS485_BAUD, SERIAL_8N1, RX_PIN, TX_PIN);

  // LED Setup
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(GREEN_LED_PIN, HIGH); // Default to Green (Vacant)

  // Pin Config
  pinMode(OUT_PIN, INPUT);
  pinMode(CLK_PIN, INPUT_PULLUP);
  pinMode(DT_PIN, INPUT_PULLUP);
  pinMode(SW_PIN, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("Display failed");
    for(;;);
  }

  // Configuration Loop
  setupComplete = false;
  displaySetupMode();
  while (!setupComplete) {
    checkSetupButton();
    readSetupEncoder();
    delay(1);
  }

  // Sensor Init
  if (readUltrasonic() > 0) ultrasonicInitialized = true;
  tofSensor.setTimeout(500);
  if (tofSensor.init()) {
    tofSensor.setMeasurementTimingBudget(200000);
    tofInitialized = true;
  }
  
  displaySpotID();
  Serial.println("System Ready. IDs: " + String(spotID));
}

// ===== MAIN LOOP =====
void loop() {
  // 1. Handle Communications
  handleRS485Communication();
  
  // 2. Handle Logic
  if (digitalRead(OUT_PIN) == HIGH) {
    // Radar detects PRESENCE
    if (millis() - lastRadarDetection > RADAR_DEBOUNCE_TIME) {
      Serial.println("Radar Motion Detected - Verifying...");
      bool occupiedResult = false;
      
      // Check Distance Sensors to confirm it's a car
      if (tofInitialized && verifyWithToF()) occupiedResult = true;
      if (ultrasonicInitialized && verifyWithUltrasonic()) occupiedResult = true;
      
      OCCUPIED = occupiedResult;
      lastRadarDetection = millis();
    }
  } 
  else {
    // Radar detects NOTHING (Car has left)
    if (OCCUPIED == true) {
      Serial.println("Radar Clear - Setting VACANT");
      OCCUPIED = false; 
    }
  }

  // 3. Update LEDs based on Status
  updateStatusLEDs();
}