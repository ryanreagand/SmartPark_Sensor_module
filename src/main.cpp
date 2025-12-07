#include <Arduino.h>
#include <ld2410.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

ld2410 radar;
VL53L0X tofSensor;

// OLED Display
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Pin definitions
#define RX_PIN 20
#define TX_PIN 21
#define OUT_PIN 4
#define SDA_PIN 8
#define SCL_PIN 9

// Rotary Encoder pins
#define CLK_PIN 5
#define DT_PIN 6
#define SW_PIN 7

// ToF settings
#define TOF_THRESHOLD 1000
#define VERIFICATION_CHECKS 5
#define CHECK_INTERVAL 500

// Spot ID settings
char spotID[5] = "A10";
bool editMode = false;
int editPosition = 0;
int charIndex = 0;

// Character set
const char charSet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 ";
const int charSetSize = 37;

// Variables
bool tofInitialized = false;
bool radarInitialized = false;

// Rotary encoder variables
volatile int lastCLK = HIGH;
volatile unsigned long lastEncoderTime = 0;
unsigned long lastButtonPress = 0;

// Forward declarations
void displaySpotID();
void displayEditMode();
int findCharIndex(char c);
void checkButton();
void readEncoder();
bool verifyWithToF();

// Function implementations
int findCharIndex(char c) {
  for (int i = 0; i < charSetSize; i++) {
    if (charSet[i] == c) return i;
  }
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

void displayEditMode() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(25, 0);
  display.println("EDIT MODE");
  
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

void checkButton() {
  if (digitalRead(SW_PIN) == LOW) {
    if (millis() - lastButtonPress > 300) {
      lastButtonPress = millis();
      
      if (!editMode) {
        // Enter edit mode
        editMode = true;
        editPosition = 0;
        charIndex = findCharIndex(spotID[0]);
        
        Serial.println("\n>>> Entering EDIT mode");
        Serial.println("Rotate encoder to change character");
        Serial.println("Press button to move to next position");
        
        displayEditMode();
        
        while(digitalRead(SW_PIN) == LOW) {
          delay(10);
        }
        
      } else {
        // Move to next position or save
        editPosition++;
        
        if (editPosition >= 4) {
          // Save and exit
          editMode = false;
          editPosition = 0;
          
          Serial.println("\n>>> Exiting EDIT mode");
          Serial.print("Final Spot ID: ");
          Serial.println(spotID);
          
          display.clearDisplay();
          display.setTextSize(2);
          display.setCursor(20, 8);
          display.println("SAVED!");
          display.display();
          delay(1500);
          
          displaySpotID();
          
        } else {
          // Next character
          charIndex = findCharIndex(spotID[editPosition]);
          Serial.print("Editing position ");
          Serial.println(editPosition);
          displayEditMode();
        }
        
        while(digitalRead(SW_PIN) == LOW) {
          delay(10);
        }
      }
    }
  }
}

void readEncoder() {
  // Only process if in edit mode
  if (!editMode) return;
  
  // Read current state
  int currentCLK = digitalRead(CLK_PIN);
  
  // Detect falling edge on CLK with debouncing
  if (currentCLK != lastCLK && currentCLK == LOW) {
    // Debounce - ignore if too soon after last change
    if (millis() - lastEncoderTime > 5) {  // 5ms debounce
      
      int dtValue = digitalRead(DT_PIN);
      
      if (dtValue == HIGH) {
        // Clockwise
        charIndex++;
        if (charIndex >= charSetSize) charIndex = 0;
      } else {
        // Counter-clockwise
        charIndex--;
        if (charIndex < 0) charIndex = charSetSize - 1;
      }
      
      // Update character
      spotID[editPosition] = charSet[charIndex];
      
      Serial.print("Character: ");
      Serial.print(spotID[editPosition]);
      Serial.print(" (");
      Serial.print(spotID);
      Serial.println(")");
      
      displayEditMode();
      
      lastEncoderTime = millis();
    }
  }
  
  lastCLK = currentCLK;
}

bool verifyWithToF() {
  if (!tofInitialized) {
    return true;
  }
  
  Serial.println("🔍 Verifying...");
  
  int passedChecks = 0;
  
  for (int i = 1; i <= VERIFICATION_CHECKS; i++) {
    uint16_t distance = tofSensor.readRangeSingleMillimeters();
    
    if (!tofSensor.timeoutOccurred()) {
      if (distance < TOF_THRESHOLD) {
        passedChecks++;
      }
    }
    
    if (i < VERIFICATION_CHECKS) {
      delay(CHECK_INTERVAL);
    }
  }
  
  return (passedChecks == VERIFICATION_CHECKS);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n=== Vehicle Detection System ===");
  
  // Initialize pins
  pinMode(OUT_PIN, INPUT);
  pinMode(CLK_PIN, INPUT_PULLUP);
  pinMode(DT_PIN, INPUT_PULLUP);
  pinMode(SW_PIN, INPUT_PULLUP);
  
  // Initialize I2C
  Wire.begin(SDA_PIN, SCL_PIN);
  delay(100);
  
  // Initialize OLED
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("✗ OLED init failed!");
  } else {
    Serial.println("✓ OLED initialized!");
  }
  
  // Initialize ToF sensor
  tofSensor.setTimeout(500);
  if (tofSensor.init()) {
    Serial.println("✓ ToF sensor connected!");
    tofSensor.setMeasurementTimingBudget(200000);
    tofInitialized = true;
  } else {
    Serial.println("✗ ToF sensor not found");
  }
  
  // Initialize Radar
  Serial1.begin(256000, SERIAL_8N1, RX_PIN, TX_PIN);
  delay(1000);
  
  for(int i = 0; i < 5; i++) {
    if(radar.begin(Serial1)) {
      Serial.println("✓ Radar connected!");
      radarInitialized = true;
      break;
    }
    delay(500);
  }
  
  if (radarInitialized) {
    radar.requestRestart();
    delay(2000);
    
    for(int i = 0; i < 5; i++) {
      if(radar.begin(Serial1)) break;
      delay(500);
    }
    
    radar.setMaxValues(0, 0, 0);
    delay(500);
  }
  
  Serial.println("✓ Setup complete!");
  Serial.print("Spot ID: ");
  Serial.println(spotID);
  
  // Show initial Spot ID
  displaySpotID();
}

void loop() {
  // Always check button and encoder
  checkButton();
  readEncoder();
  
  // If in edit mode, don't do detection
  if (editMode) {
    delay(10);  // Small delay to reduce CPU usage
    return;
  }
  
  // Normal detection mode
  bool radarDetected = digitalRead(OUT_PIN);
  
  if (radarDetected == HIGH) {
    bool vehicleConfirmed = verifyWithToF();
    
    if (vehicleConfirmed) {
      Serial.println("🚗 VEHICLE DETECTED");
    } else {
      Serial.println("⚠️  False alarm");
    }
    
    delay(1000);
  } else {
    delay(100);
  }
}