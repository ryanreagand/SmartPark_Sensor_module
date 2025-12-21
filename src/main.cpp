#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <HardwareSerial.h> 
#define OLED_RESET -1
#define SDA_PIN 8
#define SCL_PIN 9
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define RX_PIN 20
#define TX_PIN 21
#define DE_PIN 10
#define RED_LED_PIN 0
#define GREEN_LED_PIN 1
#define CLK_PIN 5
#define DT_PIN 6
#define SW_PIN 7
#define TRIGGER_PIN 2
#define ECHO_PIN 3
#define OUTPUT_PIN 4
#define TOFTRESHOLD 1000
#define ULTRASONIC_TRESHOLD 1000
#define ULTRASONIC_TIMEOUT 15000
#define RADAR_DEBOUNCE 2000
#define BUTTON_DEBOUNCE 50
VL53L0X sensor;
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
HardwareSerial RS485Serial(1);

char spotID[5] = "    "; 
bool setupComplete = false;
int editpos = 0;
int charindex = 0;
const char charSet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 ";
int charsetsize = 37;

bool tofinit = false;
bool ultrasonicinit = false;
bool OCCUPIED = false;
bool lastOccupiedState = false;

volatile int lastCLK = HIGH;
bool lastButtonState = HIGH;
unsigned long lastButtonPress = 0;
volatile unsigned long lastEncodeTime = 0;
unsigned long lastRadarDetection = 0;
String inputBuffer = "";
void updateLED() {
  digitalWrite(RED_LED_PIN, OCCUPIED ? HIGH : LOW);
  digitalWrite(GREEN_LED_PIN, OCCUPIED ? LOW : HIGH);
}

void setRS485(bool mode) {
  digitalWrite(DE_PIN, mode);
  if (mode == HIGH) delayMicroseconds(50);
}

void sendRS485() {
  String currentID = String(spotID);
  currentID.trim();
  String response = currentID + ":" + (OCCUPIED ? "OCCUPIED" : "VACANT");
  
  setRS485(HIGH);
  RS485Serial.println(response);
  RS485Serial.flush(); 
  setRS485(LOW);
}

void handleRS485() {
  while (RS485Serial.available()) {
    char c = (char)RS485Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuffer.length() > 0) {
        String myID = String(spotID);
        myID.trim();
        inputBuffer.trim();
        if (inputBuffer.equals(myID)) {
          sendRS485();
        }
        inputBuffer = "";
      }
    } else {
      inputBuffer += c;
      if (inputBuffer.length() > 10) inputBuffer = "";
    }
  }
}

long readUltrasonic() {
  digitalWrite(TRIGGER_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIGGER_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIGGER_PIN, LOW);
  
  long duration = pulseIn(ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT);
  if (duration == 0) return 9999; 
  return (duration * 0.343) / 2;
}

bool fastVerify() {
  int votes = 0;
  if (tofinit) {
    uint16_t dist = sensor.readRangeSingleMillimeters();
    if (!sensor.timeoutOccurred() && dist < TOFTRESHOLD) votes++;
  }
  if (ultrasonicinit) {
    if (readUltrasonic() < ULTRASONIC_TRESHOLD) votes++;
  }
  return (votes > 0); 
}

int findCharIndex(char c) {
  for (int i = 0; i < charsetsize; i++) if (charSet[i] == c) return i;
  return 0;
}

void displayspot() {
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
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(15, 0);
  display.println("SET SPOT ID");
  display.setTextSize(3);
  display.setCursor(20, 10);
  for (int i = 0; i < 4; i++) {
    if (i == editpos) {
      display.setTextColor(SSD1306_BLACK, SSD1306_WHITE); // Highlighted
      display.print(spotID[i]);
      display.setTextColor(SSD1306_WHITE);
    } else {
      display.print(spotID[i]);
    }
  }
  display.display();
}

void readSetupEncoder() {
  int currentCLK = digitalRead(CLK_PIN);
  if (currentCLK != lastCLK && currentCLK == LOW) {
    if (millis() - lastEncodeTime > 5) {
      if (digitalRead(DT_PIN) == HIGH) {
        charindex++;
        if (charindex >= charsetsize) charindex = 0;
      } else {
        charindex--;
        if (charindex < 0) charindex = charsetsize - 1;
      }
      spotID[editpos] = charSet[charindex];
      displaySetupMode();
      lastEncodeTime = millis();
    }
  }
  lastCLK = currentCLK;
}

void checkSetupButton() {
  bool currentButtonState = digitalRead(SW_PIN);
  if (currentButtonState == LOW && lastButtonState == HIGH) {
    if (millis() - lastButtonPress > BUTTON_DEBOUNCE) {
      lastButtonPress = millis();
      editpos++;
      if (editpos >= 4) {
        setupComplete = true;
        display.clearDisplay();
        display.setTextSize(2);
        display.setCursor(20, 8);
        display.println("SAVED!");
        display.display();
        delay(1000);
      } else {
        charindex = findCharIndex(spotID[editpos]);
        displaySetupMode();
      }
      while(digitalRead(SW_PIN) == LOW) delay(10);
    }
  }
  lastButtonState = currentButtonState;
}

// ===== MAIN PROGRAM =====

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  RS485Serial.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
  
  pinMode(DE_PIN, OUTPUT);
  setRS485(LOW);
  
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(OUTPUT_PIN, INPUT);
  pinMode(TRIGGER_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(CLK_PIN, INPUT_PULLUP);
  pinMode(DT_PIN, INPUT_PULLUP);
  pinMode(SW_PIN, INPUT_PULLUP);

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  displaySetupMode();
  while (!setupComplete) {
    readSetupEncoder();
    checkSetupButton();
  }
  sensor.setTimeout(200);
  if (sensor.init()) {
    sensor.setMeasurementTimingBudget(50000);
    tofinit = true;
  }
  if (readUltrasonic() < 4000) ultrasonicinit = true;

  displayspot();
  updateLED();
}

void loop() {
  handleRS485();
  static unsigned long lastLogicCheck = 0;
  if (millis() - lastLogicCheck > 500) {
    lastLogicCheck = millis();

    bool radarActive = (digitalRead(OUTPUT_PIN) == HIGH);

    if (radarActive) {
      OCCUPIED = fastVerify();
      lastRadarDetection = millis();
    } else {
      if (millis() - lastRadarDetection > RADAR_DEBOUNCE) {
        OCCUPIED = false;
      }
    }
    if (OCCUPIED != lastOccupiedState) {
      updateLED();
      displayspot(); 
      lastOccupiedState = OCCUPIED;
      Serial.println(OCCUPIED ? "Status: OCCUPIED" : "Status: VACANT");
    }
  }
}