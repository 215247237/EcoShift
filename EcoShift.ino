#include <WiFiNINA.h>
#include <PubSubClient.h>   // MQTT library
#include <Wire.h>     // I2C protocol library
#include <limits.h>   // For ULONG_MAX
#include "rgb_lcd.h"  // LCD display library

// Inputs
const int clutchPin = 2;
const int buttonPin = 3;
const int pressureSensorPin = A3;

// Outputs
const int gearChangeSuccessLed = 10;
const int gearWarningLed = 9;
const int ecuWarningLed = 8;
const int warningBuzzer = 21;

// Driving constraints
const int lowestGear = 1;
const int highestGear = 6;
const int highestTrackedGear = highestGear - 1;
const int stationarySpeed = 0;
const float idleThrottlePosition = 13.50;

// Sensor threshold
const int reversePressureThreshold = 750;

// RPM thresholds
const int firstGearMaxRpm = 2000;  
const int secondGearMaxRpm = 2200;  
const int thirdGearMaxRpm = 2200;   
const int fourthGearMaxRpm = 2100;  
const int fifthGearMaxRpm = 2100;  

// Violation timers
const int rpmUpshiftExceededDuration = 3000;        // Milliseconds over RPM threshold after upshift
const int rpmDownshiftExceededDuration = 5000;      // Milliseconds over RPM threshold after downshift

// Input flags
volatile bool clutchPressed = false;
volatile bool buttonPressed = false;
volatile bool buttonReleased = false;

// Button
unsigned long buttonPressStart = 0;
bool buttonShortPressed = false;
bool buttonLongPressed = false;


// Gear state
int currentGear = 0;
int previousGear;
int previousDisplayedGear = -99;
bool shifting = false;
bool reverseSelected = false;
bool gearResyncUsed = false;

// ECU data
float currentThrottlePosition = 0;
int currentSpeed = 0;
float currentRpm = 0;
bool ecuFailureOccurred = false;

// RPM violation tracking
int currentRpmExceededDuration = rpmUpshiftExceededDuration;
unsigned long rpmViolationStart = ULONG_MAX;
bool rpmViolationActive = false;

// Eco-score tracking
unsigned long rpmViolationTimeByGear[5] = { 0 };
unsigned long activeDrivingTimeByGear[6] = { 0 };
unsigned long activeDrivingTime = 0;

// Drive timers
unsigned long previousUpdateTime = 0;
unsigned long timeSinceLastUpdate = 0;

// Drive summary
bool driveFinished = false;
bool summaryPrinted = false;

// LCD state
String lcdLine1 = "";
String lcdLine2 = "";
bool lcdMessageActive = false;
unsigned long lcdMessageStart = 0;
unsigned long lcdMessageDuration = 0;

// Buzzer state
bool buzzerActive = false;
unsigned long buzzerStart = 0;
unsigned long buzzerDuration = 0;

// LED that stays on for a fixed duration
struct TimedLed {
  int pin;
  bool active;
  unsigned long startTime;
  unsigned long duration;
};

// LED that repeatedly flashes on and off
struct FlashingLed {
  int pin;
  bool active;
  bool state;
  unsigned long lastToggle;
  unsigned long interval;
};

// Timed and flashing LED instances
TimedLed ecuWarning = { ecuWarningLed, false, 0, 0 };
TimedLed gearSuccess = { gearChangeSuccessLed, false, 0, 0 };
FlashingLed gearWarningFlash = { gearWarningLed, false, false, 0, 1000 };

// Create LCD display object
rgb_lcd lcd;

// WiFi Credentials
#define WIFI_SSID "XXXXXXXXX" // REDACTED NETWORK NAME
#define WIFI_PASSWORD "XXXXXXXXX" // REDACTED NETWORK PASSWORD

#define MQTT_SERVER "broker.emqx.io"
#define MQTT_PORT 1883

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);
  while (!Serial);

  Serial.println("Starting up EcoShift");

  // Configure LCD and print welcome message
  lcd.begin(16, 2);
  showLcdMessage("Welcome to", "EcoShift", 3000);
  delay(5000);

  // Input initialisations
  pinMode(clutchPin, INPUT_PULLUP);
  pinMode(buttonPin, INPUT_PULLUP);

  // Output initialisations
  pinMode(gearWarningLed, OUTPUT);
  pinMode(ecuWarningLed, OUTPUT);
  pinMode(gearChangeSuccessLed, OUTPUT);
  pinMode(warningBuzzer, OUTPUT);

  // Interrupt configurations
  attachInterrupt(digitalPinToInterrupt(clutchPin), clutchISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(buttonPin), buttonISR, CHANGE);


  
  //connectWifi();
  
  Serial.println("Connected to WiFi");

  // Set MQTT Server
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setBufferSize(1024);

  Serial.print("MQTT Buffer Size: ");
  Serial.println(mqttClient.getBufferSize());

  // Connect to MQTT
  //connectMQTT();

  // Print ECU configuration notice to serial monitor and LCD
  Serial.println("Configuring ECU...");
  showLcdMessage("Configuring", "ECU...", 0);

  initialiseEcu();

  // Print ECU configuration completion notice to serial monitor and LCD
  Serial.println("ECU ready");
  showLcdMessage("ECU ready", "", 2000);
  delay(2000);
  displayCurrentGearLcd();

  // Initialise drive tracking variables
  updateEcuData();
  previousGear = currentGear;
  previousUpdateTime = millis();
}

// ------------------------------------------MQTT functions------------------------------------------
// Function to connect to MQTT Broker
void connectMQTT() {

  if (mqttClient.connected()) {
    return;
  }

  Serial.println("Connecting to MQTT...");

  if (mqttClient.connect("EcoShiftArduino")) {
    Serial.println("Connected to MQTT Broker");
  }
}

void updateMQTTConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  connectMQTT();

  mqttClient.loop();
}

void connectWifi() {
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    Serial.print("WiFi Status: ");
  Serial.println(WiFi.status());
    delay(1000);
    Serial.println("Connecting to WiFi...");
    showLcdMessage("Connecting to", "WiFi...", 0);
  }
}

void updateWiFiConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

// ------------------------------------------LCD functions------------------------------------------

void topLineLcd(String message) {
  lcdLine1 = message;

  lcd.setCursor(0, 0);

  lcd.print("                ");

  lcd.setCursor(0, 0);
  lcd.print(message);
}

void bottomLineLcd(String message) {
  lcdLine2 = message;

  lcd.setCursor(0, 1);

  lcd.print("                ");

  lcd.setCursor(0, 1);
  lcd.print(message);
}

void showLcdMessage(String line1, String line2, int displayDuration) {
  topLineLcd(line1);
  bottomLineLcd(line2);

  lcdLine1 = line1;
  lcdLine2 = line2;

  lcdMessageActive = true;

  lcdMessageStart = millis();
  lcdMessageDuration = displayDuration;
}

void updateLcdMessage() {
  if (!lcdMessageActive) {
    return;
  }

  if (millis() - lcdMessageStart >= lcdMessageDuration) {
    lcdMessageActive = false;

    previousDisplayedGear = -99;

    displayCurrentGearLcd();

    bottomLineLcd("");
  }
}

void scrollLcdMessage(int row, String message, int delayTime) {
  // Message fits
  if (message.length() <= 16) {

    lcd.setCursor(0, row);
    lcd.print("                ");

    lcd.setCursor(0, row);
    lcd.print(message);

    delay(delayTime);

    return;
  }

  // First half
  lcd.setCursor(0, row);
  lcd.print("                ");

  lcd.setCursor(0, row);
  lcd.print(message.substring(0, 16));

  delay(delayTime);

  // Second half
  lcd.setCursor(0, row);
  lcd.print("                ");

  lcd.setCursor(0, row);
  lcd.print(message.substring(16));

  delay(delayTime);
}

void lcdWashEffect(int delayTime) {
  for (int col = 0; col < 17; col++) {

    // Top row
    if (col < 16) {
      lcd.setCursor(col, 0);
      lcd.print(" ");
    }

    // Bottom row one column behind
    if (col > 0) {
      lcd.setCursor(col - 1, 1);
      lcd.print(" ");
    }

    delay(delayTime);
  }
}

// Displays current gear on LCD display
void displayCurrentGearLcd() {
  // Only update if gear changed
  if (currentGear != previousDisplayedGear) {
    previousDisplayedGear = currentGear;

    // Reverse
    if (currentGear == -1) {
      topLineLcd("Gear: R");
    }

    // Neutral
    else if (currentGear == 0) {
      topLineLcd("Gear: N");
    }

    // Forward gears
    else {
      topLineLcd("Gear: " + String(currentGear));
    }
  }
}

void displayDriveSummaryLcd(int delayTime) {
  showLcdMessage("Drive Summary", "", 3000);
  delay(3000);

  if (gearResyncUsed || ecuFailureOccurred) {
    if (gearResyncUsed) {
      showLcdMessage("[!]", "Gear resync used", 3000);
      delay(3000);
    }

    if (ecuFailureOccurred) {
      showLcdMessage("[!]", "ECU signal lost", 3000);
      delay(3000);
    }

    showLcdMessage("[!] Eco-score", "accuracy reduced", 3000);
    delay(3000);
  }

  lcdWashEffect(delayTime);

  showLcdMessage("Eco-score:", String(getEcoScore()) + "%", 4000);
  delay(4000);

  lcdWashEffect(delayTime);
  showLcdMessage("RPM violation", "time:", 2500);
  delay(2500);

  for (int i = 0; i < highestTrackedGear; i++) {
    unsigned long seconds = rpmViolationTimeByGear[i] / 1000;

    if (seconds > 0) {
      showLcdMessage("Gear " + String(i + 1) + ":", String(seconds) + " sec", 2000);
      delay(2000);
    }
    else {
      showLcdMessage("No RPM", "violations", 0);
      delay(3000);
    }
  }

  lcdWashEffect(delayTime);

  int rpmAdvicePercentages[5];

  getViolationBreakdown(rpmViolationTimeByGear, rpmAdvicePercentages);

  lcdWashEffect(delayTime);
  showLcdMessage("Recommended", "improvements:", 2500);
  delay(2500);

  topLineLcd("Advice:");
  scrollLcdMessage(1, getEcoAdvice(rpmAdvicePercentages), 2500);
  delay(2500);
}

// ------------------------------------------LED functions------------------------------------------

void turnOnTimedLed(TimedLed &led, unsigned long onDuration) {
  led.active = true;

  led.startTime = millis();
  led.duration = onDuration;

  digitalWrite(led.pin, HIGH);
}

void updateTimedLed(TimedLed &led) {
  if (led.active && millis() - led.startTime >= led.duration) {

    digitalWrite(led.pin, LOW);

    led.active = false;
  }
}

void startFlashingLed(FlashingLed &led) {
  led.active = true;
}

void stopFlashingLed(FlashingLed &led) {
  led.active = false;
  led.state = false;

  digitalWrite(led.pin, LOW);
}

void updateFlashingLed(FlashingLed &led) {
  if (!led.active) {
    return;
  }

  if (millis() - led.lastToggle >= led.interval) {
    led.state = !led.state;

    led.lastToggle = millis();

    digitalWrite(led.pin, led.state);
  }
}

// ------------------------------------------Buzzer functions------------------------------------------

void setBuzzer(bool state, int frequency, int duration) {
  if (state) {
    tone(warningBuzzer, frequency);

    buzzerActive = true;

    buzzerStart = millis();
    buzzerDuration = duration;
  } else {
    noTone(warningBuzzer);

    buzzerActive = false;
  }
}

void updateBuzzer() {
  if (buzzerActive && millis() - buzzerStart >= buzzerDuration) {

    noTone(warningBuzzer);

    buzzerActive = false;
  }
}

// ------------------------------------------Alert functions------------------------------------------

void ecuFailureAlerts() {
  static bool alertPlayed = false;
  static bool previousDropoutState = false;
  bool dropoutActive = ecuDropout();

  // LIVE ECU dropout state
  if (dropoutActive) {
    if (!alertPlayed) {
      alertPlayed = true;

      digitalWrite(ecuWarningLed, HIGH);
      setBuzzer(true, 300, 1500);
    }

    topLineLcd("[!] WARNING");

    bottomLineLcd("ECU signal lost");

    delay(1500);
    updateBuzzer();
  }
  // ECU reconnected
  if (!dropoutActive && previousDropoutState) {
    alertPlayed = false;
    digitalWrite(ecuWarningLed, LOW);
    turnOnTimedLed(gearSuccess, 5000);

    previousDisplayedGear = -99;
    displayCurrentGearLcd();

    showLcdMessage(lcdLine1, "ECU reconnected", 5000);
  }

  previousDropoutState = dropoutActive;
}

void setWarningLcd(bool state) {
  // First second
  if (state) {
    bottomLineLcd("High RPM");
  }
  // Second second
  else {
    bottomLineLcd("Upshift Now");
  }
}

void violationAlerts() {
  static int alertCount = 0;
  static bool previousFlashState = false;
  static bool previousViolationState = false;
  int buzzerFrequency = 500 + ((alertCount / 4) * 400);

  // No active violation
  if (!rpmViolationActive) {
    if (previousViolationState) {
      stopFlashingLed(gearWarningFlash);
      setBuzzer(false, 0, 0);
      bottomLineLcd("");

      alertCount = 0;
    }

    previousViolationState = false;
    return;
  }

  if (!gearWarningFlash.active) {
    startFlashingLed(gearWarningFlash);
  }

  if (gearWarningFlash.state != previousFlashState) {
    setWarningLcd(gearWarningFlash.state);
  }

  if (gearWarningFlash.state && !previousFlashState) {
    setBuzzer(true, buzzerFrequency, 1000);
    alertCount++;
  }

  previousFlashState = gearWarningFlash.state;
  previousViolationState = true;
}

// ------------------------------------------ECU communication functions------------------------------------------

void sendEcuCommand(String command, int delayTime) {
  Serial1.println(command);
  delay(delayTime);
}

String cleanEcuResponse(String response) {
  response.trim();

  response.replace("\r", "");
  response.replace("\n", "");
  response.replace(" ", "");

  return response;
}

String getEcuResponse(String pid) {
  String ecuResponse = "";

  Serial1.println(pid);
  delay(100);  // Give ECU time to respond

  // Read ECU response
  while (Serial1.available()) {
    char c = Serial1.read();

    if (c != '>') {
      ecuResponse += c;
    }
  }

  // Clean ECU response
  ecuResponse = cleanEcuResponse(ecuResponse);
  return ecuResponse;
}

// ------------------------------------------Speed data functions------------------------------------------

int convertSpeedResponse(String response) {
  if (response.startsWith("410D")) {
    String AString = response.substring(4, 6);      // Gets speed byte
    int speed = strtol(AString.c_str(), NULL, 16);  // Converts hex to decimal

    return speed;
  }

  return -1;
}

int getCurrentSpeed() {
  String ecuResponse = getEcuResponse("010D");

  return convertSpeedResponse(ecuResponse);
}

// ------------------------------------------RPM data functions------------------------------------------

float convertRpmResponse(String response) {
  if (response.startsWith("410C")) {
    // Gets RPM bytes
    String AString = response.substring(4, 6);
    String BString = response.substring(6, 8);

    // Converts hex to decimal
    int A = strtol(AString.c_str(), NULL, 16);
    int B = strtol(BString.c_str(), NULL, 16);

    // Calculates RPM
    float rpm = ((A * 256) + B) / 4.0;

    return rpm;
  }

  return -1.0;
}

float getCurrentRpm() {
  String ecuResponse = getEcuResponse("010C");

  return convertRpmResponse(ecuResponse);
}

// ------------------------------------------Throttle data functions------------------------------------------

float convertThrottleResponse(String response) {
  if (response.startsWith("4111")) {
    // Gets throttle byte
    String AString = response.substring(4, 6);

    // Converts hex to decimal
    int A = strtol(AString.c_str(), NULL, 16);

    // Calculates throttle %
    float throttlePercent = (100.0 * A) / 255.0;

    return throttlePercent;
  }

  return -1.0;
}

float getCurrentThrottle() {
  String ecuResponse = getEcuResponse("0111");

  return convertThrottleResponse(ecuResponse);
}

// ------------------------------------------ECU management functions------------------------------------------

void updateEcuData() {
  currentThrottlePosition = getCurrentThrottle();
  currentSpeed = getCurrentSpeed();
  currentRpm = getCurrentRpm();

  if (ecuDropout()) {
    ecuFailureOccurred = true;
    ecuFailureAlerts();
    initialiseEcu();
  }
}

bool ecuDropout() {
  return (currentSpeed == -1 && currentRpm == -1.0 && currentThrottlePosition == -1.0);
}

// ------------------------------------------Gear detection functions------------------------------------------

void detectGearShift() {
  int currentPressure = analogRead(pressureSensorPin);

  if (clutchPressed) {

    if (currentPressure >= reversePressureThreshold &&
        currentSpeed < 10) {

      reverseSelected = true;
      currentGear = -1;
    }

    else {
      reverseSelected = false;
    }

    shifting = true;
  }
}

void completeGearShift() {
  if (shifting && !clutchPressed) {
    delay(250);

    currentGear = getCurrentGear();
    turnOnTimedLed(gearSuccess, 1000);

    if (currentGear > 0) {
      reverseSelected = false;
    }

    Serial.print("New gear: ");
    Serial.println(currentGear);

    shifting = false;
  }
}

// Estimates current gear using RPM-to-speed ratio
int getCurrentGear() {
  if (reverseSelected && currentSpeed < 10) {
    //reverseSelected = false;                        // TEST THIS
    return -1;
  }

  if (currentSpeed <= stationarySpeed) {  // Prevent divide-by-zero
    return 0;
  }

  // Invalid ECU data
  if (currentRpm <= 0 || currentSpeed <= 0) {
    return currentGear;
  }

  float currentRatio = currentRpm / currentSpeed;

  // 1st gear
  if (currentRatio >= 110 && currentRatio <= 145) {
    return 1;
  }

  // 2nd gear
  if (currentRatio >= 69 && currentRatio <= 85) {
    return 2;
  }

  // 3rd gear
  if (currentRatio >= 48 && currentRatio <= 60) {
    return 3;
  }

  // 4th gear
  if (currentRatio >= 35 && currentRatio <= 43) {
    return 4;
  }

  // 5th gear
  if (currentRatio >= 28 && currentRatio <= 33) {
    return 5;
  }

  // 6th gear
  if (currentRatio >= 22 && currentRatio <= 27) {
    return 6;
  }

  //if (currentThrottlePosition <= idleThrottlePosition) {         // CHECK
    //return 0;
  //}

  // No valid match
  return currentGear;
}

bool inReverse() {
  int pressureValue = analogRead(pressureSensorPin);

  return (pressureValue >= reversePressureThreshold && currentSpeed < 7 && clutchPressed);
}

// ------------------------------------------RPM violation detection functions------------------------------------------
// Returns RPM limit threshold for current gear (no limit for top gear)
int getMaxRpm(int gear) {
  switch (gear) {
    case 1:
      return firstGearMaxRpm;

    case 2:
      return secondGearMaxRpm;

    case 3:
      return thirdGearMaxRpm;

    case 4:
      return fourthGearMaxRpm;

    case 5:
      return fifthGearMaxRpm;

    default:
      return 0;  // Current gear is reverse, neutral, sixth, or undefined
  }
}

// Returns whether RPM threshold has been exceeded for too long
void updateRpmViolation() {
  int gear = currentGear;
  float rpm = currentRpm;
  int maxRpm = getMaxRpm(gear);

  if (maxRpm == 0) {  // If current gear is reverse, neutral, sixth, or undefined
    rpmViolationActive = false;
    rpmViolationStart = ULONG_MAX;

    return;
  }

  if (rpm >= maxRpm) {
    // Start violation timer
    if (rpmViolationStart == ULONG_MAX) {
      rpmViolationStart = millis();
    }

    // Check if violation duration has been exceeded
    if (millis() - rpmViolationStart >= currentRpmExceededDuration) {
      rpmViolationActive = true;
    }
  } else {
    rpmViolationActive = false;  // Reset timer if RPM returns below threshold
    rpmViolationStart = ULONG_MAX;
  }
}

// Reset RPM violation flags and timestamps when gear changes
void resetViolationsOnGearChange() {
  int gear = currentGear;

  // If gear has changed
  if (gear != previousGear) {

    // Downshift detected
    if (gear < previousGear) {
      currentRpmExceededDuration = rpmDownshiftExceededDuration;
    }

    // Upshift detected
    else if (gear > previousGear) {
      currentRpmExceededDuration = rpmUpshiftExceededDuration;
    }

    rpmViolationActive = false;
    rpmViolationStart = ULONG_MAX;

    previousGear = gear;
  }
}

bool isActivelyDriving() {
  return (currentThrottlePosition > idleThrottlePosition && currentSpeed > stationarySpeed && currentGear >= lowestGear && !clutchPressed && !ecuDropout());
}

void updateActiveDrivingTime() {
  if (isActivelyDriving()) {
    activeDrivingTime += timeSinceLastUpdate;

    if (currentGear >= lowestGear && currentGear <= highestGear) {
      activeDrivingTimeByGear[currentGear - 1] += timeSinceLastUpdate;
    }
  }
}

void updateViolationTimes() {
  int gear = currentGear;

  if (!isActivelyDriving()) {
    return;
  }

  if (rpmViolationActive) {
    if (gear >= lowestGear && gear <= highestTrackedGear) {
      rpmViolationTimeByGear[gear - 1] += timeSinceLastUpdate;
    }
  }
}

// ------------------------------------------Eco-score functions------------------------------------------

int getEcoScore() {
  // Prevent divide-by-zero
  if (activeDrivingTime == 0) {
    return 100;
  }

  // Total violation time
  unsigned long totalViolationTime = 0;

  // RPM violations
  for (int i = 0; i < highestTrackedGear; i++) {
    totalViolationTime += rpmViolationTimeByGear[i];
  }

  // Calculate violation percentage
  float violationPercentage = ((float)totalViolationTime / activeDrivingTime) * 100.0;

  // Eco score
  int ecoScore = 100 - round(violationPercentage);

  // Prevent negative scores
  if (ecoScore < 0) {
    ecoScore = 0;
  }

  return ecoScore;
}

void getViolationBreakdown(unsigned long violationTimeByGear[], int violationPercentageByGear[]) {
  unsigned long totalViolationTime = 0;

  // Calculate total violation time
  for (int i = 0; i < highestTrackedGear; i++) {
    totalViolationTime += violationTimeByGear[i];
  }

  // Calculate percentage breakdown
  for (int i = 0; i < highestTrackedGear; i++) {
    if (totalViolationTime > 0) {
      violationPercentageByGear[i] = round(((float)violationTimeByGear[i] / totalViolationTime) * 100.0);
    } else {
      violationPercentageByGear[i] = 0;
    }
  }
}

String getEcoAdvice(int violationPercentageByGear[]) {
  int highestViolationPercentage = 0;
  int highestViolationGear = 0;

  // Find gear with highest violation percentage
  for (int i = 0; i < highestTrackedGear; i++) {
    if (violationPercentageByGear[i] > highestViolationPercentage) {
      highestViolationPercentage = violationPercentageByGear[i];
      highestViolationGear = i + 1;
    }
  }

  // No violations recorded
  if (highestViolationPercentage == 0) {
    return "Efficient shifting maintained";
  }

  return "Earlier upshifts in gear " + String(highestViolationGear);
}

String buildMqttDriveSummary() {
  String summary = "Drive Summary\n\n";

  if (gearResyncUsed || ecuFailureOccurred) {
    summary += "Warning: ";

    if (gearResyncUsed) {
      summary += "Gear resynchronisation performed";
    }

    if (gearResyncUsed && ecuFailureOccurred) {
      summary += ", ";
    }

    if (ecuFailureOccurred) {
      summary += "ECU signal lost";
    }

    summary += "\nEco-score accuracy may be affected.\n\n";
  }

  unsigned long totalViolationTime = 0;

  for (int i = 0; i < highestTrackedGear; i++) {
    totalViolationTime += rpmViolationTimeByGear[i];
  }

  summary += "Total drive time: ";
  summary += String(activeDrivingTime / 1000);
  summary += " sec\n";

  summary += "Total RPM violation time: ";
  summary += String(totalViolationTime / 1000);
  summary += " sec\n\n";

  summary += "RPM violation time by gear:\n";

  for (int i = 0; i < highestTrackedGear; i++) {
    summary += "Gear ";
    summary += String(i + 1);
    summary += ": ";
    summary += String(rpmViolationTimeByGear[i] / 1000);
    summary += " sec\n";
  }

  int rpmAdvicePercentages[5];
  getViolationBreakdown(rpmViolationTimeByGear, rpmAdvicePercentages);

  summary += "\nFinal eco-score: ";
  summary += String(getEcoScore());
  summary += "%\n\n";

  summary += "Recommended improvements:\n";
  summary += getEcoAdvice(rpmAdvicePercentages);

  return summary;
}

// ------------------------------------------Timing functions------------------------------------------

void updateTiming() {
  unsigned long currentTime = millis();

  timeSinceLastUpdate = currentTime - previousUpdateTime;

  previousUpdateTime = currentTime;
}

// ------------------------------------------Button functions------------------------------------------

void handleButtonPress() {
  static bool timingPress = false;

  if (buttonPressed) {
    buttonPressed = false;

    if (!timingPress) {
      timingPress = true;
      buttonPressStart = millis();
    }
  }

  if (buttonReleased) {
    buttonReleased = false;

    if (timingPress) {
      timingPress = false;

      unsigned long pressDuration = millis() - buttonPressStart;

      Serial.print("Duration: ");
      Serial.println(pressDuration);

      if (pressDuration < 1000) {
        buttonShortPressed = true;
      } else {
        buttonLongPressed = true;
      }
    }
  }
}

void detectDriveFinished() {
  if (vehicleStationary() && buttonLongPressed) {
    driveFinished = true;
    buttonLongPressed = false;

    Serial.println("Drive finished");
  }
}

void detectGearResync() {
  if (buttonShortPressed) {
    gearResyncUsed = true;

    currentGear = getCurrentGear();

    // Reverse
    if (currentGear == -1) {
      showLcdMessage("Resynced Gear: R", "", 3000);
    }

    // Neutral
    else if (currentGear == 0) {
      showLcdMessage("Resynced Gear: N", "", 3000);
    }

    // Forward gears
    else {
      showLcdMessage("Resynced Gear: " + String(currentGear), "", 3000);
      Serial.print("Resynced gear: ");
      Serial.println(currentGear);
    }

    buttonShortPressed = false;
  }
}

bool vehicleStationary() {
  return (currentGear == 0 && currentSpeed <= stationarySpeed &&!clutchPressed && currentThrottlePosition <= idleThrottlePosition);
}

void initialiseEcu() {
  // ECU configuration and warmup request
  sendEcuCommand("ATZ", 3000);
  sendEcuCommand("ATE0", 1000);
  sendEcuCommand("ATL0", 1000);
  sendEcuCommand("ATS0", 1000);
  sendEcuCommand("ATH0", 1000);
  sendEcuCommand("ATSP0", 3000);
  sendEcuCommand("010D", 5000);

  // Clear ECU startup junk
  while (Serial1.available()) {
    Serial1.read();
  }
}

// ------------------------------------------Debugging functions------------------------------------------

void printActiveDrivingDebug() {
  Serial.print("Actively driving: ");
  Serial.print(isActivelyDriving());

  Serial.print("   | Throttle: ");
  Serial.print(currentThrottlePosition);

  Serial.print("   | Speed: ");
  Serial.print(currentSpeed);

  Serial.print("   | Gear: ");
  Serial.print(currentGear);

  Serial.print("   | Clutch: ");
  Serial.print(clutchPressed);

  Serial.print("   | Active driving time: ");
  Serial.print(activeDrivingTime / 1000);
  Serial.println(" sec");
}

void printGearDebug() {
  Serial.print("Gear: ");
  Serial.print(currentGear);

  Serial.print("   | RPM: ");
  Serial.print(currentRpm);

  Serial.print("   | Speed: ");
  Serial.print(currentSpeed);

  Serial.print("   | Pressure: ");
  Serial.print(analogRead(pressureSensorPin));

  Serial.print("   | Ratio: ");

  if (currentSpeed > 0) {
    Serial.print(currentRpm / currentSpeed);
  } else {
    Serial.print("N/A");
  }

  Serial.println();
}

void printDriveSummaryDebug() {
  unsigned long totalViolationTime = 0;

  for (int i = 0; i < highestTrackedGear; i++) {
    totalViolationTime += rpmViolationTimeByGear[i];
  }

  int rpmAdvicePercentages[5];
  getViolationBreakdown(rpmViolationTimeByGear, rpmAdvicePercentages);

  Serial.println();
  Serial.println("========== DRIVE SUMMARY ==========");

  if (gearResyncUsed) {
    Serial.println("[WARNING] Gear resync used");
  }

  if (ecuFailureOccurred) {
    Serial.println("[WARNING] ECU signal lost");
  }

  if (gearResyncUsed || ecuFailureOccurred) {
    Serial.println("[WARNING] Eco-score accuracy reduced");
    Serial.println();
  }

  Serial.print("Active Driving Time: ");
  Serial.print(activeDrivingTime / 1000);
  Serial.println(" sec");

  Serial.print("Total Violation Time: ");
  Serial.print(totalViolationTime / 1000);
  Serial.println(" sec");

  Serial.println();
  Serial.println("Violation Time By Gear:");

  for (int i = 0; i < highestTrackedGear; i++) {
    Serial.print("  Gear ");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.print(rpmViolationTimeByGear[i] / 1000);
    Serial.println(" sec");
  }

  Serial.println();

  Serial.print("Eco Score: ");
  Serial.print(getEcoScore());
  Serial.println("%");

  Serial.print("Advice: ");
  Serial.println(getEcoAdvice(rpmAdvicePercentages));

  Serial.println("===================================");
  Serial.println();
}

void publishDriveSummary() {
  String summary = buildMqttDriveSummary();

  Serial.print("Summary length: ");
  Serial.println(summary.length());

  bool success =
    mqttClient.publish(
      "ecoshift/ecoscore",
      summary.c_str()
    );

  Serial.print("Publish success: ");
  Serial.println(success);
}

void printViolationDebug() {

  Serial.println();
  Serial.println("========== VIOLATION DEBUG ==========");

  Serial.print("Gear: ");
  Serial.println(currentGear);

  Serial.print("Previous Gear: ");
  Serial.println(previousGear);

  Serial.print("RPM: ");
  Serial.println(currentRpm);

  Serial.print("Max RPM: ");
  Serial.println(getMaxRpm(currentGear));

  Serial.print("Over Threshold: ");
  Serial.println(currentRpm >= getMaxRpm(currentGear));

  Serial.print("RPM Violation Active: ");
  Serial.println(rpmViolationActive);

  Serial.print("RPM Violation Timer: ");

  if (rpmViolationStart == ULONG_MAX) {
    Serial.println("Not Running");
  } else {
    Serial.println(millis() - rpmViolationStart);
  }

  Serial.print("Violation Duration Required: ");
  Serial.println(currentRpmExceededDuration);

  Serial.print("Shifting: ");
  Serial.println(shifting);

  Serial.print("Reverse Selected: ");
  Serial.println(reverseSelected);

  Serial.print("Clutch Pressed: ");
  Serial.println(clutchPressed);

  Serial.print("Throttle: ");
  Serial.println(currentThrottlePosition);

  Serial.print("Speed: ");
  Serial.println(currentSpeed);

  Serial.print("Ratio: ");

  if (currentSpeed > 0) {
    Serial.println(currentRpm / currentSpeed);
  } else {
    Serial.println("N/A");
  }

  Serial.print("Active Driving: ");
  Serial.println(isActivelyDriving());

  Serial.println("=====================================");
}

void printClutchDebug() {
  Serial.print("Clutch Pressed: ");
  Serial.print(clutchPressed);

  Serial.print(" | Limit Switch: ");
  Serial.println(digitalRead(clutchPin));
}

// ------------------------------------------Loop function------------------------------------------
void loop() {
  updateTiming();

  handleButtonPress();

  detectGearResync();
  detectDriveFinished();

  updateEcuData();

  detectGearShift();
  completeGearShift();

  resetViolationsOnGearChange();

  updateRpmViolation();

  updateActiveDrivingTime();
  updateViolationTimes();

  violationAlerts();
  ecuFailureAlerts();

  updateTimedLed(gearSuccess);
  updateTimedLed(ecuWarning);

  updateFlashingLed(gearWarningFlash);

  updateBuzzer();

  updateLcdMessage();

  displayCurrentGearLcd();

  if (driveFinished && !summaryPrinted) {
    displayDriveSummaryLcd(50);
    
    connectWifi();
    connectMQTT();
    
    publishDriveSummary();

    summaryPrinted = true;
  }
  
static unsigned long lastDebugPrint = 0;

if (millis() - lastDebugPrint >= 1000) {

  Serial.println();
  Serial.println("------------------Loop Debug------------------");

  Serial.print("Actively Driving: ");
  Serial.print(isActivelyDriving());

  Serial.print(" | Active Driving Time: ");
  Serial.print(activeDrivingTime / 1000);
  Serial.print(" sec");

  Serial.print(" | Current Loop Time: ");
  Serial.print(timeSinceLastUpdate);
  Serial.println(" ms");

  Serial.println();

  Serial.print("Gear: ");
  Serial.print(currentGear);

  Serial.print(" | Clutch: ");
  Serial.print(clutchPressed);

  Serial.print(" | Reverse: ");
  Serial.print(reverseSelected);

  Serial.println();

  Serial.print("RPM: ");
  Serial.print(currentRpm);

  Serial.print(" | Speed: ");
  Serial.print(currentSpeed);

  Serial.print(" | Throttle: ");
  Serial.print(currentThrottlePosition);

  Serial.print(" | Pressure: ");
  Serial.print(analogRead(pressureSensorPin));

  Serial.print(" | Ratio: ");

  if (currentSpeed > 0) {
    Serial.println(currentRpm / currentSpeed);
  } else {
    Serial.println("N/A");
  }

  Serial.println();

  Serial.print("RPM Violation: ");
  Serial.print(rpmViolationActive);

  Serial.print(" | Timer: ");

  Serial.print("Violations | ");

for (int i = 0; i < highestTrackedGear; i++) {
  Serial.print("G");
  Serial.print(i + 1);
  Serial.print(":");
  Serial.print(rpmViolationTimeByGear[i] / 1000);
  Serial.print("s ");

}
Serial.println();

  if (rpmViolationStart == ULONG_MAX) {
    Serial.println("Not Running");
  } else {
    Serial.println(millis() - rpmViolationStart);
  }

  Serial.println("---------------------------------------------");

  //lastDebugPrint = millis();

  //static unsigned long lastDebugPrint = 0;

//if (millis() - lastDebugPrint >= 500) {

  //printGearDebug();
  //printActiveDrivingDebug();
  //printViolationDebug();
  //printClutchDebug();

  lastDebugPrint = millis();
//}
}
}

// ------------------------------------------ISR functions------------------------------------------
// ISR function that sets flag when clutch engagement interrupt is triggered
void clutchISR() {
  clutchPressed = !digitalRead(clutchPin);
}

void buttonISR() {
  if (digitalRead(buttonPin) == LOW) {
    buttonPressed = true;
  } else {
    buttonReleased = true;
  }
}
