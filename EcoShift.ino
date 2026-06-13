#include <WiFiNINA.h>       // Wi-Fi library
#include <PubSubClient.h>   // MQTT library
#include <Wire.h>           // I2C protocol library
#include <limits.h>         // ULONG_MAX
#include "rgb_lcd.h"        // LCD library

// Hardware

// ------------------------------------------Hardware variables------------------------------------------
// Inputs
const int clutchPin = 2;
const int buttonPin = 3;
const int pressureSensorPin = A3;

// Outputs
const int gearChangeSuccessLed = 10;
const int gearWarningLed = 9;
const int ecuWarningLed = 8;
const int warningBuzzer = 21;

// LCD
const int lcdColumns = 16;
const int lcdRows = 2;

// ------------------------------------------System configuration variables------------------------------------------
// Driving constraints
const int lowestGear = 1;
const int highestGear = 6;
const int highestTrackedGear = highestGear - 1;
const int stationarySpeed = 0;
const float idleThrottlePosition = 13.50;

// Button
const int longPressThreshold = 1000;

// Gear detection
const int invalidGear = -99;
const int reversePressureThreshold = 750;
const int reverseDetectionMaxSpeed = 10;
const int gearDetectionDelay = 250;
const int firstGearMinRatio = 110;
const int firstGearMaxRatio = 145;
const int secondGearMinRatio = 69;
const int secondGearMaxRatio = 85;
const int thirdGearMinRatio = 48;
const int thirdGearMaxRatio = 60;
const int fourthGearMinRatio = 35;
const int fourthGearMaxRatio = 43;
const int fifthGearMinRatio = 28;
const int fifthGearMaxRatio = 33;
const int sixthGearMinRatio = 22;
const int sixthGearMaxRatio = 27;

// RPM thresholds
const int firstGearMaxRpm = 2000;
const int secondGearMaxRpm = 2200;
const int thirdGearMaxRpm = 2200;
const int fourthGearMaxRpm = 2100;
const int fifthGearMaxRpm = 2100;

// Violation timers
const int rpmUpshiftExceededDuration = 3000;
const int rpmDownshiftExceededDuration = 5000;

// Debugging
const int debugPrintInterval = 1000;

// ECU communication
const String speedPid = "010D";
const String rpmPid = "010C";
const String throttlePid = "0111";
const String speedResponsePrefix = "410D";
const String rpmResponsePrefix = "410C";
const String throttleResponsePrefix = "4111";
const int ecuResponseDelay = 100;

// ECU alerts
const int ecuFailureToneFrequency = 300;
const int ecuFailureAlertDuration = 1500;
const int ecuReconnectDuration = 5000;

// RPM violation alerts
const int rpmViolationBaseFrequency = 500;
const int rpmViolationFrequencyStep = 400;
const int rpmViolationFrequencyIncreaseInterval = 4;
const int rpmViolationToneDuration = 1000;

// Gear change alerts
const int gearChangeLedDuration = 1000;

// LCD message durations
const int gearResyncMessageDuration = 3000;
const int summaryTitleDuration = 3000;
const int warningDuration = 3000;
const int ecoScoreDuration = 4000;
const int violationHeadingDuration = 2500;
const int violationDisplayDuration = 2000;
const int noViolationDuration = 3000;
const int adviceHeadingDuration = 2500;
const int adviceScrollDuration = 2500;

// ------------------------------------------Runtime state variables------------------------------------------
// Input flags
volatile bool clutchPressed = false;
volatile bool buttonPressed = false;
volatile bool buttonReleased = false;

// Button state
unsigned long buttonPressStart = 0;
bool buttonShortPressed = false;
bool buttonLongPressed = false;

// Gear state
int currentGear = 0;
int previousGear;
int previousDisplayedGear = invalidGear;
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
unsigned long rpmViolationTimeByGear[highestTrackedGear] = {0};
unsigned long activeDrivingTimeByGear[highestGear] = {0};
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

// Wi-Fi credentials
#define WIFI_SSID "XXXXXXXX"      // Redacted network name
#define WIFI_PASSWORD "XXXXXXXX"  // Redacted network password

// MQTT broker details
#define MQTT_SERVER "broker.emqx.io"
#define MQTT_PORT 1883

// Wi-Fi and MQTT client
WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);
  while (!Serial);

  Serial.println("Starting up EcoShift");

  // Configure LCD and print welcome message
  lcd.begin(lcdColumns, lcdRows);
  showLcdMessage("Welcome to", "EcoShift", 0, 3000);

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
  
  // Set MQTT Server
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setBufferSize(1024);

  Serial.print("MQTT Buffer Size: ");
  Serial.println(mqttClient.getBufferSize());

  // Print ECU configuration notice to serial monitor and LCD
  Serial.println("Configuring ECU...");
  showLcdMessage("Configuring", "ECU...", 0, 0);

  // Configure the OBD-II interface and initialise communication with the vehicle ECU
  initialiseEcu();

  // Print ECU configuration completion notice to serial monitor and LCD
  Serial.println("ECU ready");
  showLcdMessage("ECU ready", "", 0, 2000);
  displayCurrentGearLcd();

  // Initialise drive tracking variables
  updateEcuData();
  previousGear = currentGear;
  previousUpdateTime = millis();
}

// ------------------------------------------MQTT functions------------------------------------------
// Connects to the MQTT broker used to send drive summaries to driver's phone
void connectMQTT() {
  if (mqttClient.connected()) {
    return;
  }

  Serial.println("Connecting to MQTT...");

  if (mqttClient.connect("EcoShiftArduino")) {
    Serial.println("Connected to MQTT Broker");
  }
}

// Connects to Wi-Fi to send drive summaries via MQTT
void connectWifi() {
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    Serial.print("WiFi Status: ");
  Serial.println(WiFi.status());
    delay(1000);
    Serial.println("Connecting to WiFi...");
    showLcdMessage("Connecting to", "WiFi...", 0, 0);
  }
}

// ------------------------------------------LCD functions------------------------------------------
// Clears the top LCD row and displays the given message
void topLineLcd(String message) {
  lcdLine1 = message;

  lcd.setCursor(0, 0);

  // Clear row
  lcd.print("                ");

  // Print message
  lcd.setCursor(0, 0);
  lcd.print(message);
}

// Clears the bottom LCD row and displays the given message
void bottomLineLcd(String message) {
  lcdLine2 = message;

  lcd.setCursor(0, 1);

  // Clear row
  lcd.print("                ");

  // Print message
  lcd.setCursor(0, 1);
  lcd.print(message);
}

// Displays message on both LCD rows for a given duration
void showLcdMessage(String line1, String line2, int displayDuration, int delayDuration) {
  topLineLcd(line1);
  bottomLineLcd(line2);

  lcdLine1 = line1;
  lcdLine2 = line2;

  lcdMessageActive = true;

  // Use millis() to time message display while allowing other functions to continue running
  lcdMessageStart = millis();
  lcdMessageDuration = displayDuration;

  // Use delay() only when a short blocking pause will not affect system operation
  delay(delayDuration);
}

// Updates the LCD message timer and clears expired messages
void updateLcdMessage() {
  if (!lcdMessageActive) {
    return;
  }

  // If the message display duration has elapsed, clear the message and display the current gear
  if (millis() - lcdMessageStart >= lcdMessageDuration) {
    lcdMessageActive = false;

    previousDisplayedGear = invalidGear;

    displayCurrentGearLcd();

    bottomLineLcd("");
  }
}

// Displays a message on the given LCD row, showing long messages in two parts
void scrollLcdMessage(int row, String message, int delayTime) {
  // If message fits
  if (message.length() <= lcdColumns) {
    lcd.setCursor(0, row);
    lcd.print("                ");

    lcd.setCursor(0, row);
    lcd.print(message);

    delay(delayTime);

    return;
  }

  // First half of message
  lcd.setCursor(0, row);
  lcd.print("                ");

  lcd.setCursor(0, row);
  lcd.print(message.substring(0, lcdColumns));

  delay(delayTime);

  // Second half of message
  lcd.setCursor(0, row);
  lcd.print("                ");

  lcd.setCursor(0, row);
  lcd.print(message.substring(lcdColumns));

  delay(delayTime);
}

// Clears the LCD using a left-to-right wipe animation
void lcdWashEffect(int delayTime) {
  for (int col = 0; col < lcdColumns + 1; col++) {
    // Top row
    if (col < lcdColumns) {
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

// Displays the current gear on the LCD
void displayCurrentGearLcd() {
  // Only update if gear changed
  if (currentGear != previousDisplayedGear) {
    previousDisplayedGear = currentGear;

    topLineLcd("Gear: " + getGearDisplayText(currentGear));
  }
}

// Displays the completed drive summary, warnings, eco-score, and driving advice on the LCD
void displayDriveSummaryLcd(int washEffectDuration) {
  bool violationsRecorded = false;

  showLcdMessage("Drive Summary", "", 0, summaryTitleDuration);

  // Display accuracy warnings if a gear resynchronisation or ECU dropout occurred
  if (gearResyncUsed || ecuFailureOccurred) {
    if (gearResyncUsed) {
      showLcdMessage("[!]", "Gear resync used", 0, warningDuration);
    }

    if (ecuFailureOccurred) {
      showLcdMessage("[!]", "ECU signal lost", 0, warningDuration);
    }

    showLcdMessage("[!] Eco-score", "accuracy reduced", 0, warningDuration);
  }

  lcdWashEffect(washEffectDuration);

  // Calculate and display eco-score
  showLcdMessage("Eco-score:", String(getEcoScore()) + "%", 0, ecoScoreDuration);

  lcdWashEffect(washEffectDuration);

  // Display RPM violation time by gear
  showLcdMessage("RPM violation", "time:", 0, violationHeadingDuration);

  for (int i = 0; i < highestTrackedGear; i++) {
    unsigned long seconds = rpmViolationTimeByGear[i] / 1000;
    
    // Display recorded RPM violation time for each gear
    if (seconds > 0) {
      showLcdMessage("Gear " + String(i + 1) + ":", String(seconds) + " sec", 0, violationDisplayDuration);
      violationsRecorded = true;
    }
  }

  // No RPM violations recorded, display message
  if (!violationsRecorded) {
    showLcdMessage("No RPM", "violations", 0, noViolationDuration);
  }

  // Calculate and display personalised driving advice
  lcdWashEffect(washEffectDuration);
  showLcdMessage("Recommended", "improvements:", 0, adviceHeadingDuration);

  topLineLcd("Advice:");
  scrollLcdMessage(1, getEcoAdvice(rpmViolationTimeByGear), adviceScrollDuration);
}

// ------------------------------------------LED functions------------------------------------------
// Turns on an LED for a given duration
void turnOnTimedLed(TimedLed &led, unsigned long onDuration) {
  led.active = true;

  // Record the LED start time and duration
  led.startTime = millis();
  led.duration = onDuration;

  // Turn LED on
  digitalWrite(led.pin, HIGH);
}

// Updates the LED timer and turns the LED off when its duration expires
void updateTimedLed(TimedLed &led) {
  // If the LED has been on for the defined duration
  if (led.active && millis() - led.startTime >= led.duration) {

    // Turn LED off
    digitalWrite(led.pin, LOW);

    led.active = false;
  }
}

// Activates a flashing LED (wrapper function for naming consistency)
void startFlashingLed(FlashingLed &led) {
  led.active = true;
}

// Deactivates a flashing LED
void stopFlashingLed(FlashingLed &led) {
  led.active = false;
  led.state = false;

  digitalWrite(led.pin, LOW);
}

// Updates the flashing LED state based on its flash interval
void updateFlashingLed(FlashingLed &led) {
  if (!led.active) {
    return;
  }

  // Alternate the LED between on and off states to create a flashing effect
  if (millis() - led.lastToggle >= led.interval) {
    // Toggle
    led.state = !led.state;

    led.lastToggle = millis();

    digitalWrite(led.pin, led.state);
  }
}

// ------------------------------------------Buzzer functions------------------------------------------
// Sounds the buzzer at the given frequency and duration, or silences it
void setBuzzer(bool state, int frequency, int duration) {
  if (state) {
    // Sound buzzer
    tone(warningBuzzer, frequency);

    buzzerActive = true;

    // Record the buzzer start time and duration
    buzzerStart = millis();
    buzzerDuration = duration;
  }
  
  else {
    // Silence buzzer
    noTone(warningBuzzer);

    buzzerActive = false;
  }
}

// Updates the buzzer timer and turns the buzzer off when its duration expires
void updateBuzzer() {
  // If the buzzer has been on for the defined duration
  if (buzzerActive && millis() - buzzerStart >= buzzerDuration) {

    // Turn buzzer off
    noTone(warningBuzzer);

    buzzerActive = false;
  }
}

// ------------------------------------------Alert functions------------------------------------------

// Handles alerts when ECU communication is lost or restored
void ecuFailureAlerts() {
  static bool alertPlayed = false;
  static bool previousDropoutState = false;
  bool dropoutActive = ecuDropout();

  // If ECU disconnects
  if (dropoutActive) {
    if (!alertPlayed) {
      alertPlayed = true;

      // Turn on warning LED and sound buzzer
      digitalWrite(ecuWarningLed, HIGH);
      setBuzzer(true, ecuFailureToneFrequency, ecuFailureAlertDuration);
    }

    // Display warning on LCD
    showLcdMessage("[!] WARNING", "ECU signal lost", 0, ecuFailureAlertDuration);
    updateBuzzer();
  }
  
  // If ECU reconnects
  if (!dropoutActive && previousDropoutState) {
    alertPlayed = false;

    // Turn off warning LED and turn on success LED for 5 secs
    digitalWrite(ecuWarningLed, LOW);
    turnOnTimedLed(gearSuccess, ecuReconnectDuration);

    previousDisplayedGear = invalidGear;

    // Display current gear on top line of LCD
    displayCurrentGearLcd();

    // Display reconnection message on bottom line of LCD for 5 secs
    showLcdMessage(lcdLine1, "ECU reconnected", ecuReconnectDuration, 0);
  }

  previousDropoutState = dropoutActive;
}

// Displays high RPM warning/upshift alert on LCD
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

// Handles alerts when an RPM violation is active
void violationAlerts() {
  static int alertCount = 0;
  static bool previousFlashState = false;
  static bool previousViolationState = false;
  int buzzerFrequency = rpmViolationBaseFrequency + ((alertCount / rpmViolationFrequencyIncreaseInterval) * rpmViolationFrequencyStep);

  // No active violation
  if (!rpmViolationActive) {

    // Deactivate alerts when the RPM violation ends
    if (previousViolationState) {
      stopFlashingLed(gearWarningFlash);
      setBuzzer(false, 0, 0);
      bottomLineLcd("");

      alertCount = 0;
    }

    previousViolationState = false;
    return;
  }

  // Start flashing warning LED
  if (!gearWarningFlash.active) {
    startFlashingLed(gearWarningFlash);
  }

  // Update LCD warning message when the LED state changes
  if (gearWarningFlash.state != previousFlashState) {
    setWarningLcd(gearWarningFlash.state);
  }

  // Sound buzzer each time the LED flashes on
  if (gearWarningFlash.state && !previousFlashState) {
    setBuzzer(true, buzzerFrequency, rpmViolationToneDuration);

    // Track buzzer tones to increase frequency after every four tones
    alertCount++;
  }

  previousFlashState = gearWarningFlash.state;
  previousViolationState = true;
}

// ------------------------------------------ECU communication functions------------------------------------------
// Sends a command to the ECU and waits for a response
void sendEcuCommand(String command, int delayTime) {
  Serial1.println(command);
  delay(delayTime);
}

// Cleans raw ECU responses for easier processing
String cleanEcuResponse(String response) {
  response.trim();

  response.replace("\r", "");
  response.replace("\n", "");
  response.replace(" ", "");

  return response;
}

// Sends a PID request to ECU and returns the cleaned response
String getEcuResponse(String pid) {
  String ecuResponse = "";

  Serial1.println(pid);

  // Give ECU time to respond
  delay(ecuResponseDelay);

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
// Converts a raw ECU speed response into a speed value
int convertSpeedResponse(String response) {
  if (response.startsWith(speedResponsePrefix)) {
    // Gets speed byte
    String AString = response.substring(4, 6);  

    // Converts hex to decimal
    int speed = strtol(AString.c_str(), NULL, 16);

    return speed;
  }

  return -1;
}

// Retrieves the current vehicle speed from the ECU
int getCurrentSpeed() {
  String ecuResponse = getEcuResponse(speedPid);

  return convertSpeedResponse(ecuResponse);
}

// ------------------------------------------RPM data functions------------------------------------------
// Converts a raw ECU RPM response into an RPM value
float convertRpmResponse(String response) {
  if (response.startsWith(rpmResponsePrefix)) {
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

// Retrieves the current engine RPM from the ECU
float getCurrentRpm() {
  String ecuResponse = getEcuResponse(rpmPid);

  return convertRpmResponse(ecuResponse);
}

// ------------------------------------------Throttle data functions------------------------------------------
// Converts a raw ECU throttle response into an throttle position value
float convertThrottleResponse(String response) {
  if (response.startsWith(throttleResponsePrefix)) {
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

// Retrieves the current throttle position from the ECU
float getCurrentThrottle() {
  String ecuResponse = getEcuResponse(throttlePid);

  return convertThrottleResponse(ecuResponse);
}

// ------------------------------------------ECU management functions------------------------------------------
// Updates live vehicle data and handles ECU communication failures
void updateEcuData() {
  // Retrieve current vehicle data
  currentThrottlePosition = getCurrentThrottle();
  currentSpeed = getCurrentSpeed();
  currentRpm = getCurrentRpm();

  // If ECU disconnects
  if (ecuDropout()) {
    // Retain failure flag for drive summary warnings
    ecuFailureOccurred = true;
    
    // Activate ECU communication loss alerts
    ecuFailureAlerts();

    // Attempt to reinitialise ECU communication
    initialiseEcu();
  }
}

// Determines whether ECU communication has been lost based on invalid sensor readings
bool ecuDropout() {
  return (currentSpeed == -1 && currentRpm == -1.0 && currentThrottlePosition == -1.0);
}

// Configures the OBD-II interface and initialises ECU communication
void initialiseEcu() {
  // Send OBD-II interface configuration and ECU warm-up commands
  sendEcuCommand("ATZ", 3000);
  sendEcuCommand("ATE0", 1000);
  sendEcuCommand("ATL0", 1000);
  sendEcuCommand("ATS0", 1000);
  sendEcuCommand("ATH0", 1000);
  sendEcuCommand("ATSP0", 3000);
  sendEcuCommand("010D", 5000);

  // Clear any remaining startup data from the serial buffer
  while (Serial1.available()) {
    Serial1.read();
  }
}

// ------------------------------------------Gear detection functions------------------------------------------
// Detects gear changes while the clutch is pressed and identifies reverse gear selection
void detectGearShift() {
  int currentPressure = analogRead(pressureSensorPin);

  if (clutchPressed) {
    // If reverse gear pressure is detected while travelling below the reverse detection speed limit
    if (currentPressure >= reversePressureThreshold && currentSpeed < reverseDetectionMaxSpeed) {
      
      // Mark reverse as selected
      reverseSelected = true;
      
      // Set current gear to reverse
      currentGear = -1;
    }
    else {
      reverseSelected = false;
    }

    // Mark that a gear change is in progress
    shifting = true;
  }
}

// Completes a gear change once the clutch is released
void completeGearShift() {
  if (shifting && !clutchPressed) {
    // Allow drivetrain and ECU readings to stabilise
    delay(gearDetectionDelay);

    // Determine newly selected gear
    currentGear = getCurrentGear();

    // Activate gear change confirmation LED
    turnOnTimedLed(gearSuccess, gearChangeLedDuration);

    // Clear reverse flag after selecting a forward gear
    if (currentGear > 0) {
      reverseSelected = false;
    }

    Serial.print("New gear: ");
    Serial.println(currentGear);

    // Clear gear change state
    shifting = false;
  }
}

// Determines the current gear using the RPM-to-speed ratio
int getCurrentGear() {
  // Maintain reverse gear while reverse remains selected
  if (reverseSelected && currentSpeed < reverseDetectionMaxSpeed) {
    return -1;
  }

  // Neutral when the vehicle is stationary (also prevents divide-by-zero)
  if (currentSpeed <= stationarySpeed) {
    return 0;
  }

  // Invalid ECU data
  if (currentRpm <= 0 || currentSpeed <= 0) {
    return currentGear;
  }

  float currentRatio = currentRpm / currentSpeed;

  // 1st gear
  if (currentRatio >= firstGearMinRatio && currentRatio <= firstGearMaxRatio) {
    return 1;
  }

  // 2nd gear
  if (currentRatio >= secondGearMinRatio && currentRatio <= secondGearMaxRatio) {
    return 2;
  }

  // 3rd gear
  if (currentRatio >= thirdGearMinRatio && currentRatio <= thirdGearMaxRatio) {
    return 3;
  }

  // 4th gear
  if (currentRatio >= fourthGearMinRatio && currentRatio <= fourthGearMaxRatio) {
    return 4;
  }

  // 5th gear
  if (currentRatio >= fifthGearMinRatio && currentRatio <= fifthGearMaxRatio) {
    return 5;
  }

  // 6th gear
  if (currentRatio >= sixthGearMinRatio && currentRatio <= sixthGearMaxRatio) {
    return 6;
  }

  // Assume neutral when throttle is at idle
  if (currentThrottlePosition <= idleThrottlePosition) {
    return 0;
  }

  // No valid ratio match, retain current gear
  return currentGear;
}

// Displays a gear value as R, N, or a gear number
String getGearDisplayText(int gear) {
  // Reverse
  if (gear == -1) {
    return "R";
  }

  // Neutral
  if (gear == 0) {
    return "N";
  }

  // Forward gears
  return String(gear);
}

// ------------------------------------------RPM violation detection functions------------------------------------------
// Determines the RPM limit threshold for the defined gear (no limit for top gear)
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

    // Reverse, neutral, 6th gear, or invalid gear (no RPM limit applies)
    default:
      return 0;
  }
}

// Detects whether RPM has exceeded the threshold for the current gear
void updateRpmViolation() {
  int gear = currentGear;
  float rpm = currentRpm;
  int maxRpm = getMaxRpm(gear);

  // No RPM limit applies in the current gear (reverse, neutral, 6th, or invalid)
  if (maxRpm == 0) {
    rpmViolationActive = false;
    rpmViolationStart = ULONG_MAX;

    return;
  }

  // RPM exceeds the threshold for the current gear
  if (rpm >= maxRpm) {
    // Start violation timer when RPM exceeds the limit
    if (rpmViolationStart == ULONG_MAX) {
      rpmViolationStart = millis();
    }

    // Activate the RPM violation after the allowed duration is exceeded
    if (millis() - rpmViolationStart >= currentRpmExceededDuration) {
      rpmViolationActive = true;
    }

    // Continue timing until the violation duration is reached
    else {
      rpmViolationActive = false;
      rpmViolationStart = ULONG_MAX;
    }
  }
}

// Resets RPM violation tracking and updates timing when a gear change occurs
void resetViolationsOnGearChange() {
  int gear = currentGear;

  // If the gear has changed
  if (gear != previousGear) {

    // Apply longer RPM violation timing after a downshift
    if (gear < previousGear) {
      currentRpmExceededDuration = rpmDownshiftExceededDuration;
    }

    // Apply shorter RPM violation timing after an upshift
    else if (gear > previousGear) {
      currentRpmExceededDuration = rpmUpshiftExceededDuration;
    }

    // Reset RPM violation tracking for the new gear
    rpmViolationActive = false;
    rpmViolationStart = ULONG_MAX;

    previousGear = gear;
  }
}

// Determines whether the vehicle is actively being driven
bool isActivelyDriving() {
  // Throttle is above idle, vehicle is moving, forward gear is engaged, clutch is released, and ECU communication is active
  return (currentThrottlePosition > idleThrottlePosition && currentSpeed > stationarySpeed && currentGear >= lowestGear && !clutchPressed && !ecuDropout());
}

// Updates active driving time totals
void updateActiveDrivingTime() {
  if (isActivelyDriving()) {
    activeDrivingTime += timeSinceLastUpdate;

    // Track active driving time for the current gear if between 1st and 5th gear
    if (currentGear >= lowestGear && currentGear <= highestGear) {
      activeDrivingTimeByGear[currentGear - 1] += timeSinceLastUpdate;
    }
  }
}

// Updates RPM violation time totals
void updateViolationTimes() {
  int gear = currentGear;

  // Do not track violations if not actively driving
  if (!isActivelyDriving()) {
    return;
  }

  // Record RPM violation time while a violation is active
  if (rpmViolationActive) {
    // Track RPM violation time for the current gear if between 1st and 5th gear
    if (gear >= lowestGear && gear <= highestTrackedGear) {
      rpmViolationTimeByGear[gear - 1] += timeSinceLastUpdate;
    }
  }
}

// ------------------------------------------Drive summary functions------------------------------------------
// Calculates the final eco-score from active driving time and recorded RPM violations
int getEcoScore() {
  unsigned long totalViolationTime = 0;

  // No active driving time recorded (also prevents divide-by-zero)
  if (activeDrivingTime == 0) {
    return 100;
  }

  // Sum RPM violation time across all tracked gears
  for (int i = 0; i < highestTrackedGear; i++) {
    totalViolationTime += rpmViolationTimeByGear[i];
  }

  // Calculate the percentage of active driving spent in violation
  float violationPercentage = ((float)totalViolationTime / activeDrivingTime) * 100.0;

  // Deduct the rounded violation percentage from a perfect score
  int ecoScore = 100 - round(violationPercentage);

  // Prevent negative scores
  if (ecoScore < 0) {
    ecoScore = 0;
  }

  return ecoScore;
}

// Generates driving advice based on RPM violations by gear
String getEcoAdvice(unsigned long violationTimeByGear[]) {
  unsigned long highestViolationTime = 0;
  int highestViolationGear = 0;

  // Find the gear responsible for the largest share of RPM violations
  for (int i = 0; i < highestTrackedGear; i++) {
    if (violationTimeByGear[i] > highestViolationTime) {
      highestViolationTime = violationTimeByGear[i];
      highestViolationGear = i + 1;
    }
  }

  // No RPM violations recorded
  if (highestViolationTime == 0) {
    return "Efficient shifting maintained";
  }

  // Recommend earlier upshifts in the gear with the most RPM violations
  return "Earlier upshifts in gear " + String(highestViolationGear);
}

// Builds the MQTT drive summary message sent to the driver's phone
String buildMqttDriveSummary() {
  unsigned long totalViolationTime = 0;
  String summary = "Drive Summary\n\n";

  // Add accuracy warnings if a gear resynchronisation or ECU dropout occurred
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

  // Sum RPM violation time across all tracked gears
  for (int i = 0; i < highestTrackedGear; i++) {
    totalViolationTime += rpmViolationTimeByGear[i];
  }

  // Add total drive time and RPM violation time
  summary += "Total drive time: ";
  summary += String(activeDrivingTime / 1000);
  summary += " sec\n";

  summary += "Total RPM violation time: ";
  summary += String(totalViolationTime / 1000);
  summary += " sec\n\n";

  summary += "RPM violation time by gear:\n";

  // Add RPM violation time for each gear
  for (int i = 0; i < highestTrackedGear; i++) {
    summary += "Gear ";
    summary += String(i + 1);
    summary += ": ";
    summary += String(rpmViolationTimeByGear[i] / 1000);
    summary += " sec\n";
  }

  // Add final eco-score and recommended improvements
  summary += "\nFinal eco-score: ";
  summary += String(getEcoScore());
  summary += "%\n\n";

  summary += "Recommended improvements:\n";
  summary += getEcoAdvice(rpmViolationTimeByGear);

  return summary;
}

// Publishes the completed drive summary to the MQTT broker
void publishDriveSummary() {
  String summary = buildMqttDriveSummary();

  // Check payload size before publishing (must be smaller than the MQTT buffer size)
  Serial.print("Summary length: ");
  Serial.println(summary.length());

  // Publish drive summary to the EcoShift MQTT topic
  bool success = mqttClient.publish("ecoshift/ecoscore", summary.c_str());

  Serial.print("Publish success: ");
  Serial.println(success);
}

// ------------------------------------------Timing functions------------------------------------------
// Updates elapsed time since the previous loop iteration
void updateTiming() {
  // Get current system uptime
  unsigned long currentTime = millis();

  // Calculate time elapsed since the last update
  timeSinceLastUpdate = currentTime - previousUpdateTime;

  // Store current time for the next update
  previousUpdateTime = currentTime;
}

// ------------------------------------------Button functions------------------------------------------
// Handles button presses and determines whether they are short or long presses
void handleButtonPress() {
  static bool timingPress = false;

  if (buttonPressed) {
    buttonPressed = false;

    // Start timing a new button press
    if (!timingPress) {
      timingPress = true;
      buttonPressStart = millis();
    }
  }

  if (buttonReleased) {
    buttonReleased = false;

    // Calculate button press duration when released
    if (timingPress) {
      timingPress = false;

      unsigned long pressDuration = millis() - buttonPressStart;

      Serial.print("Duration: ");
      Serial.println(pressDuration);

      // Short press detected
      if (pressDuration < longPressThreshold) {
        buttonShortPressed = true;
      }
      
      // Long press detected
      else {
        buttonLongPressed = true;
      }
    }
  }
}

// Detects when a drive has been completed
void detectDriveFinished() {
  // End drive when the vehicle is stationary and a long button press is detected
  if (vehicleStationary() && buttonLongPressed) {
    driveFinished = true;
    buttonLongPressed = false;

    Serial.println("Drive finished");
  }
}

// Recalculates the current gear when a gear resynchronisation is requested
void detectGearResync() {
  if (buttonShortPressed) {
    // Retain resync flag for drive summary warnings
    gearResyncUsed = true;

    // Calculate current gear
    currentGear = getCurrentGear();

    // Display resynced gear on LCD for 3 secs
    showLcdMessage("Resynced Gear: " + getGearDisplayText(currentGear), "", gearResyncMessageDuration, 0);

    Serial.print("Resynced gear: ");
    Serial.println(currentGear);

    buttonShortPressed = false;
  }
}

// Determines whether the vehicle is stationary
bool vehicleStationary() {
  // Vehicle is in neutral, stationary, clutch released, and throttle at idle
  return (currentGear == 0 && currentSpeed <= stationarySpeed && !clutchPressed && currentThrottlePosition <= idleThrottlePosition);
}

// ------------------------------------------Debugging functions------------------------------------------
// Prints active driving time and loop timing information to the Serial Monitor for debugging
void printActiveDrivingTimeDebug() {
  Serial.print("Actively Driving: ");
  Serial.print(isActivelyDriving());

  Serial.print(" | Active Driving Time: ");
  Serial.print(activeDrivingTime / 1000);
  Serial.print(" sec");

  Serial.print(" | Current Loop Time: ");
  Serial.print(timeSinceLastUpdate);
  Serial.println(" ms");

  Serial.println();
}

// Prints gear detection data to the Serial Monitor for debugging
void printGearDetectionDebug() {
  Serial.print("Gear: ");
  Serial.print(currentGear);

  Serial.print(" | Clutch: ");
  Serial.print(clutchPressed);

  Serial.print(" | Reverse: ");
  Serial.print(reverseSelected);

  Serial.println();
}

// Prints live vehicle data and gear ratios to the Serial Monitor for debugging
void printVehicleDataDebug() {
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
  }
  else {
    Serial.println("N/A");
  }

  Serial.println();
}

// Prints RPM violation status and timing information to the Serial Monitor for debugging
void printRpmViolationDebug() {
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
  } 
  else {
    Serial.println(millis() - rpmViolationStart);
  }
}

// ------------------------------------------Loop function------------------------------------------
void loop() {
  static unsigned long lastDebugPrint = 0;

  // Timing
  updateTiming();
  
  // Button handling
  handleButtonPress();
  detectGearResync();
  detectDriveFinished();

  // ECU and gear detection
  updateEcuData();
  detectGearShift();
  completeGearShift();

  // RPM violation detection and tracking
  resetViolationsOnGearChange();
  updateRpmViolation();
  updateActiveDrivingTime();
  updateViolationTimes();

  // Driver alerts
  violationAlerts();
  ecuFailureAlerts();

  // Output updates
  updateTimedLed(gearSuccess);
  updateTimedLed(ecuWarning);
  updateFlashingLed(gearWarningFlash);
  updateBuzzer();
  updateLcdMessage();
  displayCurrentGearLcd();

  // Display and send the drive summary once when the drive is completed
  if (driveFinished && !summaryPrinted) {
    displayDriveSummaryLcd(50);
    
    // Connect to Wi-Fi and MQTT before sending the drive summary
    connectWifi();
    connectMQTT();
    
    publishDriveSummary();

    // Prevent the summary from being displayed and sent again
    summaryPrinted = true;
  }
  
  // Print debug information once per second
  if (millis() - lastDebugPrint >= debugPrintInterval) {
    Serial.println();
    Serial.println("------------------Loop Debug------------------");

    printActiveDrivingTimeDebug();
    printGearDetectionDebug();
    printVehicleDataDebug();
    printRpmViolationDebug();

    Serial.println("---------------------------------------------");

    // Record time of last debug print
    lastDebugPrint = millis();
  }
}

// ------------------------------------------ISR functions------------------------------------------
// ISR function that updates the clutch pressed flag when a clutch interrupt is triggered
void clutchISR() {
  clutchPressed = !digitalRead(clutchPin);
}

// ISR function that sets button press and release flags when a button interrupt is triggered
void buttonISR() {
  // Button pressed
  if (digitalRead(buttonPin) == LOW) {
    buttonPressed = true;
  }
  
  // Button released
  else {
    buttonReleased = true;
  }
}
