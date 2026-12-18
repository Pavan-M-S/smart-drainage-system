/*
================================================================================
                ABPS NANDYAL - SMART DRAINAGE SYSTEM (ESP32)
                           WIRING & CONNECTION GUIDE
================================================================================
  IMPORTANT:
  - All pin numbers are defined in the "USER PIN CONFIGURATION" section below.
  - Wi-Fi credentials are stored in "include/secrets.h".
  - Make sure ALL components share a COMMON GROUND (GND).

  1. POWER DISTRIBUTION (Breadboard Power Supply Module - 5V Rail)
     - Power all components directly from the Breadboard Power Supply (+5V & GND
       rails) instead of drawing power from the ESP32 pins to reduce load on the
       ESP32 regulator.
     - Breadboard (+5V Rail) ---> * ESP32 VIN (5V) (or power ESP32 via USB)
                                  * L298N +12V/VMS & +5V (remove 5V-EN jumper if
                                    feeding regulated 5V directly to +5V logic)
                                  * Servo VCC (5V)
                                  * HC-SR04 VCC (5V)
                                  * I2C LCD VCC (5V)
     - Breadboard (GND Rail) ---> Common GND (ESP32, L298N, Servo, HC-SR04, LCD,
                                  Buzzer, Red LED, Green LED)

  2. L298N MOTOR DRIVER & N20 MESH LIFTING MOTOR
     - L298N OUT1      ---> N20 Motor Terminal (+)
     - L298N OUT2      ---> N20 Motor Terminal (-)
     - L298N ENA       ---> ESP32 PIN_MOTOR_ENA (GPIO 23 - PWM Speed Control)
     - L298N IN1       ---> ESP32 PIN_MOTOR_IN1 (GPIO 19)
     - L298N IN2       ---> ESP32 PIN_MOTOR_IN2 (GPIO 4)  [GPIO 21 reserved for I2C SDA]

  3. SERVO MESH FLIPPER ARM
     - Servo Signal    ---> ESP32 PIN_SERVO (GPIO 13)
     - Servo VCC       ---> Breadboard +5V Rail
     - Servo GND       ---> Breadboard GND Rail

  4. HC-SR04 ULTRASONIC SENSOR
     - HC-SR04 VCC     ---> Breadboard +5V Rail
     - HC-SR04 GND     ---> Breadboard GND Rail
     - HC-SR04 TRIG    ---> ESP32 PIN_TRIG (GPIO 5)
     - HC-SR04 ECHO    ---> ESP32 PIN_ECHO (GPIO 18)
       *TIP: ESP32 GPIOs are 3.3V logic. Use a voltage divider (1k + 2k ohm)
             on ECHO to protect the ESP32 pin from 5V.

  5. 16x2 I2C LCD DISPLAY (PCF8574 BACKPACK)
     - LCD VCC         ---> Breadboard +5V Rail
     - LCD GND         ---> Breadboard GND Rail
     - LCD SDA         ---> ESP32 PIN_I2C_SDA (GPIO 21)
     - LCD SCL         ---> ESP32 PIN_I2C_SCL (GPIO 22)

  6. BUZZER (ALERT SOUNDER)
     - Buzzer (+)      ---> ESP32 PIN_BUZZER (GPIO 25)
     - Buzzer (-)      ---> Common GND
       *Set BUZZER_PASSIVE to true if using a passive piezo buzzer.

  7. STATUS LEDs (RED & GREEN)
     - Red LED Anode (+ via 220-330 ohm resistor)   ---> ESP32 PIN_LED_RED (GPIO 26)
     - Green LED Anode (+ via 220-330 ohm resistor) ---> ESP32 PIN_LED_GREEN (GPIO 27)
     - LED Cathodes (-)                             ---> Common GND
================================================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "secrets.h"

// ============================================================================
//                         WI-FI & SERVER CONFIGURATION
// ============================================================================
const char* WIFI_SSID     = SECRET_WIFI_SSID;
const char* WIFI_PASSWORD = SECRET_WIFI_PASSWORD;
const uint16_t SERVER_PORT = 9080;
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 15000;

// ============================================================================
//                USER PIN CONFIGURATION (CHANGE PINS HERE)
// ============================================================================
// Ultrasonic Sensor Pins
#define PIN_TRIG        5    // HC-SR04 Trigger
#define PIN_ECHO        18   // HC-SR04 Echo

// Servo Motor Pin (Mesh Flipper)
#define PIN_SERVO       13   // Trash/Mesh Flipper Servo Signal

// L298N Motor Driver Pins (N20 Mesh Lifting Motor)
#define PIN_MOTOR_ENA   23   // L298N ENA (PWM Speed Control)
#define PIN_MOTOR_IN1   19   // L298N IN1
#define PIN_MOTOR_IN2   4    // L298N IN2 (GPIO 21 is reserved for I2C SDA)

// I2C LCD Pins
#define PIN_I2C_SDA     21   // I2C LCD SDA
#define PIN_I2C_SCL     22   // I2C LCD SCL

// Buzzer & Status LEDs
#define PIN_BUZZER      25   // Buzzer (+)
#define PIN_LED_RED     26   // Red Alert / Active LED
#define PIN_LED_GREEN   27   // Green Ready / Motor LED

// ============================================================================
//                      SYSTEM CONSTANTS & PARAMETERS
// ============================================================================
const uint32_t SERIAL_BAUD          = 115200;

const uint8_t LCD_I2C_ADDR          = 0x27;   // Primary I2C address
const uint8_t LCD_I2C_FALLBACK_ADDR = 0x3F;   // Alternate I2C address
const uint8_t LCD_COLS              = 16;
const uint8_t LCD_ROWS              = 2;

const bool BUZZER_PASSIVE           = false;  // false = active buzzer, true = passive piezo

const int PWM_FREQ                  = 1000;   // 1000 Hz PWM for L298N
const int PWM_RESOLUTION            = 8;      // 8-bit (0-255)
const int PWM_CHANNEL               = 4;      // Channel 4 (Timer 2) isolated from Servo Timer 0

// Ultrasonic & Cycle Timing Parameters
const float DISTANCE_THRESHOLD_CM   = 15.0;   // Trigger cleaning when debris < 15 cm
const uint8_t DEBRIS_CONFIRM_COUNT  = 2;      // Consecutive <15cm reads before auto-trigger
const unsigned long SENSOR_INTERVAL_MS  = 150;    // Ultrasonic polling interval
const unsigned long ECHO_TIMEOUT_US     = 18000;  // 18 ms timeout (~300 cm max) -> 999.0 cm

const unsigned long DETECT_HOLD_MS      = 1000;   // Pause showing "Debris Detected!"
const unsigned long LIFT_DURATION_MS    = 3000;   // Raise mesh duration
const unsigned long FLIP_HOLD_MS        = 1500;   // Hold servo at flip angle
const unsigned long SERVO_RETURN_MS     = 1000;   // Wait for servo return to 0 deg
const unsigned long LOWER_DURATION_MS   = 3000;   // Lower mesh duration
const unsigned long CYCLE_COOLDOWN_MS   = 1500;   // Cooldown before re-triggering

const unsigned long LCD_REFRESH_MS      = 200;    // 5 Hz flicker-free LCD refresh
const unsigned long TELEMETRY_LOG_MS    = 3000;   // Periodic Serial status snapshot

const int SERVO_MIN_US              = 500;
const int SERVO_MAX_US              = 2400;
const int SERVO_HOME_ANGLE          = 0;      // Flat / resting position
const int SERVO_FLIP_ANGLE          = 180;    // Flip angle

// ============================================================================
//                         CLEANING CYCLE STATE MACHINE
// ============================================================================
enum CycleState {
  CYCLE_IDLE,
  CYCLE_DEBRIS_DETECTED,
  CYCLE_RAISING,
  CYCLE_FLIPPING,
  CYCLE_SERVO_HOME,
  CYCLE_LOWERING,
  CYCLE_COMPLETE
};

const char* cycleStateName(CycleState s) {
  switch (s) {
    case CYCLE_IDLE:            return "IDLE";
    case CYCLE_DEBRIS_DETECTED: return "DEBRIS_DETECTED";
    case CYCLE_RAISING:         return "RISING_UP";
    case CYCLE_FLIPPING:        return "FLIPPING_MESH";
    case CYCLE_SERVO_HOME:      return "SERVO_HOME";
    case CYCLE_LOWERING:        return "LOWERING_MESH";
    case CYCLE_COMPLETE:        return "COMPLETE";
    default:                    return "UNKNOWN";
  }
}

// ============================================================================
//                           GLOBAL STATE VARIABLES
// ============================================================================
WebServer server(SERVER_PORT);
Servo trashServo;
LiquidCrystal_I2C* lcd = nullptr;
bool lcdReady = false;

CycleState cycleState   = CYCLE_IDLE;
unsigned long stageStartedMs = 0;
unsigned long lastCycleEndMs = 0;

bool autoCleanEnabled   = true;       // Automatic ultrasonic trigger enabled
int currentSpeed        = 200;        // Default motor PWM speed (0 - 255)
int currentServoAngle   = SERVO_HOME_ANGLE;
String motorState       = "stop";     // "up", "down", "stop"
float currentDistance   = 999.0;      // Latest ultrasonic reading in cm
bool debrisInRange      = false;      // True when 0 < dist < DISTANCE_THRESHOLD_CM
uint8_t debrisHitStreak = 0;          // Consecutive readings within threshold
bool sensorTimedOut     = false;      // Tracks ultrasonic timeout transitions
bool wifiConnected      = false;

unsigned long lastSensorRead   = 0;
unsigned long lastLcdUpdate    = 0;
unsigned long lastTelemetryLog = 0;

// LCD shadow buffer (prevents flicker)
char lastLcdLine0[17] = "";
char lastLcdLine1[17] = "";

// Non-blocking Buzzer sequencer state
uint8_t buzzRemaining     = 0;
unsigned long buzzOnMs    = 0;
unsigned long buzzOffMs   = 0;
uint16_t buzzFreqHz       = 2000;
bool buzzPinHigh          = false;
unsigned long buzzTimerMs = 0;

// Momentary LED alert windows
unsigned long servoAlertUntil = 0;
unsigned long errorAlertUntil = 0;

// ============================================================================
//                           SERIAL LOGGING HELPERS
// ============================================================================
enum LogLevel {
  LOG_INFO,
  LOG_WARN,
  LOG_ERROR
};

void logMsg(LogLevel level, const char* tag, const String& message) {
  const char* levelStr = "INFO ";
  if (level == LOG_WARN) {
    levelStr = "WARN ";
  } else if (level == LOG_ERROR) {
    levelStr = "ERROR";
  }
  Serial.printf("[%s][%-5s] %s\n", levelStr, tag, message.c_str());
}

// ============================================================================
//                      BUZZER & LED ALERT CONTROLLER
// ============================================================================
void setBuzzerHardware(bool on, uint16_t freqHz) {
  if (BUZZER_PASSIVE) {
    if (on) {
      tone(PIN_BUZZER, freqHz);
    } else {
      noTone(PIN_BUZZER);
    }
  } else {
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
  }
}

void triggerBuzzerPattern(uint8_t count, unsigned long onMs, unsigned long offMs, uint16_t freqHz) {
  if (count == 0) return;
  buzzRemaining = count;
  buzzOnMs      = onMs;
  buzzOffMs     = offMs;
  buzzFreqHz    = freqHz;
  buzzPinHigh   = true;
  buzzTimerMs   = millis();
  setBuzzerHardware(true, freqHz);
}

void updateBuzzer() {
  if (buzzRemaining == 0) {
    if (buzzPinHigh) {
      buzzPinHigh = false;
      setBuzzerHardware(false, 0);
    }
    return;
  }

  unsigned long now = millis();
  unsigned long elapsed = now - buzzTimerMs;

  if (buzzPinHigh) {
    if (elapsed >= buzzOnMs) {
      setBuzzerHardware(false, 0);
      buzzPinHigh = false;
      buzzTimerMs = now;
      if (buzzRemaining > 0) {
        buzzRemaining--;
      }
    }
  } else {
    if (buzzRemaining > 0 && elapsed >= buzzOffMs) {
      setBuzzerHardware(true, buzzFreqHz);
      buzzPinHigh = true;
      buzzTimerMs = now;
    }
  }
}

void waitWithBuzzer(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    updateBuzzer();
    delay(10);
  }
}

void updateStatusLEDs() {
  unsigned long now = millis();
  bool redOn = false;
  bool greenOn = false;

  if (now < errorAlertUntil) {
    // Error / invalid command -> Red rapid blink
    redOn = ((now / 120) % 2 == 0);
    greenOn = false;
  } else if (cycleState == CYCLE_DEBRIS_DETECTED) {
    // Debris detected alert -> Red rapid blink
    redOn = ((now / 140) % 2 == 0);
    greenOn = false;
  } else if (cycleState == CYCLE_FLIPPING || cycleState == CYCLE_SERVO_HOME || now < servoAlertUntil) {
    // Servo flipping/homing -> Alternating Red & Green
    bool phase = ((now / 100) % 2 == 0);
    redOn = phase;
    greenOn = !phase;
  } else if (cycleState == CYCLE_RAISING || cycleState == CYCLE_LOWERING || motorState != "stop") {
    // Lifting motor moving UP or DOWN -> Red caution ON + Green blinking
    redOn = true;
    greenOn = ((now / 200) % 2 == 0);
  } else if (debrisInRange) {
    // Manual mode with debris present -> Red steady, Green off
    redOn = true;
    greenOn = false;
  } else {
    // System Active / Ready
    redOn = false;
    if (wifiConnected) {
      greenOn = true;  // Solid Green = Connected & Ready
    } else {
      // Heartbeat pulse when running offline without Wi-Fi
      greenOn = ((now % 1000) < 200);
    }
  }

  digitalWrite(PIN_LED_RED, redOn ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN, greenOn ? HIGH : LOW);
}

// ============================================================================
//                            I2C LCD HELPERS
// ============================================================================
void lcdWriteLines(const char* line0, const char* line1) {
  if (!lcdReady || lcd == nullptr) return;

  char buf0[17];
  char buf1[17];
  snprintf(buf0, sizeof(buf0), "%-16.16s", line0);
  snprintf(buf1, sizeof(buf1), "%-16.16s", line1);

  if (strncmp(buf0, lastLcdLine0, 16) != 0) {
    lcd->setCursor(0, 0);
    lcd->print(buf0);
    strncpy(lastLcdLine0, buf0, 17);
  }
  if (strncmp(buf1, lastLcdLine1, 16) != 0) {
    lcd->setCursor(0, 1);
    lcd->print(buf1);
    strncpy(lastLcdLine1, buf1, 17);
  }
}

void initLCD() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setTimeOut(50);
  logMsg(LOG_INFO, "I2C", "Scanning I2C bus (SDA=" + String(PIN_I2C_SDA) + ", SCL=" + String(PIN_I2C_SCL) + ")...");

  bool foundPrimary = false;
  bool foundFallback = false;
  uint8_t deviceCount = 0;

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      deviceCount++;
      char hexAddr[8];
      snprintf(hexAddr, sizeof(hexAddr), "0x%02X", addr);
      logMsg(LOG_INFO, "I2C", String("Found I2C device at ") + hexAddr);
      if (addr == LCD_I2C_ADDR) foundPrimary = true;
      if (addr == LCD_I2C_FALLBACK_ADDR) foundFallback = true;
    }
  }

  if (deviceCount == 0) {
    logMsg(LOG_ERROR, "LCD", "No I2C devices found! Check LCD VCC(5V), GND, SDA, SCL wiring.");
    lcdReady = false;
    return;
  }

  uint8_t selectedAddr = 0;
  if (foundPrimary) {
    selectedAddr = LCD_I2C_ADDR;
  } else if (foundFallback) {
    selectedAddr = LCD_I2C_FALLBACK_ADDR;
    logMsg(LOG_WARN, "LCD", "Primary 0x27 not found; using fallback I2C address 0x3F.");
  } else {
    logMsg(LOG_ERROR, "LCD", "I2C LCD not detected at 0x27 or 0x3F. LCD output disabled.");
    lcdReady = false;
    return;
  }

  lcd = new LiquidCrystal_I2C(selectedAddr, LCD_COLS, LCD_ROWS);
  lcd->init();
  lcd->backlight();
  lcd->clear();
  lcdReady = true;

  char addrStr[8];
  snprintf(addrStr, sizeof(addrStr), "0x%02X", selectedAddr);
  logMsg(LOG_INFO, "LCD", String("16x2 I2C LCD initialized at ") + addrStr);
}

void showWelcomeScreen() {
  logMsg(LOG_INFO, "BOOT", "================================================");
  logMsg(LOG_INFO, "BOOT", "   ABPS NANDYAL - Smart Drainage System");
  logMsg(LOG_INFO, "BOOT", "================================================");

  if (!lcdReady) return;

  // Screen 1: Institution Name
  lcdWriteLines("  ABPS NANDYAL  ", "                ");
  delay(2000);

  // Screen 2: Project Title across two lines
  lcdWriteLines("Smart Drainage  ", "System          ");
  delay(2500);
}

void updateLCD() {
  if (!lcdReady) return;

  unsigned long now = millis();
  if (now - lastLcdUpdate < LCD_REFRESH_MS) return;
  lastLcdUpdate = now;

  char line0[17];
  char line1[17];

  switch (cycleState) {
    case CYCLE_DEBRIS_DETECTED:
      snprintf(line0, sizeof(line0), "Debris Detected!");
      if (currentDistance >= 999.0f) {
        snprintf(line1, sizeof(line1), "Manual Trigger  ");
      } else {
        snprintf(line1, sizeof(line1), "Dist: %5.1f cm  ", currentDistance);
      }
      break;

    case CYCLE_RAISING:
      snprintf(line0, sizeof(line0), "Status:         ");
      snprintf(line1, sizeof(line1), "Rising up...    ");
      break;

    case CYCLE_FLIPPING:
      snprintf(line0, sizeof(line0), "Status:         ");
      snprintf(line1, sizeof(line1), "Flipping mesh   ");
      break;

    case CYCLE_SERVO_HOME:
      snprintf(line0, sizeof(line0), "Status:         ");
      snprintf(line1, sizeof(line1), "Homing servo... ");
      break;

    case CYCLE_LOWERING:
      snprintf(line0, sizeof(line0), "Status:         ");
      snprintf(line1, sizeof(line1), "Lowering mesh   ");
      break;

    case CYCLE_COMPLETE:
      snprintf(line0, sizeof(line0), "Cycle Complete! ");
      snprintf(line1, sizeof(line1), "Mesh Ready      ");
      break;

    case CYCLE_IDLE:
    default: {
      if (motorState != "stop") {
        // Show active manual motor motion + distance
        snprintf(line0, sizeof(line0), "Manual M:%-4s%3d",
                 (motorState == "up") ? "UP" : "DOWN", currentSpeed);
      } else if (!autoCleanEnabled) {
        snprintf(line0, sizeof(line0), "Manual Mode     ");
      } else if (!wifiConnected) {
        snprintf(line0, sizeof(line0), "Sys Active OFFLN");
      } else {
        snprintf(line0, sizeof(line0), "System Active   ");
      }

      if (currentDistance >= 999.0f) {
        snprintf(line1, sizeof(line1), "Dist: OUT RNG   ");
      } else {
        snprintf(line1, sizeof(line1), "Dist: %5.1f cm  ", currentDistance);
      }
      break;
    }
  }

  lcdWriteLines(line0, line1);
}

// ============================================================================
//                    L298N & N20 MESH LIFTING MOTOR HELPERS
// ============================================================================
void writeMotorPWM(int dutyCycle) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_MOTOR_ENA, dutyCycle);
#else
  ledcWrite(PWM_CHANNEL, dutyCycle);
#endif
}

void moveMotorUp(int speed) {
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  writeMotorPWM(speed);
  motorState = "up";
}

void moveMotorDown(int speed) {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  writeMotorPWM(speed);
  motorState = "down";
}

void stopMotor() {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  writeMotorPWM(0);
  motorState = "stop";
}

// ============================================================================
//                      CLEANING CYCLE STATE MACHINE
// ============================================================================
void startCleaningCycle(const char* source) {
  if (cycleState != CYCLE_IDLE) {
    logMsg(LOG_WARN, "CYCLE", String("Ignored start from ") + source + "; cycle already active (" + cycleStateName(cycleState) + ").");
    return;
  }

  cycleState = CYCLE_DEBRIS_DETECTED;
  stageStartedMs = millis();

  triggerBuzzerPattern(3, 130, 80, 2600);
  logMsg(LOG_WARN, "CYCLE", String("Debris Detected [") + source + "] at " + String(currentDistance, 1) + " cm! Starting cleaning cycle.");
}

void abortCleaningCycle(const char* reason) {
  stopMotor();
  currentServoAngle = SERVO_HOME_ANGLE;
  trashServo.write(currentServoAngle);
  cycleState = CYCLE_IDLE;
  lastCycleEndMs = millis();

  errorAlertUntil = millis() + 800;
  triggerBuzzerPattern(2, 160, 80, 1000);
  logMsg(LOG_WARN, "CYCLE", String("Cleaning cycle aborted: ") + reason);
}

void updateCleaningCycle() {
  unsigned long now = millis();
  unsigned long elapsed = now - stageStartedMs;

  switch (cycleState) {
    case CYCLE_IDLE:
      break;

    case CYCLE_DEBRIS_DETECTED:
      if (elapsed >= DETECT_HOLD_MS) {
        // Step 1: Raise up the mesh
        cycleState = CYCLE_RAISING;
        stageStartedMs = now;
        moveMotorUp(currentSpeed);
        triggerBuzzerPattern(2, 90, 60, 1900);
        logMsg(LOG_INFO, "CYCLE", "Step 1: Raising mesh (Motor UP, PWM=" + String(currentSpeed) + ").");
      }
      break;

    case CYCLE_RAISING:
      if (elapsed >= LIFT_DURATION_MS) {
        stopMotor();
        // Step 2: Flip the mesh using servo
        cycleState = CYCLE_FLIPPING;
        stageStartedMs = now;
        currentServoAngle = SERVO_FLIP_ANGLE;
        trashServo.write(currentServoAngle);
        servoAlertUntil = now + 700;
        triggerBuzzerPattern(2, 110, 70, 2400);
        logMsg(LOG_INFO, "CYCLE", "Step 2: Flipping mesh (Servo -> " + String(SERVO_FLIP_ANGLE) + " deg).");
      }
      break;

    case CYCLE_FLIPPING:
      if (elapsed >= FLIP_HOLD_MS) {
        cycleState = CYCLE_SERVO_HOME;
        stageStartedMs = now;
        currentServoAngle = SERVO_HOME_ANGLE;
        trashServo.write(currentServoAngle);
        servoAlertUntil = now + 500;
        triggerBuzzerPattern(1, 80, 0, 1600);
        logMsg(LOG_INFO, "CYCLE", "Step 2b: Returning servo to home (" + String(SERVO_HOME_ANGLE) + " deg).");
      }
      break;

    case CYCLE_SERVO_HOME:
      if (elapsed >= SERVO_RETURN_MS) {
        // Step 3: Lower the mesh back down
        cycleState = CYCLE_LOWERING;
        stageStartedMs = now;
        moveMotorDown(currentSpeed);
        triggerBuzzerPattern(1, 100, 0, 1500);
        logMsg(LOG_INFO, "CYCLE", "Step 3: Lowering mesh (Motor DOWN, PWM=" + String(currentSpeed) + ").");
      }
      break;

    case CYCLE_LOWERING:
      if (elapsed >= LOWER_DURATION_MS) {
        stopMotor();
        cycleState = CYCLE_COMPLETE;
        stageStartedMs = now;
        triggerBuzzerPattern(2, 80, 70, 2200);
        logMsg(LOG_INFO, "CYCLE", "Cleaning cycle COMPLETE. Mesh lowered and ready.");
      }
      break;

    case CYCLE_COMPLETE:
      if (elapsed >= 800) {
        cycleState = CYCLE_IDLE;
        lastCycleEndMs = now;
      }
      break;
  }
}

// ============================================================================
//                          ULTRASONIC SENSOR LOGIC
// ============================================================================
float readUltrasonicCM() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) {
    return 999.0;  // Out of range if timeout occurs
  }
  return (duration * 0.034f) / 2.0f;
}

void updateSensorAndAutoTrigger() {
  unsigned long now = millis();
  if (now - lastSensorRead < SENSOR_INTERVAL_MS) return;
  lastSensorRead = now;

  currentDistance = readUltrasonicCM();

  // Log timeout / recovery only on transitions
  if (currentDistance >= 999.0f) {
    if (!sensorTimedOut) {
      sensorTimedOut = true;
      logMsg(LOG_WARN, "USONC", "No echo (out of range or sensor disconnected).");
    }
  } else if (sensorTimedOut) {
    sensorTimedOut = false;
    logMsg(LOG_INFO, "USONC", "Echo restored: " + String(currentDistance, 1) + " cm.");
  }

  bool prevDebris = debrisInRange;
  debrisInRange = (currentDistance > 0.0f && currentDistance < DISTANCE_THRESHOLD_CM);

  if (debrisInRange) {
    if (debrisHitStreak < 255) debrisHitStreak++;
  } else {
    debrisHitStreak = 0;
  }

  if (debrisInRange && !prevDebris) {
    logMsg(LOG_WARN, "USONC", "Object within threshold (<" + String(DISTANCE_THRESHOLD_CM, 0) + " cm): " + String(currentDistance, 1) + " cm.");
  } else if (!debrisInRange && prevDebris) {
    logMsg(LOG_INFO, "USONC", "Zone cleared (" + String(currentDistance, 1) + " cm).");
  }

  // Trigger automatic cleaning cycle if idle, auto-mode enabled, confirmed streak, and cooldown elapsed
  if (autoCleanEnabled &&
      cycleState == CYCLE_IDLE &&
      motorState == "stop" &&
      debrisHitStreak >= DEBRIS_CONFIRM_COUNT &&
      (now - lastCycleEndMs >= CYCLE_COOLDOWN_MS)) {
    debrisHitStreak = 0;
    startCleaningCycle("AUTO-SENSOR");
  }
}

void updatePeriodicTelemetryLog() {
  unsigned long now = millis();
  if (now - lastTelemetryLog < TELEMETRY_LOG_MS) return;
  lastTelemetryLog = now;

  String distStr = (currentDistance >= 999.0f) ? "OUT_OF_RANGE" : (String(currentDistance, 1) + "cm");
  logMsg(
    LOG_INFO,
    "STAT",
    "Cycle=" + String(cycleStateName(cycleState)) +
    " | Dist=" + distStr +
    " | Motor=" + motorState +
    " | Speed=" + String(currentSpeed) +
    " | Servo=" + String(currentServoAngle) + "deg" +
    " | Auto=" + String(autoCleanEnabled ? "ON" : "OFF") +
    " | WiFi=" + String(wifiConnected ? "OK" : "OFFLINE")
  );
}

// ============================================================================
//                       DARK-MODE WEB DASHBOARD (HTML)
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>ABPS Nandyal - Smart Drainage System</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: system-ui, -apple-system, sans-serif; }
    body {
      background-color: #121212;
      color: #ffffff;
      display: flex;
      justify-content: center;
      padding: 20px 14px;
      min-height: 100vh;
    }
    .container {
      width: 100%;
      max-width: 440px;
      background: #1e1e1e;
      border-radius: 16px;
      padding: 20px;
      box-shadow: 0 8px 24px rgba(0, 0, 0, 0.5);
    }
    h1 { text-align: center; font-size: 1.35rem; margin-bottom: 4px; color: #e0e0e0; }
    .subtitle { text-align: center; font-size: 0.85rem; color: #4DD0E1; margin-bottom: 16px; }
    .alert-banner {
      display: none;
      background: #d32f2f;
      color: #fff;
      font-weight: 700;
      text-align: center;
      padding: 12px;
      border-radius: 10px;
      margin-bottom: 16px;
      font-size: 0.9rem;
    }
    .telemetry-card {
      background: #252525;
      border-radius: 12px;
      padding: 16px;
      text-align: center;
      margin-bottom: 16px;
    }
    .telemetry-label { font-size: 0.82rem; color: #aaaaaa; text-transform: uppercase; letter-spacing: 1px; }
    .distance-val { font-size: 2.3rem; font-weight: 800; color: #4DD0E1; margin-top: 6px; }
    .cycle-pill {
      display: inline-block;
      margin-top: 8px;
      padding: 4px 12px;
      border-radius: 999px;
      background: #2e3b4e;
      color: #80deea;
      font-size: 0.8rem;
      font-weight: 700;
    }
    .status-row {
      display: flex;
      justify-content: space-around;
      margin-top: 12px;
      font-size: 0.85rem;
      color: #cccccc;
    }
    .section-title { font-size: 0.85rem; color: #aaaaaa; margin: 16px 0 8px; text-transform: uppercase; letter-spacing: 0.8px; }
    .btn-grid { display: grid; gap: 10px; }
    .btn-row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
    button {
      border: none;
      border-radius: 10px;
      padding: 14px;
      font-size: 0.95rem;
      font-weight: 700;
      color: #ffffff;
      cursor: pointer;
      transition: opacity 0.15s, transform 0.1s;
    }
    button:active { transform: scale(0.97); opacity: 0.85; }
    .btn-clean   { background: #00897b; }
    .btn-auto    { background: #5e35b1; }
    .btn-up      { background: #2e7d32; }
    .btn-down    { background: #1565c0; }
    .btn-stop    { background: #c62828; }
    .btn-servo   { background: #0277bd; }
    .slider-box {
      background: #252525;
      padding: 14px;
      border-radius: 12px;
      margin-top: 8px;
    }
    .slider-header { display: flex; justify-content: space-between; margin-bottom: 8px; font-size: 0.9rem; }
    input[type="range"] { width: 100%; accent-color: #4DD0E1; cursor: pointer; }
    .cmd-status {
      margin-top: 14px;
      padding: 10px 12px;
      border-radius: 10px;
      background: #252525;
      color: #b0bec5;
      font-size: 0.82rem;
      text-align: center;
      min-height: 36px;
    }
    .cmd-status.err { background: #4a1c1c; color: #ff8a80; }
    .cmd-status.ok  { background: #1b3a2b; color: #a5d6a7; }
  </style>
</head>
<body>
  <div class="container">
    <h1>Smart Drainage System</h1>
    <div class="subtitle">ABPS NANDYAL</div>

    <div id="alertBanner" class="alert-banner">
      DEBRIS DETECTED (&lt; 15 CM)
    </div>

    <div class="telemetry-card">
      <div class="telemetry-label">Ultrasonic Distance</div>
      <div id="distVal" class="distance-val">--.- cm</div>
      <div id="cycleBadge" class="cycle-pill">IDLE</div>
      <div class="status-row">
        <span>Motor: <strong id="motorStat">STOP</strong></span>
        <span>Servo: <strong id="servoStat">0°</strong></span>
        <span>Auto: <strong id="autoStat">ON</strong></span>
      </div>
    </div>

    <div class="section-title">Cleaning Automation</div>
    <div class="btn-grid">
      <button class="btn-clean" onclick="triggerCycle()">RUN CLEAN CYCLE (UP &rarr; FLIP &rarr; DOWN)</button>
      <div class="btn-row">
        <button class="btn-auto" id="autoBtn" onclick="toggleAuto()">AUTO: ON</button>
        <button class="btn-stop" onclick="sendMotor('stop')">EMERGENCY STOP</button>
      </div>
    </div>

    <div class="section-title">Manual Mesh Lift (N20 Motor)</div>
    <div class="btn-row">
      <button class="btn-up" onclick="sendMotor('up')">LIFT UP</button>
      <button class="btn-down" onclick="sendMotor('down')">LOWER DOWN</button>
    </div>

    <div class="section-title">Motor Speed (PWM)</div>
    <div class="slider-box">
      <div class="slider-header">
        <span>Lift Speed</span>
        <strong id="speedVal">200</strong>
      </div>
      <input type="range" id="speedSlider" min="100" max="255" value="200"
             oninput="document.getElementById('speedVal').innerText = this.value"
             onchange="sendSpeed(this.value)" />
    </div>

    <div class="section-title">Manual Mesh Flipper (Servo)</div>
    <div class="btn-row">
      <button class="btn-servo" onclick="sendServo(0)">HOME (0°)</button>
      <button class="btn-servo" onclick="sendServo(180)">FLIP (180°)</button>
    </div>

    <div id="cmdStatus" class="cmd-status">Connected</div>
  </div>

  <script>
    let isAuto = true;

    function setCmdStatus(msg, kind) {
      const el = document.getElementById('cmdStatus');
      el.innerText = msg;
      el.className = 'cmd-status' + (kind ? (' ' + kind) : '');
    }

    async function sendCmd(url, label) {
      try {
        const res = await fetch(url, { cache: 'no-store' });
        const text = await res.text();
        if (!res.ok) {
          setCmdStatus(label + ' blocked: ' + text + ' (HTTP ' + res.status + ')', 'err');
        } else {
          setCmdStatus(label + ': OK', 'ok');
        }
        await pollOnce();
      } catch (e) {
        setCmdStatus(label + ' failed: connection error', 'err');
      }
    }

    function triggerCycle() {
      sendCmd('/cycle', 'Clean cycle');
    }
    function toggleAuto() {
      sendCmd('/mode?auto=' + (isAuto ? '0' : '1'), 'Auto mode');
    }
    function sendMotor(dir) {
      sendCmd('/motor?dir=' + dir, 'Motor ' + dir.toUpperCase());
    }
    function sendSpeed(val) {
      sendCmd('/speed?val=' + val, 'Speed ' + val);
    }
    function sendServo(angle) {
      sendCmd('/servo?angle=' + angle, 'Servo ' + angle + ' deg');
    }

    async function pollOnce() {
      const ctrl = new AbortController();
      const timer = setTimeout(() => ctrl.abort(), 2000);
      try {
        const res = await fetch('/distance', { cache: 'no-store', signal: ctrl.signal });
        if (!res.ok) throw new Error('HTTP ' + res.status);
        const data = await res.json();

        const distEl = document.getElementById('distVal');
        distEl.innerText = (data.dist >= 999.0) ? 'Out of Range' : (data.dist.toFixed(1) + ' cm');

        document.getElementById('cycleBadge').innerText = data.cycle;
        document.getElementById('motorStat').innerText = data.motor.toUpperCase();
        document.getElementById('servoStat').innerHTML = data.servo + '°';

        isAuto = !!data.auto;
        document.getElementById('autoStat').innerText = isAuto ? 'ON' : 'OFF';
        document.getElementById('autoBtn').innerText = 'AUTO: ' + (isAuto ? 'ON' : 'OFF');

        const banner = document.getElementById('alertBanner');
        banner.style.display = data.debris ? 'block' : 'none';

        const statusEl = document.getElementById('cmdStatus');
        if (statusEl.innerText.startsWith('Telemetry')) {
          setCmdStatus('Connected', 'ok');
        }
      } catch (e) {
        setCmdStatus('Telemetry connection hiccup - retrying...', 'err');
      } finally {
        clearTimeout(timer);
      }
    }

    async function pollLoop() {
      await pollOnce();
      setTimeout(pollLoop, 350);
    }

    pollLoop();
  </script>
</body>
</html>
)rawliteral";

// ============================================================================
//                            HTTP ROUTE HANDLERS
// ============================================================================
void handleRoot() {
  logMsg(LOG_INFO, "HTTP", "Dashboard requested by " + server.client().remoteIP().toString());
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleDistance() {
  String json = "{\"dist\":" + String(currentDistance, 1) +
                ",\"motor\":\"" + motorState + "\"" +
                ",\"speed\":" + String(currentSpeed) +
                ",\"servo\":" + String(currentServoAngle) +
                ",\"cycle\":\"" + String(cycleStateName(cycleState)) + "\"" +
                ",\"auto\":" + String(autoCleanEnabled ? "true" : "false") +
                ",\"debris\":" + String(debrisInRange ? "true" : "false") + "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void handleCycle() {
  logMsg(LOG_INFO, "HTTP", "Manual clean cycle requested.");
  startCleaningCycle("WEB-DASHBOARD");
  server.send(200, "text/plain", "OK");
}

void handleMode() {
  if (!server.hasArg("auto")) {
    logMsg(LOG_ERROR, "HTTP", "400 Bad Request on /mode: missing 'auto' parameter.");
    errorAlertUntil = millis() + 600;
    triggerBuzzerPattern(2, 150, 80, 900);
    server.send(400, "text/plain", "Missing auto parameter");
    return;
  }
  autoCleanEnabled = (server.arg("auto").toInt() != 0);
  triggerBuzzerPattern(1, 60, 0, autoCleanEnabled ? 2000 : 1200);
  logMsg(LOG_INFO, "MODE", String("Auto-clean mode set to ") + (autoCleanEnabled ? "ON" : "OFF"));
  server.send(200, "text/plain", "OK");
}

void handleMotor() {
  if (!server.hasArg("dir")) {
    logMsg(LOG_ERROR, "HTTP", "400 Bad Request on /motor: missing 'dir' parameter.");
    errorAlertUntil = millis() + 600;
    triggerBuzzerPattern(2, 150, 80, 900);
    server.send(400, "text/plain", "Missing dir parameter");
    return;
  }

  String dir = server.arg("dir");
  if (dir == "stop") {
    if (cycleState != CYCLE_IDLE) {
      abortCleaningCycle("Emergency stop via /motor?dir=stop");
    } else {
      stopMotor();
      triggerBuzzerPattern(1, 60, 0, 1200);
      logMsg(LOG_INFO, "MOTOR", "Motor STOPPED manually.");
    }
  } else if (cycleState != CYCLE_IDLE) {
    logMsg(LOG_WARN, "MOTOR", "Manual motor '" + dir + "' ignored while cleaning cycle is active.");
  } else if (dir == "up" || dir == "forward") {
    moveMotorUp(currentSpeed);
    triggerBuzzerPattern(1, 90, 0, 1900);
    logMsg(LOG_INFO, "MOTOR", "Manual Lift UP at PWM " + String(currentSpeed));
  } else if (dir == "down" || dir == "backward") {
    moveMotorDown(currentSpeed);
    triggerBuzzerPattern(1, 90, 0, 1500);
    logMsg(LOG_INFO, "MOTOR", "Manual Lower DOWN at PWM " + String(currentSpeed));
  } else {
    logMsg(LOG_WARN, "HTTP", "Unknown motor dir '" + dir + "'; stopping motor safely.");
    stopMotor();
  }

  server.send(200, "text/plain", "OK");
}

void handleSpeed() {
  if (!server.hasArg("val")) {
    logMsg(LOG_ERROR, "HTTP", "400 Bad Request on /speed: missing 'val' parameter.");
    errorAlertUntil = millis() + 600;
    triggerBuzzerPattern(2, 150, 80, 900);
    server.send(400, "text/plain", "Missing val parameter");
    return;
  }

  int rawVal = server.arg("val").toInt();
  int clamped = constrain(rawVal, 0, 255);
  if (rawVal != clamped) {
    logMsg(LOG_WARN, "SPEED", "Requested speed " + String(rawVal) + " clamped to " + String(clamped));
  }
  currentSpeed = clamped;
  if (motorState == "up" || motorState == "down") {
    writeMotorPWM(currentSpeed);
  }

  logMsg(LOG_INFO, "SPEED", "Motor PWM speed set to " + String(currentSpeed));
  server.send(200, "text/plain", "OK");
}

void handleServo() {
  if (!server.hasArg("angle")) {
    logMsg(LOG_ERROR, "HTTP", "400 Bad Request on /servo: missing 'angle' parameter.");
    errorAlertUntil = millis() + 600;
    triggerBuzzerPattern(2, 150, 80, 900);
    server.send(400, "text/plain", "Missing angle parameter");
    return;
  }

  if (cycleState != CYCLE_IDLE) {
    logMsg(LOG_WARN, "SERVO", "Manual servo ignored while cleaning cycle is active.");
    server.send(409, "text/plain", "Busy in cleaning cycle");
    return;
  }

  int rawAngle = server.arg("angle").toInt();
  int clamped = constrain(rawAngle, 0, 180);
  if (rawAngle != clamped) {
    logMsg(LOG_WARN, "SERVO", "Requested angle " + String(rawAngle) + " clamped to " + String(clamped));
  }

  currentServoAngle = clamped;
  trashServo.write(currentServoAngle);

  servoAlertUntil = millis() + 700;
  if (currentServoAngle > SERVO_HOME_ANGLE) {
    triggerBuzzerPattern(2, 100, 70, 2400);
    logMsg(LOG_INFO, "SERVO", "Manual flip to " + String(currentServoAngle) + " deg (ALERT triggered).");
  } else {
    triggerBuzzerPattern(1, 80, 0, 1600);
    logMsg(LOG_INFO, "SERVO", "Manual return HOME (0 deg).");
  }

  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  logMsg(LOG_WARN, "HTTP", "404 Not Found: " + server.uri());
  server.send(404, "text/plain", "Not Found");
}

// ============================================================================
//                               SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.println();
  logMsg(LOG_INFO, "BOOT", "Serial Monitor initialized at " + String(SERIAL_BAUD) + " baud.");

  // 1. Buzzer & Status LEDs Setup
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  setBuzzerHardware(false, 0);
  digitalWrite(PIN_LED_RED, HIGH);
  digitalWrite(PIN_LED_GREEN, HIGH);
  logMsg(LOG_INFO, "IO", "Buzzer (GPIO " + String(PIN_BUZZER) + "), Red LED (GPIO " + String(PIN_LED_RED) + "), Green LED (GPIO " + String(PIN_LED_GREEN) + ") ready.");

  // 2. I2C LCD Setup & Welcome Screen
  initLCD();
  showWelcomeScreen();

  // 3. Servo Setup FIRST (50 Hz, 500-2400 us, uses Timer 0 / Channel 0)
  //    Must be attached before Motor LEDC so motor PWM does not claim Channel 0!
  ESP32PWM::allocateTimer(0);
  trashServo.setPeriodHertz(50);
  int servoChannel = trashServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
  trashServo.write(SERVO_HOME_ANGLE);
  if (trashServo.attached()) {
    logMsg(LOG_INFO, "SERVO", "Mesh Flipper Servo ready on GPIO " + String(PIN_SERVO) + " (LEDC ch " + String(servoChannel) + ") at " + String(SERVO_HOME_ANGLE) + " deg.");
  } else {
    logMsg(LOG_ERROR, "SERVO", "Failed to attach Mesh Flipper Servo on GPIO " + String(PIN_SERVO) + "!");
  }

  // 4. Motor Driver Pins & PWM Setup (explicitly on isolated PWM_CHANNEL=4 / Timer 2)
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttachChannel(PIN_MOTOR_ENA, PWM_FREQ, PWM_RESOLUTION, PWM_CHANNEL)) {
    logMsg(LOG_ERROR, "MOTOR", "ledcAttachChannel failed for ENA on GPIO " + String(PIN_MOTOR_ENA));
  }
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_MOTOR_ENA, PWM_CHANNEL);
#endif
  stopMotor();
  logMsg(LOG_INFO, "MOTOR", "L298N Mesh Lifter ready (ENA=" + String(PIN_MOTOR_ENA) + " ch=" + String(PWM_CHANNEL) + ", IN1=" + String(PIN_MOTOR_IN1) + ", IN2=" + String(PIN_MOTOR_IN2) + ").");

  // 5. Ultrasonic Sensor Pins
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
  logMsg(LOG_INFO, "USONC", "HC-SR04 ready (TRIG=" + String(PIN_TRIG) + ", ECHO=" + String(PIN_ECHO) + ", Threshold=" + String(DISTANCE_THRESHOLD_CM, 0) + "cm).");

  // 6. Connect to Wi-Fi (with timeout fallback so offline operation still works)
  if (String(WIFI_SSID) == "YOUR_WIFI_NAME") {
    logMsg(LOG_WARN, "WIFI", "SECRET_WIFI_SSID is still placeholder 'YOUR_WIFI_NAME'. Update include/secrets.h!");
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  logMsg(LOG_INFO, "WIFI", "Connecting to Wi-Fi SSID: " + String(WIFI_SSID));
  lcdWriteLines("Connecting WiFi ", WIFI_SSID);

  unsigned long wifiStart = millis();
  uint8_t dotPhase = 0;
  while (WiFi.status() != WL_CONNECTED && (millis() - wifiStart < WIFI_CONNECT_TIMEOUT_MS)) {
    digitalWrite(PIN_LED_GREEN, (dotPhase % 2 == 0) ? HIGH : LOW);
    digitalWrite(PIN_LED_RED, (dotPhase % 2 == 1) ? HIGH : LOW);
    Serial.print(".");
    dotPhase++;
    delay(400);
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    String ipStr = WiFi.localIP().toString();
    String url = "http://" + ipStr + (SERVER_PORT != 80 ? (":" + String(SERVER_PORT)) : "") + "/";
    logMsg(LOG_INFO, "WIFI", "Wi-Fi Connected! IP=" + ipStr + " RSSI=" + String(WiFi.RSSI()) + " dBm");
    logMsg(LOG_INFO, "WEB", "Dashboard URL: " + url);

    lcdWriteLines("WiFi Connected! ", ipStr.c_str());
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(PIN_LED_GREEN, HIGH);
    triggerBuzzerPattern(2, 90, 80, 2200);
    waitWithBuzzer(1800);
  } else {
    wifiConnected = false;
    logMsg(LOG_ERROR, "WIFI", "Wi-Fi connection timed out! Continuing in offline mode.");
    lcdWriteLines("WiFi Failed!    ", "Offline Mode    ");
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_RED, HIGH);
    triggerBuzzerPattern(3, 180, 120, 1000);
    waitWithBuzzer(1800);
  }

  // 7. Start Web Server
  server.on("/", HTTP_GET, handleRoot);
  server.on("/distance", HTTP_GET, handleDistance);
  server.on("/cycle", HTTP_GET, handleCycle);
  server.on("/mode", HTTP_GET, handleMode);
  server.on("/motor", HTTP_GET, handleMotor);
  server.on("/speed", HTTP_GET, handleSpeed);
  server.on("/servo", HTTP_GET, handleServo);
  server.onNotFound(handleNotFound);
  server.begin();
  logMsg(LOG_INFO, "WEB", "HTTP WebServer started on port " + String(SERVER_PORT) + ".");
  logMsg(LOG_INFO, "BOOT", "System Active.");
}

void loop() {
  // Monitor runtime Wi-Fi status transitions
  bool nowConnected = (WiFi.status() == WL_CONNECTED);
  if (nowConnected != wifiConnected) {
    wifiConnected = nowConnected;
    if (wifiConnected) {
      logMsg(LOG_INFO, "WIFI", "Wi-Fi reconnected! IP=" + WiFi.localIP().toString());
    } else {
      logMsg(LOG_WARN, "WIFI", "Wi-Fi connection lost! Entering offline mode.");
      errorAlertUntil = millis() + 1000;
      triggerBuzzerPattern(2, 150, 100, 1100);
    }
  }

  server.handleClient();
  updateSensorAndAutoTrigger();
  updateCleaningCycle();
  updateBuzzer();
  updateStatusLEDs();
  updateLCD();
  updatePeriodicTelemetryLog();
}
