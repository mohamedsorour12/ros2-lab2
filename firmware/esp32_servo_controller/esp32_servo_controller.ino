/*
 * ROS 2 Robotic Arm — ESP32 Servo Controller Firmware (Zero External Libraries)
 *
 * Uses the built-in ESP32 LEDC hardware PWM peripheral (50 Hz, 16-bit timer)
 * compatible with both ESP32 Arduino Core 2.x and 3.x.
 *
 * Transport:   USB Serial (115200 baud, 8N1)
 * Protocol:    S,<j1_deg>,<j2_deg>,<j3_deg>,<j4_deg>\n
 *
 * Wiring (ESP32 DevKit):
 *   GPIO 13 -> Servo 1 signal wire (joint1: Base rotation)        [Required]
 *   GPIO 12 -> Servo 2 signal wire (joint2: Shoulder / L2 pitch)  [Required]
 *   GPIO 14 -> Servo 3 signal wire (joint3: Elbow / L3 pitch)     [Optional]
 *   GPIO 27 -> Servo 4 signal wire (joint4: Wrist / Gripper)      [Optional]
 *   GND     -> Shared ground with external 5V servo power supply
 */

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

static const uint32_t SERIAL_BAUD = 115200;
static const uint8_t NUM_SERVOS = 4;
static const uint8_t SERVO_PINS[NUM_SERVOS] = {13, 12, 14, 27};

static const uint32_t SERVO_PWM_FREQ = 50;      // 50 Hz (20,000 us period)
static const uint8_t SERVO_PWM_BITS = 16;       // 65,535 counts per period
static const uint32_t MIN_PULSE_US = 500;       // 0 deg
static const uint32_t MAX_PULSE_US = 2500;      // 180 deg
static const uint32_t PERIOD_US = 20000;

int currentAngles[NUM_SERVOS] = {90, 90, 90, 90};

static const size_t LINE_BUF_SIZE = 64;
char lineBuf[LINE_BUF_SIZE];
size_t linePos = 0;

int clampAngle(long angle) {
  if (angle < 0) return 0;
  if (angle > 180) return 180;
  return static_cast<int>(angle);
}

uint32_t angleToDuty(int angleDeg) {
  uint32_t pulseUs = MIN_PULSE_US +
      (static_cast<uint32_t>(angleDeg) * (MAX_PULSE_US - MIN_PULSE_US)) / 180UL;
  uint32_t maxDuty = (1UL << SERVO_PWM_BITS) - 1UL;
  return (pulseUs * maxDuty) / PERIOD_US;
}

void writeServo(uint8_t idx, int angleDeg) {
  uint32_t duty = angleToDuty(angleDeg);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PINS[idx], duty);
#else
  ledcWrite(idx, duty);
#endif
}

void parseCommandLine(char *line) {
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len < 3 || line[0] != 'S' || line[1] != ',') {
    return;
  }

  int parsed[NUM_SERVOS];
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    parsed[i] = currentAngles[i];
  }

  char *cursor = line + 2;
  uint8_t count = 0;

  while (count < NUM_SERVOS && *cursor != '\0') {
    char *endPtr = nullptr;
    long val = strtol(cursor, &endPtr, 10);
    if (endPtr == cursor) {
      return;
    }
    parsed[count++] = clampAngle(val);
    if (*endPtr == ',') {
      cursor = endPtr + 1;
    } else if (*endPtr == '\0') {
      break;
    } else {
      return;
    }
  }

  if (count < 2) {
    return;
  }

  for (uint8_t i = 0; i < count; ++i) {
    currentAngles[i] = parsed[i];
    writeServo(i, currentAngles[i]);
  }

  Serial.print("OK");
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    Serial.print(',');
    Serial.print(currentAngles[i]);
  }
  Serial.println();
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(SERVO_PINS[i], SERVO_PWM_FREQ, SERVO_PWM_BITS);
#else
    ledcSetup(i, SERVO_PWM_FREQ, SERVO_PWM_BITS);
    ledcAttachPin(SERVO_PINS[i], i);
#endif
    writeServo(i, currentAngles[i]);
  }
  Serial.println("READY,90,90,90,90");
}

void loop() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      lineBuf[linePos] = '\0';
      parseCommandLine(lineBuf);
      linePos = 0;
    } else if (c != '\r') {
      if (linePos < LINE_BUF_SIZE - 1) {
        lineBuf[linePos++] = c;
      } else {
        linePos = 0;
      }
    }
  }
}
