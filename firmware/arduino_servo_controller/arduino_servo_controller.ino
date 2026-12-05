/*
 * ROS 2 Robotic Arm — Arduino Uno / Nano Servo Controller Firmware
 *
 * Transport:   USB Serial (115200 baud, 8N1)
 * Protocol:    S,<j1_deg>,<j2_deg>,<j3_deg>,<j4_deg>\n
 *              Each angle is an integer in [0, 180] degrees (90 = neutral 0 rad).
 *              Two-servo frames (S,<j1_deg>,<j2_deg>\n) are also accepted.
 *
 * Wiring (Arduino Uno / Nano):
 *   D9  -> Servo 1 signal wire (joint1: Base rotation)        [Required]
 *   D10 -> Servo 2 signal wire (joint2: Shoulder / L2 pitch)  [Required]
 *   D11 -> Servo 3 signal wire (joint3: Elbow / L3 pitch)     [Optional]
 *   D6  -> Servo 4 signal wire (joint4: Wrist / Gripper)      [Optional]
 *   GND -> Shared ground with external 5V servo power supply
 */

#include <Servo.h>
#include <stdlib.h>
#include <string.h>

static const uint32_t SERIAL_BAUD = 115200;
static const uint8_t NUM_SERVOS = 4;
static const uint8_t SERVO_PINS[NUM_SERVOS] = {9, 10, 11, 6};
static const int DEFAULT_ANGLE = 90;

Servo servos[NUM_SERVOS];
int currentAngles[NUM_SERVOS] = {DEFAULT_ANGLE, DEFAULT_ANGLE, DEFAULT_ANGLE, DEFAULT_ANGLE};

static const size_t LINE_BUF_SIZE = 64;
char lineBuf[LINE_BUF_SIZE];
size_t linePos = 0;

int clampAngle(long angle) {
  if (angle < 0) return 0;
  if (angle > 180) return 180;
  return static_cast<int>(angle);
}

void applyAngles() {
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    servos[i].write(currentAngles[i]);
  }
}

void parseCommandLine(char *line) {
  // Trim trailing CR/LF/spaces
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len < 3) {
    return;
  }

  // Expect frame prefix "S,"
  if (line[0] != 'S' || line[1] != ',') {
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
      return;  // Malformed integer token; reject frame
    }
    parsed[count++] = clampAngle(val);

    if (*endPtr == ',') {
      cursor = endPtr + 1;
    } else if (*endPtr == '\0') {
      break;
    } else {
      return;  // Unexpected character; reject frame
    }
  }

  // Require at least 2 servo angles (base + arm joint)
  if (count < 2) {
    return;
  }

  for (uint8_t i = 0; i < count; ++i) {
    currentAngles[i] = parsed[i];
  }
  applyAngles();

  // Acknowledge applied angles for Serial Monitor / host debugging
  Serial.print(F("OK"));
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    Serial.print(',');
    Serial.print(currentAngles[i]);
  }
  Serial.println();
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    servos[i].attach(SERVO_PINS[i]);
    servos[i].write(currentAngles[i]);
  }
  Serial.println(F("READY,90,90,90,90"));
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
        // Overflow protection: reset buffer until next newline
        linePos = 0;
      }
    }
  }
}
