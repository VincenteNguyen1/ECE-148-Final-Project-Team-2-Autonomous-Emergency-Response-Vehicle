#include <Arduino.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

Servo servo1;
Servo servo2;

const uint8_t SERVO1_PIN = 18;
const uint8_t SERVO2_PIN = 19;
const int SERVO1_CLOSED = 60;
const int SERVO2_CLOSED = 60;

char inputBuffer[32];
size_t inputLength = 0;
bool discardLine = false;

void sendError(const __FlashStringHelper* reason) {
  Serial.print(F("ERR:"));
  Serial.println(reason);
}

bool parseInteger(const char* value, long* parsed) {
  if (value == NULL || *value == '\0') {
    return false;
  }
  char* end = NULL;
  long result = strtol(value, &end, 10);
  if (end == value || *end != '\0') {
    return false;
  }
  *parsed = result;
  return true;
}

void handleCommand(char* line) {
  char* separator = strchr(line, ',');
  if (separator == NULL) {
    sendError(F("FORMAT"));
    return;
  }
  *separator = '\0';

  long servoId = 0;
  long angle = 0;
  if (!parseInteger(line, &servoId) || !parseInteger(separator + 1, &angle)) {
    sendError(F("FORMAT"));
    return;
  }
  if (servoId != 1 && servoId != 2) {
    sendError(F("SERVO_ID"));
    return;
  }
  if (angle < 0 || angle > 180) {
    sendError(F("ANGLE"));
    return;
  }

  if (servoId == 1) {
    servo1.write((int)angle);
  } else {
    servo2.write((int)angle);
  }

  Serial.print(F("OK:S"));
  Serial.print(servoId);
  Serial.print('=');
  Serial.println(angle);
}

void setup() {
  Serial.begin(115200);
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  servo1.write(SERVO1_CLOSED);
  servo2.write(SERVO2_CLOSED);
  Serial.println(F("READY"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (discardLine) {
      if (c == '\n') {
        discardLine = false;
        inputLength = 0;
      }
      continue;
    }

    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      inputBuffer[inputLength] = '\0';
      if (inputLength > 0) {
        handleCommand(inputBuffer);
      }
      inputLength = 0;
      continue;
    }

    if (inputLength < sizeof(inputBuffer) - 1) {
      inputBuffer[inputLength++] = c;
    } else {
      inputLength = 0;
      discardLine = true;
      sendError(F("LINE_TOO_LONG"));
    }
  }
}
