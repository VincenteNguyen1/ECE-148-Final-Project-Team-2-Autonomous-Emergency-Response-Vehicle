#include <Arduino.h>
#include <ESP32Servo.h>

Servo servo1;
Servo servo2;

const int SERVO1_PIN = 18;
const int SERVO2_PIN = 19;

String inputBuffer = "";

void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servo1.setPeriodHertz(50);
  servo2.setPeriodHertz(50);

  servo1.attach(SERVO1_PIN, 500, 2400);
  servo2.attach(SERVO2_PIN, 500, 2400);

  servo1.write(90);
  servo2.write(90);
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      inputBuffer.trim();
      int commaIdx = inputBuffer.indexOf(',');
      if (commaIdx > 0) {
        int servoId = inputBuffer.substring(0, commaIdx).toInt();
        int angle = constrain(inputBuffer.substring(commaIdx + 1).toInt(), 0, 180);

        if (servoId == 1) {
          servo1.write(angle);
          Serial.printf("OK:S1=%d\n", angle);
        } else if (servoId == 2) {
          servo2.write(angle);
          Serial.printf("OK:S2=%d\n", angle);
        }
      }
      inputBuffer = "";
    } else {
      inputBuffer += c;
    }
  }
}