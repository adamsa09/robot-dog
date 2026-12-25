/*
IK TEST FILE
TESTS THE FRONT LEFT LEG ONLY
ACCEPTS COORDINATES IN THE FORMAT "x,z" (WITHOUT QUOTES) OVER SERIAL
*/


#define USE_PCA9685_SERVO_EXPANDER
#include <ServoEasing.hpp>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <Arduino.h>
#include "config.h"
#include "Calibration.h"
#include "IK.h"

const float HOME_X = 31.746;
const float HOME_Z = 60.599;

ServoEasing* servos[NUM_CHANNELS];
bool attached[NUM_CHANNELS];

String inputLine = "";

int physToApi(int physDeg) {
  return map(physDeg, 0, 270, 0, 180);
}

// startApi: angle the servo goes to when it first gets a signal. Pass the first target,
// not 0, or the servo snaps to 0 and can force the linkage.
void ensureAttached(uint8_t ch, int startApi) {
  if (attached[ch]) return;

  servos[ch]->attach(ch, startApi, SERVO_US_MIN, SERVO_US_MAX);
  servos[ch]->setEasingType(EASE_CUBIC_IN_OUT);
  servos[ch]->setSpeed(EASE_SPEED_DPS);
  attached[ch] = true;

  Serial.print("Ch ");
  Serial.print(ch);
  Serial.println(" initialized.");
}

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);

  for (int i = 0; i < NUM_CHANNELS; i++) {
    servos[i] = new ServoEasing(0x40);
    attached[i] = false;
  }

  if (servos[0]->InitializeAndCheckI2CConnection(&Serial)) {
    Serial.println("PCA9685 not found — check wiring/address!");
    while (true) {}
  }

  Serial.println("Ready. Format: x,z");
}

void handleSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    // Too many nested if statements. fix.
    if (c == '\n' || c == '\r') {
      inputLine.trim();
      if (inputLine.length() > 0) {
        int commaIdx = inputLine.indexOf(',');
        if (commaIdx < 0 && inputLine != "home") {
          Serial.println("Format: x,z");
        } else {
          float theta2, theta3;
          if (inputLine == "home") {
            IK(HOME_X, HOME_Z, &theta2, &theta3, legCalibrations[LEG_FL]);
          } else {
            float x = inputLine.substring(0, commaIdx).toFloat();
            float z = inputLine.substring(commaIdx + 1).toFloat();

            IKParallelogram(x, z, s3_x, s3_z, &theta2, &theta3, legCalibrations[LEG_FL]);
          }

          if (isnan(theta2) || isnan(theta3)) {
            Serial.println("Invalid.");
          } else {
            float hipServo = theta2;
            float kneeServo = theta3;

            const uint8_t hipChannel = LEG_FL * 2;      // 0
            const uint8_t kneeChannel = LEG_FL * 2 + 1; // 1

            int hipTargetApi = physToApi((int)hipServo);
            int kneeTargetApi = physToApi((int)kneeServo);

            ensureAttached(hipChannel, hipTargetApi);
            ensureAttached(kneeChannel, kneeTargetApi);

            servos[hipChannel]->setEaseTo(hipTargetApi);
            servos[kneeChannel]->setEaseTo(kneeTargetApi);

            setEaseToForAllServosSynchronizeAndStartInterrupt();

            Serial.print("Hip: ");
            Serial.print(hipServo);
            Serial.print(" ----- Knee: ");
            Serial.println(kneeServo);
          }
        }
      }
      inputLine = "";
    } else {
      inputLine += c;
      if (inputLine.length() > 12) inputLine = "";
    }
  }
}

void loop() {
  handleSerial();
}
