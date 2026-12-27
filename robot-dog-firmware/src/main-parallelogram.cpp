#include <Wire.h>
#include <math.h>
#include <Adafruit_PWMServoDriver.h>
#include <ps5Controller.h>
#include <Arduino.h>
#include "config.h"
#include "Calibration.h"
#include "IK.h"
#include "Gait.h"
#include "ServoDriver.h"


/* TODO
- Make deadzone for sticks, not set their zeroes. More accurate.
*/

// ----- CONSTANTS -----
const int LStickXZero = 0;
const int LStickYZero = -2;

const int RStickXZero = 1;
const int RStickYZero = -3;


bool isHome;
unsigned long lastHomeRead;
const unsigned long homeReadDelay = 5000;
bool pendingHome;
bool pendingStand;

const float HOME_THETA1 = 135;  // leg straight down
const float HOME_THETA2 = 122;
const float HOME_THETA3 = 140;

const float STAND_X = 115;
const float STAND_Y = 0;  // sideways, + = away from the body
const float STAND_Z = -135;

float speedFactor = 1.0f;


FootKey footKeyPoints[NUM_LEGS][NUM_KEYS];


// ----- STATE VARIABLES -----
float gaitPhase = 0.0f;


unsigned long currentTimeMs;
unsigned long lastTimeMs;


// ----- HELPERS -----

void onConnect() {
  Serial.println("[i] Connected to controller");
}

void onDisconnect() {
  Serial.println("[i] Disconnected from controller");
}

float stickToSpeed(int stickValue) {
  return map(stickValue, LStickYZero, 127, 0, 3);
}

void homeAllLegs() {
  for (int i = 0; i < NUM_LEGS; i++) {
    int hipChannel = i * 2;
    int kneeChannel = i * 2 + 1;

    // The home angles are those of a left leg. A right leg turns the other way from 135.
    writeServo(ABAD_FIRST_CHANNEL + i, HOME_THETA1 + trims[i][0]);
    writeServo(hipChannel, 135 + sigmas2[i] * (HOME_THETA2 - 135) + trims[i][1]);
    writeServo(kneeChannel, 135 + sigmas3[i] * (HOME_THETA3 - 135) + trims[i][2]);
  }
}


void standAllLegs() {
  for (int i = 0; i < NUM_LEGS; i++) {
    float theta1, theta2, theta3;
    if (!IKParallelogram3D(STAND_X, STAND_Y, STAND_Z, s3_x, s3_z, &theta1, &theta2, &theta3, i)) continue;

    int hipChannel = i * 2;
    int kneeChannel = i * 2 + 1;

    writeServo(ABAD_FIRST_CHANNEL + i, theta1);
    writeServo(hipChannel, theta2);
    writeServo(kneeChannel, theta3);
  }
}

void interpretController() {
  speedFactor = stickToSpeed(ps5.LStickY());

  if (ps5.Triangle() == 1 && millis() - lastHomeRead >= homeReadDelay) {
    if (isHome == false) {
      pendingHome = true;
    } else {
      pendingStand = true;
    }
    lastHomeRead = millis();
  }
}

// ----- SETUP / LOOP -----

void setup() {
  for (int i = 0; i < NUM_LEGS; i++) {
    // On the ground from 0.5 to 1.0: when this pair of legs lifts off, the other pair is already down
    footKeyPoints[i][0] = { 0.000f, 115.0f, -135.0f };  // on ground
    footKeyPoints[i][1] = { 0.125f, 115.0f,  -90.0f };  // lifted
    footKeyPoints[i][2] = { 0.375f,  0.0f,  -90.0f };  // lifted
    footKeyPoints[i][3] = { 0.500f,  0.0f, -135.0f };  // on ground
  }

  Serial.begin(115200);
  
  servoDriverBegin();

  lastTimeMs = millis();
  Serial.println("[*] Ready.");

  ps5.attach(interpretController);
  ps5.attachOnConnect(onConnect);
  ps5.attachOnDisconnect(onDisconnect);
  ps5.begin("90:B6:85:91:77:42");


  Serial.println("[i] Ready");

  while (ps5.isConnected() == false) {
    Serial.println("[i] Waiting for PS5 Controller");
    delay(300);
  }
}


void loop() {
  if (pendingHome == true) {
    pendingHome = false;
    homeAllLegs();
    isHome = true;
  }

  if (pendingStand == true) {
    pendingStand = false;
    standAllLegs();
    isHome = false;
  }

  if (!isHome) {
    currentTimeMs = millis();
    unsigned long dt = currentTimeMs - lastTimeMs;
    lastTimeMs = currentTimeMs;

    float phaseDelta = ((float)dt / GAIT_PERIOD_MS) * speedFactor;
    gaitPhase = wrapPhase(gaitPhase + phaseDelta);

    for (int i = 0; i < NUM_LEGS; i++) {
      float legPhase = wrapPhase(gaitPhase + legPhaseOffset[i]);

      Coord foot = getFootPositionForPhase(i, legPhase, footKeyPoints);

      float theta1, theta2, theta3;
      if (!IKParallelogram3D(foot.x, STAND_Y, foot.z, s3_x, s3_z, &theta1, &theta2, &theta3, i)) continue;

      int hipChannel = i * 2;
      int kneeChannel = i * 2 + 1;

      writeServo(ABAD_FIRST_CHANNEL + i, theta1);
      writeServo(hipChannel, theta2);
      writeServo(kneeChannel, theta3);
    }
  }
}
