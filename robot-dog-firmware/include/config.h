#pragma once
#include <stdint.h>

// PCA9685 Config
constexpr int I2C_SDA           = 21;
constexpr int I2C_SCL           = 22;
constexpr int SERVO_US_MIN      = 537;   // SERVO_MIN=110 counts @ 50 Hz → 537 µs
constexpr int SERVO_US_MAX      = 2930;  // SERVO_MAX=600 counts
constexpr int EASE_SPEED_DPS    = 60;    // degrees/sec (0–180 API scale)
constexpr int NUM_CHANNELS      = 16;

// Geometry constants -- belt driven
constexpr float belt_L2              = 115.707f;
constexpr float belt_L3              = 115.000f;

// Geometry constants -- Parallelogram driven
constexpr float L1 = 35;
constexpr float L2 = 42.178;
constexpr float L3 = 49.497;
constexpr float L4 = 35;
constexpr float L5 = 35;
constexpr float L6 = 42.178;
constexpr float L7 = 115.718;
constexpr float L8 = 115.718;
constexpr float L9 = 35;
constexpr float L10 = 108.55;

constexpr float s3_x = 22.48573;
constexpr float s3_z = 35.505;

// Geometry constants -- Ab/ad (sideways) joint, measured in Onshape (MASTER ASSEMBLY)
// Position of the ab/ad axis (carbon fiber rod center), from the bottom servo's shaft.
// y is sideways, + = away from the body. Measured to the middle of the foot.
constexpr float s1_y = -20.5;
constexpr float s1_z = 105.0;

// Timing belt pulley tooth counts (40:40, so the leg turns 1 deg per servo deg)
constexpr float T_servo = 40;  // pulley on the servo
constexpr float T_leg   = 40;  // pulley on the leg

// Ab/ad travel limits, degrees from leg straight down. In CAD the leg starts
// hitting the hip servo plate/pulley between 20 and 25 deg inward.
constexpr float abad_max_in  = 20;
constexpr float abad_max_out = 45;

constexpr int NUM_LEGS          = 4;

// Servo directions of hip and knee, per leg: FL, FR, RL, RR. The right legs are mirrored.
// If +1: servo rotates CCW on input increase; If -1: Servo rotates CW on input increase
constexpr int sigmas2[NUM_LEGS] = { 1, -1, 1, -1 };
constexpr int sigmas3[NUM_LEGS] = { 1, -1, 1, -1 };

// Degrees to add so that each joint stands where the IK thinks it stands. { ab/ad, hip, knee }
constexpr float trims[NUM_LEGS][3] = {
  {0, 0, 0},  // FL
  {0, 0, 0},  // FR
  {0, 0, 0},  // RL
  {0, 0, 0},  // RR
};

// Ab/ad servo directions, per leg: the hip servos face each other front to back and
// are mirrored left to right. From CAD, not tested. Flip a leg's sign if +y moves it inward.
constexpr int sigmas1[NUM_LEGS] = {
  -1,  // FL
   1,  // FR
   1,  // RL
  -1   // RR
};

// Leg definitions
constexpr int LEG_FL                = 0; // PCA9685 PINS: 0, 1
constexpr int LEG_FR                = 1; // PCA9685 PINS: 2, 3
constexpr int LEG_RL                = 2; // PCA9685 PINS: 4, 5
constexpr int LEG_RR                = 3; // PCA9685 PINS: 6, 7

// Ab/ad servos: one per leg, on PCA9685 PINS 8 (FL), 9 (FR), 10 (RL), 11 (RR)
constexpr int ABAD_FIRST_CHANNEL    = 8;

constexpr float legPhaseOffset[NUM_LEGS] = {
  0.0f,  // FL
  0.5f,  // FR
  0.5f,  // RL
  0.0f   // RR
};

// Servo calibration structs
struct JointCalibration {
    float slope;
    float intercept;
};

struct LegCalibration {
    JointCalibration hip;
    JointCalibration knee;
};

// Gait config
constexpr int GAIT_PERIOD_MS = 2000;
constexpr int NUM_KEYS = 4;

// TODO: Should I use coord struct in here instead of x and z variables?
struct FootKey {
  float phase;
  float x;
  float z;
};


struct Coord {
  float x;
  float z;
};

