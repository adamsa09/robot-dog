#include "IK.h"
#include <Arduino.h>
#include <math.h>
#include "config.h"

void IK(float x, float z, float* theta2, float* theta3, const LegCalibration& cal) {
  float belt_L23 = sqrtf(x * x + z * z);
  float theta23 = acosf((belt_L2 * belt_L2 + belt_L3 * belt_L3 - belt_L23 * belt_L23) / (2.0f * belt_L2 * belt_L3));

  *theta3 = cal.knee.slope * (180.0f - degrees(theta23)) + cal.knee.intercept;

  float alpha1 = atanf(x / z);
  float gamma1 = asinf((sinf(theta23) * belt_L3) / belt_L23);

  *theta2 = cal.hip.slope * (90.0f - (degrees(gamma1) + degrees(alpha1))) + cal.hip.intercept;
}


// Parallelogram: link angle definitions (deg, CCW from +x) at which each servo reads 135.
constexpr float PHI1_AT_135 = 180.0f;   // L1 points left
constexpr float PHI8_AT_135 =   0.0f;   // L8 points right

static float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

bool IKParallelogram(float x, float z, float servo2_x, float servo2_z, float* theta2, float* theta3, int leg) {
  float delta_x = x - servo2_x;
  float delta_z = z - servo2_z;

  float r_squared = delta_x*delta_x + delta_z*delta_z;

  float r_min = fabsf(L8 - L10);
  float r_max = L8 + L10;
  if (r_squared < r_min*r_min || r_squared > r_max*r_max) return false;

  float c = (r_squared - L8*L8 - L10*L10) / (2.0f * L8 * L10);
  c = fmaxf(-1.0f, fminf(1.0f, c));

  float psi   = -acosf(c);
  float phi_8 = atan2f(delta_z, delta_x) - atan2f(L10 * sinf(psi), L8 + L10 * cosf(psi));
  float phi_1 = phi_8 + psi - (float)M_PI_2;

  float d1 = wrap180(degrees(phi_1) - PHI1_AT_135);
  float d2 = wrap180(degrees(phi_8) - PHI8_AT_135);

  float t2 = 135.0f + sigmas2[leg] * d1 + trims[leg][1];
  float t3 = 135.0f + sigmas3[leg] * d2 + trims[leg][2];

  if (t2 < 0.0f || t2 > 270.0f || t3 < 0.0f || t3 > 270.0f) return false;

  *theta2 = t2;
  *theta3 = t3;
  return true;
}


// Ab/ad: the whole leg swings sideways about the carbon fiber rod.
// Solve that swing first, then hand the leg's own (x, z) to IKParallelogram.
constexpr float ABAD_AT_0 = 135.0f;   // servo reading with the leg straight down

bool IKParallelogram3D(float x, float y, float z, float servo2_x, float servo2_z, float* theta1, float* theta2, float* theta3, int leg) {
  // Foot relative to the ab/ad axis, seen from the front
  float delta_y = y - s1_y;
  float delta_z = z - s1_z;

  // The foot plane stays |s1_y| away from the axis, so the rest of the distance is leg height
  float h_squared = delta_y*delta_y + delta_z*delta_z - s1_y*s1_y;
  if (h_squared < 0.0f) return false;
  float h = -sqrtf(h_squared);   // negative: leg hangs below the axis

  // Swing angle, + = outward
  float phi_abad = wrap180(degrees(atan2f(delta_z, delta_y) - atan2f(h, -s1_y)));
  if (phi_abad < -abad_max_in || phi_abad > abad_max_out) return false;

  float t1 = ABAD_AT_0 + sigmas1[leg] * phi_abad * (T_leg / T_servo) + trims[leg][0];
  if (t1 < 0.0f || t1 > 270.0f) return false;

  if (!IKParallelogram(x, h + s1_z, servo2_x, servo2_z, theta2, theta3, leg)) return false;

  *theta1 = t1;
  return true;
}
