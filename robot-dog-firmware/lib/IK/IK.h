#pragma once

#include "config.h"

void IK(float x, float z, float* theta2, float* theta3, const LegCalibration& cal);
// Same as IKParallelogram, plus y: sideways foot position, + = away from the body, 0 = leg straight down.
// theta1 is the ab/ad servo. Returns false (thetas untouched) if the foot can't get there.
bool IKParallelogram3D(float x, float y, float z, float servo2_x, float servo2_z, float* theta1, float* theta2, float* theta3, int leg, const LegCalibration& cal);
bool IKParallelogram(float x, float z, float servo2_x, float servo2_z, float* theta2, float* theta3, const LegCalibration& cal);