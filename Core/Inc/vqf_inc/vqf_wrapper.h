#ifndef VQF_WRAPPER_H
#define VQF_WRAPPER_H

#include "main.h"

#ifdef __cplusplus
#include "vqf.hpp"

extern "C" {
#endif

void VQF_Init(void);
// Gyro in rad/s, accel in m/s2; magnetometer in consistent units.
void VQF_UpdateIMU(float gx, float gy, float gz, float ax, float ay, float az);
void VQF_Update(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz);
void VQF_ComputeAngles(float *pitch, float *roll, float *yaw);

#ifdef __cplusplus
}
#endif

#endif
