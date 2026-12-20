#ifndef _PID_H_
#define _PID_H_

#include "main.h"
#include "lpf.h"
#include "math.h"
#include "stdio.h"

#define D_CUTOFF 40.0f
#define OPTICAL_D_CUTOFF 0.8f

#define MAX_KP 1000
#define MAX_KI 1000
#define MAX_KD 1000

typedef struct
{
  float kp, ki, kd;
  float baseKp, baseKi, baseKd;
  float proportional, integral, derivative;
  float error, errorLast;
  float linearLast, angleLast, rateLast;
  float linearDerivativeLast, angleDerivativeLast, rateDerivativeLast;
  float maxPIDValue, maxIntegral;
  float filterCutoff;
  float PIDValue;
  uint8_t linearInitialized, angleInitialized, rateInitialized;
} PID_Data_t;

uint8_t PID_Init(PID_Data_t *object, float kp, float ki, float kd, float maxIntegral, float maxPIDValue, float filterCutoff);

void PID_Reset(PID_Data_t *object);

void PID_Calculate_Linear(PID_Data_t *object, float setpoint, float measurement, float dt);

void PID_Calculate_Angle(PID_Data_t *object, float setpoint, float measurement, float dt);

void PID_Calculate_Rate(PID_Data_t *object, float setpoint, float measurement, float dt);

#endif