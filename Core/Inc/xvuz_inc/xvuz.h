#ifndef _XVUZ_H_
#define _XVUZ_H_

#include "stdio.h"
#include "stdbool.h"
#include "math.h"
#include "stdlib.h"
#include "stdint.h"
#include "stm32f4xx_hal.h"

#define PI 3.141592653589793238462643383279f
#define DEG_TO_RAD (PI / 180.0f)
#define RAD_TO_DEG (180.0f / PI)
#define G_TO_MS2 9.80665f

uint8_t CheckValue(float value, float minValue, float maxValue);

float Constrain(float value, float low, float high);

float Map(float value, float inMin, float inMax, float outMin, float outMax);

typedef struct
{
  uint32_t lastCycle;
  float dt;
  bool initialized;
} CycleTime_Data_t;

void CycleTime_Init(CycleTime_Data_t *data, float period);

void CycleTime_Update(CycleTime_Data_t *data);

#endif