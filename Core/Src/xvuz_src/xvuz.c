#include "xvuz.h"

uint8_t CheckValue(float value, float minValue, float maxValue)
{
  return isfinite(value) && minValue <= value && value <= maxValue;
}

float Constrain(float x, float low, float high)
{
  if(x < low)
    x = low;
  if(x > high)
    x = high;
  return x;
}

float Map(float value, float inMin, float inMax, float outMin, float outMax)
{
  if(inMax == inMin)
    return 0.0f;
  return (value - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

void CycleTime_Init(CycleTime_Data_t *data, float period)
{
  if(data == NULL)
    return;

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  data->lastCycle = 0;
  data->dt = isfinite(period) && period > 0.0f ? period : 0.0f;
  data->initialized = false;
}

void CycleTime_Update(CycleTime_Data_t *data)
{
  if(data == NULL)
    return;

  uint32_t currentCycle = DWT->CYCCNT;
  if(data->initialized)
    data->dt = SystemCoreClock != 0 ? (float)(uint32_t)(currentCycle - data->lastCycle) / (float)SystemCoreClock : 0.0f;
  else
    data->initialized = true;
  data->lastCycle = currentCycle;
}