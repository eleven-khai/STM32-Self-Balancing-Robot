#include "lpf.h"

float PT1_Alpha(float cutoff, float dt)
{
  if(!isfinite(cutoff) || cutoff < 0.0f || !isfinite(dt) || dt <= 0.0f)
    return 0.0f;

  if(cutoff == 0.0f)
    return 1.0f;

  float rc = 1.0f / (2.0f * PI * cutoff);
  return dt / (rc + dt);
}

void PT1_Init(PT1_Data_t *filter, float cutoff)
{
  if(filter == NULL)
    return;

  filter->cutoff = cutoff;
  filter->state = 0.0f;
  filter->seeded = 0;
}

void PT1_Update(PT1_Data_t *filter, float *value, float dt)
{
  if(filter == NULL || value == NULL || !isfinite(*value) ||
     !isfinite(filter->cutoff) || filter->cutoff < 0.0f || !isfinite(dt) || dt <= 0.0f)
    return;

  if(!filter->seeded)
  {
    filter->state = *value;
    filter->seeded = 1;
    return;
  }

  float alpha = PT1_Alpha(filter->cutoff, dt);
  filter->state += alpha * (*value - filter->state);
  *value = filter->state;
}
