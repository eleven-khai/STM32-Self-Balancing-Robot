#ifndef _LPF_H_
#define _LPF_H_

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

// PT1 low-pass: cutoff in Hz, dt in seconds.
typedef struct
{
  float state;
  float cutoff;
  uint8_t seeded;
} PT1_Data_t;

float PT1_Alpha(float cutoff, float dt);
void PT1_Init(PT1_Data_t *filter, float cutoff);
void PT1_Update(PT1_Data_t *filter, float *value, float dt);

#ifdef __cplusplus
}
#endif

#endif
