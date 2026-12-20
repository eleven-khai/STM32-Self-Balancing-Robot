#include "pid.h"

uint8_t PID_Init(PID_Data_t *object, float kp, float ki, float kd, float maxIntegral, float maxPIDValue, float filterCutoff)
{
  if(object == NULL)
    return 0;

  *object = (PID_Data_t){0};
  if(!isfinite(kp) || kp < 0.0f || !isfinite(ki) || ki < 0.0f || !isfinite(kd) || kd < 0.0f ||
     !isfinite(maxIntegral) || maxIntegral < 0.0f || !isfinite(maxPIDValue) || maxPIDValue < 0.0f ||
     !isfinite(filterCutoff) || filterCutoff < 0.0f)
    return 0;

  object->kp = kp;
  object->ki = ki;
  object->kd = kd;
  object->baseKp = kp;
  object->baseKi = ki;
  object->baseKd = kd;
  object->maxPIDValue = maxPIDValue;
  object->maxIntegral = maxIntegral;
  object->filterCutoff = filterCutoff;
  return 1;
}

void PID_Reset(PID_Data_t *object)
{
  if(object == NULL)
    return;
  object->error = 0.0f;
  object->errorLast = 0.0f;
  object->linearLast = 0.0f;
  object->angleLast = 0.0f;
  object->rateLast = 0.0f;
  object->linearDerivativeLast = 0.0f;
  object->angleDerivativeLast = 0.0f;
  object->rateDerivativeLast = 0.0f;
  object->proportional = 0.0f;
  object->integral = 0.0f;
  object->derivative = 0.0f;
  object->PIDValue = 0.0f;
  object->linearInitialized = 0;
  object->angleInitialized = 0;
  object->rateInitialized = 0;
}

void PID_Calculate_Linear(PID_Data_t *object, float setpoint, float measurement, float dt)
{
  if(object == NULL)
    return;
  if(!isfinite(setpoint) || !isfinite(measurement) || !isfinite(dt) || dt <= 0.0f)
  {
    PID_Reset(object);
    return;
  }

  object->error = setpoint - measurement;
  object->proportional = object->error * object->kp;
  if(!object->linearInitialized)
  {
    object->linearLast = measurement;
    object->linearDerivativeLast = 0.0f;
    object->linearInitialized = 1;
  }
  float measurementDelta = measurement - object->linearLast;
  float derivativeRaw = -object->kd * measurementDelta / dt;
  float alpha = PT1_Alpha(object->filterCutoff, dt);
  object->derivative = alpha * derivativeRaw + (1.0f - alpha) * object->linearDerivativeLast;
  object->linearLast = measurement;
  object->linearDerivativeLast = object->derivative;

  float integralCandidate = Constrain(object->integral + object->error * dt, -object->maxIntegral, object->maxIntegral);
  float outputCandidate = object->proportional + integralCandidate * object->ki + object->derivative;
  if((outputCandidate <= object->maxPIDValue && outputCandidate >= -object->maxPIDValue) ||
     (outputCandidate > object->maxPIDValue && object->error < 0.0f) ||
     (outputCandidate < -object->maxPIDValue && object->error > 0.0f))
    object->integral = integralCandidate;

  object->PIDValue = Constrain(object->proportional + object->integral * object->ki + object->derivative,
                               -object->maxPIDValue, object->maxPIDValue);
  if(!isfinite(object->PIDValue))
    PID_Reset(object);
}

void PID_Calculate_Angle(PID_Data_t *object, float setpoint, float measurement, float dt)
{
  if(object == NULL)
    return;
  if(!isfinite(setpoint) || !isfinite(measurement) || !isfinite(dt) || dt <= 0.0f)
  {
    PID_Reset(object);
    return;
  }

  object->error = setpoint - measurement;
  if(object->error > 180.0f)
    object->error -= 360.0f;
  else if(object->error < -180.0f)
    object->error += 360.0f;
  object->proportional = object->error * object->kp;
  if(!object->angleInitialized)
  {
    object->angleLast = measurement;
    object->angleDerivativeLast = 0.0f;
    object->angleInitialized = 1;
  }
  float measurementDelta = measurement - object->angleLast;
  if(measurementDelta > 180.0f)
    measurementDelta -= 360.0f; 
  else if(measurementDelta < -180.0f)
    measurementDelta += 360.0f;
  float derivativeRaw = -object->kd * measurementDelta / dt;
  float alpha = PT1_Alpha(object->filterCutoff, dt);
  object->derivative = alpha * derivativeRaw + (1.0f - alpha) * object->angleDerivativeLast;
  object->angleLast = measurement;
  object->angleDerivativeLast = object->derivative;

  float integralCandidate = Constrain(object->integral + object->error * dt, -object->maxIntegral, object->maxIntegral);
  float outputCandidate = object->proportional + integralCandidate * object->ki + object->derivative;
  if((outputCandidate <= object->maxPIDValue && outputCandidate >= -object->maxPIDValue) ||
     (outputCandidate > object->maxPIDValue && object->error < 0.0f) ||
     (outputCandidate < -object->maxPIDValue && object->error > 0.0f))
    object->integral = integralCandidate;

  object->PIDValue = Constrain(object->proportional + object->integral * object->ki + object->derivative,
                               -object->maxPIDValue, object->maxPIDValue);
  if(!isfinite(object->PIDValue))
    PID_Reset(object);
}

void PID_Calculate_Rate(PID_Data_t *object, float setpoint, float measurement, float dt)
{
  if(object == NULL)
    return;
  if(!isfinite(setpoint) || !isfinite(measurement) || !isfinite(dt) || dt <= 0.0f)
  {
    PID_Reset(object);
    return;
  }

  object->error = setpoint - measurement;
  object->proportional = object->error * object->kp;
  if(!object->rateInitialized)
  {
    object->rateLast = measurement;
    object->rateDerivativeLast = 0.0f;
    object->rateInitialized = 1;
  }
  float measurementDelta = measurement - object->rateLast;
  float derivativeRaw = -object->kd * measurementDelta / dt;
  float alpha = PT1_Alpha(object->filterCutoff, dt);
  object->derivative = alpha * derivativeRaw + (1.0f - alpha) * object->rateDerivativeLast;
  object->rateLast = measurement;
  object->rateDerivativeLast = object->derivative;

  float integralCandidate = Constrain(object->integral + object->error * dt, -object->maxIntegral, object->maxIntegral);
  float outputCandidate = object->proportional + integralCandidate * object->ki + object->derivative;
  if((outputCandidate <= object->maxPIDValue && outputCandidate >= -object->maxPIDValue) ||
     (outputCandidate > object->maxPIDValue && object->error < 0.0f) ||
     (outputCandidate < -object->maxPIDValue && object->error > 0.0f))
    object->integral = integralCandidate;

  object->PIDValue = Constrain(object->proportional + object->integral * object->ki + object->derivative,
                               -object->maxPIDValue, object->maxPIDValue);
  if(!isfinite(object->PIDValue))
    PID_Reset(object);
}