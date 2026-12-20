#include "encoder.h"

HAL_StatusTypeDef EncMotor_Init(EncMotor_Data_t *data, TIM_HandleTypeDef *pwmTimer,
                                uint32_t pwmChannel, TIM_HandleTypeDef *encoderTimer,
                                uint16_t in1Pin, uint16_t in2Pin,
                                GPIO_TypeDef *directionPort,
                                int8_t encoderDirection, int8_t motorDirection)
{
  if(data == NULL || pwmTimer == NULL || encoderTimer == NULL || directionPort == NULL ||
     (pwmChannel != TIM_CHANNEL_1 && pwmChannel != TIM_CHANNEL_2 &&
      pwmChannel != TIM_CHANNEL_3 && pwmChannel != TIM_CHANNEL_4) ||
     in1Pin == 0 || in2Pin == 0 || in1Pin == in2Pin ||
     (encoderDirection != 1 && encoderDirection != -1) ||
     (motorDirection != 1 && motorDirection != -1))
    return HAL_ERROR;

  data->pwmTimer = pwmTimer;
  data->encoderTimer = encoderTimer;
  data->pwmChannel = pwmChannel;
  data->directionPort = directionPort;
  data->in1Pin = in1Pin;
  data->in2Pin = in2Pin;
  data->encoderDirection = encoderDirection;
  data->motorDirection = motorDirection;
  data->encoderSampleCounts = 0;
  data->encoderSampleElapsed = 0.0f;
  data->rpm = 0.0f;
  data->motorOutput = 0;

  if(HAL_TIM_Encoder_Start(data->encoderTimer, TIM_CHANNEL_ALL) != HAL_OK)
    return HAL_ERROR;
  data->lastEncoderCount = (uint16_t)__HAL_TIM_GET_COUNTER(data->encoderTimer);
  if(HAL_TIM_PWM_Start(data->pwmTimer, data->pwmChannel) != HAL_OK)
  {
    HAL_TIM_Encoder_Stop(data->encoderTimer, TIM_CHANNEL_ALL);
    return HAL_ERROR;
  }

  EncMotor_Stop(data);
  return HAL_OK;
}

uint8_t EncMotor_Update(EncMotor_Data_t *data, float dt)
{
  if(data == NULL || data->encoderTimer == NULL || !isfinite(dt) || dt <= 0.0f)
    return 0;

  uint16_t currentCount = (uint16_t)__HAL_TIM_GET_COUNTER(data->encoderTimer);
  int16_t delta = (int16_t)(currentCount - data->lastEncoderCount);
  data->lastEncoderCount = currentCount;
  data->encoderSampleCounts += (int32_t)delta * data->encoderDirection;
  data->encoderSampleElapsed += dt;
  if(data->encoderSampleElapsed < ENCODER_SAMPLE_PERIOD)
    return 0;

  data->rpm = (float)data->encoderSampleCounts * 60.0f /
              (ENCODER_COUNTS_PER_WHEEL_REV * data->encoderSampleElapsed);
  data->encoderSampleCounts = 0;
  data->encoderSampleElapsed = 0.0f;
  return 1;
}

void EncMotor_Set(EncMotor_Data_t *data, int16_t output)
{
  if(data == NULL || data->pwmTimer == NULL || data->directionPort == NULL)
    return;

  data->motorOutput = output;
  int32_t signedOutput = (int32_t)data->motorOutput * data->motorDirection;
  uint32_t duty = (uint32_t)abs(signedOutput);
  uint32_t maxDuty = __HAL_TIM_GET_AUTORELOAD(data->pwmTimer);
  if(duty > maxDuty)
    duty = maxDuty;

  if(duty == 0)
  {
    EncMotor_Stop(data);
    return;
  }

  HAL_GPIO_WritePin(data->directionPort, data->in1Pin,
                    signedOutput > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(data->directionPort, data->in2Pin,
                    signedOutput > 0 ? GPIO_PIN_RESET : GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(data->pwmTimer, data->pwmChannel, duty);
}

void EncMotor_Stop(EncMotor_Data_t *data)
{
  if(data == NULL || data->pwmTimer == NULL || data->directionPort == NULL)
    return;

  data->motorOutput = 0;
  __HAL_TIM_SET_COMPARE(data->pwmTimer, data->pwmChannel, 0);
  HAL_GPIO_WritePin(data->directionPort, data->in1Pin | data->in2Pin, GPIO_PIN_RESET);
}
