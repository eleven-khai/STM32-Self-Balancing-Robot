#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

/* Datasheet: 11 pulses/channel/motor-shaft rev; 30:1 gearbox. */
#define ENCODER_PULSES_PER_MOTOR_REV 11.0f
#define ENCODER_GEAR_RATIO 30.0f
/* TI12 counts both edges on A and B; verify measured counts per wheel revolution. */
#define ENCODER_QUADRATURE_MULTIPLIER 4.0f
/* count/vòng bánh = PPR motor × tỉ số truyền × hệ số giải mã timer; xác nhận datasheet và đo thực tế */
#define ENCODER_COUNTS_PER_WHEEL_REV (ENCODER_PULSES_PER_MOTOR_REV * ENCODER_GEAR_RATIO * ENCODER_QUADRATURE_MULTIPLIER)
/* RPM sampling window in seconds. */
#define ENCODER_SAMPLE_PERIOD 0.020f
#define SPEED_MAX_COMMAND_RPM 250.0f

typedef struct
{
  TIM_HandleTypeDef *pwmTimer;
  TIM_HandleTypeDef *encoderTimer;
  uint32_t pwmChannel;
  GPIO_TypeDef *directionPort;
  uint16_t in1Pin;
  uint16_t in2Pin;
  uint16_t lastEncoderCount;
  int32_t encoderSampleCounts;
  float encoderSampleElapsed;
  float rpm;
  int8_t encoderDirection;
  int8_t motorDirection;
  int16_t motorOutput;
} EncMotor_Data_t;

HAL_StatusTypeDef EncMotor_Init(EncMotor_Data_t *data, TIM_HandleTypeDef *pwmTimer,
                                uint32_t pwmChannel, TIM_HandleTypeDef *encoderTimer,
                                uint16_t in1Pin, uint16_t in2Pin,
                                GPIO_TypeDef *directionPort,
                                int8_t encoderDirection, int8_t motorDirection);
uint8_t EncMotor_Update(EncMotor_Data_t *data, float dt);
void EncMotor_Set(EncMotor_Data_t *data, int16_t output);
void EncMotor_Stop(EncMotor_Data_t *data);

#endif
