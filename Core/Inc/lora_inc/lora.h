#ifndef _LORA_H_
#define _LORA_H_

#include "main.h"
#include "stdio.h"
#include "string.h"

#define LORA_SIZE 128
#define LINK_TIMEOUT 1000

#define MIN_CONTROL 1000
#define MID_CONTROL 1500
#define MAX_CONTROL 2000
#define MIN_CONTROL_DEADBAND 1400
#define MAX_CONTROL_DEADBAND 1600
#define MAX_STEER_COMMAND 750
#define MAX_FRAME_ERRORS 3

typedef struct __attribute__((packed))
{
  uint8_t header1;
  uint8_t header2;
  uint8_t length;

  uint16_t speedCommand;
  uint16_t steerCommand;
  uint8_t motorEnable;
  // float speedKp, speedKi, speedKd;
  // float angleKp, angleKi, angleKd;

  uint8_t checksum;
} LoRaRx_Data_t;

typedef struct __attribute__((packed))
{
  uint8_t header1;
  uint8_t header2;
  uint8_t length;

  uint16_t speedCommand, steerCommand;
  uint8_t motorEnable;
  int16_t leftMotor, rightMotor;
  float speedSetpoint, speed, leftRpm, rightRpm;
  float targetAngle, pitch;
  float speedKp, speedKi, speedKd;
  float angleKp, angleKi, angleKd;
  uint8_t status;

  uint8_t checksum;
} LoRaTx_Data_t;

typedef struct
{
  UART_HandleTypeDef *huart;
  uint8_t LoRaBuffer[LORA_SIZE];
  LoRaRx_Data_t LoRaPayload;
  uint32_t lastRxTime;
  uint32_t checkedRxTime;
  uint8_t link;
  uint8_t frameErrorCount;
  uint8_t frameValid;
} LoRa_Data_t;

void LoRa_Init(LoRa_Data_t *data, UART_HandleTypeDef *huart);

void LoRa_Reset(LoRa_Data_t *data);

void LoRa_TransmitData(LoRa_Data_t *data, uint8_t addh, uint8_t addl, uint8_t chan, uint8_t *LoRaSend, uint16_t LoRaLength);

void LoRa_ReceiveData(LoRa_Data_t *data);

uint8_t CRC8Calculate(uint8_t *data, uint8_t length);

void LoRa_Handle(LoRa_Data_t *data);

#endif
