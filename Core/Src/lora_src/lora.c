#include "lora.h"

void LoRa_Init(LoRa_Data_t *data, UART_HandleTypeDef *huart)
{
  data->huart = huart;
  LoRa_Reset(data);
}

void LoRa_Reset(LoRa_Data_t *data)
{
  data->LoRaPayload.header1 = 0xAA;
  data->LoRaPayload.header2 = 0x55;
  data->LoRaPayload.length = sizeof(LoRaRx_Data_t) - 4;
  data->LoRaPayload.speedCommand = MID_CONTROL;
  data->LoRaPayload.steerCommand = MID_CONTROL;
  data->LoRaPayload.motorEnable = 0;
  // data->LoRaPayload.speedKp = 0.0f;
  // data->LoRaPayload.speedKi = 0.0f;
  // data->LoRaPayload.speedKd = 0.0f;
  // data->LoRaPayload.angleKp = 0.0f;
  // data->LoRaPayload.angleKi = 0.0f;
  // data->LoRaPayload.angleKd = 0.0f;
  data->lastRxTime = 0;
  data->checkedRxTime = 0;
  data->link = 0;
  data->frameErrorCount = 0;
  data->frameValid = 0;
  data->LoRaPayload.checksum = CRC8Calculate((uint8_t *)&data->LoRaPayload,
                                            sizeof(LoRaRx_Data_t) - 1);
}

void LoRa_TransmitData(LoRa_Data_t *data, uint8_t addh, uint8_t addl, uint8_t chan, uint8_t *LoRaSend, uint16_t LoRaLength)
{
  static uint8_t txBuf[3 + 64];
  if(data->huart->gState != HAL_UART_STATE_READY)
    return;
  if(LoRaLength > 64) LoRaLength = 64;
  txBuf[0] = addh;
  txBuf[1] = addl;
  txBuf[2] = chan;
  memcpy(&txBuf[3], LoRaSend, LoRaLength);
  // HAL_UART_Transmit(data->huart, txBuf, 3 + LoRaLength, 50);
  HAL_UART_Transmit_DMA(data->huart, txBuf, 3 + LoRaLength);
}

void LoRa_ReceiveData(LoRa_Data_t *data)
{
	HAL_UARTEx_ReceiveToIdle_DMA(data->huart, (uint8_t *)data->LoRaBuffer, sizeof(data->LoRaBuffer));
}

uint8_t CRC8Calculate(uint8_t *data, uint8_t length) 
{
  uint8_t crc = 0x00;
  for(uint8_t i = 0; i < length; i++)
  {
		crc ^= data[i];
		for(uint8_t j = 0; j < 8; j++)
		{
			if((crc & 0x80) != 0)
			{
				crc = (uint8_t)((crc << 1) ^ 0x31);
			}
			else
			{
				crc <<= 1;
			}
		}
  }
  return crc;
}

void LoRa_Handle(LoRa_Data_t *data)
{
  uint8_t buffer[LORA_SIZE];
  memcpy(buffer, data->LoRaBuffer, sizeof(data->LoRaBuffer));
  const uint8_t payloadSize = sizeof(LoRaRx_Data_t);
  const uint8_t payloadLength = payloadSize - 4;
  const uint8_t CRC8Length = payloadLength + 3;

  for(int i = 0; i <= LORA_SIZE - payloadSize; ++i)
  {
		if(buffer[i] == 0xAA && buffer[i + 1] == 0x55)
		{
			if(buffer[i + 2] != payloadLength)
			{
				++i;
				continue;
			}
			if(buffer[i + CRC8Length] == CRC8Calculate((uint8_t *) &(buffer[i]), CRC8Length))
			{
				memcpy(&data->LoRaPayload, &(buffer[i]), payloadSize);
				data->LoRaBuffer[i] = 0x00;
				data->LoRaBuffer[i + 1] = 0x00;
				i += payloadSize - 1;
        data->lastRxTime = HAL_GetTick();
			}
		}
  }
  data->link = data->lastRxTime != 0 && ((HAL_GetTick() - data->lastRxTime) <= LINK_TIMEOUT);
}








