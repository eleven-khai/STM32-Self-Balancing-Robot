/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "math.h"
#include "stdint.h"
#include "icm20948.h"
#include "lora.h"
#include "pid.h"
#include "encoder.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart6_tx;
DMA_HandleTypeDef hdma_usart6_rx;

osThreadId MainTskHandle;
osThreadId LoRaRecTskHandle;
osThreadId LoRaTrnTskHandle;
osThreadId DebugTskHandle;
osMutexId MutexLoRaHandle;
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_TIM2_Init(void);
void MainFnc(void const * argument);
void LoRaRecFnc(void const * argument);
void LoRaTrnFnc(void const * argument);
void DebugFnc(void const * argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
CycleTime_Data_t mainCycle, debugCycle, loRaReceiveCycle, loRaTransmitCycle;
IMU_Data_t ICM20948;
LoRa_Data_t E22;
LoRaTx_Data_t E22_Transmit;
EncMotor_Data_t wheelLeft, wheelRight;
PID_Data_t PIDSpeed, PIDAngle;

float mainPeriod = MAIN_PERIOD;
float debugPeriod = DEBUG_PERIOD;
float loRaReceivePeriod = LORA_RECEIVE_PERIOD;
float loRaTransmitPeriod = LORA_TRANSMIT_PERIOD;

volatile float pitch = 0.0f;
volatile uint8_t motorEnable = 0;
volatile uint8_t disarm = 1;
volatile uint8_t controlStatus = 0;
volatile float speedCommand = 0.0f;
volatile float targetAngle = 0.0f;
volatile int16_t steerCommand = 0;

void Controller_Handle(void);
void Motor_Control(void);
int __io_putchar(int ch);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_USART6_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  printf("Vu begin\r\n");

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 1);

  CycleTime_Init(&mainCycle, mainPeriod);
  CycleTime_Init(&debugCycle, debugPeriod);
  CycleTime_Init(&loRaReceiveCycle, loRaReceivePeriod);
  CycleTime_Init(&loRaTransmitCycle, loRaTransmitPeriod);
  
  EncMotor_Init(&wheelLeft, &htim2, TIM_CHANNEL_1, &htim3, AIN1_Pin, AIN2_Pin, AIN1_GPIO_Port, -1, -1);
  EncMotor_Init(&wheelRight, &htim2, TIM_CHANNEL_2, &htim4, BIN1_Pin, BIN2_Pin, BIN1_GPIO_Port, 1, 1);

  IMU_Init(&ICM20948);

  LoRa_Init(&E22, &huart6);

  PID_Init(&PIDSpeed, 0.09f, 0.02f, 0.0f, 100.0f, 15.0f, D_CUTOFF);
  PID_Init(&PIDAngle, 330.0f, 0.0f, 8.5f, 0.0f, 4000.0f, D_CUTOFF);
  
  E22_Transmit = (LoRaTx_Data_t){0};
  IMU_ReceiveAngleData(&ICM20948, mainPeriod);
  pitch = ICM20948.pitch;
  EncMotor_Stop(&wheelLeft);
  EncMotor_Stop(&wheelRight);
  LoRa_ReceiveData(&E22);

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 0);
  printf("Vu end\r\n");
  /* USER CODE END 2 */

  /* Create the mutex(es) */
  /* definition and creation of MutexLoRa */
  osMutexDef(MutexLoRa);
  MutexLoRaHandle = osMutexCreate(osMutex(MutexLoRa));

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of MainTsk */
  osThreadDef(MainTsk, MainFnc, osPriorityAboveNormal, 0, 512);
  MainTskHandle = osThreadCreate(osThread(MainTsk), NULL);

  /* definition and creation of LoRaRecTsk */
  osThreadDef(LoRaRecTsk, LoRaRecFnc, osPriorityAboveNormal, 0, 256);
  LoRaRecTskHandle = osThreadCreate(osThread(LoRaRecTsk), NULL);

  /* definition and creation of LoRaTrnTsk */
  osThreadDef(LoRaTrnTsk, LoRaTrnFnc, osPriorityNormal, 0, 256);
  LoRaTrnTskHandle = osThreadCreate(osThread(LoRaTrnTsk), NULL);

  /* definition and creation of DebugTsk */
  osThreadDef(DebugTsk, DebugFnc, osPriorityNormal, 0, 512);
  DebugTskHandle = osThreadCreate(osThread(DebugTsk), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 12;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
  /* DMA2_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, IMU_CS_Pin|AIN1_Pin|AIN2_Pin|BIN1_Pin
                          |BIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : IMU_CS_Pin AIN1_Pin AIN2_Pin BIN1_Pin
                           BIN2_Pin */
  GPIO_InitStruct.Pin = IMU_CS_Pin|AIN1_Pin|AIN2_Pin|BIN1_Pin
                          |BIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : STBY_Pin */
  GPIO_InitStruct.Pin = STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STBY_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
  return ch;
}

void Controller_Handle(void)
{
  if(!CheckValue(E22.LoRaPayload.speedCommand, MIN_CONTROL, MAX_CONTROL) ||
     !CheckValue(E22.LoRaPayload.steerCommand, MIN_CONTROL, MAX_CONTROL) ||
     !CheckValue(E22.LoRaPayload.motorEnable, 0, 1) ||
     (!E22.LoRaPayload.motorEnable &&
      (E22.LoRaPayload.speedCommand <= MIN_CONTROL_DEADBAND || E22.LoRaPayload.speedCommand >= MAX_CONTROL_DEADBAND ||
       E22.LoRaPayload.steerCommand <= MIN_CONTROL_DEADBAND || E22.LoRaPayload.steerCommand >= MAX_CONTROL_DEADBAND)))
  {
    if(!E22.lastRxTime || E22.checkedRxTime == E22.lastRxTime)
      return;
    E22.checkedRxTime = E22.lastRxTime;
    if(E22.frameValid)
    {
      if(E22.frameErrorCount >= MAX_FRAME_ERRORS - 1)
        E22.frameValid = 0;
      else
        ++E22.frameErrorCount;
    }
    return;
  }
  else
  {
    E22.frameErrorCount = 0;
    E22.frameValid = 1;
  }

  E22.LoRaPayload.speedCommand = (uint16_t)Constrain(E22.LoRaPayload.speedCommand, MIN_CONTROL, MAX_CONTROL);
  E22.LoRaPayload.steerCommand = (uint16_t)Constrain(E22.LoRaPayload.steerCommand, MIN_CONTROL, MAX_CONTROL);
  if(MIN_CONTROL_DEADBAND < E22.LoRaPayload.speedCommand && E22.LoRaPayload.speedCommand < MAX_CONTROL_DEADBAND)
    E22.LoRaPayload.speedCommand = MID_CONTROL;
  if(MIN_CONTROL_DEADBAND < E22.LoRaPayload.steerCommand && E22.LoRaPayload.steerCommand < MAX_CONTROL_DEADBAND)
    E22.LoRaPayload.steerCommand = MID_CONTROL;

  if(!motorEnable && E22.LoRaPayload.motorEnable &&
     (E22.LoRaPayload.speedCommand != MID_CONTROL || E22.LoRaPayload.steerCommand != MID_CONTROL))
    E22.frameValid = 0;

  speedCommand = Map(E22.LoRaPayload.speedCommand, MIN_CONTROL, MAX_CONTROL, -SPEED_MAX_COMMAND_RPM, SPEED_MAX_COMMAND_RPM);
  steerCommand = (int16_t)Map(E22.LoRaPayload.steerCommand, MIN_CONTROL, MAX_CONTROL, -MAX_STEER_COMMAND, MAX_STEER_COMMAND);
  motorEnable = E22.LoRaPayload.motorEnable;
}

void Motor_Control(void)
{
  if(!isfinite(pitch) || !isfinite(wheelLeft.rpm) || !isfinite(wheelRight.rpm) ||
     !isfinite(mainPeriod) || !isfinite(PIDAngle.PIDValue))
    disarm = 1;
  if(!motorEnable && !speedCommand && !steerCommand)
    disarm = 0;

  if(disarm || !motorEnable)
  {
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
    speedCommand = 0.0f;
    targetAngle = 0.0f;
    steerCommand = 0;
    EncMotor_Stop(&wheelLeft);
    EncMotor_Stop(&wheelRight);
    PID_Reset(&PIDSpeed);
    PID_Reset(&PIDAngle);
    controlStatus = disarm ? 0x08 : 0x00;
    return;
  }

  int32_t left = (int32_t)PIDAngle.PIDValue + steerCommand;
  int32_t right = (int32_t)PIDAngle.PIDValue - steerCommand;
  int32_t maxDuty = (int32_t)__HAL_TIM_GET_AUTORELOAD(&htim2);
  left = left < -maxDuty ? -maxDuty : (left > maxDuty ? maxDuty : left);
  right = right < -maxDuty ? -maxDuty : (right > maxDuty ? maxDuty : right);
  EncMotor_Set(&wheelLeft, (int16_t)left);
  EncMotor_Set(&wheelRight, (int16_t)right);
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
  controlStatus = 0x01;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if(huart == &huart6)
  {
    LoRa_TransmitData(&E22, 0xFF, 0xFF, 0x12, (uint8_t *)&E22_Transmit, sizeof(E22_Transmit));
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if(huart == &huart6)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    HAL_UART_AbortReceive(huart);
    LoRa_ReceiveData(&E22);
  }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_MainFnc */
/**
  * @brief  Function implementing the MainTsk thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_MainFnc */
void MainFnc(void const * argument)
{
  /* USER CODE BEGIN 5 */
  const TickType_t MainFrequency = pdMS_TO_TICKS(MAIN_PERIOD * 1000);
  TickType_t MainLastWakeTime = xTaskGetTickCount();
  float speedDt = 0.0f;
  float maxRatio = 0.0f;
  int previousDirection = 0;
  /* Infinite loop */
  for(;;)
  {
    CycleTime_Update(&mainCycle);
    mainPeriod = mainCycle.dt;

    IMU_ReceiveAngleData(&ICM20948, mainPeriod);
    pitch = ICM20948.pitch;
    
    uint8_t speedSampleReady = EncMotor_Update(&wheelLeft, mainPeriod) & EncMotor_Update(&wheelRight, mainPeriod);
    if(isfinite(mainPeriod) && mainPeriod > 0.0f)
      speedDt += mainPeriod;
 
    if(osMutexWait(MutexLoRaHandle, osWaitForever) == osOK)
    {
      Controller_Handle();
      if(!E22.link || !E22.frameValid || fabsf(pitch) > MAX_BALANCE_TILT_DEG)
      {
        speedCommand = 0.0f;
        steerCommand = 0;
      }
      osMutexRelease(MutexLoRaHandle);
    }

    if(speedSampleReady)
    {
      float speed = (wheelLeft.rpm + wheelRight.rpm) * 0.5f;
      PID_Calculate_Linear(&PIDSpeed, speedCommand, speed, speedDt);

      if (speedCommand == 0.0f)
      {
        maxRatio = 0.0f;
        previousDirection = 0;
        targetAngle = -1.0f - PIDSpeed.PIDValue;
      }
      else if (speedCommand > 0.0f)
      {
        if (previousDirection != 1) maxRatio = 0.0f;
        float ratio = Constrain(speed / SPEED_MAX_COMMAND_RPM, 0.0f, 1.0f);
        ratio = fmaxf(ratio, maxRatio);
        maxRatio = ratio;
        float offset = 3.0f + 10.0f * ratio;
        targetAngle = offset - PIDSpeed.PIDValue;
        previousDirection = 1;
      }
      else
      {
        if (previousDirection != -1) maxRatio = 0.0f;
        float ratio = Constrain(-speed / SPEED_MAX_COMMAND_RPM, 0.0f, 1.0f);
        ratio = fmaxf(ratio, maxRatio);
        maxRatio = ratio;
        float offset = 3.0f + 10.0f * ratio;
        targetAngle = -offset - PIDSpeed.PIDValue;
        previousDirection = -1;
      }
    }
    
    PID_Calculate_Angle(&PIDAngle, targetAngle, pitch, mainPeriod);

    if(speedSampleReady)
      speedDt = 0.0f;

    Motor_Control();

    vTaskDelayUntil(&MainLastWakeTime, MainFrequency);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_LoRaRecFnc */
/**
* @brief Function implementing the LoRaRecTsk thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_LoRaRecFnc */
void LoRaRecFnc(void const * argument)
{
  /* USER CODE BEGIN LoRaRecFnc */
  const TickType_t LoRaReceiveFrequency = pdMS_TO_TICKS(LORA_RECEIVE_PERIOD * 1000);
  TickType_t LoRaReceiveLastWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    CycleTime_Update(&loRaReceiveCycle);
    loRaReceivePeriod = loRaReceiveCycle.dt;

    if(osMutexWait(MutexLoRaHandle, osWaitForever) == osOK)
    {
      LoRa_Handle(&E22);  
      osMutexRelease(MutexLoRaHandle);
    }  
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, motorEnable);

    vTaskDelayUntil(&LoRaReceiveLastWakeTime, LoRaReceiveFrequency);
  }
  /* USER CODE END LoRaRecFnc */
}

/* USER CODE BEGIN Header_LoRaTrnFnc */
/**
* @brief Function implementing the LoRaTrnTsk thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_LoRaTrnFnc */
void LoRaTrnFnc(void const * argument)
{
  /* USER CODE BEGIN LoRaTrnFnc */
  const TickType_t LoRaTransmitFrequency = pdMS_TO_TICKS(LORA_TRANSMIT_PERIOD * 1000);
  TickType_t LoRaTransmitLastWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    CycleTime_Update(&loRaTransmitCycle);
    loRaTransmitPeriod = loRaTransmitCycle.dt;

    E22_Transmit.header1 = 0xAA;
    E22_Transmit.header2 = 0x56;
    E22_Transmit.length = sizeof(LoRaTx_Data_t) - 4;
    E22_Transmit.speedCommand = E22.LoRaPayload.speedCommand;
    E22_Transmit.steerCommand = E22.LoRaPayload.steerCommand;
    E22_Transmit.motorEnable = motorEnable;
    E22_Transmit.leftMotor = wheelLeft.motorOutput;
    E22_Transmit.rightMotor = wheelRight.motorOutput;
    E22_Transmit.speedSetpoint = speedCommand;
    E22_Transmit.speed = (wheelLeft.rpm + wheelRight.rpm) * 0.5f;
    E22_Transmit.leftRpm = wheelLeft.rpm;
    E22_Transmit.rightRpm = wheelRight.rpm;
    E22_Transmit.targetAngle = targetAngle;
    E22_Transmit.pitch = pitch;
    E22_Transmit.speedKp = PIDSpeed.kp;
    E22_Transmit.speedKi = PIDSpeed.ki;
    E22_Transmit.speedKd = PIDSpeed.kd;
    E22_Transmit.angleKp = PIDAngle.kp;
    E22_Transmit.angleKi = PIDAngle.ki;
    E22_Transmit.angleKd = PIDAngle.kd;
    E22_Transmit.status = controlStatus;
    E22_Transmit.checksum = CRC8Calculate((uint8_t *)&E22_Transmit, sizeof(LoRaTx_Data_t) - 1);
    vTaskDelayUntil(&LoRaTransmitLastWakeTime, LoRaTransmitFrequency);
  }
  /* USER CODE END LoRaTrnFnc */
}

/* USER CODE BEGIN Header_DebugFnc */
/**
* @brief Function implementing the DebugTsk thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_DebugFnc */
void DebugFnc(void const * argument)
{
  /* USER CODE BEGIN DebugFnc */
  const TickType_t DebugFrequency = pdMS_TO_TICKS(DEBUG_PERIOD * 1000);
  TickType_t DebugLastWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    CycleTime_Update(&debugCycle);
    debugPeriod = debugCycle.dt;

    // printf("speedSetpoint %.2f\r\nspeedLeft %.2f\r\nspeedRight %.2f\r\nspeedAverage %.2f\r\n",
    //        (double)speedCommand, (double)wheelLeft.rpm, (double)wheelRight.rpm,
    //        (double)((wheelLeft.rpm + wheelRight.rpm) * 0.5f));
    // printf("speedKp %.3f\r\nspeedKi %.3f\r\nspeedKd %.3f\r\nspeedIntegral %.2f\r\nspeedPID %.2f\r\nspeedPIDLimit %.2f\r\n",
    //        (double)PIDSpeed.kp, (double)PIDSpeed.ki, (double)PIDSpeed.kd,
    //        (double)PIDSpeed.integral, (double)PIDSpeed.PIDValue, (double)PIDSpeed.maxPIDValue);
    // printf("angleSetpoint %.2f\r\npitch %.2f\r\nangleError %.2f\r\n",
    //        (double)targetAngle, (double)pitch, (double)PIDAngle.error);
    // printf("angleKp %.3f\r\nangleKi %.3f\r\nangleKd %.3f\r\nangleIntegral %.2f\r\nanglePID %.2f\r\nanglePIDLimit %.2f\r\n",
    //        (double)PIDAngle.kp, (double)PIDAngle.ki, (double)PIDAngle.kd,
    //        (double)PIDAngle.integral, (double)PIDAngle.PIDValue, (double)PIDAngle.maxPIDValue);
    // printf("enable %u\r\ndisarm %u\r\nmotorLeft %d\r\nmotorRight %d\r\n\r\n",
    //        (unsigned)motorEnable, (unsigned)disarm, (int)wheelLeft.motorOutput, (int)wheelRight.motorOutput);
    
    vTaskDelayUntil(&DebugLastWakeTime, DebugFrequency);
  }
  /* USER CODE END DebugFnc */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
