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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FAILSAFE_TIMEOUT 200
#define MAX_MOTOR_SPEED 75
#define ARMING_DEAD_ZONE 5
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
volatile uint8_t nrf_status = 0;
volatile uint8_t nrf_channel_before = 0;
volatile uint8_t nrf_channel_after = 0;
volatile uint8_t nrf_test_passed = 0;
volatile uint8_t nrf_spi_error = 0;

volatile int16_t rx_steering = 0;
volatile int16_t rx_throttle = 0;
volatile uint8_t rx_sequence = 0;

volatile uint32_t packets_received = 0;
volatile uint32_t packets_invalid = 0;
volatile uint32_t last_packet_time = 0;

volatile uint8_t connection_active = 0;

static const uint8_t radioAddress[5] = {
    'C', 'A', 'T', '0', '1'
};
volatile uint8_t motors_armed = 0;
volatile int16_t motor_throttle = 0;
volatile int16_t motor_steering = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Motor_SetSpeed(TIM_HandleTypeDef *timer, int16_t speed)
{
    // Limit speed to -100 through +100
	if (speed > MAX_MOTOR_SPEED)
	    speed = MAX_MOTOR_SPEED;

	if (speed < -MAX_MOTOR_SPEED)
	    speed = -MAX_MOTOR_SPEED;

    uint32_t period = __HAL_TIM_GET_AUTORELOAD(timer) + 1;
    uint32_t pwm;

    if (speed > 0)
    {
        pwm = (uint32_t)speed * period / 100;

        __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_2, 0);
        __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_1, pwm);
    }
    else if (speed < 0)
    {
        pwm = (uint32_t)(-speed) * period / 100;

        __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_2, pwm);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(timer, TIM_CHANNEL_2, 0);
    }
}

void Motor_Left(int16_t speed)
{
    Motor_SetSpeed(&htim2, speed);
}

void Motor_Right(int16_t speed)
{
    Motor_SetSpeed(&htim3, speed);
}

void Motor_StopAll(void)
{
    Motor_Left(0);
    Motor_Right(0);
}

void Motor_Init(void)
{
    Motor_StopAll();

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
}

void Drive(int16_t throttle, int16_t steering)
{
    int32_t left = throttle + steering;
    int32_t right = throttle - steering;

    int32_t absLeft = left < 0 ? -left : left;
    int32_t absRight = right < 0 ? -right : right;

    int32_t maximum = absLeft > absRight
                    ? absLeft : absRight;

    if (maximum > 100)
    {
        left = left * 100 / maximum;
        right = right * 100 / maximum;
    }

    left = left * MAX_MOTOR_SPEED / 100;
    right = right * MAX_MOTOR_SPEED / 100;

    Motor_Left((int16_t)left);
    Motor_Right((int16_t)right);
}

uint8_t NRF_Transfer(uint8_t data)
{
    uint8_t received = 0;

    if (HAL_SPI_TransmitReceive(
        &hspi1, &data, &received, 1, 2) != HAL_OK)
    {
        nrf_spi_error = 1;
    }

    return received;
}

uint8_t NRF_ReadRegister(uint8_t reg)
{
    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_RESET);

    nrf_status = NRF_Transfer(reg & 0x1F);

    uint8_t value = NRF_Transfer(0xFF);

    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_SET);

    return value;
}

void NRF_WriteRegister(uint8_t reg, uint8_t value)
{
    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_RESET);

    NRF_Transfer(0x20 | (reg & 0x1F));
    NRF_Transfer(value);

    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_SET);
}


void NRF_Test(void)
{
    nrf_test_passed = 0;
    nrf_spi_error = 0;

    HAL_GPIO_WritePin(NRF_CE_GPIO_Port,
                      NRF_CE_Pin, GPIO_PIN_RESET);

    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_SET);

    HAL_Delay(100);

    // Read current RF channel
    nrf_channel_before = NRF_ReadRegister(0x05);

    // Set channel to 76
    NRF_WriteRegister(0x05, 76);

    // Verify the new value
    nrf_channel_after = NRF_ReadRegister(0x05);

    if (nrf_channel_after == 76 && !nrf_spi_error)
    {
        nrf_test_passed = 1;
    }
}

void NRF_Command(uint8_t command)
{
    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_RESET);

    NRF_Transfer(command);

    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_SET);
}

void NRF_WriteBuffer(uint8_t reg,
                     const uint8_t *data,
                     uint8_t length)
{
    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_RESET);

    NRF_Transfer(0x20 | (reg & 0x1F));

    for (uint8_t i = 0; i < length; i++)
    {
        NRF_Transfer(data[i]);
    }

    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_SET);
}

void NRF_RX_Init(void)
{
    HAL_GPIO_WritePin(NRF_CE_GPIO_Port,
                      NRF_CE_Pin, GPIO_PIN_RESET);

    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_SET);

    HAL_Delay(100);

    // Power down during configuration
    NRF_WriteRegister(0x00, 0x0C);

    // Enable auto acknowledgment on pipe 0
    NRF_WriteRegister(0x01, 0x01);

    // Enable receive pipe 0
    NRF_WriteRegister(0x02, 0x01);

    // Five-byte address
    NRF_WriteRegister(0x03, 0x03);

    NRF_WriteRegister(0x04, 0x15);

    // RF channel 76
    NRF_WriteRegister(0x05, 76);

    // 1 Mbps, maximum RF power
    NRF_WriteRegister(0x06, 0x06);

    // Configure receiving address
    NRF_WriteBuffer(0x0A, radioAddress, 5);
    NRF_WriteBuffer(0x10, radioAddress, 5);

    // Three-byte fixed payload
    NRF_WriteRegister(0x11, 3);

    // Disable dynamic payloads
    NRF_WriteRegister(0x1C, 0x00);
    NRF_WriteRegister(0x1D, 0x00);

    // Clear interrupt flags
    NRF_WriteRegister(0x07, 0x70);

    // Clear FIFOs
    NRF_Command(0xE1);
    NRF_Command(0xE2);

    // Power up in receiver mode
    // 16-bit CRC enabled
    NRF_WriteRegister(0x00, 0x0F);

    HAL_Delay(5);

    // Begin listening continuously
    HAL_GPIO_WritePin(NRF_CE_GPIO_Port,
                      NRF_CE_Pin, GPIO_PIN_SET);

    HAL_Delay(1);
}

uint8_t NRF_ReceivePacket(void)
{
    uint8_t payload[3];

    if (nrf_spi_error)
    {
        return 0;
    }

    // Check whether RX FIFO is empty
    if (NRF_ReadRegister(0x17) & 0x01)
    {
        return 0;
    }

    if (nrf_spi_error)
    {
        return 0;
    }

    // Read received payload
    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_RESET);

    NRF_Transfer(0x61);

    for (uint8_t i = 0; i < 3; i++)
    {
        payload[i] = NRF_Transfer(0xFF);
    }

    HAL_GPIO_WritePin(NFR_CSN_GPIO_Port,
                      NFR_CSN_Pin, GPIO_PIN_SET);

    // Clear receive interrupt flag
    NRF_WriteRegister(0x07, 0x40);

    if (nrf_spi_error)
    {
        return 0;
    }

    // Decode signed joystick values
    int16_t steer = (int8_t)payload[0];
    int16_t drive = (int8_t)payload[1];

    // Reject invalid commands
    if (steer < -100 || steer > 100 ||
        drive < -100 || drive > 100)
    {
        packets_invalid++;
        return 0;
    }

    rx_steering = steer;
    rx_throttle = drive;
    rx_sequence = payload[2];

    packets_received++;
    last_packet_time = HAL_GetTick();

    connection_active = 1;

    return 1;
}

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
  MX_TIM2_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  Motor_Init();
  Motor_StopAll();

  NRF_Test();

  if (nrf_test_passed && !nrf_spi_error)
  {
      NRF_RX_Init();
  }
  /* USER CODE END 2 */



  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* USER CODE END WHILE */
      /* USER CODE BEGIN 3 */

      // Check for a lost connection before receiving
      if (nrf_spi_error ||
          !connection_active ||
          (HAL_GetTick() - last_packet_time >= FAILSAFE_TIMEOUT))
      {
          connection_active = 0;
          motors_armed = 0;

          Motor_StopAll();
      }

      // Receive wireless packets
      if (nrf_test_passed && !nrf_spi_error)
      {
          for (uint8_t i = 0; i < 3; i++)
          {
              if (!NRF_ReceivePacket())
              {
                  break;
              }
          }
      }

      // Connection loss failsafe
      if (nrf_spi_error ||
          !connection_active ||
          (HAL_GetTick() - last_packet_time >= FAILSAFE_TIMEOUT))
      {
          connection_active = 0;
          motors_armed = 0;

          rx_steering = 0;
          rx_throttle = 0;

          motor_throttle = 0;
          motor_steering = 0;

          Motor_StopAll();
      }
      else
      {
          // Require neutral joystick before arming
          if (!motors_armed)
          {
              if (rx_throttle >= -ARMING_DEAD_ZONE &&
                  rx_throttle <= ARMING_DEAD_ZONE &&
                  rx_steering >= -ARMING_DEAD_ZONE &&
                  rx_steering <= ARMING_DEAD_ZONE)
              {
                  motors_armed = 1;
              }

              Motor_StopAll();
          }
          else
          {
              motor_throttle = rx_throttle;
              motor_steering = rx_steering;

              Drive(motor_throttle, motor_steering);
          }
      }

      // Wireless connection indicator
      HAL_GPIO_WritePin(
          STATUS_LED_GPIO_Port,
          STATUS_LED_Pin,
          connection_active ? GPIO_PIN_SET : GPIO_PIN_RESET
      );

      HAL_Delay(1);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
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
  htim2.Init.Period = 399;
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 399;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NFR_CSN_GPIO_Port, NFR_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : NRF_CE_Pin NFR_CSN_Pin */
  GPIO_InitStruct.Pin = NRF_CE_Pin|NFR_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : STATUS_LED_Pin */
  GPIO_InitStruct.Pin = STATUS_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STATUS_LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
