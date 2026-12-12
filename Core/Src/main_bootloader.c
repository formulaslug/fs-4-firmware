#include <boot_jump.h>
#include <main_bootloader.h>
#include <string.h>

UART_HandleTypeDef huart1;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);

void I2C_Init(void);

int main(void)
{

  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART1_UART_Init();

  HAL_Delay(100);

  HAL_UART_Transmit(&huart1, (uint8_t*)"Inside bootloader!\n", strlen("Inside bootloader!\n"), 100);

  if (IsAppValid() != 0) {

  }

  else {

	  JumpToApplication();

  }

  while (1)
  {

	  HAL_UART_Transmit(&huart1, (uint8_t*)"Failed to jump to application!\n", strlen("Failed to jump to application!\n"), 100);
	  HAL_Delay(100);

  }

}

void I2C_Init(void) {

	RCC->APB1ENR |= 0x200000; // enable I2C1 clock
	RCC->AHB1ENR |= 0x02; // enable GPIOB clock on pins PB8/9

	GPIOB_MODER->MODER8 = 2; // configure direction of PB8 (10)
	GPIOB_MODER->MODER9 = 2; // configure direction of PB9
	GPIOB->OTYPER = 1; // open drain output
	GPIOB_OTYPER->OT9 = 1;
	GPIOB_OSPEEDR->OSPEEDR8 = 3; // high speed output
	GPIOB_OSPEEDR->OSPEEDR9 = 3;
	GPIOB_AFRH->AFRH8 = 4; // select alternate function AF4 for I2C
	GPIOB_AFRH->AFRH9 = 4;

	I2C_CR1->SWRST = 1; // reset I2C
	I2C_CR1->SWRST = 0; // exit reset state

	I2C_CR1->PE = 0; // disable I2C

	I2C_CR1->ACK = 1; // enable acknowledge

	I2C_CR2->FREQ = 0x0b000010; // 2 MHz peripheral input clock
	I2C_CCR->F/S = 0; // Sm mode
	I2C_CCR->CCR = 10; // change depending on FREQ
	I2C_TRISE->TRISE = 3; // 1000ns/500ns=2 + 1

	I2C_CR2->ITEVTEN = 1; // enable event interrupts
	I2C_CR2->ITBUFEN = 1; // enable event interrupt when TxE=1 or RxNE=1

	I2C_CR1->PE = 1; // enable I2C
	I2C_CR1->START = 1; // generate start condition and switch bootloader to controller mode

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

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
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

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
