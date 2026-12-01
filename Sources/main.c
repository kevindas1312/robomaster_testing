/* Sources/main.c */
#include "app_controller.h"
#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <stdio.h>

FDCAN_HandleTypeDef hfdcan1 = {0};
UART_HandleTypeDef hlpuart1 = {0};

static uint8_t g_uart_rx_byte = 0U;

static void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}

/* 170 MHz SYSCLK from 16 MHz HSI via PLL:
- 16 MHz / M(4) * N(85) / R(2) = 170 MHz */
static void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK) {
    Error_Handler();
  }

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
    Error_Handler();
  }
}

/* FDCAN1 at 1 Mbps on 170 MHz PCLK1:
- 170 MHz / (Prescaler=10 * (1 + Seg1=14 + Seg2=2)) = 1.0 Mbps, SJW=2 */
static void MX_FDCAN1_Init(void) {
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 10;
  hfdcan1.Init.NominalSyncJumpWidth = 2;
  hfdcan1.Init.NominalTimeSeg1 = 14;
  hfdcan1.Init.NominalTimeSeg2 = 2;
  hfdcan1.Init.DataPrescaler = 10;
  hfdcan1.Init.DataSyncJumpWidth = 2;
  hfdcan1.Init.DataTimeSeg1 = 14;
  hfdcan1.Init.DataTimeSeg2 = 2;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
    Error_Handler();
  }
}

static void MX_FDCAN1_Filter_Init(void) {
  FDCAN_FilterTypeDef filter = {0};
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0U;
  filter.FilterType = FDCAN_FILTER_RANGE;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = 0x201U;
  filter.FilterID2 = 0x204U;

  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK ||
      HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
    Error_Handler();
  }
}

/* LPUART1 at 115200 8N1 (PB10 = TX, PB11 = RX, AF12) */
static void MX_LPUART1_Init(void) {
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK) {
    Error_Handler();
  }
}

/* HAL MSP callbacks: configure PA11/PA12 (FDCAN1) and PB10/PB11 (LPUART1) */
void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *hfdcan) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  if (hfdcan->Instance == FDCAN1) {
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
      Error_Handler();
    }

    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA11 = FDCAN1_RX, PA12 = FDCAN1_TX (AF9) */
    GPIO_InitStruct.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  }
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  if (huart->Instance == LPUART1) {
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_LPUART1;
    PeriphClkInit.Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
      Error_Handler();
    }

    __HAL_RCC_LPUART1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB10 = LPUART1_TX, PB11 = LPUART1_RX (AF12) */
    GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF12_LPUART1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(LPUART1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(LPUART1_IRQn);
  }
}

void SysTick_Handler(void) {
  HAL_IncTick();
}

void LPUART1_IRQHandler(void) {
  HAL_UART_IRQHandler(&hlpuart1);
}

void FDCAN1_IT0_IRQHandler(void) {
  HAL_FDCAN_IRQHandler(&hfdcan1);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t flags) {
  if (hfdcan == NULL || hfdcan->Instance != FDCAN1 ||
      (flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) {
    return;
  }

  FDCAN_RxHeaderTypeDef header;
  uint8_t data[8];
  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
      g_motor_can_rx_failures++;
      break;
    }
    if (header.IdType == FDCAN_STANDARD_ID && header.DataLength == FDCAN_DLC_BYTES_8) {
      SingleMotorTest_OnCanFeedback((uint16_t)header.Identifier, data, HAL_GetTick());
    }
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart != NULL && huart->Instance == LPUART1) {
    SingleMotorTest_OnUartByte(g_uart_rx_byte);
    (void)HAL_UART_Receive_IT(&hlpuart1, &g_uart_rx_byte, 1U);
  }
}

static void MX_GPIO_Init(void) { /*armed session*/
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* PC13 interlock input. A closed normally-closed switch connects this pin to GND. */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

int main(void) {
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_LPUART1_Init();
  MX_FDCAN1_Init();
  MX_FDCAN1_Filter_Init();

  SingleMotorTest_Init(0U);

  if (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                     FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                     0U) != HAL_OK ||
      HAL_FDCAN_Start(&hfdcan1) != HAL_OK ||
      HAL_UART_Receive_IT(&hlpuart1, &g_uart_rx_byte, 1U) != HAL_OK) {
    Error_Handler();
  }

  const uint8_t ready[] = "Ready. W forward, S reverse, X/space stop.\r\n";
  (void)HAL_UART_Transmit(&hlpuart1, (uint8_t *)ready, sizeof(ready) - 1U, 100U);
  uint32_t last_telemetry_ms = HAL_GetTick();

  while (1) {
    uint32_t now_ms = HAL_GetTick();
    uint8_t interlock_open =
        (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET) ? 1U : 0U;
    SingleMotorTest_SetHwInterlock(interlock_open);
    SingleMotorTest_Tick1ms(now_ms);

    if ((uint32_t)(now_ms - last_telemetry_ms) >= 100U) {
      char line[192];
      int length;
      uint32_t feedback_age_ms = g_motor_feedback.valid
                                     ? now_ms - g_motor_feedback.last_update_ms
                                     : 0U;
      const char *feedback_status = !g_motor_feedback.valid
                                        ? "WAIT"
                                        : (feedback_age_ms > 500U ? "STALE" : "OK");
      last_telemetry_ms = now_ms;
      length = snprintf(line, sizeof(line),
                        "t=%lu ms cmd=%d raw fb=%s age=%lu ms angle=%u rpm=%d current=%d mA temp=%u C interlock=%s can_tx_err=%lu can_rx_err=%lu\r\n",
                        (unsigned long)now_ms,
                        (int)g_motor_command_raw,
                        feedback_status,
                        (unsigned long)feedback_age_ms,
                        (unsigned int)g_motor_feedback.encoder_angle,
                        (int)g_motor_feedback.speed_rpm,
                        (int)g_motor_feedback.current_raw,
                        (unsigned int)g_motor_feedback.temperature_c,
                        g_motor_interlock_active ? "OPEN" : "closed",
                        (unsigned long)g_motor_can_tx_failures,
                        (unsigned long)g_motor_can_rx_failures);
      if (length > 0) {
        uint16_t transmit_length = (length < (int)sizeof(line))
                                       ? (uint16_t)length
                                       : (uint16_t)(sizeof(line) - 1U);
        (void)HAL_UART_Transmit(&hlpuart1, (uint8_t *)line,
                                transmit_length, 100U);
      }
    }
  }
}
