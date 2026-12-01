#include "app_controller.h"

#if defined(USE_HAL_DRIVER)
#include "stm32g4xx_hal.h"
#endif

#if defined(HAL_FDCAN_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)
extern FDCAN_HandleTypeDef hfdcan1;
#else
typedef struct {
  int Instance;
} FDCAN_HandleTypeDef;

typedef struct {
  uint32_t Identifier;
  uint32_t IdType;
  uint32_t TxFrameType;
  uint32_t DataLength;
  uint32_t ErrorStateIndicator;
  uint32_t BitRateSwitch;
  uint32_t FDFormat;
  uint32_t TxEventFifoControl;
  uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;

#define FDCAN_STANDARD_ID       0U
#define FDCAN_DATA_FRAME        0U
#define FDCAN_DLC_BYTES_8       8U
#define FDCAN_ESI_PASSIVE       0U
#define FDCAN_BRS_OFF           0U
#define FDCAN_CLASSIC_CAN       0U
#define FDCAN_NO_TX_EVENTS      0U
#ifndef HAL_OK
#define HAL_OK                  0
#endif

static FDCAN_HandleTypeDef hfdcan1 = {0};

static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                         const FDCAN_TxHeaderTypeDef *header,
                                         const uint8_t *data) {
  (void)hfdcan;
  (void)header;
  (void)data;
  return HAL_OK;
}
#endif

#define MOTOR_CURRENT_LIMIT_RAW  3000
#define MOTOR_COMMAND_ID         0x200U

volatile SingleMotorFeedback_t g_motor_feedback;
volatile int16_t g_motor_command_raw;
volatile uint8_t g_motor_interlock_active;
volatile uint32_t g_motor_can_tx_failures;
volatile uint32_t g_motor_can_rx_failures;

static uint8_t g_motor_index;
static uint32_t g_last_can_tx_ms;

static int16_t ClampCurrentCommand(int16_t command) {
  if (command > MOTOR_CURRENT_LIMIT_RAW) {
    return MOTOR_CURRENT_LIMIT_RAW;
  }
  if (command < -MOTOR_CURRENT_LIMIT_RAW) {
    return -MOTOR_CURRENT_LIMIT_RAW;
  }
  return command;
}

void SingleMotorTest_SetHwInterlock(uint8_t active) {
  g_motor_interlock_active = (active != 0U) ? 1U : 0U;
  if (g_motor_interlock_active != 0U) {
    g_motor_command_raw = 0;
  }
}

void SingleMotorTest_SetRawCmd(int16_t command) {
  g_motor_command_raw = (g_motor_interlock_active != 0U)
                            ? 0
                            : ClampCurrentCommand(command);
}

void SingleMotorTest_OnUartByte(uint8_t byte) {
  switch (byte) {
    case 'w':
    case 'W':
      SingleMotorTest_SetRawCmd(MOTOR_CURRENT_LIMIT_RAW);
      break;
    case 's':
    case 'S':
      SingleMotorTest_SetRawCmd(-MOTOR_CURRENT_LIMIT_RAW);
      break;
    case 'x':
    case 'X':
    case ' ':
      SingleMotorTest_SetRawCmd(0);
      break;
    default:
      break;
  }
}

static void SendCanCommand(void) {
  FDCAN_TxHeaderTypeDef tx = {0};
  uint8_t data[8] = {0};
  int16_t command = (g_motor_interlock_active != 0U)
                        ? 0
                        : g_motor_command_raw;
  uint16_t unsigned_command = (uint16_t)command;

  data[g_motor_index * 2U] = (uint8_t)(unsigned_command >> 8);
  data[g_motor_index * 2U + 1U] = (uint8_t)(unsigned_command & 0xFFU);

  tx.Identifier = MOTOR_COMMAND_ID;
  tx.IdType = FDCAN_STANDARD_ID;
  tx.TxFrameType = FDCAN_DATA_FRAME;
  tx.DataLength = FDCAN_DLC_BYTES_8;
  tx.ErrorStateIndicator = FDCAN_ESI_PASSIVE;
  tx.BitRateSwitch = FDCAN_BRS_OFF;
  tx.FDFormat = FDCAN_CLASSIC_CAN;
  tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx.MessageMarker = 0U;

  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, data) != HAL_OK) {
    g_motor_can_tx_failures++;
  }
}

void SingleMotorTest_Init(uint8_t motor_index_0_to_3) {
  g_motor_index = (motor_index_0_to_3 < 4U) ? motor_index_0_to_3 : 0U;
  g_motor_feedback = (SingleMotorFeedback_t){0};
  g_motor_command_raw = 0;
  g_motor_interlock_active = 0U;
  g_motor_can_tx_failures = 0U;
  g_motor_can_rx_failures = 0U;
  g_last_can_tx_ms = 0U;
}

void SingleMotorTest_OnCanFeedback(uint16_t can_id,
                                   const uint8_t data[8],
                                   uint32_t now_ms) {
  uint16_t expected_id = (uint16_t)(0x201U + g_motor_index);
  if (data == 0 || can_id != expected_id) {
    return;
  }

  g_motor_feedback.encoder_angle =
      (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
  g_motor_feedback.speed_rpm =
      (int16_t)(((uint16_t)data[2] << 8) | data[3]);
  g_motor_feedback.current_raw =
      (int16_t)(((uint16_t)data[4] << 8) | data[5]);
  g_motor_feedback.temperature_c = data[6];
  g_motor_feedback.last_update_ms = now_ms;
  g_motor_feedback.valid = 1U;
}

void SingleMotorTest_Tick1ms(uint32_t now_ms) {
  if ((uint32_t)(now_ms - g_last_can_tx_ms) >= 10U) {
    g_last_can_tx_ms = now_ms;
    SendCanCommand();
  }
}
