/* Sources/app_controller.c */
#include "app_controller.h"

#if defined(USE_HAL_DRIVER)
#include "stm32g4xx_hal.h"
#endif

#if defined(HAL_FDCAN_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)
extern FDCAN_HandleTypeDef hfdcan1;
extern UART_HandleTypeDef hlpuart1;
#else
typedef struct {
  int Instance;
} FDCAN_HandleTypeDef;

typedef struct {
  int Instance;
} UART_HandleTypeDef;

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
static UART_HandleTypeDef hlpuart1 = {0};

static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                         const FDCAN_TxHeaderTypeDef *pTxHeader,
                                         const uint8_t *pTxData) {
  (void)hfdcan;
  (void)pTxHeader;
  (void)pTxData;
  return HAL_OK;
}
#endif

/* Wheel direction, current cap, and timeout settings */
static const int8_t kMotorSign = 1;
static const int16_t kMaxSafeCurrent = 3000;
static const uint32_t kCmdTimeoutMs __attribute__((unused)) = 250U;

static uint8_t g_motor_idx = 0U;          /* 0 -> ID 1, 1 -> ID 2, etc. */
static int16_t g_signed_cmd = 0;          /* Current command sent on CAN */
static uint32_t g_now_ms = 0U;            /* Updated each 1 ms tick */
static uint32_t g_last_valid_rx_ms = 0U;  /* Timestamp of last valid UART frame */
static uint8_t g_has_valid_cmd = 0U;      /* 0 until first valid UART frame arrives */
static uint8_t g_hw_interlock_active = 0U;
static volatile uint32_t g_can_tx_fail_count = 0U;
static volatile uint32_t g_crc_fail_count = 0U;

static int16_t ClampCmd(int16_t cmd) {
  if (g_hw_interlock_active != 0U) {
    return 0;
  }
  if (cmd > kMaxSafeCurrent) {
    return kMaxSafeCurrent;
  }
  if (cmd < -kMaxSafeCurrent) {
    return -kMaxSafeCurrent;
  }
  return cmd;
}

/* CRC-16/CCITT-FALSE over data bytes (len - 2), compared big-endian against last 2 bytes */
static uint16_t ComputeCrc16Ccitt(const uint8_t *buf, uint16_t len) {
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0U; i < len; ++i) {
    crc ^= (uint16_t)buf[i] << 8;
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

static uint8_t CheckCrc16(const uint8_t *buf, uint16_t len) {
  if (buf == 0 || len < 6U) {
    return 0U;
  }
  uint16_t expected = ComputeCrc16Ccitt(buf, (uint16_t)(len - 2U));
  uint16_t received = (uint16_t)(((uint16_t)buf[len - 2U] << 8) | buf[len - 1U]);
  return (expected == received) ? 1U : 0U;
}

/* Call from main/GPIO/limit check when E-stop or limit switch trips (active = 1) */
void SingleMotorTest_SetHwInterlock(uint8_t active) {
  g_hw_interlock_active = (active != 0U) ? 1U : 0U;
  if (g_hw_interlock_active != 0U) {
    g_signed_cmd = 0;
  }
}

/* Simple test parser: [0xAA][CMD_ID][INT16_HI][INT16_LO][CRC_HI][CRC_LO] */
void SingleMotorTest_OnUartByte(uint8_t byte) {
  static uint8_t buf[6];
  static uint16_t idx = 0U;

  if (idx == 0U && byte != 0xAAU) {
    return;
  }
  buf[idx++] = byte;
  if (idx < 6U) {
    return;
  }

  if (buf[1] == 0x02U) {
    if (CheckCrc16(buf, 6U) != 0U) {
      int16_t raw = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
      g_last_valid_rx_ms = g_now_ms;
      g_has_valid_cmd = 1U;
      g_signed_cmd = (int16_t)(ClampCmd(raw) * kMotorSign);
    } else {
      g_crc_fail_count++;
    }
  }
  idx = 0U;
}

void SingleMotorTest_SetRawCmd(int16_t cmd) {
  g_last_valid_rx_ms = g_now_ms;
  g_has_valid_cmd = 1U;
  g_signed_cmd = (int16_t)(ClampCmd(cmd) * kMotorSign);
}

static void SendCan0x200(void) {
  FDCAN_TxHeaderTypeDef tx = {0};
  uint8_t data[8] = {0};
  int16_t slots[4] = {0, 0, 0, 0};
  int16_t out_cmd = (g_hw_interlock_active != 0U) ? 0 : g_signed_cmd;

  slots[g_motor_idx] = out_cmd;

  for (int i = 0; i < 4; ++i) {
    data[i * 2]     = (uint8_t)(((uint16_t)slots[i]) >> 8);
    data[i * 2 + 1] = (uint8_t)(((uint16_t)slots[i]) & 0xFFU);
  }

  tx.Identifier = 0x200U; /* Motor command id */
  tx.IdType = FDCAN_STANDARD_ID;
  tx.TxFrameType = FDCAN_DATA_FRAME; /* 11-bit data frame */
  tx.DataLength = FDCAN_DLC_BYTES_8; /* payload length */
  tx.ErrorStateIndicator = FDCAN_ESI_PASSIVE;
  tx.BitRateSwitch = FDCAN_BRS_OFF;
  tx.FDFormat = FDCAN_CLASSIC_CAN;
  tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx.MessageMarker = 0U;

  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, data) != HAL_OK) {
    g_can_tx_fail_count++;
  }
}

void SingleMotorTest_Init(uint8_t motor_index_0_to_3) {
  g_motor_idx = (motor_index_0_to_3 < 4U) ? motor_index_0_to_3 : 0U;
  g_signed_cmd = 0;
  g_now_ms = 0U;
  g_last_valid_rx_ms = 0U;
  g_has_valid_cmd = 0U;
  g_hw_interlock_active = 0U;
  g_can_tx_fail_count = 0U;
  g_crc_fail_count = 0U;
}

void SingleMotorTest_Tick1ms(uint32_t now_ms) {
  g_now_ms = now_ms;

  if (g_hw_interlock_active != 0U) {
    g_signed_cmd = 0;
  }
  /* Temporary for no-UART test so SetRawCmd isn't cleared after 250 ms:
  else if (g_has_valid_cmd != 0U && ((now_ms - g_last_valid_rx_ms) > kCmdTimeoutMs)) {
    g_signed_cmd = 0;
  }
  */

  /* Send CAN motor frame every 100 ms (10 Hz) */
  if ((now_ms % 100U) == 0U) {
    SendCan0x200();
  }
}
