/* Core/Inc/app_controller.h */
#ifndef APP_CONTROLLER_H
#define APP_CONTROLLER_H

#include <stdint.h>

typedef struct {
  volatile uint16_t encoder_angle;
  volatile int16_t speed_rpm;
  volatile int16_t current_raw;
  volatile uint8_t temperature_c;
  volatile uint8_t valid;
  volatile uint32_t last_update_ms;
} SingleMotorFeedback_t;

extern volatile SingleMotorFeedback_t g_motor_feedback;
extern volatile int16_t g_motor_command_raw;
extern volatile uint8_t g_motor_interlock_active;
extern volatile uint32_t g_motor_can_tx_failures;
extern volatile uint32_t g_motor_can_rx_failures;

void SingleMotorTest_Init(uint8_t motor_index_0_to_3);
void SingleMotorTest_SetRawCmd(int16_t cmd);
void SingleMotorTest_OnUartByte(uint8_t byte);
void SingleMotorTest_OnCanFeedback(uint16_t can_id, const uint8_t data[8], uint32_t now_ms);
void SingleMotorTest_Tick1ms(uint32_t now_ms);
void SingleMotorTest_SetHwInterlock(uint8_t active);

#endif
