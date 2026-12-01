/* Core/Inc/app_controller.h */
#ifndef APP_CONTROLLER_H
#define APP_CONTROLLER_H

#include <stdint.h>

void SingleMotorTest_Init(uint8_t motor_index_0_to_3);
void SingleMotorTest_SetRawCmd(int16_t cmd);
void SingleMotorTest_OnUartByte(uint8_t byte);
void SingleMotorTest_Tick1ms(uint32_t now_ms);
void SingleMotorTest_SetHwInterlock(uint8_t active);

#endif
