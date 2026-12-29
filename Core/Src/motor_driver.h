#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include "main.h"
#include <stdint.h>

/* Set to 1 to test the pins without PWM. */
#define MOTOR_GPIO_TEST 0

void Motor_CheckInputs(void);
void Motor_StaticTest(void);
void Motor_CheckPWM(uint8_t driver, uint8_t input, uint8_t duty);
void Motor_CheckLevels(uint8_t driver, uint8_t input);
void Motor_Init(void);

void Motor_StopAll(void);

void Motor_SetInput(uint8_t driver,
                    uint8_t input,
                    uint8_t duty_percent);

uint8_t Motor_GetPWM(uint8_t driver,
                     uint8_t input);

#endif
