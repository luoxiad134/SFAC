#ifndef _MOTOR_H
#define _MOTOR_H

#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"

#define MOTOR_A_GPIO_PORT  GPIOA
#define MOTOR_A_GPIO_PIN   GPIO_PIN_0
#define MOTOR_B_GPIO_PORT  GPIOA
#define MOTOR_B_GPIO_PIN   GPIO_PIN_1
#define MOTOR_C_GPIO_PORT  GPIOA
#define MOTOR_C_GPIO_PIN   GPIO_PIN_4
#define MOTOR_D_GPIO_PORT  GPIOA
#define MOTOR_D_GPIO_PIN   GPIO_PIN_5

void Motor_GPIO_Init(void);
void Motor_Forward(uint16_t n_pulse);
void Motor_Backward(uint16_t n_pulse);
void Motor_Stop(void);

#endif

