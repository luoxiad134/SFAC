#ifndef __TIMER_H
#define __TIMER_H
#include "./SYSTEM/sys/sys.h"

    // 全局定时器句柄声明
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim7;

    // 函数声明
void TIM3_Int_Init(uint16_t arr, uint16_t psc);
void TIM7_Int_Init(uint16_t arr, uint16_t psc);

#endif

