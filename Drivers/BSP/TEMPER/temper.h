#ifndef _TEMPER_H
#define _TEMPER_H
#include "./SYSTEM/sys/sys.h"

/************************* 引脚定义 *************************/
#define Temper_DQ_GPIO_PORT    GPIOB
#define Temper_DQ_GPIO_PIN     GPIO_PIN_0

/************************* 引脚电平操作宏定义 *************************/
#define Temper_DQ_H()  HAL_GPIO_WritePin(Temper_DQ_GPIO_PORT, Temper_DQ_GPIO_PIN, GPIO_PIN_SET)          // DQ置高
#define Temper_DQ_L()  HAL_GPIO_WritePin(Temper_DQ_GPIO_PORT, Temper_DQ_GPIO_PIN, GPIO_PIN_RESET)        // DQ置低
#define Temper_DQ_READ()  HAL_GPIO_ReadPin(Temper_DQ_GPIO_PORT, Temper_DQ_GPIO_PIN)                      // 读取DQ电平

/************************* 函数声明 *************************/
void Temperyj_Init(void);                                                                                // GPIO初始化（模拟单总线）
uint8_t Temper_Init(void);                                                                               // Temper初始化（复位+应答检测）
uint8_t Temper_Read_Byte(void);                                                                          // 读取1个字节
void Temper_Write_Byte(uint8_t dat);                                                                     // 写入1个字节
float Temper_Read_Temperature(void);                                                                     // 读取温度（返回浮点型，含正负和小数）
void Temper_Start_Convert(void);                                                                         // 启动温度转换

#endif

