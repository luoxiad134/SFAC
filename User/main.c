#include "./stm32f1xx_it.h"
#include "freertos_demo.h"
#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LED/led.h"
#include "./BSP/KEY/key.h"
#include "./BSP/MOTOR/motor.h"
#include "./BSP/TEMPER/temper.h"
#include "./BSP/HARDWARE/as608.h"
#include "./BSP/OLED/oled.h"
#include "./BSP/BEEP/beep.h"
#include <string.h>
#include <stdlib.h>



int main(void)
{
    HAL_Init();                             /* 初始化HAL库 */
    sys_stm32_clock_init(RCC_PLL_MUL9);     /* 设置时钟, 72Mhz */
    delay_init(72);                         /* 延时初始化 */
    led_init();                             /* 初始化LED */
    key_init();                             /* 初始化按键 */
    oled_init();                            /* 初始化OLED */
    Motor_GPIO_Init();                      /* 初始化电机 */
    Temperyj_Init();                        /* 初始化温度传感器 */
    beep_init();                            /* 初始化蜂鸣器 */
    usart_init(115200);                     /* USART1：串口助手，115200 */
    usart3_init(57600);                     /* USART3：指纹,57600 */
    uart4_init(9600);                       /* UART4：蓝牙，9600波特率 */
    
    freertos_demo();
}

