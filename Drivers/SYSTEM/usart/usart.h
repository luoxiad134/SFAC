#ifndef __USART_H
#define __USART_H

#include "stdio.h"
#include "./SYSTEM/sys/sys.h"

/************************* USART1 配置（串口助手调试） *************************/

#define USART_TX_GPIO_PORT                  GPIOA
#define USART_TX_GPIO_PIN                   GPIO_PIN_9
#define USART_TX_GPIO_CLK_ENABLE()          do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)   /* PA口时钟使能 */

#define USART_RX_GPIO_PORT                  GPIOA
#define USART_RX_GPIO_PIN                   GPIO_PIN_10
#define USART_RX_GPIO_CLK_ENABLE()          do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)   /* PA口时钟使能 */

#define USART_UX                            USART1
#define USART_UX_IRQn                       USART1_IRQn
#define USART_UX_IRQHandler                 USART1_IRQHandler
#define USART_UX_CLK_ENABLE()               do{ __HAL_RCC_USART1_CLK_ENABLE(); }while(0)  /* USART1 时钟使能 */

/**************************USART3 引脚 和 串口 定义 ***************************************/

#define USART3_TX_GPIO_PORT                 GPIOB
#define USART3_TX_GPIO_PIN                  GPIO_PIN_10
#define USART3_TX_GPIO_CLK_ENABLE()         do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

#define USART3_RX_GPIO_PORT                 GPIOB
#define USART3_RX_GPIO_PIN                  GPIO_PIN_11
#define USART3_RX_GPIO_CLK_ENABLE()         do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

#define USART3_UX                           USART3
#define USART3_UX_IRQn                      USART3_IRQn
#define USART3_UX_IRQHandler                USART3_IRQHandler
#define USART3_UX_CLK_ENABLE()              do{ __HAL_RCC_USART3_CLK_ENABLE(); }while(0)

/************************* UART4 蓝牙配置（HC-05） *************************/

#define UART4_TX_GPIO_PORT                  GPIOC
#define UART4_TX_GPIO_PIN                   GPIO_PIN_10
#define UART4_TX_GPIO_CLK_ENABLE()          do{ __HAL_RCC_GPIOC_CLK_ENABLE(); }while(0)

#define UART4_RX_GPIO_PORT                  GPIOC
#define UART4_RX_GPIO_PIN                   GPIO_PIN_11
#define UART4_RX_GPIO_CLK_ENABLE()          do{ __HAL_RCC_GPIOC_CLK_ENABLE(); }while(0)

#define UART4_UX                            UART4
#define UART4_UX_IRQn                       UART4_IRQn
#define UART4_UX_IRQHandler                 UART4_IRQHandler
#define UART4_UX_CLK_ENABLE()               do{ __HAL_RCC_UART4_CLK_ENABLE(); }while(0)

/******************************************************************************************/
/* 串口1 配置 */
#define USART_REC_LEN               200                     /* 定义最大接收字节数 200 */
#define USART_EN_RX                 1                       /* 使能（1）/禁止（0）串口1接收 */
#define RXBUFFERSIZE                1                       /* 缓存大小 */

/* USART3 配置 */
#define USART3_MAX_RECV_LEN         400                     /* 最大接收缓存字节数 */
#define USART3_MAX_SEND_LEN         400                     /* 最大发送缓存字节数 */
#define USART3_RX_EN                1                       /* 0,不接收;1,接收 */
#define USART3_RXBUFFERSIZE         1                       /* 缓存大小 */

// USART4 配置
#define UART4_MAX_RECV_LEN          200                     /* 蓝牙最大接收字节数 */
#define UART4_RXBUFFERSIZE          1                       /* 单字节接收 */
#define UART4_EN_RX                 1                       /* 使能接收 */

/************************ 全局变量声明 *************************************************/

/* 串口1  */
extern UART_HandleTypeDef g_uart1_handle;                   /* HAL UART句柄 */
extern uint8_t  g_usart_rx_buf[USART_REC_LEN];              /* 接收缓冲,最大USART_REC_LEN个字节.末字节为换行符 */
extern uint16_t g_usart_rx_sta;                             /* 接收状态标记 */
extern uint8_t g_rx_buffer[RXBUFFERSIZE];                   /* HAL库USART接收Buffer */
extern uint32_t USART1_IDLE_TIMER;                          // USART1空闲计时

/* USART3 */
extern UART_HandleTypeDef g_uart3_handle;                   /* USART3句柄 */
extern uint8_t  USART3_RX_BUF[USART3_MAX_RECV_LEN];         /* 接收缓冲 */
extern uint8_t  USART3_TX_BUF[USART3_MAX_SEND_LEN];         /* 发送缓冲 */
extern uint16_t USART3_RX_STA;                              /* 接收数据状态 */
extern uint8_t  g_usart3_rx_buffer[USART3_RXBUFFERSIZE];    /* USART3接收缓存 */
extern uint8_t USART3_RX_FLAG;                              // 串口3接收1个字节标志
extern uint8_t foundTrailer1;                               // 包尾检测标志
extern uint16_t usart3_recv_num;                            // 接收字节计数（调试用）

/* UART4（蓝牙）*/
extern UART_HandleTypeDef g_uart4_handle;
extern uint8_t  UART4_RX_BUF[UART4_MAX_RECV_LEN];
extern uint16_t UART4_RX_STA;                               // bit15:完成，bit0~14:长度
extern uint8_t  g_uart4_rx_buffer[UART4_RXBUFFERSIZE];
extern uint8_t  UART4_RX_FLAG;                              // 单字节接收标志
extern uint32_t UART4_IDLE_TIMER;                           // UART4空闲计时

/************************* 函数声明 *************************/

/* 串口1 */
void usart_init(uint32_t bound);                            /* 串口1初始化函数 */

/* USART3 函数 */
void usart3_init(uint32_t bound);                           /* 串口3初始化 */
void u3_printf(char* fmt, ...);                             /* 串口3格式化输出 */
/* USART4 函数 */
void uart4_init(uint32_t bound);                            // UART4初始化（蓝牙）
void u4_printf(char* fmt, ...);                             // 蓝牙格式化发送（确保手机能接收）
int u4_send_byte(uint8_t data);                             // 单字节发送
void on_USART1_IDLE(UART_HandleTypeDef *huart);             // USART1空闲中断处理

#endif



