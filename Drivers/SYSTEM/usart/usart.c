#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./BSP/TIMER/timer.h"
#include <stdarg.h>
#include <string.h>

/******************************************************************************************/
/* 串口1 printf */
#if 1
#if (__ARMCC_VERSION >= 6010050)            /* 使用AC6编译器时 */
__asm(".global __use_no_semihosting\n\t");  /* 声明不使用半主机模式 */
__asm(".global __ARM_use_no_argv \n\t");    /* AC6下需要声明main函数为无参数格式 */
#else
#pragma import(__use_no_semihosting)
struct __FILE
{
    int handle;
};
#endif

int _ttywrch(int ch)
{
    ch = ch;
    return ch;
}

void _sys_exit(int x)
{
    x = x;
}

char *_sys_command_string(char *cmd, int len)
{
    return NULL;
}

FILE __stdout;

/* MDK下重定义fputc函数, printf默认输出到USART1 */
int fputc(int ch, FILE *f)
{
    while ((USART_UX->SR & 0X40) == 0);     /* 等待上一个字符发送完成 */
    USART_UX->DR = (uint8_t)ch;             /* 发送字符 */
    return ch;
}
#endif

/************************* 全局变量定义 *************************/

// USART1
UART_HandleTypeDef g_uart1_handle;
uint8_t g_rx_buffer[RXBUFFERSIZE];
uint8_t g_usart_rx_buf[USART_REC_LEN];
uint16_t g_usart_rx_sta = 0;
uint32_t USART1_IDLE_TIMER = 0;

/* 串口3  */
#if USART3_RX_EN
uint8_t USART3_RX_FLAG = 0;    // 串口3接收1个字节标志
uint8_t foundTrailer1 = 0;     // 包尾检测标志（指纹模块应答包尾）
uint16_t usart3_recv_num = 0;  // 串口3接收字节计数
#endif

// UART4（蓝牙）
UART_HandleTypeDef g_uart4_handle;
uint8_t  UART4_RX_BUF[UART4_MAX_RECV_LEN];
uint16_t UART4_RX_STA = 0;
uint8_t  g_uart4_rx_buffer[UART4_RXBUFFERSIZE];
uint8_t  UART4_RX_FLAG = 0;
uint32_t UART4_IDLE_TIMER = 0;
/******************************************************************************************/

void on_UART4_IDLE(UART_HandleTypeDef *huart);
void on_USART1_IDLE(UART_HandleTypeDef *huart);

void usart_init(uint32_t bound)
{
    g_uart1_handle.Instance = USART_UX;
    g_uart1_handle.Init.BaudRate = bound;
    g_uart1_handle.Init.WordLength = UART_WORDLENGTH_8B;
    g_uart1_handle.Init.StopBits = UART_STOPBITS_1;
    g_uart1_handle.Init.Parity = UART_PARITY_NONE;
    g_uart1_handle.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    g_uart1_handle.Init.Mode = UART_MODE_TX_RX;
    HAL_UART_Init(&g_uart1_handle);
    __HAL_UART_ENABLE_IT(&g_uart1_handle, UART_IT_IDLE);
    
    // 开启USART1单字节接收中断
    HAL_UART_Receive_IT(&g_uart1_handle, (uint8_t*)g_rx_buffer, 1);
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio_init_struct;

    if (huart->Instance == USART_UX)                  /* 串口1初始化 */
    {
        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        
        gpio_init_struct.Pin = GPIO_PIN_9;
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOA, &gpio_init_struct);
        
        gpio_init_struct.Pin = GPIO_PIN_10;
        gpio_init_struct.Mode = GPIO_MODE_AF_INPUT;
        gpio_init_struct.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(GPIOA, &gpio_init_struct);
        
        // 中断配置
        HAL_NVIC_SetPriority(USART1_IRQn, 2 ,3);    // 优先级略高于UART4
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    }
    
    /* USART3 MSP初始化 */
    else if (huart->Instance == USART3_UX)
    {
        USART3_TX_GPIO_CLK_ENABLE();
        USART3_RX_GPIO_CLK_ENABLE();
        USART3_UX_CLK_ENABLE();
        
        /* USART3_TX引脚配置 */
        gpio_init_struct.Pin = USART3_TX_GPIO_PIN;
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;
        gpio_init_struct.Pull = GPIO_PULLUP;
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(USART3_TX_GPIO_PORT, &gpio_init_struct);
        
        /* USART3_RX引脚配置 */
        gpio_init_struct.Pin = USART3_RX_GPIO_PIN;
        gpio_init_struct.Mode = GPIO_MODE_AF_INPUT;
        HAL_GPIO_Init(USART3_RX_GPIO_PORT, &gpio_init_struct);
        
        // USART3中断配置
        HAL_NVIC_EnableIRQ(USART3_UX_IRQn);
        HAL_NVIC_SetPriority(USART3_UX_IRQn, 1, 0); 
    }
    
    // UART4
    else if (huart->Instance == UART4_UX)
    {
        
        // TX引脚：PC10 复用推挽输出
        gpio_init_struct.Pin = UART4_TX_GPIO_PIN;
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;                  // 复用推挽
        gpio_init_struct.Pull = GPIO_PULLUP;                      // 上拉
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;            // 高速输出
        HAL_GPIO_Init(UART4_TX_GPIO_PORT, &gpio_init_struct);
        
        // RX引脚：PC11 复用输入 + 上拉
        gpio_init_struct.Pin = UART4_RX_GPIO_PIN;
        gpio_init_struct.Mode = GPIO_MODE_AF_INPUT;
        gpio_init_struct.Pull = GPIO_PULLUP;                      // 上拉
        HAL_GPIO_Init(UART4_RX_GPIO_PORT, &gpio_init_struct);
        
        // 中断配置
        HAL_NVIC_EnableIRQ(UART4_UX_IRQn);
        HAL_NVIC_SetPriority(UART4_UX_IRQn, 3, 3);
    }
}

/************************* USART1中断服务函数 *************************/
void USART1_IRQHandler(void)
{
    uint32_t temp_flag = 0;
    uint32_t temp;
    
    // 清理USART1异常标志（避免中断卡死）
    temp_flag = __HAL_UART_GET_FLAG(&g_uart1_handle, UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE | UART_FLAG_PE);
    if(temp_flag != RESET)
    {
        temp = g_uart1_handle.Instance->SR;
        temp = g_uart1_handle.Instance->DR;
        (void)temp;
    }
    
    // 处理IDLE中断
    if(__HAL_UART_GET_FLAG(&g_uart1_handle, UART_FLAG_IDLE) != RESET)
    {
        on_USART1_IDLE(&g_uart1_handle);
    }
    
    // 处理接收完成中断
    HAL_UART_IRQHandler(&g_uart1_handle);
    
    // 强制重启接收中断（确保每次接收后都重启）
    if(g_uart1_handle.Instance == USART1)
    {
        HAL_UART_Receive_IT(&g_uart1_handle, (uint8_t*)g_rx_buffer, 1);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    
    // USART1接收回调
    if(huart->Instance == USART1)
    {
        
        // 存储当前字节
        if((g_usart_rx_sta & 0x8000) == 0 && g_usart_rx_sta < USART_REC_LEN)
        {
            g_usart_rx_buf[g_usart_rx_sta++] = g_rx_buffer[0];
            USART1_IDLE_TIMER = 0;
        }
        else
        {
            
            // 溢出时强制复位，避免状态卡死
            g_usart_rx_sta = 0;
            memset(g_usart_rx_buf, 0, USART_REC_LEN);
        }
        
        // 强制重启接收中断
        HAL_UART_Receive_IT(&g_uart1_handle, g_rx_buffer, 1);
    }
    
    /* USART3 接收回调 */
    else if (huart->Instance == USART3_UX)
    {
        USART3_RX_FLAG = SET;                  
        __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); 
        usart3_recv_num++;                     
        
        // 将接收到的字节存入USART3_RX_BUF
        if ((USART3_RX_STA & 0x8000) == 0 && USART3_RX_STA < USART3_MAX_RECV_LEN)
        {
            USART3_RX_BUF[USART3_RX_STA++] = g_usart3_rx_buffer[0];             // 存储当前字节
            __HAL_TIM_SET_COUNTER(&htim7, 0);                                   // 重置超时定时器
            if (USART3_RX_STA == 1)
            {
                HAL_TIM_Base_Start_IT(&htim7);                                  // 启动超时定时器
            }
        }
        else
        {
            USART3_RX_STA = 0;                                                  // 溢出重置
        }
        
        // 重启USART3接收中断（确保持续接收）
        HAL_UART_Receive_IT(&g_uart3_handle, g_usart3_rx_buffer, USART3_RXBUFFERSIZE);
    }
    
    // UART4接收回调
    else if (huart->Instance == UART4_UX)
    {
        
        // 立即将收到的字节存入缓冲区（避免多字节覆盖）
        if((UART4_RX_STA & 0x8000) == 0 && UART4_RX_STA < UART4_MAX_RECV_LEN)
        {
            UART4_RX_BUF[UART4_RX_STA++] = g_uart4_rx_buffer[0];                // 存当前字节
            UART4_IDLE_TIMER = 0;                                               // 有新数据，重置空闲计时
        }
        else
        {
            UART4_RX_STA = 0;                                                   // 溢出重置
        }
        
        // 立即重启接收中断（确保持续接收下一个字节）
        HAL_UART_Receive_IT(&g_uart4_handle, g_uart4_rx_buffer, 1);
    }
}

/************************* USART1 IDLE空闲中断处理 *************************/
void on_USART1_IDLE(UART_HandleTypeDef *huart)
{
    
    // 清理IDLE标志
    uint32_t temp = huart->Instance->SR;
    temp = huart->Instance->DR;
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    
    // 标记USART1接收完成
    if(g_usart_rx_sta > 0 && !(g_usart_rx_sta & 0x8000))
    {
        g_usart_rx_sta |= 0x8000;                                              // 置位完成标志
        g_usart_rx_buf[g_usart_rx_sta] = '\0';                                 // 添加结束符
    }
}

/******************************************************************************************/
/* USART3 空闲中断检测函数 */
#if USART3_RX_EN
void on_UART3_IDLE(UART_HandleTypeDef *huart)
{
    uint8_t Res;
    
    // 判断是否是IDLE空闲中断触发
    if(__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) == RESET)  
        return ; 
    
    // 清理IDLE标志
    uint32_t temp = huart->Instance->SR;
    temp = huart->Instance->DR;
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    __HAL_UART_DISABLE_IT(huart, UART_IT_IDLE);                               // 关闭IDLE中断
    
    // 处理已接收的1个字节
    if(USART3_RX_FLAG == 1) 
    {    
        Res = g_usart3_rx_buffer[0];                                          // 读取接收的1个字节
        
        // 存储字节到接收缓冲区
        if ((USART3_RX_STA & (1 << 15)) == 0 && USART3_RX_STA < USART3_MAX_RECV_LEN)
        {
            USART3_RX_BUF[USART3_RX_STA++] = Res;
            __HAL_TIM_SET_COUNTER(&htim7, 0);                                 // 重置TIM7超时计数器
            if (USART3_RX_STA == 1)
            {
                HAL_TIM_Base_Start_IT(&htim7);                                // 启动超时定时器
            }
        }
        else
        {
            USART3_RX_STA |= 1 << 15;                                         // 标记接收完成
        }
    }
    
    // 重置标志 + 重新开启接收中断
    USART3_RX_FLAG = RESET;         
    HAL_UART_Receive_IT(huart, (uint8_t *)g_usart3_rx_buffer, USART3_RXBUFFERSIZE); 
}
#endif

/******************************************************************************************/
#if USART3_RX_EN
uint8_t  USART3_RX_BUF[USART3_MAX_RECV_LEN];
uint8_t  USART3_TX_BUF[USART3_MAX_SEND_LEN];
uint16_t USART3_RX_STA = 0;
uint8_t  g_usart3_rx_buffer[USART3_RXBUFFERSIZE];
UART_HandleTypeDef g_uart3_handle;

void usart3_init(uint32_t bound)
{
    /* 初始化TIM7 */
    TIM7_Int_Init(99, 7199);                                                 // 72MHz/(7199+1)=10KHz, (99+1)*10us=10ms

    /* USART3 初始化 */
    g_uart3_handle.Instance = USART3_UX;
    g_uart3_handle.Init.BaudRate = bound;
    g_uart3_handle.Init.WordLength = UART_WORDLENGTH_8B;
    g_uart3_handle.Init.StopBits = UART_STOPBITS_1;
    g_uart3_handle.Init.Parity = UART_PARITY_NONE;
    g_uart3_handle.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    g_uart3_handle.Init.Mode = UART_MODE_TX_RX;
    HAL_UART_Init(&g_uart3_handle);

    /* 开启USART3接收中断（单字节接收） */
    HAL_UART_Receive_IT(&g_uart3_handle, g_usart3_rx_buffer, USART3_RXBUFFERSIZE);
}

    // USART3中断服务函数
void USART3_UX_IRQHandler(void)
{
    uint32_t temp_flag = 0;
    uint32_t temp;
    
    // 清理USART3异常标志（ORE/FE/NE/PE），避免中断卡死
    temp_flag = __HAL_UART_GET_FLAG(&g_uart3_handle, UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE | UART_FLAG_PE);
    if(temp_flag != RESET)
    {
        temp = g_uart3_handle.Instance->SR;
        temp = g_uart3_handle.Instance->DR;
        (void)temp;
    }
    
    // 处理IDLE中断（若已开启）
    if(__HAL_UART_GET_FLAG(&g_uart3_handle, UART_FLAG_IDLE) != RESET)
    {
        on_UART3_IDLE(&g_uart3_handle);
    }
    
    // 调用HAL库中断处理函数
    HAL_UART_IRQHandler(&g_uart3_handle);
    
    // 安全重启接收中断
    if (g_uart3_handle.Instance == USART3 && g_uart3_handle.gState != HAL_UART_STATE_BUSY_TX)
    {
        HAL_StatusTypeDef status = HAL_UART_Receive_IT(&g_uart3_handle, (uint8_t *)g_usart3_rx_buffer, USART3_RXBUFFERSIZE);
        if (status != HAL_OK)
        {
            g_uart3_handle.gState = HAL_UART_STATE_READY;
            HAL_UART_Receive_IT(&g_uart3_handle, (uint8_t *)g_usart3_rx_buffer, USART3_RXBUFFERSIZE);
        }
    }
}

/* 串口3格式化输出函数 */
void u3_printf(char* fmt, ...)
{
    va_list ap;
    uint16_t i, j;

    va_start(ap, fmt);
    vsprintf((char*)USART3_TX_BUF, fmt, ap);
    va_end(ap);

    i = strlen((const char*)USART3_TX_BUF);                                             // 获取发送长度
    for (j = 0; j < i; j++)                                                             // 逐字节发送
    {
        while (__HAL_UART_GET_FLAG(&g_uart3_handle, UART_FLAG_TC) == RESET);            // 等待发送完成
        HAL_UART_Transmit(&g_uart3_handle, &USART3_TX_BUF[j], 1, HAL_MAX_DELAY);
    }
}
#endif

/************************* UART4初始化（蓝牙） *************************/
void uart4_init(uint32_t bound)
{
    
    // 使能时钟
    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // UART4参数初始化
    g_uart4_handle.Instance = UART4_UX;
    g_uart4_handle.Init.BaudRate = bound;
    g_uart4_handle.Init.WordLength = UART_WORDLENGTH_8B;
    g_uart4_handle.Init.StopBits = UART_STOPBITS_1;
    g_uart4_handle.Init.Parity = UART_PARITY_NONE;
    g_uart4_handle.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    g_uart4_handle.Init.Mode = UART_MODE_TX_RX;
    HAL_UART_Init(&g_uart4_handle);
    
    // 开启单字节接收中断+IDLE中断
    __HAL_UART_ENABLE_IT(&g_uart4_handle, UART_IT_IDLE);
    HAL_UART_Receive_IT(&g_uart4_handle, g_uart4_rx_buffer, UART4_RXBUFFERSIZE);
}

/************************* UART4中断服务函数 *************************/
void UART4_UX_IRQHandler(void)
{
    uint32_t temp_flag = 0;
    uint32_t temp;
    
    // 清理UART4异常标志
    temp_flag = __HAL_UART_GET_FLAG(&g_uart4_handle, UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE | UART_FLAG_PE);
    if(temp_flag != RESET)
    {
        temp = g_uart4_handle.Instance->SR;
        temp = g_uart4_handle.Instance->DR;
        (void)temp;
    }
    
    if(__HAL_UART_GET_FLAG(&g_uart4_handle, UART_FLAG_IDLE) != RESET)
    {
        on_UART4_IDLE(&g_uart4_handle);
    }
    
    HAL_UART_IRQHandler(&g_uart4_handle);
    
    if(g_uart4_handle.Instance == UART4)
    {
        HAL_UART_Receive_IT(&g_uart4_handle, g_uart4_rx_buffer, 1);
    }
}

/************************* UART4 IDLE空闲中断处理 *************************/
void on_UART4_IDLE(UART_HandleTypeDef *huart)
{
    
    // 清理IDLE标志
    uint32_t temp = huart->Instance->SR;
    temp = huart->Instance->DR;
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    
    // 标记UART4接收完成
    if(UART4_RX_STA > 0 && !(UART4_RX_STA & 0x8000))
    {
        UART4_RX_STA |= 0x8000;
        UART4_RX_BUF[UART4_RX_STA] = '\0';
    }
}

/************************* 蓝牙单字节发送 *************************/
int u4_send_byte(uint8_t data)
{
    
    // 轮询发送，直到发送完成
    while(!(__HAL_UART_GET_FLAG(&g_uart4_handle, UART_FLAG_TXE)));
    g_uart4_handle.Instance->DR = data;
    
    // 等待发送完成
    while(!(__HAL_UART_GET_FLAG(&g_uart4_handle, UART_FLAG_TC)));
    return 0;
}

/************************* 蓝牙格式化发送 *************************/
void u4_printf(char* fmt, ...)
{
    va_list ap;
    uint16_t i, len;
    uint8_t UART4_TX_BUF[UART4_MAX_RECV_LEN];
    
    // 格式化字符串
    va_start(ap, fmt);
    vsprintf((char*)UART4_TX_BUF, fmt, ap);
    va_end(ap);
    
    // 逐字节发送
    len = strlen((const char*)UART4_TX_BUF);
    for(i = 0; i < len; i++)
    {
        u4_send_byte(UART4_TX_BUF[i]);                          // 调用底层单字节发送
    }
    // 发送换行，方便手机端查看
    u4_send_byte('\r');
    u4_send_byte('\n');
}

