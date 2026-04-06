#include "./BSP/TIMER/timer.h"
#include "./SYSTEM/usart/usart.h"

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim7;

void TIM3_Int_Init(uint16_t arr, uint16_t psc)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    
    /* TIM3时钟使能 */
    __HAL_RCC_TIM3_CLK_ENABLE();
    
    /* TIM3 基本配置 */
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = psc;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = arr;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
    {
        // 可根据实际情况替换为自定义错误处理
    }
    
    /* 主模式配置 */
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
    {
    }
    
    /* 使能更新中断 */
    HAL_TIM_Base_Start_IT(&htim3);
}

void TIM7_Int_Init(uint16_t arr, uint16_t psc)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    
    /* TIM7时钟使能 */
    __HAL_RCC_TIM7_CLK_ENABLE();
    
    /* TIM7 基本配置 */
    htim7.Instance = TIM7;
    htim7.Init.Prescaler = psc;
    htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim7.Init.Period = arr;
    htim7.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
    {
        
    }
    
    /* 主模式配置 */
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
    {
    }
    
    /* 初始化时先关闭定时器（原逻辑） */
    HAL_TIM_Base_Stop_IT(&htim7);
}

    // 定时器底层初始化（GPIO、NVIC）
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle)
{
    if(tim_baseHandle->Instance==TIM3)
    {
        /* TIM3中断配置 */
        HAL_NVIC_SetPriority(TIM3_IRQn, 0, 1);            // 抢占0，子优先级1
        HAL_NVIC_EnableIRQ(TIM3_IRQn);
    }
    else if(tim_baseHandle->Instance==TIM7)
    {
        /* TIM7中断配置 */
        HAL_NVIC_SetPriority(TIM7_IRQn, 0, 2);            // 抢占0，子优先级2
        HAL_NVIC_EnableIRQ(TIM7_IRQn);
    }
}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle)
{
    if(tim_baseHandle->Instance==TIM3)
    {
        __HAL_RCC_TIM3_CLK_DISABLE();
        HAL_NVIC_DisableIRQ(TIM3_IRQn);
    }
    else if(tim_baseHandle->Instance==TIM7)
    {
        __HAL_RCC_TIM7_CLK_DISABLE();
        HAL_NVIC_DisableIRQ(TIM7_IRQn);
    }
}

    // 定时器3中断服务函数
void TIM3_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim3);
}

    // 定时器7中断服务函数
void TIM7_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim7);
}

    // 定时器更新中断回调函数
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM3)
    {
        
    }
    else if(htim->Instance == TIM7)
    {
        /* TIM7中断：标记USART3接收完成，关闭定时器 */
        USART3_RX_STA |= 1 << 15;                   // 标记接收完成
        HAL_TIM_Base_Stop_IT(&htim7);               // 关闭TIM7中断
        __HAL_TIM_SET_COUNTER(&htim7, 0);           // 清零计数器
    }
}

    // 错误处理函数
void Error_Handler(void)
{
    while(1)
    {
        
    }
}


