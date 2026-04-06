#include "./BSP/MOTOR/motor.h"
#include "FreeRTOS.h"
#include "task.h"


uint8_t Motor_Forward_Table[4][4] = { {0,0,1,1},     // AB通电（A=0,B=0,C=1,D=1）
                                      {1,0,0,1},     // BC通电（A=1,B=0,C=0,D=1）
                                      {1,1,0,0},     // CD通电（A=1,B=1,C=0,D=0）
                                      {0,1,1,0}};    // DA通电（A=0,B=1,C=1,D=0）

    // 反转相序表（对应：AB→DA→CD→BC）
uint8_t Motor_Backward_Table[4][4] = {{0,0,1,1},     // AB通电
                                      {0,1,1,0},     // DA通电
                                      {1,1,0,0},     // CD通电
                                      {1,0,0,1}};    // BC通电
 
void Motor_GPIO_Init(void)
{
    // 开启GPIOA时钟
    __HAL_RCC_GPIOA_CLK_ENABLE();
    
    GPIO_InitTypeDef GPIO_InitStruct;
    // 配置4个电机引脚为推挽输出、上拉、低速
    GPIO_InitStruct.Pin = MOTOR_A_GPIO_PIN | MOTOR_B_GPIO_PIN | MOTOR_C_GPIO_PIN | MOTOR_D_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;            // 推挽输出模式
    GPIO_InitStruct.Pull = GPIO_PULLUP;                    // 使能上拉电阻
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;           // 低速输出
    HAL_GPIO_Init(MOTOR_A_GPIO_PORT, &GPIO_InitStruct);    // 一次性初始化4个电机引脚
}

    // 电机正转函数：n_pulse=脉冲数（1圈=64脉冲）
void Motor_Forward(uint16_t n_pulse)
{
    uint16_t i;
    uint16_t j;
    for(i=0;i<n_pulse;i++)
    {
        for(j=0;j<4;j++) // 遍历4个相序
        {
            // 根据相序表设置A引脚电平
            if(Motor_Forward_Table[j][0] == 0)
                HAL_GPIO_WritePin(MOTOR_A_GPIO_PORT, MOTOR_A_GPIO_PIN, GPIO_PIN_RESET); // 置低（通电）
            else
                HAL_GPIO_WritePin(MOTOR_A_GPIO_PORT, MOTOR_A_GPIO_PIN, GPIO_PIN_SET);   // 置高（断电）
            
            // 设置B引脚电平
            if(Motor_Forward_Table[j][1] == 0)
                HAL_GPIO_WritePin(MOTOR_B_GPIO_PORT, MOTOR_B_GPIO_PIN, GPIO_PIN_RESET);
            else
                HAL_GPIO_WritePin(MOTOR_B_GPIO_PORT, MOTOR_B_GPIO_PIN, GPIO_PIN_SET);
            
            // 设置C引脚电平
            if(Motor_Forward_Table[j][2] == 0)
                HAL_GPIO_WritePin(MOTOR_C_GPIO_PORT, MOTOR_C_GPIO_PIN, GPIO_PIN_RESET);
            else
                HAL_GPIO_WritePin(MOTOR_C_GPIO_PORT, MOTOR_C_GPIO_PIN, GPIO_PIN_SET);
            
            // 设置D引脚电平
            if(Motor_Forward_Table[j][3] == 0)
                HAL_GPIO_WritePin(MOTOR_D_GPIO_PORT, MOTOR_D_GPIO_PIN, GPIO_PIN_RESET);
            else
                HAL_GPIO_WritePin(MOTOR_D_GPIO_PORT, MOTOR_D_GPIO_PIN, GPIO_PIN_SET);
            
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

// 电机反转函数：n_pulse=脉冲数
void Motor_Backward(uint16_t n_pulse)
{
    uint16_t i;
    uint16_t j;
    for(i=0;i<n_pulse;i++)
    {
        for(j=0;j<4;j++)
        {
            // 同理，使用反转相序表
            if(Motor_Backward_Table[j][0] == 0)
                HAL_GPIO_WritePin(MOTOR_A_GPIO_PORT, MOTOR_A_GPIO_PIN, GPIO_PIN_RESET);
            else
                HAL_GPIO_WritePin(MOTOR_A_GPIO_PORT, MOTOR_A_GPIO_PIN, GPIO_PIN_SET);
            
            if(Motor_Backward_Table[j][1] == 0)
                HAL_GPIO_WritePin(MOTOR_B_GPIO_PORT, MOTOR_B_GPIO_PIN, GPIO_PIN_RESET);
            else
                HAL_GPIO_WritePin(MOTOR_B_GPIO_PORT, MOTOR_B_GPIO_PIN, GPIO_PIN_SET);
            
            if(Motor_Backward_Table[j][2] == 0)
                HAL_GPIO_WritePin(MOTOR_C_GPIO_PORT, MOTOR_C_GPIO_PIN, GPIO_PIN_RESET);
            else
                HAL_GPIO_WritePin(MOTOR_C_GPIO_PORT, MOTOR_C_GPIO_PIN, GPIO_PIN_SET);
            
            if(Motor_Backward_Table[j][3] == 0)
                HAL_GPIO_WritePin(MOTOR_D_GPIO_PORT, MOTOR_D_GPIO_PIN, GPIO_PIN_RESET);
            else
                HAL_GPIO_WritePin(MOTOR_D_GPIO_PORT, MOTOR_D_GPIO_PIN, GPIO_PIN_SET);
            
           vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}
void Motor_Stop(void)
{
    HAL_GPIO_WritePin(MOTOR_A_GPIO_PORT, MOTOR_A_GPIO_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_B_GPIO_PORT, MOTOR_B_GPIO_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_C_GPIO_PORT, MOTOR_C_GPIO_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_D_GPIO_PORT, MOTOR_D_GPIO_PIN, GPIO_PIN_SET);
    // 短暂延时（2ms），确保电平稳定，避免电机抖动
    vTaskDelay(pdMS_TO_TICKS(2));
}


