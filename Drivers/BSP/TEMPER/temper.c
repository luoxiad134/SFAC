#include "./BSP/TEMPER/temper.h"
#include "./SYSTEM/delay/delay.h"
#include "FreeRTOS.h"
#include "task.h"

    // GPIO初始化（模拟单总线，推挽输出+上拉）
void Temperyj_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // 开启GPIO时钟
    __HAL_RCC_GPIOB_CLK_ENABLE();
    
    // 配置为推挽输出模式（可双向切换为输入）
    GPIO_InitStruct.Pin = Temper_DQ_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;                 // 上拉电阻，增强总线稳定性
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(Temper_DQ_GPIO_PORT, &GPIO_InitStruct);

    Temper_DQ_H();                                      // 初始化时DQ置高（空闲状态）
}

    // Temper初始化（复位+应答检测）
    // 返回值：0=初始化成功（检测到Temper），1=初始化失败（未检测到）
uint8_t Temper_Init(void)
{
    uint8_t retry = 0;

    // 配置GPIO为输出模式（确保能拉低/拉高）
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = Temper_DQ_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(Temper_DQ_GPIO_PORT, &GPIO_InitStruct);

    Temper_DQ_L();                  // 主机拉低DQ，发送复位脉冲（>480us）
    delay_us(500);                  // 延时500us，满足复位时序
    Temper_DQ_H();                  // 释放DQ，等待从机应答（15~60us）
    delay_us(60);                   // 延时60us，采样应答信号

    // 切换GPIO为输入模式，读取应答信号
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(Temper_DQ_GPIO_PORT, &GPIO_InitStruct);

    // 检测应答（DQ为低表示有应答）
    while(Temper_DQ_READ() == GPIO_PIN_SET && retry < 100)
    {
        retry++;
        delay_us(1);
    }
    if(retry >= 100)
    {
        return 1;                   // 无应答，初始化失败
    }
    else
    {
        retry = 0;
    }

    // 等待应答结束（从机拉低DQ约60~240us）
    while(Temper_DQ_READ() == GPIO_PIN_RESET && retry < 200)
    {
        retry++;
        delay_us(1);
    }
    if(retry >= 200)
    {
        return 1;                   // 应答异常
    }

    // 切换回输出模式，空闲状态
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(Temper_DQ_GPIO_PORT, &GPIO_InitStruct);
    Temper_DQ_H();

    return 0;                       // 初始化成功
}

    // 读取1个字节
uint8_t Temper_Read_Byte(void)
{
    uint8_t i, dat = 0;

    // 切换GPIO为输出模式
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = Temper_DQ_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(Temper_DQ_GPIO_PORT, &GPIO_InitStruct);

    for(i = 0; i < 8; i++)          // 循环8次，读取1字节
    {
        dat >>= 1;                  // 数据右移，准备接收下一位（先读低位）
        Temper_DQ_L();              // 主机拉低DQ，启动读时序（>1us）
        delay_us(2);
        Temper_DQ_H();              // 释放DQ，等待从机输出数据
        delay_us(10);               // 延时10us，采样数据电平

        // 切换GPIO为输入模式，读取数据
        GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
        HAL_GPIO_Init(Temper_DQ_GPIO_PORT, &GPIO_InitStruct);

        if(Temper_DQ_READ() == GPIO_PIN_SET)
        {
            dat |= 0x80;            // 采样为高，置当前位为1
        }

        // 切换回输出模式，准备下一位读取
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
        HAL_GPIO_Init(Temper_DQ_GPIO_PORT, &GPIO_InitStruct);
        Temper_DQ_H();
        delay_us(50);               // 满足读时序恢复期（>1us）
    }

    return dat;
}

    // 写入1个字节
void Temper_Write_Byte(uint8_t dat)
{
    uint8_t i;

    // 切换GPIO为输出模式
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = Temper_DQ_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(Temper_DQ_GPIO_PORT, &GPIO_InitStruct);

    for(i = 0; i < 8; i++)          // 循环8次，写入1字节
    {
        Temper_DQ_L();              // 主机拉低DQ，启动写时序（>1us）
        delay_us(2);
        
        // 输出当前位数据（先写低位）
        if(dat & 0x01)
        {
            Temper_DQ_H();          // 写1：释放DQ，保持高电平
        }
        else
        {
            Temper_DQ_L();          // 写0：保持DQ低电平
        }
        delay_us(60);               // 保持数据电平，让从机采样（15~60us）
        Temper_DQ_H();              // 释放DQ，准备下一位写入
        dat >>= 1;                  // 数据右移，准备写下一位
        delay_us(2);                // 满足写时序恢复期（>1us）
    }
}

    // 启动温度转换
void Temper_Start_Convert(void)
{
    Temper_Init();                  // 先初始化
    Temper_Write_Byte(0xCC);        // 跳过读取序列号（节省时间）
    Temper_Write_Byte(0x44);        // 发送温度转换指令
}

float Temper_Read_Temperature(void)
{
    uint8_t tempL = 0, tempH = 0;
    int16_t temp_raw = 0;
    float temp = 0.0f;

    // 启动温度转换
    Temper_Start_Convert();
    vTaskDelay(pdMS_TO_TICKS(1));               // FreeRTOS延时

    // 初始化后读取温度寄存器
    Temper_Init();
    Temper_Write_Byte(0xCC);                    // 跳过序列号
    Temper_Write_Byte(0xBE);                    // 发送读取温度寄存器指令

    // 读取高低位数据
    tempL = Temper_Read_Byte();                 // 低8位
    tempH = Temper_Read_Byte();                 // 高8位

    // 组合16位原始数据
    temp_raw = (tempH << 8) | tempL;

    // 温度换算（0.0625℃精度）
    temp = temp_raw * 0.0625f;

    return temp;
}



