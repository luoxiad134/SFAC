#include "freertos_demo.h"
#include "./BSP/LED/led.h"
#include "./BSP/KEY/key.h"
#include "./BSP/MOTOR/motor.h"
#include "./BSP/TEMPER/temper.h"
#include "./BSP/HARDWARE/as608.h"
#include "./BSP/OLED/oled.h"
#include "./BSP/BEEP/beep.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <string.h>

/************************* 全局变量与同步对象定义 *************************/
static float g_temperature = 0.0f;                 // 全局温度变量
static uint8_t g_door_state = 0;                   // 门禁状态：0-关门，1-开门
uint8_t g_fp_verify_success = 0;                   // 指纹验证成功标志
static SemaphoreHandle_t xKeyMutex = NULL;         // 按键/蓝牙互斥量
static QueueHandle_t xMotorQueue = NULL;           // 电机开门请求队列（长度5）
static SemaphoreHandle_t xBeepSem = NULL;          // 蜂鸣器请求信号量
static uint8_t g_temp_print_count = 0;             // 温度打印计数（4次后关门）
static uint8_t g_motor_close_flag = 0;             // 电机关门标志
static uint8_t g_non_temp_open = 0;                // 非温度开门标志
static char g_bt_cmd[10] = {0};

extern uint16_t ID_NUM;

// 引用as608.c的指纹状态标志
extern uint8_t g_fp_verify_ok;
extern uint8_t g_fp_task_flag;
extern uint8_t g_fp_oper_exit_flag;                // 指纹退出标志

/************************* 任务配置 *************************/
#define TASK_TEMP_PRIO          2                  // 温度采集任务优先级
#define TASK_OLED_PRIO          2                  // OLED显示任务优先级
#define TASK_BLUETOOTH_PRIO     2                  // 蓝牙通信任务优先级
#define TASK_MOTOR_PRIO         4                  // 电机控制任务优先级（最高）
#define TASK_BEEP_PRIO          1                  // 蜂鸣器任务优先级
#define TASK_FINGERPRINT_PRIO   3                  // 指纹任务优先级（与按键任务同级别）

// 原有任务栈大小（不修改）
#define TASK_TEMP_STACK_SIZE    128    
#define TASK_OLED_STACK_SIZE    256    
#define TASK_BLUETOOTH_STACK_SIZE 256  
#define TASK_MOTOR_STACK_SIZE   128    
#define TASK_BEEP_STACK_SIZE    128    
#define TASK_FINGERPRINT_STACK_SIZE 1024    

// 任务句柄
static TaskHandle_t xTaskTemp = NULL;
static TaskHandle_t xTaskOled = NULL;
static TaskHandle_t xTaskBluetooth = NULL;
static TaskHandle_t xTaskMotor = NULL;
static TaskHandle_t xTaskBeep = NULL;
static TaskHandle_t xTaskFingerprint = NULL;

/************************* 函数声明 *************************/
void ShowErrMessage(uint8_t ensure);             // 错误提示函数声明

static void vTaskFingerprint(void *pvParameters);

/************************* 指纹模块任务函数 *************************/
static void vTaskFingerprint(void *pvParameters)
{
    uint8_t key = 0;
    BaseType_t xStatus;
    uint8_t motor_type = 0;                     // 0=指纹开门（需关门）
    vTaskDelay(pdMS_TO_TICKS(500));             // 初始化延时

    for(;;)
    {
        
        // 非阻塞按键扫描（key_scan(0)表示不等待，立即返回）
        key = key_scan(0);
        
        // 触发指纹录入（KEY0）
        if(key == KEY0_PRES)
        {
            key = 0;
            printf("★触发指纹录入★\r\n");
            
            g_fp_oper_exit_flag = 0;
            Add_FR();                           // 执行指纹录入（内部带退出检查，执行完自动返回）
            printf("★指纹录入功能已退出★\r\n");
        }
        
        // 触发指纹删除（KEY1）
        else if(key == KEY1_PRES)
        {
            key = 0;
            printf("★触发指纹删除★\r\n");
            
            g_fp_oper_exit_flag = 0;
            Del_FR();                            // 执行指纹删除（KEY0按下立即退出，返回此处）
            printf("★指纹删除功能已退出★\r\n");
        }
        
        // 触发指纹验证（WKUP）
        else if(key == WKUP_PRES)
        {
            key = 0;
            printf("请按手指\r\n");
            
            g_fp_oper_exit_flag = 0;
            g_fp_verify_ok = 0; 
            press_FR();                          // 执行指纹验证（执行完自动返回）
            
            // 指纹验证成功：触发电机开门
            if(g_fp_verify_ok == 1)
            {
                printf("★指纹验证成功，发送电机开门请求★\r\n");
                xStatus = xQueueSend(xMotorQueue, &motor_type, pdMS_TO_TICKS(100));
                if(xStatus == pdPASS)
                {
                    g_fp_verify_success = 1;
                    g_fp_verify_ok = 0;         // 重置成功标志
                }
                else
                {
                    printf("指纹验证：电机队列发送失败！\r\n");
                }
            }
        }

        // 无按键操作时，让出CPU
        // 10ms延时保证FreeRTOS调度器能切换到温度/蓝牙/OLED任务
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/************************* 任务函数 *************************/

    // 温度采集任务：每4秒读取温度，超限触发开门+蜂鸣器
static void vTaskTemp(void *pvParameters)
{
    BaseType_t xStatus;
    uint8_t motor_type = 1;                    // 1=温度超限开门（无需关门）
    Temperyj_Init();
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    for(;;)
    {
        
        // 读取温度并串口打印
        g_temperature = Temper_Read_Temperature();
        printf("当前温度：%.2f ℃\r\n", g_temperature);
        
        // 非温度开门时，温度打印计数+1
        if(g_non_temp_open == 1 && g_motor_close_flag == 0)
        {
            g_temp_print_count++;
            printf("温度打印计数：%d/4\r\n", g_temp_print_count);
            
            // 计数达到4，设置关门标志
            if(g_temp_print_count >= 4)
            {
                g_motor_close_flag = 1;
                printf("4次温度打印完成，触发关门！\r\n");
            }
        }
        
        // 温度超过35℃触发开门+蜂鸣器
        if(g_temperature > 35.0f)
        {
            printf("★温度超限！%.2f ℃，触发开门+蜂鸣器★\r\n", g_temperature);
            xStatus = xQueueSend(xMotorQueue, &motor_type, pdMS_TO_TICKS(100));
            if(xStatus != pdPASS) printf("温度超限：电机请求发送失败！\r\n");
            xSemaphoreGive(xBeepSem);
        }
        
        vTaskDelay(pdMS_TO_TICKS(4000));      // 每4秒执行一次
    }
}

    // OLED显示任务：门禁状态更新
static void vTaskOled(void *pvParameters)
{
    char temp_str[20] = {0};
    char door_str[20] = {0};
    oled_init();
    oled_clear();
    oled_refresh_gram();
    vTaskDelay(pdMS_TO_TICKS(100));

    for(;;)
    {
        // 第一行：Welcome
        oled_show_string(0, 0, "Welcome", 16);
        
        // 第二行：温度
        sprintf(temp_str, "Temp: %.2f °C", g_temperature);
        oled_show_string(0, 16, temp_str, 16);
        
        // 第三行：门禁状态
        sprintf(door_str, "Door: %s", g_door_state ? "Open" : "Close");
        oled_show_string(0, 32, door_str, 16);
        
        oled_refresh_gram();
        vTaskDelay(pdMS_TO_TICKS(50));       // 缩短刷新间隔，提升实时性
    }
}

    // 蓝牙通信任务：识别K0/K1/KUP指令，触发对应指纹任务
static void vTaskBluetooth(void *pvParameters)
{
    BaseType_t xStatus;
    uint8_t motor_type = 0;                  // 0=蓝牙/指纹开门（需关门）
    vTaskDelay(pdMS_TO_TICKS(1000));

    for(;;)
    {
        
        // 手机→STM32→串口助手
        if(UART4_RX_STA & 0x8000)
        {
            
            // 清空原有指令
            memset(g_bt_cmd, 0, sizeof(g_bt_cmd));
            
            // 复制蓝牙指令（去除换行符）
            strncpy(g_bt_cmd, (char*)UART4_RX_BUF, (UART4_RX_STA & 0x7FFF));
            printf("手机发送指令：%s\r\n", g_bt_cmd);
            u4_printf("已接收指令：%s\r\n", g_bt_cmd);
            
            // 检测蓝牙密码"1234"
            if(strcmp(g_bt_cmd, "1234") == 0)
            {
                printf("★蓝牙密码验证成功，触发开门★\r\n");
                xStatus = xQueueSend(xMotorQueue, &motor_type, pdMS_TO_TICKS(100));
                if(xStatus != pdPASS) printf("蓝牙密码：电机请求发送失败！\r\n");
            }
            
            // 复位蓝牙接收状态
            memset(UART4_RX_BUF, 0, UART4_MAX_RECV_LEN);
            UART4_RX_STA = 0;
        }
        
        // PC串口助手→STM32→手机
        if(g_usart_rx_sta & 0x8000)
        {
            u4_printf("PC发送：%s\r\n", g_usart_rx_buf);
            memset(g_usart_rx_buf, 0, USART_REC_LEN);
            g_usart_rx_sta = 0;
            HAL_UART_Receive_IT(&g_uart1_handle, g_rx_buffer, 1);
        }
        
        vTaskDelay(pdMS_TO_TICKS(5));               // 极短延时，保证指令不丢失
    }
}

    // 电机控制任务：4次温度打印后关门，关门后重置初始化
static void vTaskMotor(void *pvParameters)
{
    uint8_t motor_type = 0;
    BaseType_t xStatus;
    
    for(;;)
    {
        xStatus = xQueueReceive(xMotorQueue, &motor_type, portMAX_DELAY);
        if(xStatus == pdPASS)
        {
            printf("接收到电机开门请求，类型：%d\r\n", motor_type);
            g_door_state = 1;
            printf("门禁状态更新：开门，当前温度：%.2f ℃\r\n", g_temperature);
            
            // 电机正转开门
            printf("电机正转开门（5秒）...\r\n");
            Motor_Forward(512 * 5); 
            Motor_Stop();
            printf("开门完成！\r\n");
            
            // 类型0（指纹/蓝牙）：4次温度打印后关门
            if(motor_type == 0)
            {
                g_non_temp_open = 1;                                       // 标记非温度开门
                g_temp_print_count = 0;                                    // 重置温度计数
                g_motor_close_flag = 0;                                    // 重置关门标志
                printf("非温度超限开门，等待4次温度打印后关门...\r\n");
                
                // 等待关门标志置位（循环检查，不阻塞调度）
                while(g_motor_close_flag == 0)
                {
                    vTaskDelay(pdMS_TO_TICKS(50));                         // 极短延时，保证OLED/蓝牙工作
                }
                
                // 电机反转关门
                printf("4次温度打印完成，电机反转关门（5秒）...\r\n");
                Motor_Backward(512 * 5); 
                Motor_Stop();
                g_door_state = 0;
                printf("门禁状态更新：关门，当前温度：%.2f ℃\r\n", g_temperature);
                printf("关门完成！\r\n");
                

            }
            else
            {
                printf("温度超限开门，无需关门！\r\n");
            }
        }
        else
        {
            printf("电机队列接收失败！\r\n");
        }
    }
}

    // 蜂鸣器任务
static void vTaskBeep(void *pvParameters)
{
    vTaskDelay(pdMS_TO_TICKS(100));
    
    for(;;)
    {
        if(xSemaphoreTake(xBeepSem, portMAX_DELAY) == pdTRUE)
        {
            printf("蜂鸣器响3秒...\r\n");
            BEEP(1);
            vTaskDelay(pdMS_TO_TICKS(3000));
            BEEP(0);
            printf("蜂鸣器停止！\r\n");
        }
    }
}

/************************* FreeRTOS初始化入口 *************************/
void freertos_demo(void)
{
    
    // 创建同步对象
    xKeyMutex = xSemaphoreCreateMutex();        
    xMotorQueue = xQueueCreate(5, sizeof(uint8_t)); 
    xBeepSem = xSemaphoreCreateBinary();        
    
    if(xKeyMutex == NULL || xMotorQueue == NULL || xBeepSem == NULL)
    {
        printf("同步对象创建失败！\r\n");
        return;
    }
    
    // 打印初始化信息
    printf("==========================================\r\n");
    printf("★FreeRTOS门禁系统初始化完成★\r\n");
    printf("按键操作：KEY0-录入 | KEY1-删除 | WKUP-验证\r\n");
    printf("蓝牙密码：1234 → 开门 | 温度>35℃ → 开门+蜂鸣器\r\n");
    printf("非温度开门：4次温度打印后关门\r\n");
    printf("==========================================\r\n");
    
    // 创建任务
    xTaskCreate(vTaskTemp,        "TaskTemp",        TASK_TEMP_STACK_SIZE,    NULL, TASK_TEMP_PRIO,    &xTaskTemp);
    xTaskCreate(vTaskOled,        "TaskOled",        TASK_OLED_STACK_SIZE,    NULL, TASK_OLED_PRIO,    &xTaskOled);
    xTaskCreate(vTaskBluetooth,   "TaskBluetooth",   TASK_BLUETOOTH_STACK_SIZE, NULL, TASK_BLUETOOTH_PRIO, &xTaskBluetooth);
    xTaskCreate(vTaskMotor,       "TaskMotor",       TASK_MOTOR_STACK_SIZE,   NULL, TASK_MOTOR_PRIO,   &xTaskMotor);
    xTaskCreate(vTaskBeep,        "TaskBeep",        TASK_BEEP_STACK_SIZE,    NULL, TASK_BEEP_PRIO,    &xTaskBeep);
    
    // 创建指纹模块任务
    xTaskCreate(vTaskFingerprint, "TaskFingerprint", TASK_FINGERPRINT_STACK_SIZE, NULL, TASK_FINGERPRINT_PRIO, &xTaskFingerprint);
    
    // 启动FreeRTOS调度器
    vTaskStartScheduler();
    while(1);
}



