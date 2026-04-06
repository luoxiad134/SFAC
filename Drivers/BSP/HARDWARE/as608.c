#include <string.h>
#include <stdio.h>
#include "./SYSTEM/delay/delay.h"
#include "./SYSTEM/usart/usart.h"
#include "./BSP/HARDWARE/as608.h"
#include "./BSP/KEY/key.h"
#include "FreeRTOS.h"
#include "task.h"

uint32_t AS608Addr = 0XFFFFFFFF;                 //默认
char str2[6] = {0};
uint8_t key = 0;
uint16_t ID_NUM = 0;
uint8_t g_fp_verify_ok = 0;                      // 指纹验证成功标志
uint8_t g_fp_task_flag = 0;                      // 指纹任务触发标志
uint8_t g_fp_oper_exit_flag = 0;                 // 指纹操作退出标志

    // 串口3发送一个字节（非阻塞+正确时序+临界区保护）
static void MYUSART_SendData(uint8_t data)
{
    taskENTER_CRITICAL();
    
    // 等待TXE（数据寄存器空）
    uint32_t timeout = 100;
    TickType_t start_tick = xTaskGetTickCount();
    while(__HAL_UART_GET_FLAG(&g_uart3_handle, UART_FLAG_TXE) == RESET)
    {
        if((xTaskGetTickCount() - start_tick) >= pdMS_TO_TICKS(timeout))
        {
            taskEXIT_CRITICAL();
            return;
        }
    }
    USART3->DR = (uint8_t)data;
    
    // 等待TC（发送完成）
    start_tick = xTaskGetTickCount();
    while(__HAL_UART_GET_FLAG(&g_uart3_handle, UART_FLAG_TC) == RESET)
    {
        if((xTaskGetTickCount() - start_tick) >= pdMS_TO_TICKS(timeout))
        {
            taskEXIT_CRITICAL();
            return;
        }
    }
    __HAL_UART_CLEAR_FLAG(&g_uart3_handle, UART_FLAG_TC);
    taskEXIT_CRITICAL();
    delay_us(50);
}

    // 发送包头
static void SendHead(void)
{
    MYUSART_SendData(0xEF);
    MYUSART_SendData(0x01);
}

    // 发送地址
static void SendAddr(void)
{
    MYUSART_SendData(AS608Addr >> 24);
    MYUSART_SendData(AS608Addr >> 16);
    MYUSART_SendData(AS608Addr >> 8);
    MYUSART_SendData(AS608Addr);
}

    // 发送包标识
static void SendFlag(uint8_t flag)
{
    MYUSART_SendData(flag);
}

    // 发送包长度
static void SendLength(int length)
{
    MYUSART_SendData(length >> 8);
    MYUSART_SendData(length);
}

    // 发送指令码
static void Sendcmd(uint8_t cmd)
{
    MYUSART_SendData(cmd);
}

    // 发送校验和
static void SendCheck(uint16_t check)
{
    MYUSART_SendData(check >> 8);
    MYUSART_SendData(check);
}

    // 辅助函数：带退出检查的安全延时（内部使用）
static void fp_safe_delay(uint32_t ms)
{
    TickType_t start_tick = xTaskGetTickCount();
    while((xTaskGetTickCount() - start_tick) < pdMS_TO_TICKS(ms) && g_fp_oper_exit_flag == 0)
    {
        vTaskDelay(pdMS_TO_TICKS(10)); // 每10ms检查一次退出标志
    }
}

    // 判断是否接收到AS608应答包（返回：数据包首地址 | NULL）
    // waittime：等待时间(ms)，≤1000ms
static uint8_t *JudgeStr(uint16_t waittime)
{
    USART3_RX_STA = 0;
    memset(USART3_RX_BUF, 0, USART3_MAX_RECV_LEN);
    
    // 重启接收中断（单次接收，避免重复开启）
    HAL_UART_Receive_IT(&g_uart3_handle, g_usart3_rx_buffer, 1);
    
    TickType_t start_tick = xTaskGetTickCount();
    while(1)
    {
        // 优先检查退出标志，确保能立即退出
        if(g_fp_oper_exit_flag == 1) 
        {
            USART3_RX_STA = 0;
            return NULL;
        }
        // 超时判断（缩短到500ms，适配AS608响应速度）
        if((xTaskGetTickCount() - start_tick) >= pdMS_TO_TICKS(waittime))
        {
            USART3_RX_STA = 0;
            return NULL;
        }
        // 接收完成（USART3_RX_STA最高位为1）
        if(USART3_RX_STA & 0X8000)
        {
            uint16_t recv_len = USART3_RX_STA & 0X7FFF;
            // AS608应答包标准格式验证
            // 格式：EF 01 + 4字节地址 + 07（应答包标志） + 长度 + 确认码 + 校验和
            if(recv_len >= 9  // 最小有效包长度：9字节
               && USART3_RX_BUF[0] == 0xEF                                            // 包头1
               && USART3_RX_BUF[1] == 0x01                                            // 包头2
               // 修复位运算：括号保证优先级，地址比对正确
               && USART3_RX_BUF[2] == ((AS608Addr >> 24) & 0xFF)
               && USART3_RX_BUF[3] == ((AS608Addr >> 16) & 0xFF)
               && USART3_RX_BUF[4] == ((AS608Addr >> 8) & 0xFF)
               && USART3_RX_BUF[5] == (AS608Addr & 0xFF)
               && USART3_RX_BUF[6] == 0x07)                                          // 应答包标志位（固定0x07）
            {
                USART3_RX_STA = 0;                                                   // 重置接收状态
                return USART3_RX_BUF;
            }
            else
            {
                USART3_RX_STA = 0;
                memset(USART3_RX_BUF, 0, USART3_MAX_RECV_LEN);
                // 重启接收中断
                HAL_UART_Receive_IT(&g_uart3_handle, g_usart3_rx_buffer, 1);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

    // 录入图像 PS_GetImage
uint8_t PS_GetImage(void)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    
    // 发送获取图像指令（0x01）
    SendHead();
    SendAddr();
    SendFlag(0x01);                                        // 命令包标识
    SendLength(0x03);
    Sendcmd(0x01);
    temp =  0x01 + 0x03 + 0x01;
    SendCheck(temp);
    data = JudgeStr(500);
    
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 生成特征 PS_GenChar
uint8_t PS_GenChar(uint8_t BufferID)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                       // 命令包标识
    SendLength(0x04);
    Sendcmd(0x02);
    MYUSART_SendData(BufferID);
    temp = 0x01 + 0x04 + 0x02 + BufferID;
    SendCheck(temp);
    data = JudgeStr(2000);
    
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 精确比对两枚指纹特征 PS_Match
uint8_t PS_Match(void)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     // 命令包标识
    SendLength(0x03);
    Sendcmd(0x03);
    temp = 0x01 + 0x03 + 0x03;
    SendCheck(temp);
    data = JudgeStr(2000);
    
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 搜索指纹 PS_Search
uint8_t PS_Search(uint8_t BufferID, uint16_t StartPage, uint16_t PageNum, SearchResult *p)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                    // 命令包标识
    SendLength(0x08);
    Sendcmd(0x04);
    MYUSART_SendData(BufferID);
    MYUSART_SendData(StartPage >> 8);
    MYUSART_SendData(StartPage);
    MYUSART_SendData(PageNum >> 8);
    MYUSART_SendData(PageNum);
    temp = 0x01 + 0x08 + 0x04 + BufferID
         + (StartPage >> 8) + (uint8_t)StartPage
         + (PageNum >> 8) + (uint8_t)PageNum;
    SendCheck(temp);
    data = JudgeStr(2000);
    if(data)
    {
    ensure = data[9];
    p->pageID   = (data[10] << 8) + data[11];
    p->mathscore = (data[12] << 8) + data[13];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 合并特征（生成模板）PS_RegModel
uint8_t PS_RegModel(void)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                       // 命令包标识
    SendLength(0x03);
    Sendcmd(0x05);
    temp = 0x01 + 0x03 + 0x05;
    SendCheck(temp);
    data = JudgeStr(2000);
    
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 储存模板 PS_StoreChar
uint8_t PS_StoreChar(uint8_t BufferID, uint16_t PageID)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                      //命令包标识
    SendLength(0x06);
    Sendcmd(0x06);
    MYUSART_SendData(BufferID);
    MYUSART_SendData(PageID >> 8);
    MYUSART_SendData(PageID);
    temp = 0x01 + 0x06 + 0x06 + BufferID
         + (PageID >> 8) + (uint8_t)PageID;
    SendCheck(temp);
    data = JudgeStr(2000);
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 删除模板 PS_DeletChar
uint8_t PS_DeletChar(uint16_t PageID, uint16_t N)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(0x07);
    Sendcmd(0x0C);
    MYUSART_SendData(PageID >> 8);
    MYUSART_SendData(PageID);
    MYUSART_SendData(N >> 8);
    MYUSART_SendData(N);
    temp = 0x01 + 0x07 + 0x0C
         + (PageID >> 8) + (uint8_t)PageID
         + (N >> 8) + (uint8_t)N;
    SendCheck(temp);
    data = JudgeStr(2000);
    
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 清空指纹库 PS_Empty
uint8_t PS_Empty(void)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(0x03);
    Sendcmd(0x0D);
    temp = 0x01 + 0x03 + 0x0D;
    SendCheck(temp);
    data = JudgeStr(2000);
    
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 写系统寄存器 PS_WriteReg
uint8_t PS_WriteReg(uint8_t RegNum, uint8_t DATA)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(0x05);
    Sendcmd(0x0E);
    MYUSART_SendData(RegNum);
    MYUSART_SendData(DATA);
    temp = RegNum + DATA + 0x01 + 0x05 + 0x0E;
    SendCheck(temp);
    data = JudgeStr(2000);
    
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 读系统基本参数 PS_ReadSysPara
uint8_t PS_ReadSysPara(SysPara *p)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(0x03);
    Sendcmd(0x0F);
    temp = 0x01 + 0x03 + 0x0F;
    SendCheck(temp);
    data = JudgeStr(1000);
    if(data)
    {
    ensure = data[9];
    p->PS_max = (data[14] << 8) + data[15];
    p->PS_level = data[17];
    p->PS_addr = (data[18] << 24) + (data[19] << 16) + (data[20] << 8) + data[21];
    p->PS_size = data[23];
    p->PS_N = data[25];
    }
    else
    {
        ensure = 0xff;
    }
    if(ensure == 0x00)
    {
    printf("\r\n模块最大指纹容量=%d", p->PS_max);
    printf("\r\n对比等级=%d", p->PS_level);
    printf("\r\n地址=%x", p->PS_addr);
    printf("\r\n波特率=%d", p->PS_N * 9600);
    }
    else
    {
        printf("\r\n%s", EnsureMessage(ensure));
    }
    return ensure;
}

    // 设置模块地址 PS_SetAddr
uint8_t PS_SetAddr(uint32_t PS_addr)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(0x07);
    Sendcmd(0x15);
    MYUSART_SendData(PS_addr >> 24);
    MYUSART_SendData(PS_addr >> 16);
    MYUSART_SendData(PS_addr >> 8);
    MYUSART_SendData(PS_addr);
    temp = 0x01 + 0x07 + 0x15
         + (uint8_t)(PS_addr >> 24) + (uint8_t)(PS_addr >> 16)
         + (uint8_t)(PS_addr >> 8) + (uint8_t)PS_addr;
    SendCheck(temp);
    AS608Addr = PS_addr;                                //发送完指令，更换地址
    data = JudgeStr(2000);
    
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    AS608Addr = PS_addr;
    return ensure;
}

    // 写记事本 PS_WriteNotepad
uint8_t PS_WriteNotepad(uint8_t NotePageNum, uint8_t *Byte32)
{
    uint16_t temp = 0;
    uint8_t  ensure, i;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(36);
    Sendcmd(0x18);
    MYUSART_SendData(NotePageNum);
    for(i = 0; i < 32; i++)
    {
    MYUSART_SendData(Byte32[i]);
    temp += Byte32[i];
    }
    temp = 0x01 + 36 + 0x18 + NotePageNum + temp;
    SendCheck(temp);
    data = JudgeStr(2000);
    if(data)
    {
        ensure = data[9];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 读记事PS_ReadNotepad
uint8_t PS_ReadNotepad(uint8_t NotePageNum, uint8_t *Byte32)
{
    uint16_t temp;
    uint8_t  ensure, i;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(0x04);
    Sendcmd(0x19);
    MYUSART_SendData(NotePageNum);
    temp = 0x01 + 0x04 + 0x19 + NotePageNum;
    SendCheck(temp);
    data = JudgeStr(2000);
    if(data)
    {
    ensure = data[9];
    for(i = 0; i < 32; i++)
    {
      Byte32[i] = data[10 + i];
    }
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 高速搜索PS_HighSpeedSearch
uint8_t PS_HighSpeedSearch(uint8_t BufferID, uint16_t StartPage, uint16_t PageNum, SearchResult *p)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(0x08);
    Sendcmd(0x1b);
    MYUSART_SendData(BufferID);
    MYUSART_SendData(StartPage >> 8);
    MYUSART_SendData(StartPage);
    MYUSART_SendData(PageNum >> 8);
    MYUSART_SendData(PageNum);
    temp = 0x01 + 0x08 + 0x1b + BufferID
         + (StartPage >> 8) + (uint8_t)StartPage
         + (PageNum >> 8) + (uint8_t)PageNum;
    SendCheck(temp);
    data = JudgeStr(2000);
    if(data)
    {
    ensure = data[9];
    p->pageID 	= (data[10] << 8) + data[11];
    p->mathscore = (data[12] << 8) + data[13];
    }
    else
    {
        ensure = 0xff;
    }
    return ensure;
}

    // 读有效模板个数 PS_ValidTempleteNum
uint8_t PS_ValidTempleteNum(uint16_t *ValidN)
{
    uint16_t temp;
    uint8_t  ensure;
    uint8_t  *data;
    SendHead();
    SendAddr();
    SendFlag(0x01);                                     //命令包标识
    SendLength(0x03);
    Sendcmd(0x1d);
    temp = 0x01 + 0x03 + 0x1d;
    SendCheck(temp);
    data = JudgeStr(2000);
    if(data)
    {
    ensure = data[9];
    *ValidN = (data[10] << 8) + data[11];
    }
    else
    {
        ensure = 0xff;
    }
    if(ensure == 0x00)
    {
        printf(" ");
    }
    else
    {
        printf("\r\n%s", EnsureMessage(ensure));
    }
    return ensure;
}

    // 与AS608握手 PS_HandShake
uint8_t PS_HandShake(uint32_t *PS_Addr)
{
    // 重置接收状态
    USART3_RX_STA = 0;
    memset(USART3_RX_BUF, 0, USART3_MAX_RECV_LEN);
    
    // 发送握手包（EF 01 + 4字节地址 + 01 00 00）
    SendHead();
    SendAddr();
    MYUSART_SendData(0X01);
    MYUSART_SendData(0X00);
    MYUSART_SendData(0X00);
    
    // 等待响应
    vTaskDelay(pdMS_TO_TICKS(500));
    
    if(USART3_RX_STA & 0X8000)                          // 接收到数据
    {
        printf("[握手] 接收到响应：");
        for(uint8_t i=0; i<8; i++)
        {
            printf("%02X ", USART3_RX_BUF[i]);
        }
        printf("\r\n");
        
        // 验证应答包格式
        if(USART3_RX_BUF[0] == 0XEF
           && USART3_RX_BUF[1] == 0X01
           && USART3_RX_BUF[6] == 0X07)
        {
            *PS_Addr = (USART3_RX_BUF[2] << 24) + (USART3_RX_BUF[3] << 16)
                       + (USART3_RX_BUF[4] << 8) + (USART3_RX_BUF[5]);
            USART3_RX_STA = 0;
            return 0;
        }
        else
        {
            printf("[握手] 响应格式错误\r\n");
            USART3_RX_STA = 0;
            return 1;
        }
    }
    else
    {
        printf("[握手] 未接收到响应\r\n");
        return 1;
    }
}

    // 模块应答包确认码信息解析
const char *EnsureMessage(uint8_t ensure)
{
    const char *p;
    switch(ensure)
    {
    case  0x00:
    p = "       OK       ";
    break;
    case  0x01:
    p = " 数据包接收错误 ";
    break;
    case  0x02:
    p = "传感器上没有手指";
    break;
    case  0x03:
    p = "录入指纹图像失败";
    break;
    case  0x04:
    p = " 指纹太干或太淡 ";
    break;
    case  0x05:
    p = " 指纹太湿或太糊 ";
    break;
    case  0x06:
    p = "  指纹图像太乱  ";
    break;
    case  0x07:
    p = " 指纹特征点太少 ";
    break;
    case  0x08:
    p = "  指纹不匹配    ";
    break;
    case  0x09:
    p = " 没有搜索到指纹 ";
    break;
    case  0x0a:
    p = "   特征合并失败 ";
    break;
    case  0x0b:
    p = "地址序号超出范围";
    case  0x10:
    p = "  删除模板失败  ";
    break;
    case  0x11:
    p = " 清空指纹库失败 ";
    break;
    case  0x15:
    p = "缓冲区内无有效图";
    break;
    case  0x18:
    p = " 读写FLASH出错  ";
    break;
    case  0x19:
    p = "   未定义错误   ";
    break;
    case  0x1a:
    p = "  无效寄存器号  ";
    break;
    case  0x1b:
    p = " 寄存器内容错误 ";
    break;
    case  0x1c:
    p = " 记事本页码错误 ";
    break;
    case  0x1f:
    p = "    指纹库满    ";
    break;
    case  0x20:
    p = "    地址错误    ";
    break;
    default :
    p = " 返回确认码有误 ";
    break;
    }
    return p;
}

    // 显示确认码错误信息
void ShowErrMessage(uint8_t ensure)
{
    printf("%s\r\n",EnsureMessage(ensure));
}

void Add_FR(void)
{
    uint8_t ensure, processnum = 0;
    uint8_t retry_count = 0;
    g_fp_oper_exit_flag = 0;                                 // 进入函数时强制重置标志
    
    // 最多重试5次，避免无限循环
    while(retry_count < 5 && g_fp_oper_exit_flag == 0)
    {
        switch (processnum)
        {
        case 0:
            printf("    请按手指    \r\n");
            ensure = PS_GetImage();
            if(ensure == 0x00)
            {
                ensure = PS_GenChar(CharBuffer1);
                if(ensure == 0x00)
                {
                    printf( "    指纹正常    \r\n");
                    processnum = 1;
                    retry_count = 0;                        // 重置重试计数
                }
                else 
                {
                    ShowErrMessage(ensure);
                    retry_count++;
                    fp_safe_delay(500);
                }
            }
            else 
            {
                ShowErrMessage(ensure);
                retry_count++;
                fp_safe_delay(500);
            }
            break;

        case 1:
            printf( "    请再次按手指    \r\n");
            ensure = PS_GetImage();
            if(ensure == 0x00)
            {
                ensure = PS_GenChar(CharBuffer2);
                if(ensure == 0x00)
                {
                    printf( "    指纹正常    \r\n");
                    processnum = 2;
                    retry_count = 0;
                }
                else 
                {
                    ShowErrMessage(ensure);
                    processnum = 0;
                    retry_count++;
                    fp_safe_delay(500);
                }
            }
            else 
            {
                ShowErrMessage(ensure);
                retry_count++;
                fp_safe_delay(500);
            }
            break;

        case 2:
            printf( "  对比两次指纹  \r\n");
            ensure = PS_Match();
            if(ensure == 0x00)
            {
                printf("    对比成功    \r\n");
                processnum = 3;
                retry_count = 0;
            }
            else
            {
                printf("    对比失败    \r\n");
                ShowErrMessage(ensure);
                processnum = 0;
                retry_count++;
                fp_safe_delay(500);
            }
            break;

        case 3:
            printf("  生成指纹模板  \r\n");
            fp_safe_delay(500);
            ensure = PS_RegModel();
            if(ensure == 0x00)
            {
                printf("  生成模板成功  \r\n");
                processnum = 4;
                retry_count = 0;
            }
            else
            {
                ShowErrMessage(ensure);
                processnum = 0;
                retry_count++;
                fp_safe_delay(500);
            }
            break;

        case 4:
        {
            printf("  保存指纹模板  \r\n");
            
            // 获取当前有效指纹数，自动分配ID
            uint16_t valid_num = 0;
            PS_ValidTempleteNum(&valid_num);
            ID_NUM = valid_num;                                     // 新指纹ID为当前有效数
            ensure = PS_StoreChar(CharBuffer1, ID_NUM);
            if(ensure == 0x00)
            {
                printf("  ID=%d 保存成功  \r\n", ID_NUM);
                
                // 录入完成，强制退出
                g_fp_oper_exit_flag = 1;
                retry_count = 5;                                    // 终止循环
            }
            else
            {
                ShowErrMessage(ensure);
                processnum = 0;
                retry_count++;
                fp_safe_delay(500);
            }
            break;
        }
        default:
            processnum = 0;
            retry_count++;
            break;
        }
    }
    
    // 退出处理
    if(retry_count >= 5)
    {
        printf(" ");
    }
    g_fp_oper_exit_flag = 0;                                       // 退出函数前重置标志
}

void press_FR(void)
{
    SearchResult seach;
    uint8_t ensure;
    uint8_t n = 0;
    
    g_fp_verify_ok = 0;
    g_fp_oper_exit_flag = 0;
    
    // 循环条件优先检查退出标志，确保一次触发仅执行一次验证
    while(n < 8 && g_fp_oper_exit_flag == 0)
    {
        
        // 每次循环先检查退出标志，确保能立即退出
        if(g_fp_oper_exit_flag == 1)
        {
            break;
        }
        
        ensure = PS_GetImage();
        if(ensure == 0x00)
        {
            ensure = PS_GenChar(CharBuffer1);
            if(ensure == 0x00)
            {
                ensure = PS_HighSpeedSearch(CharBuffer1, 0, 99, &seach);
                if(ensure == 0x00)
                {
                    printf( "  指纹验证成功  ID:%d 吻合度:%d \r\n", seach.pageID, seach.mathscore);
                    n = 8;
                    g_fp_verify_ok = 1;                                                              // 验证成功，设置标志
                    g_fp_oper_exit_flag = 1;                                                         // 验证成功，立即设置退出标志
                    break;                                                                           // 直接退出循环，确保只验证一次
                }
                else
                {
                    printf( "验证失败，请按手指\r\n");
                    n++;
                    fp_safe_delay(500);
                }
            }
        }
        
        // 短延时，降低CPU占用，同时检查退出标志
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    
    // 验证超时/失败也强制设置退出标志
    if(g_fp_verify_ok == 0)
    {
        printf("指纹验证超时/失败\r\n");
        g_fp_oper_exit_flag = 1;
    }
    
    // 仅重置退出标志，保留验证成功标志
    g_fp_oper_exit_flag = 0;
}

void Del_FR(void)
{
    uint8_t  ensure;
    
    g_fp_oper_exit_flag = 0;
    printf("指纹删除模式：K1-选择ID | WKUP-清空 | KEY0-确认删除并退出\r\n");
    
    while(g_fp_oper_exit_flag == 0)
    {
        key = key_scan(0);
        
        // 每次按键扫描后先检查退出标志
        if(g_fp_oper_exit_flag == 1)
        {
            break;
        }
        
        if(key == KEY1_PRES)
        {
            key = 0;
            if(ID_NUM > 0)
            {
                ID_NUM--;
                printf("已选择删除ID=%d（按KEY0确认删除）\r\n",ID_NUM);
            }
            fp_safe_delay(200);
        }
        else if(key == WKUP_PRES)
        {
            key = 0;
            ID_NUM = 0;
            ensure = PS_Empty();
            if(ensure == 0)
            {
                printf("指纹库已清空,ID=%d\r\n",ID_NUM);
            }
            fp_safe_delay(200);
        }
        else if(key == KEY0_PRES)
        {
            key = 0;
            ensure = PS_DeletChar(ID_NUM, 1);
            if(ensure == 0)
            {
                printf( "  ID=%d 删除成功  \r\n", ID_NUM);
            }
            else
            {
                ShowErrMessage(ensure);
            }
            
            // 确认删除后立即设置退出标志，确保只执行一次删除
            g_fp_oper_exit_flag = 1;
            printf("退出指纹删除模式\r\n");
            break;                                                      // 直接退出循环
        }
        
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    
    // 函数退出前统一重置标志
    g_fp_oper_exit_flag = 0;
    key = 0;
}


