#include "UART.h"
#include <stdlib.h>

// 串口接收缓冲区：存储串口收到的一整包数据，大小由 USART_RECEIVE_LENGTH 决定
uint8_t UART_Buff[USART_RECEIVE_LENGTH];

// 记录当前已经接收到的数据长度（字节数）
int UART_Buff_Length;
// 解析出来的 16位数据（和你Python发送的x对应）
uint16_t data1;
// 全局变量：用于存放串口接收到的数据（示例中默认存第一个字节）
uint8_t gEchoData;
volatile float actual_x;

/**
 * @brief  串口格式化打印函数（类似C语言printf），支持变量输出
 * @param  uart: 串口号（UART0/UART1等）
 * @param  format: 格式化字符串，如"num:%d\r\n"
 * @return 无
 */
void UART_Printf(UART_Regs *uart, char *format, ...)
{
    char String[64] = {0};  // 临时字符串缓冲区，存放拼接后的打印内容
    va_list arg;            // 可变参数列表

    va_start(arg, format);          // 初始化可变参数
    vsprintf(String, format, arg);   // 将可变参数拼接成完整字符串
    va_end(arg);                    // 结束可变参数处理

    uint8_t Length = strlen(String); // 获取要发送的字符串长度
    // 循环逐个字节发送
    for(uint8_t i = 0; i < Length; i++)
    {
        // 发送单个字符
        DL_UART_Main_transmitData(uart, String[i]);
        // 等待当前字节发送完成，再发送下一个（保证发送不乱码）
        while (DL_UART_isBusy(uart) == true);
    }
}

/**
 * @brief  空闲定时器中断服务函数（配置为10ms溢出）
 * @note   10ms没收到新数据 → 定时器溢出 → 判定一帧数据接收完成
 */
void TIMG12_IRQHandler(void)
{
    // 判断定时器中断类型
    switch( DL_TimerG_getPendingInterrupt(TIMG12) )
    {
        // 定时器溢出中断（10ms时间到）
        case DL_TIMER_IIDX_ZERO:
        {
            // 调用接收完成回调函数，通知用户处理数据
            HAL_UARTEx_RxEventCallback(UART_Buff_Length);
            // 接收长度清零，准备接收下一帧数据
            UART_Buff_Length = 0;
        } break;

        default: break;
    }
}

/**
 * @brief  串口0中断服务函数（每收到1个字节触发一次）
 */
void UART0_IRQHandler(void)
{
    uint8_t RecvDATA = 0;  // 临时存储接收到的单个字节数据

    // 判断串口中断类型
    switch( DL_UART_getPendingInterrupt(UART0) )
    {
        // 串口接收中断（收到了1个字节数据）
        case DL_UART_IIDX_RX:
        {
            // 读取硬件接收到的数据
            RecvDATA = DL_UART_Main_receiveData(UART0);

            // 防止缓冲区溢出：如果缓冲区没满，才存储数据
            if (UART_Buff_Length < USART_RECEIVE_LENGTH - 1)
            {
                // 将收到的字节存入接收缓冲区
                UART_Buff[UART_Buff_Length ++] = RecvDATA;
                // 字符串结束符，方便直接当字符串使用
                UART_Buff[UART_Buff_Length] = '\0';
            }

            // ===================== 核心 =====================
            // 收到1个字节，就重置10ms空闲定时器
            // 只要持续收数据，定时器永远不会溢出
            // ================================================
            DL_Timer_stopCounter (TIMG12);   // 先停止定时器
            DL_Timer_startCounter(TIMG12);   // 再启动定时器（重置计时）
        }
        break;

        // 其他中断类型不处理
        default:
        break;
    }
}

/**
 * @brief  初始化串口空闲接收功能（开启中断）
 */
void UART_IDLE_Init(void)
{
    // 清除串口0中断挂起标志
    NVIC_ClearPendingIRQ(UART0_INT_IRQn);
    // 使能串口0中断（必须开启，才能接收数据）
    NVIC_EnableIRQ(UART0_INT_IRQn);

    // 清除定时器中断挂起标志
    NVIC_ClearPendingIRQ(TIMG12_INT_IRQn);
    // 使能定时器中断（必须开启，才能判断接收完成）
    NVIC_EnableIRQ(TIMG12_INT_IRQn);
}

/**
 * @brief  串口一帧数据接收完成回调函数
 * @param  Size: 接收到的数据长度
 * @note   用户在这里写自己的逻辑：解析数据、控制外设等
 */
// void HAL_UARTEx_RxEventCallback(uint16_t Size)
// {
//    // 默认：把收到的第一个字节存到全局变量 gEchoData
//    // gEchoData = UART_Buff[0];

// // 将接收到的字符串 转成 整数
// // "66" → 66   "123" → 123
//     gEchoData = atoi((char *)UART_Buff);   
// // 收到一次发一次！
//    UART_Printf(UART0,"rx_data:%d\r\n", gEchoData);
// }


void HAL_UARTEx_RxEventCallback(uint16_t Size)
{
    // 帧长度 = 5 字节
    if(Size == 5)
    {
        // 校验帧头 0xAA + 帧尾 0x55
        if(UART_Buff[0] == 0xAA && UART_Buff[4] == 0x55)
        {
            uint8_t high = UART_Buff[1];    // 数据高8位
            uint8_t low  = UART_Buff[2];    // 数据低8位
            uint8_t checksum = UART_Buff[3];// 校验和

            // 校验和核对（和发送端一致）
            if((high + low) == checksum)
            {
                // 解析出最终 16 位数据
                data1 = ((uint16_t)high << 8) | low;
                actual_x=data1;  // 视觉传回的当前X，自动转float,作为pid反馈量
            }
        }
    }
}