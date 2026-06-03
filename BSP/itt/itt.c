#include "main.h"
#include "usart.h"
#include "XYZtoAngles.h"
#include <string.h>  // 需包含strcpy函数的头文件

char rx_data[20] = {0};       // 接收缓冲区
uint8_t rxdat = 0;            // 当前接收的字节
unsigned char rx_pointer = 0; // 接收指针
char rx_end = 0;              // 当前帧预期的结束符
char rx_cmd[5] = {0};        // 存储"b...e"帧
char rx_eula[20];       // 存储"i...d"帧

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        // 检查缓冲区是否溢出（预留1位给终止符）
        if (rx_pointer >= sizeof(rx_data) - 1)
        {
            rx_pointer = 0;  // 溢出重置
        }

        // 存储当前接收的字节
        rx_data[rx_pointer++] = rxdat;

        // 处理起始位
        if (rx_pointer == 1)
        {
            if (rxdat == 'i')
            {
                rx_end = 'd';  // 预期结束符'd'
            }
            else if (rxdat == 'b')
            {
                rx_end = 'e';  // 预期结束符'e'
            }
            else
            {
                rx_pointer = 0;  // 无效起始位，丢弃
            }
        }

        // 处理结束符（当前字节是预期的结束符）
        if (rxdat == rx_end)
        {
            rx_data[rx_pointer] = '\0';  // 添加字符串终止符
            
            if (rx_data[0] == 'i')
            {
                strcpy(rx_eula, rx_data);
            }
            else if (rx_data[0] == 'b')
            {
                strcpy(rx_cmd, rx_data);
            }
            rx_pointer = 0;  // 重置指针
        }
        // 重新启动UART中断接收，确保持续接收
        HAL_UART_Receive_IT(&huart1, &rxdat, 1);
				
    }
}