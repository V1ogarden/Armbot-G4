#include "main.h"
#include "usart.h"
#include <string.h>

#define RX_BUF_SIZE 20

// 统一缓冲区大小，彻底解决之前 5 字节溢出导致的灾难
char rx_data[RX_BUF_SIZE] = {0}; 
char rx_cmd[RX_BUF_SIZE] = {0};  
char rx_eula[RX_BUF_SIZE] = {0}; 

// HAL 库专属：DMA + 空闲中断超级回调函数
// 当串口接收到一帧数据且总线空闲时，会自动跳入这里
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart1)
    {
        // 1. 安全截断：给收到的数据末尾强行补 '\0'，防止当成字符串处理时越界
        if (Size < RX_BUF_SIZE) {
            rx_data[Size] = '\0';
        } else {
            rx_data[RX_BUF_SIZE - 1] = '\0';
        }

        // 2. 帧头帧尾校验，并安全拷贝
        if (rx_data[0] == 'i' && rx_data[Size - 1] == 'd')
        {
            strncpy(rx_eula, rx_data, sizeof(rx_eula) - 1);
        }
        else if (rx_data[0] == 'b' && rx_data[Size - 1] == 'e')
        {
            strncpy(rx_cmd, rx_data, sizeof(rx_cmd) - 1);
        }

        // 3. 重新开启 DMA 空闲中断接收，准备抓取下一帧
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, (uint8_t *)rx_data, RX_BUF_SIZE);
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT); 
    }
}