#ifndef __ITT_H
#define __ITT_H

#include "main.h"

extern char rx_data[];
extern uint8_t rxdat;
extern unsigned char rx_pointer;
extern char rx_cmd[]; 
extern char rx_eula[];

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

#endif
