/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "XYZtoAngles.h"
#include "Servos.h"
#include "Delay.h"
#include "itt.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

//extern uint8_t rxdata[];
//extern uint8_t rxdat;
//extern unsigned char p_rx;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t current_mode=0;
uint8_t target_mode=0;

float angle1_lseek;
float angle4_lseek;
float angle5_lseek;
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
	
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	
	HAL_UART_Receive_IT(&huart1,&rxdat,1);
	delay_init(); 
	
	Servos_Init();
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
			float speed=0.04;
			if (strlen(rx_cmd) >= 3 && rx_cmd[0] == 'b' && rx_cmd[2] == 'e')
			{
				if(current_mode==0)
				{
					if(rx_cmd[1]=='u')
					{
						target_XYZ.z+=speed;
					}
					
					else if (rx_cmd[1]=='d')
					{
						target_XYZ.z-=speed;
					}
					
					else if(rx_cmd[1]=='f')
					{
						target_XYZ.x+=speed;
					}
					else if(rx_cmd[1]=='b')
					{
						target_XYZ.x-=speed;
					}
					else if(rx_cmd[1]=='l')
					{
						target_XYZ.y+=speed;
					}
					else if(rx_cmd[1]=='r')
					{
						target_XYZ.y-=speed;
					}
					else if(rx_cmd[1]=='m')
					{
						Servos_Init();
					}
					else if(rx_cmd[1]=='U')
					{
						angle4_temp+=0.25;
					}
					else if(rx_cmd[1]=='D')
					{
						angle4_temp-=0.25;
					}
					else if(rx_cmd[1]=='R')
					{
						target_angles.angle5++;
					}
					else if(rx_cmd[1]=='L')
					{
						target_angles.angle5--;
					}
					else if(rx_cmd[1]=='O')
					{
						target_angles.angle6--;
					}
					else if(rx_cmd[1]=='C')
					{
						target_angles.angle6++;
					}
					else if(rx_cmd[1]=='T')
					{
						angle1_lseek=current_angles.angle1;
						angle4_lseek=current_angles.angle4;
						angle5_lseek=current_angles.angle5;
						target_mode=1;
					}
				}
				else if(current_mode==1)
				{
					
					int roll,pitch,yaw;
					sscanf(rx_eula,"i,%d,%d,%d,d",&roll,&pitch,&yaw);
					
					target_angles.angle1=yaw*2+angle1_lseek;
					target_angles.angle4=pitch+angle4_lseek;
					target_angles.angle5=-roll+angle5_lseek;
//					char tp[20];
//					sprintf(tp,"a1:%d,a4:%d,a5:%d\n",(int)current_angles.angle1,(int)current_angles.angle4,(int)current_angles.angle5);
//					HAL_UART_Transmit(&huart1,(uint8_t*)rx_eula,strlen(rx_eula)+2,20);
//					HAL_UART_Transmit(&huart1,(uint8_t*)tp,strlen(tp),20);			

					if(rx_cmd[1]=='t')
					{
						target_mode=0;
					}

				}
			}

			if(current_mode!=target_mode)
			{
				if(current_mode==1&&target_mode==0)
				{
					
					float r,h;										

					forward_kinematics_full(&target_angles, &target_XYZ);

				}
				current_mode=target_mode;
			}
		  Servos_Update();

			delay_ms(10);
			
			//HAL_UART_Transmit(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size, uint32_t Timeout)
//			HAL_UART_Transmit(&huart1,(uint8_t *)"HELLO",5,50);	
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */





/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

//can you feel me?
