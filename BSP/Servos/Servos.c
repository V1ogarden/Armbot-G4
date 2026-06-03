#include "main.h"
#include "tim.h"
#include "Servos.h"
#include "XYZtoAngles.h"
#include "usart.h"
#include <math.h>

float angle4_temp=0;

angles_struct current_angles={0,90,0,90,180,60};

angles_struct target_angles={0,90,0,90,180,60};

coord target_XYZ={0,0,L3};

extern uint8_t current_mode;

void SetServoAngle(int8_t index, float angle)
{
		index--;
    if (index >= 6) return; // 防止越界
		
    // 偏差数组（单位：度）
    static float servo_offset[6] = {135.0f, 40.0f, 150.0f, 0.0f, 0.0f, 90.0f};

    // 校正后的角度
    float corrected_angle = angle + servo_offset[index];

    // 限制角度范围
    if (corrected_angle < 0.0f) corrected_angle = 0.0f;
    if (corrected_angle > 270.0f) corrected_angle = 270.0f;
		
    // 计算CCR值 
		
		uint16_t CCRx;
    if(index==2||index==3||index==4||index==5)
		{
			CCRx = (200.0 / 180.0) * corrected_angle + 50;
		}
		else 
		{
			CCRx = (200.0 / 270.0) * corrected_angle + 50;
		}
		
    // 设置到对应通道
    switch(index) {
        case 0: __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, CCRx); break;
        case 1: __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, CCRx); break;
        case 2: __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, CCRx); break;
        case 3: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, CCRx); break;
        case 4: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, CCRx); break;
        case 5: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, CCRx); break;
    }
}

void Servos_Init()
{
		target_XYZ.x=0;
		target_XYZ.y=0;
		target_XYZ.z=L3;

		inverse_kinematics_optimal(&current_XYZ,&current_angles);
		SetServoAngle(1, current_angles.angle1);
		SetServoAngle(2, current_angles.angle2);
		SetServoAngle(3, current_angles.angle3);

		current_XYZ.x=target_XYZ.x;
		current_XYZ.y=target_XYZ.y;
		current_XYZ.z=target_XYZ.z;
}

void Servos_Update()
{
		
	if (current_mode==1)
    {
       // 驱动角度1（yaw）
			if (target_angles.angle1 >= THETA1_MIN && target_angles.angle1 <= THETA1_MAX)
			{
				SetServoAngle(1, target_angles.angle1);
				current_angles.angle1 = target_angles.angle1;
			}

      // 驱动角度4（pitch）
      if (target_angles.angle4 >= THETA4_MIN && target_angles.angle4 <= THETA4_MAX)
      {
				SetServoAngle(4, target_angles.angle4);
        current_angles.angle4 = target_angles.angle4;
      }
      // 驱动角度5（roll）
      if (target_angles.angle5 >= THETA5_MIN && target_angles.angle5 <= THETA5_MAX)
      {
        SetServoAngle(5, target_angles.angle5);
        current_angles.angle5 = target_angles.angle5;
      }
		}
		
		
		else if(current_mode==0)
		{
			
			target_angles.angle4=180-(current_angles.angle2)+(-current_angles.angle3)-15+angle4_temp;
			
			if(sqrt(target_XYZ.x*target_XYZ.x+target_XYZ.y*target_XYZ.y+target_XYZ.z*target_XYZ.z)<=L3)   //如果目标点到原点的距离小于等于机械臂总长度，则机械臂转动到目标坐标点
			{
				inverse_kinematics_optimal(&target_XYZ,&target_angles);
				
				SetServoAngle(1, target_angles.angle1);
				SetServoAngle(2, target_angles.angle2);
				SetServoAngle(3, target_angles.angle3);
				
				current_XYZ.x=target_XYZ.x;
				current_XYZ.y=target_XYZ.y;
				current_XYZ.z=target_XYZ.z;
				
				current_angles.angle1=target_angles.angle1;
				current_angles.angle2=target_angles.angle2;
				current_angles.angle3=target_angles.angle3;		
			}
			else
			{
				target_XYZ.x=current_XYZ.x;
				target_XYZ.y=current_XYZ.y;
				target_XYZ.z=current_XYZ.z;
			}
			
			
			if(target_angles.angle4>=THETA4_MIN&&target_angles.angle4<=THETA4_MAX)
			{
				SetServoAngle(4, target_angles.angle4);
				current_angles.angle4=target_angles.angle4;
			}
			else
			{
				target_angles.angle4=current_angles.angle4;
			}
				
			
			if(target_angles.angle5>=THETA5_MIN&&target_angles.angle5<=THETA5_MAX)
			{
				SetServoAngle(5, target_angles.angle5);
				current_angles.angle5=target_angles.angle5;
			}
			else
			{
				target_angles.angle5=current_angles.angle5;
			}
			
			
			
			if(target_angles.angle6>=THETA6_MIN&&target_angles.angle6<=THETA6_MAX)
			{
				SetServoAngle(6, target_angles.angle6);
				current_angles.angle6=target_angles.angle6;
			}
			else
			{
				target_angles.angle6=current_angles.angle6;
			}
		}
	
}
