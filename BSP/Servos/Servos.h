#ifndef __SERVOS_H
#define __SERVOS_H

#include "main.h"
#include "XYZtoAngles.h"

extern float angle4_temp;

typedef struct angles_struct
{
	float angle1;
	float angle2;
	float angle3;
	float angle4;
	float angle5;
	float angle6;
}angles_struct;

typedef struct coord coord; //声明坐标结构体

extern angles_struct current_angles;

extern angles_struct target_angles;

extern coord target_XYZ;

void SetServoAngle(int8_t index, float angle);

void Servos_Init(void);

void Servos_Update(void);

#endif
