#ifndef __XYZTOANGLES_H__
#define __XYZTOANGLES_H__

	// 机械臂参数（单位：cm）
#define L1 10  // 肩部长度
#define L2 9.5  // 肘部长度
#define L3 L1+L2 //基座到末端总长度
#define L0 0   // 基座到肩部的高度

// 定义各关节角度限制（单位：°）
#define THETA1_MIN -135.0
#define THETA1_MAX 135.0
#define THETA2_MIN -20.0
#define THETA2_MAX 180.0
#define THETA3_MIN -120.0
#define THETA3_MAX 20.0
#define THETA4_MIN 20.0
#define THETA4_MAX 180.0
#define THETA5_MIN 0.0
#define THETA5_MAX 180.0
#define THETA6_MIN 10.0
#define THETA6_MAX 65.0

#include "main.h"
#include "Servos.h"

typedef struct coord
{
    float x;
    float y;
    float z;
}coord;

typedef struct angles_struct angles_struct;

extern coord current_XYZ;

void inverse_kinematics_optimal(coord* XYZ,angles_struct* angles);

void forward_kinematics_full(angles_struct* angles, coord* result);

#endif
