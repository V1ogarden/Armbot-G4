#include <math.h>
#include "Servos.h"
#include "XYZtoAngles.h"
#include "main.h"

#define PI 3.1415926

coord current_XYZ={0,0,L3};

/**
 * 计算逆运动学最优解，加入关节角度约束和优化肘部反转
 */
void inverse_kinematics_optimal(coord* XYZ, angles_struct* angles) 
{
    float current_theta1 = angles->angle1;
    float current_theta2 = angles->angle2;
    float current_theta3 = angles->angle3;

    // 计算末端在水平面上的距离和相对于肩部的高度
    float r = sqrt(XYZ->x * XYZ->x + XYZ->y * XYZ->y);
    float h = XYZ->z - L0;

    // 计算底座旋转角度（所有候选解均相同）
    float theta1 = atan2(XYZ->y, XYZ->x) * 180.0 / PI;

    // 计算 D 值（余弦定理），并限制其范围以防止浮点误差问题
    float D = (r * r + h * h - L1 * L1 - L2 * L2) / (2 * L1 * L2);
    if (D < -1.0) D = -1.0;
    if (D > 1.0) D = 1.0;

    // 计算 Elbow Down（肘下解）对应的 θ3 和 θ2
    float theta3_down = acos(D) * 180.0 / PI;
    float sin_theta3_down = sin(theta3_down * PI / 180.0);
    float d = sqrt(r * r + h * h);
    float beta = 0.0f;
    if (d > 1e-6f) 
		{
        beta = asin((L2 * sin_theta3_down) / d) * 180.0 / PI;
    }
    float alpha = atan2(h, r) * 180.0 / PI;
    float theta2_down = alpha - beta;
		
    // 计算 Elbow Up（肘上解）对应的 θ3 和 θ2
    float theta3_up = -theta3_down;
    float theta2_up = alpha + beta;

    // 检查候选解是否满足关节角度约束
    int valid_down = 1, valid_up = 1;
    if (theta1 < THETA1_MIN || theta1 > THETA1_MAX)
        valid_down = valid_up = 0;
    if (theta2_down < THETA2_MIN || theta2_down > THETA2_MAX)
        valid_down = 0;
    if (theta3_down < THETA3_MIN || theta3_down > THETA3_MAX)
        valid_down = 0;
    if (theta2_up < THETA2_MIN || theta2_up > THETA2_MAX)
        valid_up = 0;
    if (theta3_up < THETA3_MIN || theta3_up > THETA3_MAX)
        valid_up = 0;

    // 优先选择肘上解
    if (valid_up) 
		{
        angles->angle1 = theta1;
        angles->angle2 = theta2_up;
        angles->angle3 = theta3_up;
    }
    else if (valid_down) 
		{
        angles->angle1 = theta1;
        angles->angle2 = theta2_down;
        angles->angle3 = theta3_down;
    }
    else {
        // 如果两者都不在允许范围内，将肘上解夹持到允许范围内
        float clamped_theta1 = fmin(fmax(theta1, THETA1_MIN), THETA1_MAX);
        float clamped_theta2 = fmin(fmax(theta2_up, THETA2_MIN), THETA2_MAX);
        float clamped_theta3 = fmin(fmax(theta3_up, THETA3_MIN), THETA3_MAX);
        angles->angle1 = clamped_theta1;
        angles->angle2 = clamped_theta2;
        angles->angle3 = clamped_theta3;
    }
}

float r,h;

//void vertical_inverse_kinematics(coord* XYZ, angles_struct* angles, float* r_out, float* z_out)
//{
//    // 计算垂直平面的几何量
//    float r = sqrtf(XYZ->x * XYZ->x + XYZ->y * XYZ->y);
//    float h = XYZ->z - L0;

//    // 反解 θ2、θ3
//    float D = (r*r + h*h - L1*L1 - L2*L2) / (2 * L1 * L2);
//    if (D > 1.0f) D = 1.0f;
//    if (D < -1.0f) D = -1.0f;

//    float theta3 = acosf(D);
//    float theta2 = atan2f(h, r) - atan2f(L2 * sinf(theta3), L1 + L2 * cosf(theta3));

//    // 输出角度（°）
//    angles->angle2 = theta2 * 180.0f / PI;
//    angles->angle3 = theta3 * 180.0f / PI;

//    // 输出对应的末端r和z
//    *r_out = L1 * cosf(theta2) + L2 * cosf(theta2 + theta3);
//    *z_out = L0 + L1 * sinf(theta2) + L2 * sinf(theta2 + theta3);
//}

void forward_kinematics_full(angles_struct* angles, coord* result)
{
    // 1. 角度转换：度 → 弧度（三角函数需弧度制）
    float angle1_rad = angles->angle1 * PI / 180.0f;  // 底座旋转角（绕Z轴）
    float angle2_rad = angles->angle2 * PI / 180.0f;  // 肩部俯仰角（绕Y轴，影响上下）
    float angle3_rad = angles->angle3 * PI / 180.0f;  // 肘部俯仰角（绕Y轴，与angle2叠加）

    // 2. 计算小臂相对于肩部的总角度（angle2 + angle3）
    float total_angle_rad = angle2_rad + angle3_rad;  // 大臂+小臂的总旋转角

    // 3. 计算末端在“肩部坐标系”中的位置（未考虑底座旋转）
    // 肩部坐标系：原点在肩部关节，X轴与底座X轴一致，Z轴向上
    float x_shoulder = L1 * cosf(angle2_rad) + L2 * cosf(total_angle_rad);  // 水平方向（前后）
    float z_shoulder = L0 + L1 * sinf(angle2_rad) + L2 * sinf(total_angle_rad);  // 垂直方向（上下）
    // Y方向在肩部坐标系中为0（因angle2/3仅在XZ平面运动）

    // 4. 叠加底座旋转（angle1）的影响，转换到“底座坐标系”
    // 底座旋转会让X/Y坐标绕Z轴旋转angle1角度
    result->x = x_shoulder * cosf(angle1_rad);  // X = 肩部X * cos(angle1)
    result->y = x_shoulder * sinf(angle1_rad);  // Y = 肩部X * sin(angle1)（因肩部Y=0）
    result->z = z_shoulder;  // Z坐标不受底座旋转影响
}






