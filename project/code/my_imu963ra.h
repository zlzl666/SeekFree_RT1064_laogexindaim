#ifndef __MY_IMU963RA_H
#define __MY_IMU963RA_H

#include "zf_common_headfile.h"
#include "math.h"

// 三轴数据结构体（陀螺仪/加速度计通用）
typedef struct {
    float Xdata;
    float Ydata;
    float Zdata;
} gyro_param_t;

// ========================================================
// 外部函数声明
// ========================================================
void my_imu963ra_init(void);    // IMU 初始化（含滤波参数）
void get_imu(void);             // IMU 数据采集与处理
float process_gyro_z_data(float gyro_z);  // Z轴角速度滤波处理

// ========================================================
// 外部全局变量声明
// ========================================================
// 传感器核心参数
extern gyro_param_t Gyro_Bias;     // 陀螺仪零偏
extern gyro_param_t Gyro_Angle;    // 陀螺仪角度
extern gyro_param_t Acc_Angle;     // 加速度计角度
extern gyro_param_t Fusion_Angle;  // 融合角度

// 滤波后传感器数据
extern float tra_acc_x, tra_acc_y, tra_acc_z;    // 加速度
extern  float tra_gyro_x, tra_gyro_y, tra_gyro_z;  // 角速度
extern float tra_vel_x, tra_vel_y;               // 积分速度

// 角度控制变量
extern float angle_before_turn;   // 转向前角度
extern float angle_turn;          // 目标转向角
extern  float Angle_now;           // 当前角度

extern float imu_vx, imu_vy;

#endif