#ifndef __MY_MOTOR_H__
#define __MY_MOTOR_H__

#include "zf_common_headfile.h"

//#define MAX_DUTY                 (100 )                                              // ???? MAX_DUTY% ?????

// 定义电机DIR与PWM
#define MOTOR1_DIR               (C9)
#define MOTOR1_PWM               (PWM2_MODULE1_CHA_C8)//左前

#define MOTOR2_DIR               (C7 )
#define MOTOR2_PWM               (PWM2_MODULE0_CHA_C6)//右前

#define MOTOR3_DIR               (C10)
#define MOTOR3_PWM               (PWM2_MODULE2_CHB_C11)//右后

#define MOTOR4_DIR               (D2)
#define MOTOR4_PWM               (PWM2_MODULE3_CHB_D3)//左后

// ==========================================
// 全局变量声明 (全部升级为 float 高精度！)
// ==========================================
extern float Pwm_out[4];          // 名字和类型对齐 .c 文件
extern float motor_bias_last[4];  // 类型对齐 .c 文件
extern float motor_bias_last2[4]; // 类型对齐 .c 文件
extern int motor_left_pwm;
extern int motor_right_pwm;
extern float Kp_base[4];
extern float Ki_base[4];
extern float Kd_base[4];
extern float smc_comp[4];

extern float v_w[4];              // 关键！四个轮子的目标速度数组，改为浮点
extern float target_vx;           // 关键！全局目标 X 速度，改为浮点
extern float target_vy;           // 关键！全局目标 Y 速度，改为浮点
extern float w;                   // 关键！新增全局角速度 w

//extern float  target_x_pos;
//extern float  target_y_pos;

// ==========================================
// 函数声明
// ==========================================
// 电机初始化与控制
void my_motor_init(void);
void motor_set_duty(uint8_t motor_num, int16_t duty);
void motor_control_1(void);
void control_system_init(void);

// 运动解算与顶层控制
// ?? 已修复：将原来的 v_y, v_x 纠正为 v_x, v_y，防止方向错乱！
void car_omni(float v_x, float v_y, float w); 
void Cascade_Control(float target_x_pos, float target_y_pos, int target_angle);
void pos_clear(void);

// 中断服务函数
void pit_handler_0(void);
void clear_speed_ramp(void);

#endif