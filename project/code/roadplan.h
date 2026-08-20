#ifndef _ROADPLAN_H_
#define _ROADPLAN_H_

#include "zf_common_headfile.h"

#define MIN_DISTANCE_THRESHOLD    0.5f 
/*************************全局变量声明*************************/



typedef enum {
    CONTROL_MODE_GLOBAL_POS = 0,  // 全局定位控制模式
    CONTROL_MODE_ATTITUDE  =1 ,     // 姿态控制模式
	    CONTROL_MODE_COMPENSATION = 2,     // 补偿模式（新增：全局→姿态之间的过渡）
} CarControlMode;

// 全局坐标变量（外部可访问）
extern int32_t curr_x ;          // 车模当前X坐标
extern int32_t curr_y ;           // 车模当前Y坐标
extern int32_t target_x_point;        // 目标点X坐标
extern int32_t target_y_point;      // 目标点Y坐标
extern CarControlMode car_mode;   // 当前控制模式
extern int32_t dx_point;
extern int32_t dy_point;          //坐标差值
extern float dx_pos;
extern float dy_pos;
extern uint8_t attitude_flag;
extern float    target_angle;
extern int32_t target_z_point;
extern uint8_t  motor_init_flag;
extern uint8_t  open_init_flag;

extern uint8_t  last_buchang_flag;
/*************************函数声明*************************/



void CarGlobalPos_Init(void);                     // 初始化全局定位
void CarUpdateGlobalPos(int32_t x_point, int32_t y_point) ;     // 更新全局坐标
void CarCalcDistanceToTarget(void);              // 计算到目标点的距离
void CarCheckTargetArrived(void);                 // 检查是否到达目标点
void CarSwitchToAttitudeControl(void);            // 切换到姿态控制
void CarchangeGlobalPos(void);  //变化坐标量
void CarUpdatetargetGlobalPos(int16_t x_point, int16_t y_point) ;  //更新目标值
void CarGlobalPos(void);
void AttitudeControl(void);
void cargototarget(void);
void CompensationMode(void);  // 新增：补偿模式处理函数声明
void GlobalPosMode(void);
void AttitudeMode(void);
void CarControlTask(void);
void motor_stop_all(void);
void CarControl(void);
#endif