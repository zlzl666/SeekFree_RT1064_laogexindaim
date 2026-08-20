#ifndef _GLOBAL_POSTURE_H_
#define _GLOBAL_POSTURE_H_

#include "zf_common_headfile.h"

/*************************全局变量声明*************************/

extern float v1, v2, v3, v4;//四轮实际速度
extern float v_body_x,v_body_y,curr_x_pos,curr_y_pos;//车辆实际速度
extern int  get_flag,motor_flag,finish_flag,stop_flag;//标志位
extern uint8 flag_motor;
extern float curr_x_pos ;         // X轴累计位移(前正)
extern float curr_y_pos ;         // Y轴累计位移(右正)
void reset_distance_integrator(void);

/*************************函数声明*************************/


void pit_handler_1(void);//中断处理函数


#endif