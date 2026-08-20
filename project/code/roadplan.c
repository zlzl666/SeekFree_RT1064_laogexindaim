#include "zf_common_headfile.h"
#include <math.h>

//绝对值
float fabs_(float a){
	return (float)(fabs((double) a));
}

uint8_t  att_init_flag = 0;  
uint8_t  motor_init_flag = 0; 
uint8_t  open_init_flag = 0; 
uint8_t  last_buchang_flag = 0; 
// ==================== 新增：姿态模式子状态枚举 ====================
typedef enum {
    ATT_STATE_ROTATE_TO_TARGET,  // 子状态1：旋转到目标角度
    ATT_STATE_WAIT_1S,            // 子状态2：等待1秒
    ATT_STATE_ROTATE_BACK,        // 子状态3：旋转回原始角度
	ATT_STATE_WAIT_05S,            // 子状态2：等待1秒
    ATT_STATE_FINISH ,              // 子状态4：完成，停止
	ATT_STATE_BREAK
} AttSubStateTypeDef;



// ==================== 新增：补偿模式定义 ====================
typedef enum {
    COMP_STATE_ADJUST,    // 补偿方向位置
    COMP_STATE_CHECK,       // 检查补偿结果是否达标
    COMP_STATE_FINISH ,      // 补偿完成，准备切姿态模式
	COMP_STATE_DELAY_WAIT   // 新增：非堵塞延时等待状态
} CompSubStateTypeDef;
CompSubStateTypeDef comp_sub_state = COMP_STATE_ADJUST; // 补偿模式子状态
static uint32_t comp_counter = 0;                        // 补偿调整计数器
#define COMP_ADJUST_TICKS 200                            // 单轴补偿时长（200ms）
#define COMP_ERR_THRESH 0.1f                             // 补偿后误差阈值（0.1m）

// 新增：补偿模式非堵塞延时相关定义
static uint32_t comp_delay_counter = 0;                  // 补偿模式延时计数器
#define COMP_DELAY_TICKS 500                // 补偿模式延时时长500ms（可自定义）

// ==================== 新增：姿态模式扩展变量 ====================
AttSubStateTypeDef att_sub_state = ATT_STATE_ROTATE_TO_TARGET; // 姿态子状态
float original_angle = 0.0f;       // 记录进入姿态模式时的原始角度
static uint32_t wait_counter = 0;  // 等待计数器（非阻塞延时）
static uint32_t wait_counter1 = 0;  // 等待计数器（非阻塞延时）
#define WAIT_1S_TICKS  2000      // 1秒对应计数（假设控制周期1ms）
#define WAIT_05S_TICKS  500        // 1秒对应计数（假设控制周期1ms）

uint8_t attitude_flag=0;
int32_t curr_x = 6;    // 初始X坐标
int32_t curr_y = 1;    // 初始Y坐标
float angle_err=0.0f;  //角度差值
int32_t dx_point=0;    //x坐标差值
int32_t dy_point=0;   //y坐标差值
float dx_pos=0.0f;  //x实际距离差值
float dy_pos=0.0f;   //y实际距离差值
int32_t target_x_point = 0;  // 目标点X坐标（需外部设置）
int32_t target_y_point = 0;  // 目标点Y坐标（需外部设置）
float dx =0;
float dy =0;
float    target_angle = 0.0f;
int32_t target_z_point=0;

// ===================== 坐标系核心宏定义（可直接修改适配硬件） =====================
#define GRID_X_COUNT       12      // X轴网格数量（向下，正方向）
#define GRID_Y_COUNT       16      // Y轴网格数量（向右，正方向）
#define CELL_SIZE_METER    20.0f    // 单格物理尺寸：20cm = 0.2米

// 物理地图总尺寸（自动计算，严格对应3.2*2.4m）
#define PHYSICAL_X_MAX     (GRID_X_COUNT * CELL_SIZE_METER)  // X轴总长：2.4m
#define PHYSICAL_Y_MAX     (GRID_Y_COUNT * CELL_SIZE_METER)  // Y轴总长：3.2m

// 坐标边界限制
#define GRID_X_MIN         0
#define GRID_X_MAX         (GRID_X_COUNT - 1)  // X网格最大坐标：11
#define GRID_Y_MIN         0
#define GRID_Y_MAX         (GRID_Y_COUNT - 1)  // Y网格最大坐标：15


#define ANGLE_ARRIVE_THRESH 2.0f
CarControlMode car_mode = CONTROL_MODE_GLOBAL_POS;

/**
 * @brief 初始化全局定位（可扩展硬件/参数初始化）
 */
void CarGlobalPos_Init(void)
{
    curr_x = 5;
    curr_y = 2;
    car_mode = CONTROL_MODE_GLOBAL_POS;
	motor_init_flag=1;
	open_init_flag=1;
    
}
void CarUpdatetargetGlobalPos(int16_t x_point, int16_t y_point)
{
   
    target_x_point = x_point;
    target_y_point = y_point;
}

void motor_stop_all(void)
{
    motor_set_duty(1,0);
    motor_set_duty(2,0);
    motor_set_duty(3,0);
    motor_set_duty(4,0);
	  clear_speed_ramp();
    
    // 3. 清除速度环的目标指令
    // ? 修改后的代码：
// 3. 清除速度环的目标指令
   extern float target_vx;  // ?? 改成 float！
   extern float target_vy;  // ?? 改成 float！
   target_vx = 0.0f;        // ?? 顺手加上 .0f
   target_vy = 0.0f;        // ?? 顺手加上 .0f
    // 重置PID状态（你原有PID变量自行补充）
}


// 全局定位模式：平移到目标点
void GlobalPosMode(void)
{	//0.给目标点

    // 1. 计算目标坐标差值
    dx_point =target_x_point -curr_x;
    dy_point =target_y_point -curr_y;

    // 2. 计算与目标点距离
    dx_pos=-dx_point*CELL_SIZE_METER;
	dy_pos=dy_point*CELL_SIZE_METER;

    // 3. 前往目标点
	if(dy_point==0)
	Cascade_Control(dx_pos, 0.0f, 0.0f);	
	else if(dx_point==0)
	Cascade_Control(0.0f, dy_pos, 0.0f);
    // 4. 判断是否到达目标点
    dx = curr_x_pos - dx_pos;
    dy = curr_y_pos - dy_pos;
	if(fabs(dx)<0.6f&&fabs(dy)<0.6f)
	stop_flag=1;
	if(stop_flag==1)
	{
	//更新当前坐标
	curr_x = target_x_point;
    curr_y = target_y_point;
	//切换模式
	car_mode = CONTROL_MODE_COMPENSATION;
	//停止位归零
	stop_flag=0;
	//复位
	reset_distance_integrator(); 
	 attitude_flag = 0;  // 重置姿态完成标志	
	//extern uint8_t att_init_flag; // 引用姿态初始化标志
     att_init_flag = 0;             // 每次进入姿态模式前重置，确保重新记录原始角度
	path_point_current++;
	}
		
	
}

// ==================== 新增：补偿模式核心逻辑 ====================
void CompensationMode(void)
{		ControlCmd_t cmd;
	 switch(comp_sub_state)
    {
        case COMP_STATE_ADJUST: // 方向补偿
		{
			motor_stop_all(); // 等待期间保持停止
		comp_sub_state = COMP_STATE_DELAY_WAIT; // 进入非堵塞延时
            comp_delay_counter = 0; // 延时计数器清零
		break;
		}
		case COMP_STATE_DELAY_WAIT:
        {
            comp_delay_counter++; // 计数器自增（系统周期1ms）
            // 判断是否达到延时时长
            if(comp_delay_counter >= COMP_DELAY_TICKS)
            {
                comp_sub_state = COMP_STATE_CHECK; // 延时完成，进入补偿状态
            }
            // 非堵塞：此处不做任何阻塞操作，仅计数
            break;
        }
        case COMP_STATE_CHECK:    // 补偿检查
        {
            if(UART_IsControlCmdReady())
            {
                if(UART_GetControlCmd(&cmd) == 0)
                {
                    // 根据指令ID执行补偿
                    switch(cmd.cmd_id)
                    {
                        case 1: Cascade_Control(cmd.cmd_param, 0.0f, 0.0f);  break;
                        case 2: Cascade_Control(0.0f, cmd.cmd_param, 0.0f);  break;
                        case 3: Cascade_Control(-cmd.cmd_param, 0.0f, 0.0f); break;
                        case 4: Cascade_Control(0.0f, -cmd.cmd_param, 0.0f); break;
                        default: break;
                    }

                    // 【修复2】：将到位判定移入收到指令的代码块内，防止局部变量乱码引发误判
                    if(cmd.cmd_id==1 || cmd.cmd_id==2)
                    {
                        if(fabs(cmd.cmd_param - curr_x_pos) < 0.8f || fabs(cmd.cmd_param - curr_y_pos) < 0.8f)
                        {
                            motor_stop_all();  // 【修复1】：补偿到位后，必须强制停机！
                            UART_ClearControlCmd(); 
                            comp_sub_state = COMP_STATE_FINISH; 
                        }
                    }
                    else if(cmd.cmd_id==3 || cmd.cmd_id==4) 
                    {
                        if(fabs(-cmd.cmd_param - curr_x_pos) < 0.6f || fabs(-cmd.cmd_param - curr_y_pos) < 0.6f)
                        {
                            motor_stop_all();  // 【修复1】：补偿到位后，必须强制停机！
                            UART_ClearControlCmd(); 
                            comp_sub_state = COMP_STATE_FINISH; 
                        }
                    }
                }
            }
            break;
        }

        // 新增：非堵塞延时状态
        

        case COMP_STATE_FINISH: // 补偿模式结束
        {	reset_distance_integrator(); 
            car_mode = CONTROL_MODE_ATTITUDE; // 切换到姿态模式
            comp_sub_state = COMP_STATE_ADJUST; // 复位补偿状态机
			if(path_point_current >= path_point_total)
			
			if(last_buchang_flag==1)
			{
			car_mode = CONTROL_MODE_GLOBAL_POS;
				open_init_flag=1;
			}
            break;
        }

        default:
        {
            comp_sub_state = COMP_STATE_ADJUST; // 异常复位
            break;
        }
    }
 
	
	
}

// 姿态控制模式：原地旋转（不移动位置！）
void AttitudeMode(void)
{
	// --------------------- 第一步：进入姿态模式时初始化（仅执行1次） ---------------------
	// static uint8_t att_init_flag = 0;
	//att_init_flag = 0; 
	if (att_init_flag == 0)
    {
        //original_angle = Angle_now; // 记录原始角度
			original_angle = 0; // 记录原始角度
        att_sub_state = ATT_STATE_ROTATE_TO_TARGET; // 从“旋转到目标”开始
        wait_counter = 0;
		wait_counter1 = 0;
        attitude_flag = 0;
        att_init_flag = 1;
    }
	if(!(target_z_point==60||target_z_point==80||target_z_point==100||target_z_point==120))
	{
	att_sub_state = ATT_STATE_BREAK;
	}
	// --------------------- 第二步：状态机执行完整流程 ---------------------
    switch (att_sub_state)
    {
        // ==================================
        // 子状态1：旋转到目标角度（a=90°/b=180°）
        // ==================================
        case ATT_STATE_ROTATE_TO_TARGET:
        {
            // 1. 解析指令，设置目标角度
            if (target_z_point == 60)       target_angle = 90.0f;
            else if (target_z_point == 80)  target_angle = 180.0f;
			 else if (target_z_point == 100)  target_angle = -90.0f;
			else if (target_z_point == 120)  target_angle = Angle_now;
            else                target_angle = Angle_now; // 无指令保持原始

            // 2. 原地旋转（锁定XY坐标，只改角度）
            Cascade_Control(0,
                            0,
                            target_angle);

            // 3. 判断是否到达目标角度
            float angle_err = fabs(Angle_now - target_angle);
            if (angle_err < ANGLE_ARRIVE_THRESH)
            {
               // motor_stop_all();       // 到位先停电机
				
                wait_counter = 0;       // 清零等待计数器
				
                att_sub_state = ATT_STATE_WAIT_1S; // 切换到“等待1s”状态
            }
            break;
        }

        // ==================================
        // 子状态2：等待1秒（非阻塞，不卡死系统）
        // ==================================
        case ATT_STATE_WAIT_1S:
        {
            motor_stop_all(); // 等待期间保持停止
            wait_counter++;   // 计数器累加（假设控制周期1ms，加1000次=1s）
			
            // 判断是否等待够1秒
            if (wait_counter >= WAIT_1S_TICKS)
            {
                att_sub_state = ATT_STATE_ROTATE_BACK; // 切换到“旋转回原始”状态
            }
            break;
        }

        // ==================================
        // 子状态3：旋转回原始角度
        // ==================================
        case ATT_STATE_ROTATE_BACK:
        {
            // 1. 目标角度 = 原始角度
            target_angle = original_angle;

            // 2. 原地旋转回原始角度
            Cascade_Control(0,
                            0,
                            target_angle);

            // 3. 判断是否回到原始角度
            float angle_err = fabs(Angle_now - target_angle);
            if (angle_err < ANGLE_ARRIVE_THRESH)
            {
                //motor_stop_all();       // 到位停止电机
              
                attitude_flag = 1;      // 标记整个姿态流程完成
				att_sub_state = ATT_STATE_WAIT_05S; // 切换到“等待1s”状态
				wait_counter1 = 0;       // 清零等待计数器
            }
            break;
        }
		
		// ==================================
        // 子状态4：等待0.5秒（非阻塞，不卡死系统）
        // ==================================
        case ATT_STATE_WAIT_05S:
        {
            motor_stop_all(); // 等待期间保持停止
            wait_counter1++;   // 计数器累加（假设控制周期1ms，加1000次=1s）
			
            // 判断是否等待够1秒
            if (wait_counter1 >= WAIT_05S_TICKS)
            {
                att_sub_state = ATT_STATE_FINISH; // 切换到“旋转回原始”状态
            }
            break;
        }

        // ==================================
        // 子状态4：完成，永久停止
        // ==================================
        case ATT_STATE_FINISH:
        {	target_z_point=0;
			path_point_current++;
			car_mode = CONTROL_MODE_GLOBAL_POS;
            //motor_stop_all(); // 保持停止
            break;
        }
		case ATT_STATE_BREAK:
		{
		car_mode = CONTROL_MODE_GLOBAL_POS;
			break;
		}
		default:
        {
			//car_mode = CONTROL_MODE_GLOBAL_POS;
            //motor_stop_all(); // 保持停止
            break;
        }
    }
   
    
}


// 车辆控制总调度（主函数/中断中只调用这一个函数）
void CarControlTask(void)
{
	
    switch (car_mode)
    {
        case CONTROL_MODE_GLOBAL_POS:
            GlobalPosMode();  // 全局模式：平移
            break;
		case CONTROL_MODE_COMPENSATION:
           CompensationMode(); // 补偿模式（新增分支）
            break;
		
        case CONTROL_MODE_ATTITUDE:
            AttitudeMode();   // 姿态模式：原地旋转
            break;
        default:
            car_mode = CONTROL_MODE_GLOBAL_POS;
            break;
    }
	
	
}
void CarControl(void)
{	
	// 新增：动态初始化标志位，用于捕捉新路径数据的到来
    static uint8_t dynamic_init_done = 0;
	// ================= 【核心改进点】 =================
        // 当收到新一组路径数据时，如果是第一周期，强制将所有状态机和标志位复位洗白
        // 从而彻底打破上一次可能卡在“补偿模式”的僵局，实现新移动的强行无缝切换
        if(dynamic_init_done == 0)
        {
            car_mode = CONTROL_MODE_GLOBAL_POS;         // 强制洗白为全局平移模式
            comp_sub_state = COMP_STATE_ADJUST;         // 复位补偿状态机
            att_sub_state = ATT_STATE_ROTATE_TO_TARGET; // 复位姿态状态机
           // open_init_flag = 1;                         // 恢复开启标志
            //last_buchang_flag = 0;                      // 清除上一次的结尾补偿标志
           // stop_flag = 0;                              // 确保停止标志复位
            dynamic_init_done = 1;                      // 标记当前这组路径的初始化已完成
        }
        // ==================================================
	if(path_data_ready_flag == 1&&path_point_current < path_point_total)
	{
	    uint16_t point_count = UART_GetPathPointCount();
		PathPoint_t point;
        UART_GetPathPoint(path_point_current, &point);
		if(point.x>20||point.y>20)
		{
		target_z_point =point.x+point.y;
			//path_point_current++;
		target_x_point =curr_x ;
		target_y_point =curr_y; 
		//car_mode = CONTROL_MODE_ATTITUDE; // 强制切姿态模式
		}
		else{
		target_x_point = point.x;
		target_y_point = point.y;
		}
		
		CarControlTask();
		

		if(path_point_current >= path_point_total)
        {
			dynamic_init_done = 0;  // 路径执行完毕，把标志位置零，允许下一组新数据来时触发上面
            path_data_ready_flag = 0; // 清除路径就绪标志
			open_init_flag=0;
			
		
        }
			
	}
	else if(path_point_current >= path_point_total&&open_init_flag==0)
	{		last_buchang_flag=1;
			CompensationMode();
		
			
	}
	
	

}




