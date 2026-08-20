#include "zf_common_headfile.h"

// 麦克纳姆轮速度变量
float v1 = 0.0f, v2 = 0.0f, v3 = 0.0f, v4 = 0.0f;  // 四轮转速
float v_body_x = 0.0f, v_body_y = 0.0f;            // 车体坐标系速度
int get_flag = 0, motor_flag = 0, finish_flag = 0,stop_flag =0 ;

// 位移积分配置参数
#define DT              0.001f   // 积分周期 1ms
#define SAMPLE_RATE     1000.0f  // 采样频率 1kHz
#define ALPHA           0.1f     // 低通滤波系数
#define ZERO_SPEED_THRESH 0.01f  // 零速判断阈值
#define ZERO_SPEED_DELAY  20     // 零速确认延时(ms)

// 位移补偿系数
#define POS_COMPENSATE_X  8.05f  // X轴补偿系数7.93627
#define POS_COMPENSATE_Y  7.65f  // Y轴补偿系数

// 位移积分状态变量
float curr_x_pos = 0.0f;         // X轴累计位移(前正)
float curr_y_pos = 0.0f;         // Y轴累计位移(右正)
float velocity_x_filtered = 0.0f; // 滤波后X轴速度

float velocity_y_filtered = 0.0f; // 滤波后Y轴速度
float distance_bias_x = 0.0f;     // X轴漂移补偿量
float distance_bias_y = 0.0f;     // Y轴漂移补偿量
int zero_speed_counter = 0;       // 零速计数器
float prev_v_x = 0.0f;            // 上周期X轴速度
float prev_v_y = 0.0f;            // 上周期Y轴速度
uint8 flag_motor =1;
/**
 * @brief 一阶低通滤波
 * @param new_value 新采样值
 * @param old_value 历史滤波值
 * @param alpha 滤波系数
 * @return 滤波后数值
 */
static inline float lowpass_filter(float new_value, float old_value, float alpha)
{
    return old_value + alpha * (new_value - old_value);
}        //感觉这个值太小了看的都是前面的

/**
 * @brief 速度漂移补偿计算
 * @param velocity 当前速度
 * @param bias 历史漂移量
 * @param dt 积分周期
 * @return 补偿后漂移量
 */
static inline float calculate_drift_compensation(float velocity, float bias, float dt)
{
    if(fabsf(velocity) < 0.005f)
    {
        return bias * 0.99f;  // 零速区间缓慢衰减漂移
    }
    return bias;   
}
 //衰减也可以增大点
/**
 * @brief 零速状态检测
 * @param vx X轴速度
 * @param vy Y轴速度
 * @return 零速状态标志
 */
static inline bool zero_speed_detection(float vx, float vy)
{
    if(fabsf(vx) < ZERO_SPEED_THRESH && fabsf(vy) < ZERO_SPEED_THRESH)
    {
        zero_speed_counter++;
        if(zero_speed_counter > ZERO_SPEED_DELAY)
        {
            return true;
        }
    }
    else
    {
        zero_speed_counter = 0;
    }
    return false;
}

/**
 * @brief 麦轮车体速度解算与位移积分(1ms调用一次)
 * @note 轮序：1左前 2右前 3右后 4左后
 *       v_body_x = (v1+v2+v3+v4)/4
 *       v_body_y = (-v1+v2+v3-v4)/4
 */
void mwheel_calc_body_speed(void)
{
    // 读取编码器原始速度
    v1 = encoder_raw_1;
    v2 = encoder_raw_2;
    v3 = encoder_raw_3;
    v4 = encoder_raw_4;

    // 车体速度运动学解算
    float v_x_raw = (v1 + v2 + v3 + v4) / 4.0f;
    float v_y_raw = (v1 -v2 + v3 - v4) / 4.0f;

    // 速度低通滤波
    velocity_x_filtered = lowpass_filter(v_x_raw, velocity_x_filtered, ALPHA);
    velocity_y_filtered = lowpass_filter(v_y_raw, velocity_y_filtered, ALPHA);

    // 零速状态处理
    if(zero_speed_detection(velocity_x_filtered, velocity_y_filtered))
    {
        prev_v_x = 0.0f;
        prev_v_y = 0.0f;
        distance_bias_x = calculate_drift_compensation(0, distance_bias_x, DT);
        distance_bias_y = calculate_drift_compensation(0, distance_bias_y, DT);
        v_body_x = 0.0f;
        v_body_y = 0.0f;
        return;
    }

    // 梯形积分计算位移增量
    // 梯形积分计算车体坐标系下的位移增量
    float curr_v_x = velocity_x_filtered;
    float curr_v_y = velocity_y_filtered;
    
    // 包含补偿的车体相对位移
    float delta_x_body = ((prev_v_x + curr_v_x) * 0.5f * DT - distance_bias_x * DT) * POS_COMPENSATE_X;
    float delta_y_body = ((prev_v_y + curr_v_y) * 0.5f * DT - distance_bias_y * DT) * POS_COMPENSATE_Y;

    // --- 新增：利用陀螺仪角度进行坐标系旋转 (车体坐标 -> 全局坐标) ---
    // 假设 Angle_now 是角度制，需要转为弧度制
    float rad = Angle_now * 3.14159265f / 180.0f;
    float cos_theta = cosf(rad);
    float sin_theta = sinf(rad);

    // 计算全局坐标系下的位移增量 (注意这里的正负号可能需要根据你实际的陀螺仪Z轴正方向调整)
    float delta_x_global = delta_x_body * cos_theta - delta_y_body * sin_theta;
    float delta_y_global = delta_x_body * sin_theta + delta_y_body * cos_theta;

    // 累计全局位移
    curr_x_pos += delta_x_global;
    curr_y_pos += delta_y_global;

    // 保存历史速度
    prev_v_x = curr_v_x;
    prev_v_y = curr_v_y;

    // 更新车体输出速度
    v_body_x = curr_v_x;
    v_body_y = curr_v_y;

    // 位移限幅保护
    const float POS_LIMIT = 3000.0f;
    curr_x_pos = (curr_x_pos > POS_LIMIT) ? POS_LIMIT : curr_x_pos;
    curr_x_pos = (curr_x_pos < -POS_LIMIT) ? -POS_LIMIT : curr_x_pos;
    curr_y_pos = (curr_y_pos > POS_LIMIT) ? POS_LIMIT : curr_y_pos;
    curr_y_pos = (curr_y_pos < -POS_LIMIT) ? -POS_LIMIT : curr_y_pos;
}

/**
 * @brief 位移积分器复位
 * @note 用于重新定位初始化
 */
void reset_distance_integrator(void)
{
    curr_x_pos = 0.0f;
    curr_y_pos = 0.0f;
    velocity_x_filtered = 0.0f;
    velocity_y_filtered = 0.0f;
    distance_bias_x = 0.0f;
    distance_bias_y = 0.0f;
    zero_speed_counter = 0;
    prev_v_x = 0.0f;
    prev_v_y = 0.0f;
    v_body_x = 0.0f;
    v_body_y = 0.0f;
	
}

/**
 * @brief PIT定时中断服务函数(1ms)
 */
void pit_handler_1(void)
{
    if(get_flag == 0)
    {
        get_encoder();        // 编码器数据采集
        mwheel_calc_body_speed(); // 速度解算+位移积分
        get_imu();            // IMU数据采集
        get_flag = 1;         // 数据就绪标志
    }
}