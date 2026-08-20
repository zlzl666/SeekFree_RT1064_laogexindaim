#include "zf_common_headfile.h"
#include "math.h"

// ============================ 宏定义 =============================
// 陀螺仪Z轴静态判断与跳变过滤阈值
#define GYRO_Z_STATIC_THRESHOLD    1.0f     // 静止判断阈值
#define ANGLE_JUMP_THRESHOLD       1.0f     // 角度跳变过滤阈值

// 异常值与死区配置
#define GYRO_Z_MAX_VALID_GYRO      500.0f   // 最大有效角速度
#define GYRO_Z_DEADBAND_HIGH       0.05f    // 极限微小死区上限 (若仍有微弱抖动可改0.08)
#define GYRO_Z_DEADBAND_LOW       -0.05f    // 极限微小死区下限 (若仍有微弱抖动可改-0.08)

// 一阶卡尔曼滤波参数
#define GYRO_Z_Q                  0.001f    // 过程噪声协方差
#define GYRO_Z_R                  0.1f      // 测量噪声协方差
#define GYRO_Z_P_INIT             1.0f      // 初始误差协方差

// 系统定时周期
#define PIT_TIME_DELTA            0.001f    // 1ms 积分周期

// ========================== 全局变量 =============================
gyro_param_t Gyro_Bias    = {0.0f, 0.0f, 0.0f};  // 陀螺仪零偏
gyro_param_t Gyro_Angle   = {0.0f, 0.0f, 0.0f};  // 陀螺仪角度

float tra_gyro_z            = 0.0f;               // 滤波后Z轴角速度
float angle_before_turn     = 0.0f;               // 转向前角度
float angle_turn            = 0.0f;               // 转向角度
float Angle_now             = 0.0f;               // 当前角度

// ======================== 滤波内部变量 ===========================
static float gyro_z_prev_raw     = 0.0f;         // 上一帧原始角速度

// 卡尔曼滤波状态变量
static float gyro_z_kf_x_hat     = 0.0f;         // 最优状态估计
static float gyro_z_kf_p         = GYRO_Z_P_INIT;// 误差协方差
static float gyro_z_kf_k         = 0.0f;         // 卡尔曼增益

// ======================== 函数声明 ===============================
// 提前声明函数，彻底消除 C99 implicit declaration 警告！
float process_gyro_z_data_optimized(float gyro_z);

// ======================== 函数实现 ===============================
/**
 * @brief  陀螺仪Z轴异常值检测 (青春版中值滤波)
 */
static bool gyro_z_outlier_detect(float gyro_z)
{
    // 超出量程判定为异常
    if (fabsf(gyro_z) > GYRO_Z_MAX_VALID_GYRO)
        return false;

    // 帧间跳变过大判定为异常
    if (fabsf(gyro_z - gyro_z_prev_raw) > 50.0f)
        return false;

    gyro_z_prev_raw = gyro_z;
    return true;
}

/**
 * @brief  陀螺仪Z轴死区处理（消除零漂）
 */
static float gyro_z_deadband_process(float gyro_z)
{
    // 死区内强制归零，抑制静态漂移
    if (gyro_z >= GYRO_Z_DEADBAND_LOW && gyro_z <= GYRO_Z_DEADBAND_HIGH)
        return 0.0f;

    return gyro_z;
}

/**
 * @brief  一阶卡尔曼滤波（Z轴角速度专用）
 */
static float gyro_z_kalman_filter(float measure_val)
{
    // 1. 状态预测
    float x_hat_minus = gyro_z_kf_x_hat;
    float p_minus     = gyro_z_kf_p + GYRO_Z_Q;

    // 2. 卡尔曼增益计算
    gyro_z_kf_k = p_minus / (p_minus + GYRO_Z_R);

    // 3. 状态更新
    gyro_z_kf_x_hat = x_hat_minus + gyro_z_kf_k * (measure_val - x_hat_minus);

    // 4. 协方差更新
    gyro_z_kf_p = (1 - gyro_z_kf_k) * p_minus;

    return gyro_z_kf_x_hat;
}

/**
 * @brief  陀螺仪Z轴数据处理主函数 (核心修复：先滤波，后死区！)
 */
float process_gyro_z_data_optimized(float gyro_z)
{
    // 1. 异常值过滤 (防大跳变野值)
    if (!gyro_z_outlier_detect(gyro_z))
        return gyro_z_kf_x_hat;

    // 2. 核心：先进行卡尔曼滤波，利用完整的物理噪声模型熨平毛刺
    float kf_out = gyro_z_kalman_filter(gyro_z);

    // 3. 核心：对平滑后的干净数据加微距死区，彻底锁死绝对静止状态
    return gyro_z_deadband_process(kf_out);
}

/**
 * @brief IMU 初始化与上电去皮校准
 */
void my_imu963ra_init(void)
{
    imu963ra_init();

    // 角度与零偏初始化
    Gyro_Angle.Zdata  = 0.0f;
    Gyro_Angle.Ydata  = 0.0f;
    Gyro_Bias.Zdata   = 0.0f;

    // 滤波变量初始化
    gyro_z_prev_raw   = 0.0f;
    gyro_z_kf_x_hat   = 0.0f;
    gyro_z_kf_p       = GYRO_Z_P_INIT;
    gyro_z_kf_k       = 0.0f;

    // ================= 新增：给陀螺仪“热身”时间 =================
    // 刚初始化的传感器极不稳定，死等 500 毫秒让硬件彻底冷静
    system_delay_ms(500); 
    // ============================================================

    // 开始上电静态零偏自动校准（警告：车体必须保持绝对静止！）
    int32_t sample_times = 500;
    float temp_bias_sum = 0.0f;

    for(int i = 0; i < sample_times; i++)
    {
        imu963ra_get_gyro(); 
        temp_bias_sum += -imu963ra_gyro_transition(imu963ra_gyro_z);
        
        // 采样间隔设为 2ms，让校准过程持续 1 秒钟，拿到的零偏绝对精准
        // 若您的库找不到 system_delay_ms，请替换为工程内可用的毫秒延时函数
        system_delay_ms(2);  
    }

    // 计算这 500 次的平均静态零偏
    Gyro_Bias.Zdata = temp_bias_sum / (float)sample_times;
}

/**
 * @brief IMU 数据采集（1ms调用）
 */
void get_imu(void)
{
    // 获取原始陀螺仪数据
    imu963ra_get_gyro();

    // 角速度转换 + 真实去皮（减去上电时测出的绝对零偏）
    float raw_gyro_z = -imu963ra_gyro_transition(imu963ra_gyro_z) - Gyro_Bias.Zdata;
    
    // 滤波处理与微死区限制
    tra_gyro_z = process_gyro_z_data_optimized(raw_gyro_z);
    
    // 角度积分
    Gyro_Angle.Zdata += tra_gyro_z * PIT_TIME_DELTA;
    Angle_now = Gyro_Angle.Zdata;
}
