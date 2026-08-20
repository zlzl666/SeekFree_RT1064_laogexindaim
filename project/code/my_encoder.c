#include "zf_common_headfile.h"
#include "math.h"

// ============================ 编码器引脚定义 ============================
//左前
#define ENCODER_1                   (QTIMER1_ENCODER1)
#define ENCODER_1_A                 (QTIMER1_ENCODER1_CH1_C0)
#define ENCODER_1_B                 (QTIMER1_ENCODER1_CH2_C1)
//右前
#define ENCODER_2                   (QTIMER1_ENCODER2)
#define ENCODER_2_A                 (QTIMER1_ENCODER2_CH1_C2)
#define ENCODER_2_B                 (QTIMER1_ENCODER2_CH2_C24)
//右后
#define ENCODER_3                   (QTIMER2_ENCODER1)
#define ENCODER_3_A                 (QTIMER2_ENCODER1_CH1_C3)
#define ENCODER_3_B                 (QTIMER2_ENCODER1_CH2_C4)
//左后
#define ENCODER_4                   (QTIMER2_ENCODER2)
#define ENCODER_4_A                 (QTIMER2_ENCODER2_CH1_C5)
#define ENCODER_4_B                 (QTIMER2_ENCODER2_CH2_C25)

// ============================ 输出数据 ============================
// 整数数据
int16_t encoder_data_1 = 0;
int16_t encoder_data_2 = 0;
int16_t encoder_data_3 = 0;
int16_t encoder_data_4 = 0;

// 浮点数据
float encoder_data_1_f = 0.0f;
float encoder_data_2_f = 0.0f;
float encoder_data_3_f = 0.0f;
float encoder_data_4_f = 0.0f;

// 原始计数缓存
float encoder_raw_1 = 0.0f;
float encoder_raw_2 = 0.0f;
float encoder_raw_3 = 0.0f;
float encoder_raw_4 = 0.0f;

// ============================ 卡尔曼滤波参数 ============================
#define ENC_KF_Q          (0.3f)
#define ENC_KF_R          (1.0f)
#define ENC_KF_P_INIT     (1.0f)

//极小值死区，抑制抖动//不用修改
#define ENC_ZERO_DEADBAND (0.05f)

// ============================ 卡尔曼滤波器结构体 ============================
typedef struct
{
    float x_hat;   // 当前最优估计值
    float p;       // 估计误差协方差
    float k;       // 卡尔曼增益
} encoder_kf_t;

// 四路编码器独立滤波器
static encoder_kf_t enc1_kf = {0.0f, ENC_KF_P_INIT, 0.0f};
static encoder_kf_t enc2_kf = {0.0f, ENC_KF_P_INIT, 0.0f};
static encoder_kf_t enc3_kf = {0.0f, ENC_KF_P_INIT, 0.0f};
static encoder_kf_t enc4_kf = {0.0f, ENC_KF_P_INIT, 0.0f};

// ============================ 内部函数 ============================
/**
 * @brief 一维卡尔曼滤波
 * @param measure_val 当前测量值
 * @param kf 滤波器状态指针
 * @return 滤波后的浮点值
 */
static float encoder_kalman_filter(float measure_val, encoder_kf_t *kf)
{
    float x_hat_minus;
    float p_minus;

    //预测
    x_hat_minus = kf->x_hat;
    p_minus = kf->p + ENC_KF_Q;

    //更新
    kf->k = p_minus / (p_minus + ENC_KF_R);
    kf->x_hat = x_hat_minus + kf->k * (measure_val - x_hat_minus);
    kf->p = (1.0f - kf->k) * p_minus;

    return kf->x_hat;
}

/**
 * @brief 卡尔曼滤波器复位
 * @param kf 滤波器状态指针
 */
static void encoder_kalman_reset(encoder_kf_t *kf)
{
    kf->x_hat = 0.0f;
    kf->p = ENC_KF_P_INIT;
    kf->k = 0.0f;
}

/**
 * @brief 对极小数值加死区，抑制静止抖动
 * @param val 输入值
 * @return 死区处理后的值
 */
static float encoder_deadband_process(float val)
{
    if(fabsf(val) < ENC_ZERO_DEADBAND)
    {
        return 0.0f;
    }
    return val;
}

/**
 * @brief 编码器初始化
 */
void my_encoder_init(void)
{
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B);
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B);
    encoder_quad_init(ENCODER_3, ENCODER_3_A, ENCODER_3_B);
    encoder_quad_init(ENCODER_4, ENCODER_4_A, ENCODER_4_B);

    encoder_kalman_reset(&enc1_kf);
    encoder_kalman_reset(&enc2_kf);
    encoder_kalman_reset(&enc3_kf);
    encoder_kalman_reset(&enc4_kf);

    encoder_data_1 = 0;
    encoder_data_2 = 0;
    encoder_data_3 = 0;
    encoder_data_4 = 0;

    encoder_data_1_f = 0.0f;
    encoder_data_2_f = 0.0f;
    encoder_data_3_f = 0.0f;
    encoder_data_4_f = 0.0f;

    encoder_raw_1 = 0.0f;
    encoder_raw_2 = 0.0f;
    encoder_raw_3 = 0.0f;
    encoder_raw_4 = 0.0f;
}

/**
 * @brief 四路编码器数据
 * @note 
 */
void get_encoder(void)
{
    //读取原始值
    // 左前 +, 右前 -, 右后 -, 左后 +//注意修改
    encoder_raw_1 = (float)encoder_get_count(ENCODER_1);
    encoder_raw_2 = (float)(-encoder_get_count(ENCODER_2));
    encoder_raw_3 = (float)(-encoder_get_count(ENCODER_3));
    encoder_raw_4 = (float)encoder_get_count(ENCODER_4);

    //清零
    encoder_clear_count(ENCODER_1);
    encoder_clear_count(ENCODER_2);
    encoder_clear_count(ENCODER_3);
    encoder_clear_count(ENCODER_4);

    //滤波//float数据
    encoder_data_1_f = encoder_kalman_filter(encoder_raw_1, &enc1_kf);
    encoder_data_2_f = encoder_kalman_filter(encoder_raw_2, &enc2_kf);
    encoder_data_3_f = encoder_kalman_filter(encoder_raw_3, &enc3_kf);
    encoder_data_4_f = encoder_kalman_filter(encoder_raw_4, &enc4_kf);

    // //死区处理//忽略
    // encoder_data_1_f = encoder_deadband_process(encoder_data_1_f);
    // encoder_data_2_f = encoder_deadband_process(encoder_data_2_f);
    // encoder_data_3_f = encoder_deadband_process(encoder_data_3_f);
    // encoder_data_4_f = encoder_deadband_process(encoder_data_4_f);

    //int数据
    encoder_data_1 = (int16_t)roundf(encoder_data_1_f);
    encoder_data_2 = (int16_t)roundf(encoder_data_2_f);
    encoder_data_3 = (int16_t)roundf(encoder_data_3_f);
    encoder_data_4 = (int16_t)roundf(encoder_data_4_f);
}