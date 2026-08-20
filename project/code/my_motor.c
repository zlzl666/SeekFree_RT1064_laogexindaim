#include "zf_common_headfile.h"
#include <math.h>
#include "stdint.h"

// ==========================================
// 1. PWM�����ʼ�������
// ==========================================
void my_motor_init()
{
    gpio_init(MOTOR1_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR1_PWM, 30000, 0);

    gpio_init(MOTOR2_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR2_PWM, 30000, 0);

    gpio_init(MOTOR3_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR3_PWM, 30000, 0);

    gpio_init(MOTOR4_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR4_PWM, 30000, 0);
}

void motor_set_duty(uint8 motor_num, int16 duty)
{
    duty = func_limit(duty, 5000);
    if(duty >= 0)
    {
        if(motor_num == 1) { gpio_set_level(MOTOR1_DIR, GPIO_HIGH); pwm_set_duty(MOTOR1_PWM, (uint32_t)duty);}
        if(motor_num == 2) { gpio_set_level(MOTOR2_DIR, GPIO_HIGH); pwm_set_duty(MOTOR2_PWM, (uint32_t)duty);}
        if(motor_num == 3) { gpio_set_level(MOTOR3_DIR, GPIO_LOW); pwm_set_duty(MOTOR3_PWM, (uint32_t)duty);}
        if(motor_num == 4) { gpio_set_level(MOTOR4_DIR, GPIO_LOW); pwm_set_duty(MOTOR4_PWM, (uint32_t)duty);}
    }
    else
    {
        if(motor_num == 1) { gpio_set_level(MOTOR1_DIR, GPIO_LOW); pwm_set_duty(MOTOR1_PWM, (uint32_t)-duty);}
        if(motor_num == 2) { gpio_set_level(MOTOR2_DIR, GPIO_LOW); pwm_set_duty(MOTOR2_PWM, (uint32_t)-duty);}
        if(motor_num == 3) { gpio_set_level(MOTOR3_DIR, GPIO_HIGH); pwm_set_duty(MOTOR3_PWM, (uint32_t)-duty);}
        if(motor_num == 4) { gpio_set_level(MOTOR4_DIR, GPIO_HIGH); pwm_set_duty(MOTOR4_PWM, (uint32_t)-duty);}
    }
}

// ==========================================
// 2. �ײ�������ʽ PID ���� (ȫ����߾��Ȱ�)
// ==========================================
float Pwm_out[4] = {0.0f};
float motor_bias_last[4] = {0.0f};
float motor_bias_last2[4] = {0.0f};

float Kp_base[4]  = {220.0f, 220.0f, 220.0f, 220.0f};
float Ki_base[4]  = {3.5f,  3.5f,  3.5f,  3.5f};
float Kd_base[4]  = {0.0f,   0.0f,   0.0f,   0.0f};

// ע������ Target �ĳ��� float����� error Ҳ�� float��
int16 Incremental_PID(uint8 motor_num, int16 Encoder, float Target)
{
    int idx = motor_num - 1;
    float error = Target - (float)Encoder;

    Pwm_out[idx] += Kp_base[idx] * (error - motor_bias_last[idx])
              + Ki_base[idx] * error
              + Kd_base[idx] * (error - 2*motor_bias_last[idx] + motor_bias_last2[idx]);

    if(Pwm_out[idx] > 8000.0f)  Pwm_out[idx] = 8000.0f;
    if(Pwm_out[idx] < -8000.0f) Pwm_out[idx] = -8000.0f;

    motor_bias_last2[idx] = motor_bias_last[idx];
    motor_bias_last[idx]  = error;

    return (int16)Pwm_out[idx]; // ���һ�̲�ת�� PWM ����
}

// ==========================================
// 3. �ٶȻ�/���ٶȻ� PID ����
// ==========================================
float vx_Kp = 0.18f, vx_Ki = 0.1f, vx_Kd = 0.01f;
float vy_Kp = 0.18f, vy_Ki = 0.1f, vy_Kd = 0.01f;

#define VX_LIMIT  20
#define VY_LIMIT  20

// ȫ�ָ���Ŀ���ٶ�����ٶ� (ˮ�ܳ��״�ͨ)
float target_vx = 0.0f;
float target_vy = 0.0f;
float w = 0.0f;

float vx_err, vx_err_last, vx_err_last2;
float vy_err, vy_err_last, vy_err_last2;
static float vx_calc = 0.0f, vy_calc = 0.0f;

float vx_inc_pid(float target, float feedback)
{
    vx_err = target - feedback;
    float delta_v = vx_Kp * (vx_err - vx_err_last)
                  + vx_Ki * vx_err
                  + vx_Kd * (vx_err - 2*vx_err_last + vx_err_last2);

    vx_calc += delta_v;
    vx_calc = (vx_calc > VX_LIMIT) ? VX_LIMIT : vx_calc;
    vx_calc = (vx_calc < -VX_LIMIT) ? -VX_LIMIT : vx_calc;

    vx_err_last2 = vx_err_last;
    vx_err_last  = vx_err;

    if(fabs(target) < 0.01f && fabs(feedback) < 0.01f)
    {
        vx_calc = 0;
        vx_err = vx_err_last = vx_err_last2 = 0;
    }
    return vx_calc;
}

float vy_inc_pid(float target, float feedback)
{
    vy_err = target - feedback;
    float delta_v = vy_Kp * (vy_err - vy_err_last)
                  + vy_Ki * vy_err
                  + vy_Kd * (vy_err - 2*vy_err_last + vy_err_last2);

    vy_calc += delta_v;
    vy_calc = (vy_calc > VY_LIMIT) ? VY_LIMIT : vy_calc;
    vy_calc = (vy_calc < -VY_LIMIT) ? -VY_LIMIT : vy_calc;

    vy_err_last2 = vy_err_last;
    vy_err_last  = vy_err;

    if(fabs(target) < 0.01f && fabs(feedback) < 0.01f)
    {
        vy_calc = 0;
        vy_err = vy_err_last = vy_err_last2 = 0;
    }
    return vy_calc;
}

// ���ٶ� PID
float omega_Kp = 0.38f;
float omega_Ki = 0.03f;
float omega_Kd = 0.000019f;

static float omega_integral = 0;
static float omega_output_pd = 0;

#define OUTPUT_MAX         300.0f
#define OUTPUT_MIN         -300.0f
#define INTEGRAL_MAX       100.0f
#define INTEGRAL_MIN       -100.0f
#define ERROR_DEAD_ZONE    5.0f
#define INTEGRAL_STOP_ZONE 1.5f

int16 omega_target  = 0;
float omega_current = 0;
float omega_bias_last = 0;
float omega_bias_last2 = 0;

float omega_pid_calc(int16 target_omega, float current_omega)
{
    float error = target_omega - current_omega;

    if(fabs(error) < ERROR_DEAD_ZONE) error = 0;

    float delta_pd = omega_Kp * (error - omega_bias_last)
                    + omega_Kd * (error - 2*omega_bias_last + omega_bias_last2);

    float temp_output = omega_output_pd + delta_pd + omega_integral;

    if(!((temp_output >= OUTPUT_MAX && error > 0) || (temp_output <= OUTPUT_MIN && error < 0))
       && fabs(error) > INTEGRAL_STOP_ZONE)
    {
        omega_integral += omega_Ki * error;
        omega_integral = (omega_integral > INTEGRAL_MAX) ? INTEGRAL_MAX : omega_integral;
        omega_integral = (omega_integral < INTEGRAL_MIN) ? INTEGRAL_MIN : omega_integral;
    }

    omega_output_pd += delta_pd;
    omega_output_pd = (omega_output_pd > OUTPUT_MAX) ? OUTPUT_MAX : omega_output_pd;
    omega_output_pd = (omega_output_pd < OUTPUT_MIN) ? OUTPUT_MIN : omega_output_pd;

    float w_output = omega_output_pd + omega_integral;
    w_output = (w_output > OUTPUT_MAX) ? OUTPUT_MAX : w_output;
    w_output = (w_output < OUTPUT_MIN) ? OUTPUT_MIN : w_output;

    omega_bias_last2 = omega_bias_last;
    omega_bias_last  = error;

    return w_output;
}

// �Ƕ�PID���� (�����⻷)
float angle_Kp = 4.8f;
float angle_Ki = 0.02f;
float angle_Kd = 0.01f;

#define INTEGRAL_SEPARATION_THRESHOLD 30
#define INTEGRAL_STOP_THRESHOLD      1.0

int16_t angle_error_last  = 0;
int16_t angle_error_last2 = 0;

#define ANGLE_INTEGRAL_LIMIT 800
int32_t angle_integral = 0;

#define LARGE_ANGLE_THRESH    30
#define ANGLE_SPEED_MAX_LARGE 130
#define ANGLE_SPEED_MIN_LARGE -130
#define ANGLE_SPEED_MAX_SMALL 200
#define ANGLE_SPEED_MIN_SMALL -200

int16_t angle_pid_calc(int16_t target_angle, int16_t current_angle)
{
    int32_t error = (int32_t)target_angle - (int32_t)current_angle;
    //if (error >  180) error -= 360;
    //if (error < -180) error += 360;
    int16_t err = (int16_t)error;

    int32_t p_out = (int32_t)(angle_Kp * err);
    int32_t i_out = 0;
    uint8_t integral_enable = 0;

    if (abs(err) > INTEGRAL_SEPARATION_THRESHOLD)
    {
        angle_integral = 0;
        i_out = 0;
    }
    else if (abs(err) > INTEGRAL_STOP_THRESHOLD)
    {
        integral_enable = 1;
        angle_integral += (int32_t)(angle_Ki * err);
        angle_integral = (angle_integral >  ANGLE_INTEGRAL_LIMIT) ? ANGLE_INTEGRAL_LIMIT : angle_integral;
        angle_integral = (angle_integral < -ANGLE_INTEGRAL_LIMIT) ? -ANGLE_INTEGRAL_LIMIT : angle_integral;
        i_out = angle_integral;
    }
    else
    {
        i_out = angle_integral;
    }

    int32_t d_out = (int32_t)(angle_Kd * (angle_error_last - angle_error_last2));
    int32_t output = p_out + i_out + d_out;

    int16_t speed_out;
    if(abs(err) > LARGE_ANGLE_THRESH)
    {
        speed_out = (output > ANGLE_SPEED_MAX_LARGE) ? ANGLE_SPEED_MAX_LARGE : output;
        speed_out = (speed_out < ANGLE_SPEED_MIN_LARGE) ? ANGLE_SPEED_MIN_LARGE : speed_out;
    }
    else
    {
        speed_out = (output > ANGLE_SPEED_MAX_SMALL) ? ANGLE_SPEED_MAX_SMALL : output;
        speed_out = (speed_out < ANGLE_SPEED_MIN_SMALL) ? ANGLE_SPEED_MIN_SMALL : speed_out;
    }

    if ((speed_out == (abs(err)>LARGE_ANGLE_THRESH ? ANGLE_SPEED_MAX_LARGE : ANGLE_SPEED_MAX_SMALL) && err > 0) ||
        (speed_out == (abs(err)>LARGE_ANGLE_THRESH ? ANGLE_SPEED_MIN_LARGE : ANGLE_SPEED_MIN_SMALL) && err < 0))
    {
        if(integral_enable) angle_integral -= (int32_t)(angle_Ki * err);
    }

    angle_error_last2 = angle_error_last;
    angle_error_last  = err;

    return speed_out;
}

// ==========================================
// 4. X/Y ȫ��λ�û� PID ����
// ==========================================
float pos_x_kp = 0.3f;
float pos_x_ki = 0.0013f;
float pos_x_kd = 0.00f;

float pos_y_kp = 0.2f;
float pos_y_ki = 0.0013f;
float pos_y_kd = 0.0f;

#define POS_OUTPUT_MAX     8.0f
#define POS_OUTPUT_MIN     -8.0f
#define ENABLE_DYNAMIC_SPEED_LIMIT  1
#define POS_ARRIVE_THRESH 1.5f
#define INTEGRAL_SEPARATION_THRESH  10.0f

// ��̬�����ٶȺ궨�� (��ȡ��ȫ�֣���ֹ�ظ����屨��)
#define MAX_FLOOR_SPEED 3.0f   // Զ������󱣵��ٶ�
#define DECAY_ZONE_DIST 3.0f   // �����յ�������׿�ʼ���٣�
#define MIN_CREEP_SPEED 0.3f   // ��С�����ٶ�

float target_x = 0.0f;
float target_y = 0.0f;
float pos_err_last_x = 0.0f;
float pos_err_last_y = 0.0f;
float pos_integral_x = 0.0f;
float pos_integral_y = 0.0f;

float pos_pid_x(float target, float curr)
{
    float err = target - curr;
    float abs_err = fabsf(err);
    
    float p = pos_x_kp * err;
    float d = pos_x_kd * (err - pos_err_last_x);
    float i = 0.0f;
    
    if(abs_err < INTEGRAL_SEPARATION_THRESH)
    {
        pos_integral_x += pos_x_ki * err;
        pos_integral_x = (pos_integral_x > 500.0f) ? 500.0f : pos_integral_x;
        pos_integral_x = (pos_integral_x < -500.0f) ? -500.0f : pos_integral_x;
        i = pos_integral_x;
    }
    else
    {
        pos_integral_x = 0.0f;
        i = 0.0f;
    }
    
    float out = p + i + d;
    
    #if ENABLE_DYNAMIC_SPEED_LIMIT
    float max_speed = POS_OUTPUT_MAX;
    if(abs_err < 15.0f)
    {
        max_speed = 3.0f + (abs_err / 15.0f) * (POS_OUTPUT_MAX - 3.0f);
    }
    out = (out > max_speed) ? max_speed : out;
    out = (out < -max_speed) ? -max_speed : out;
    #else
    out = (out > POS_OUTPUT_MAX) ? POS_OUTPUT_MAX : out;
    out = (out < POS_OUTPUT_MIN) ? POS_OUTPUT_MIN : out;
    #endif

    // ��̬�����ٶȣ�ƽ������½�㷨
    if(abs_err >= 0.6f) 
    {
        float dynamic_floor_speed = MAX_FLOOR_SPEED;
        if (abs_err < DECAY_ZONE_DIST) 
        {
            dynamic_floor_speed = MAX_FLOOR_SPEED * (abs_err / DECAY_ZONE_DIST);
            if (dynamic_floor_speed < MIN_CREEP_SPEED) {
                dynamic_floor_speed = MIN_CREEP_SPEED; 
            }
        }
        if(err > 0 && out < dynamic_floor_speed)       out = dynamic_floor_speed;
        else if(err < 0 && out > -dynamic_floor_speed) out = -dynamic_floor_speed;
    }
    
    // �������
    if(abs_err < 0.6f) {
        out = 0.0f;
        pos_integral_x = 0.0f;
    }
    
    pos_err_last_x = err;
    return out;
}

float pos_pid_y(float target, float curr)
{
    float err = target - curr;
    float abs_err = fabsf(err);
    
    float p = pos_y_kp * err;
    float d = pos_y_kd * (err - pos_err_last_y);
    float i = 0.0f;
    
    if(abs_err < INTEGRAL_SEPARATION_THRESH)
    {
        pos_integral_y += pos_y_ki * err;
        pos_integral_y = (pos_integral_y > 500.0f) ? 500.0f : pos_integral_y;
        pos_integral_y = (pos_integral_y < -500.0f) ? -500.0f : pos_integral_y;
        i = pos_integral_y;
    }
    else
    {
        pos_integral_y = 0.0f;
        i = 0.0f;
    }
    
    float out = p + i + d;
    
    #if ENABLE_DYNAMIC_SPEED_LIMIT
    float max_speed = POS_OUTPUT_MAX;
    if(abs_err < 15.0f)
    {
        max_speed = 3.0f + (abs_err / 15.0f) * (POS_OUTPUT_MAX - 3.0f);
    }
    out = (out > max_speed) ? max_speed : out;
    out = (out < -max_speed) ? -max_speed : out;
    #else
    out = (out > POS_OUTPUT_MAX) ? POS_OUTPUT_MAX : out;
    out = (out < POS_OUTPUT_MIN) ? POS_OUTPUT_MIN : out;
    #endif

    // ��̬�����ٶȣ�ƽ������½�㷨
    if(abs_err >= 0.6f) 
    {
        float dynamic_floor_speed = MAX_FLOOR_SPEED;
        if (abs_err < DECAY_ZONE_DIST) 
        {
            dynamic_floor_speed = MAX_FLOOR_SPEED * (abs_err / DECAY_ZONE_DIST);
            if (dynamic_floor_speed < MIN_CREEP_SPEED) {
                dynamic_floor_speed = MIN_CREEP_SPEED; 
            }
        }
        if(err > 0 && out < dynamic_floor_speed)       out = dynamic_floor_speed;
        else if(err < 0 && out > -dynamic_floor_speed) out = -dynamic_floor_speed;
    }
    
    // �������
    if(abs_err < 0.6f) {
        out = 0.0f;
        pos_integral_y = 0.0f;
    }
    
    pos_err_last_y = err;
    return out;
}

// ==========================================
// 5. �˶�ѧ�����붥����� (��ȫ���㻯)
// ==========================================
// �滻Ϊ���������飬���ȵ�ˮ��©
float v_w[4] = {0.0f}; 

#define r_x    0.089f
#define r_y    0.1f

void car_omni(float v_x, float v_y, float w)
{
    v_w[0] = v_x + v_y - (r_x + r_y)*w;
    v_w[1] = v_x - v_y + (r_x + r_y)*w;
    v_w[2] = v_x + v_y + (r_x + r_y)*w;
    v_w[3] = v_x - v_y - (r_x + r_y)*w;
}

static uint16_t tick_1ms = 0;
static float current_vx_cmd = 0.0f;
static float current_vy_cmd = 0.0f;

#define MAX_ACCEL_STEP 0.2f  

void Cascade_Control(float target_x_pos, float target_y_pos, int target_angle)
{
    tick_1ms = (tick_1ms + 1) % 20;

    static float target_global_vx = 0.0f;
    static float target_global_vy = 0.0f;

    // 1. λ�û����ǶȻ���10msִ��һ��
    if(tick_1ms % 10 == 0)
    {
        target_global_vx = pos_pid_x(target_x_pos, curr_x_pos);
        target_global_vy = pos_pid_y(target_y_pos, curr_y_pos);
        omega_target = angle_pid_calc(target_angle, Angle_now);
    }

    // 2. �ٶȻ������ٶȻ���5msִ��һ��
    if(tick_1ms % 5 == 0)
    {
        omega_current = tra_gyro_z;
        w = omega_pid_calc(omega_target, omega_current);
    }
    
    // ========================================================
    // ?? ˫����Ḵ��ǰ������ϵͳ (Full Cross-Coupling FF)
    // ========================================================
    float ff_x2y_coeff = -0.0f; // Xֱ��ʱ�������Y��Ư�Ʊ���
    float ff_y2x_coeff = 0.0f; // Y����ʱ�������X��Ư�Ʊ��� (��ʵ�����)

    // 2. �˷���Ħ������Ӳ��н���ֵ
    // ?? �������ԣ�Y�����Ħ�������󣬸� 2.0��X��ֱ��Ħ������С���� 1.0 �͹���
    float vy_friction_boost_max = -0.0f; 
    float vx_friction_boost_max = 0.0f; 

    // 3. ?? �����ж����쵽�յ�ʱ������3cm�ڣ���û��Ӳ��н����ֹ�յ�鴤��
    float err_x = fabsf(target_x_pos - curr_x_pos);
    float err_y = fabsf(target_y_pos - curr_y_pos);
    
    // ������� 3cm������Ӳ��н��С�ڵ��� 3cm����нֱ�ӱ� 0������ PID ����½
    float current_vx_boost = (err_x > 3.0f) ? vx_friction_boost_max : 0.0f;
    float current_vy_boost = (err_y > 3.0f) ? vy_friction_boost_max : 0.0f;

    // --- ����ǰ���� (����̬��н) ---
    // Y��ǰ�� = (X�ٶȴ�����Ư�Ʊ���) + (Y������ƫʱ�����ܵ�н)
    float feedforward_vy = (target_global_vx * ff_x2y_coeff);
    if(target_global_vy > 0.1f)       feedforward_vy += current_vy_boost;
    else if(target_global_vy < -0.1f) feedforward_vy -= current_vy_boost;

    // X��ǰ�� = (Y�ٶȴ�����Ư�Ʊ���) + (X������ƫʱ�����ܵ�н)
    float feedforward_vx = (target_global_vy * ff_y2x_coeff);
    if(target_global_vx > 0.1f)       feedforward_vx += current_vx_boost;
    else if(target_global_vx < -0.1f) feedforward_vx -= current_vx_boost;

    // --- ���պϳ��ٶ� (PID ���� + ǰ��) ---
    float final_global_vx = target_global_vx + feedforward_vx;
    float final_global_vy = target_global_vy + feedforward_vy;

    // ?? ���㶪ʧ����껺���ٸ������� ??
    if (current_vx_cmd < final_global_vx) {
        current_vx_cmd += MAX_ACCEL_STEP;
        if (current_vx_cmd > final_global_vx) current_vx_cmd = final_global_vx;
    } else if (current_vx_cmd > final_global_vx) {
        current_vx_cmd -= MAX_ACCEL_STEP;
        if (current_vx_cmd < final_global_vx) current_vx_cmd = final_global_vx;
    }

    if (current_vy_cmd < final_global_vy) {
        current_vy_cmd += MAX_ACCEL_STEP;
        if (current_vy_cmd > final_global_vy) current_vy_cmd = final_global_vy;
    } else if (current_vy_cmd > final_global_vy) {
        current_vy_cmd -= MAX_ACCEL_STEP;
        if (current_vy_cmd < final_global_vy) current_vy_cmd = final_global_vy;
    }
    // ?? ��ȫ���� ??

    // ���������ǽǶȷ�����ת����ָ�� (���ﻻ����� current ������)
    float rad = Angle_now * 3.14159265f / 180.0f; 
    float cos_theta = cosf(rad);                  
    float sin_theta = sinf(rad);                  

    target_vx = current_vx_cmd * cos_theta + current_vy_cmd * sin_theta;
    target_vy = -current_vx_cmd * sin_theta + current_vy_cmd * cos_theta;
    // ι��ȫ�����˶�����
    car_omni(target_vx, target_vy, w);
    
    // ?? ��������� PID ���� (����������������׼ȷ)
    motor_set_duty(1, Incremental_PID(1, encoder_get_count(ENCODER_1), v_w[0]));
    motor_set_duty(2, Incremental_PID(2, -encoder_get_count(ENCODER_2), v_w[1]));
    motor_set_duty(3, Incremental_PID(3, -encoder_get_count(ENCODER_3), v_w[2]));
    motor_set_duty(4, Incremental_PID(4, encoder_get_count(ENCODER_4), v_w[3]));
}

void clear_speed_ramp(void)
{
    current_vx_cmd = 0.0f;
    current_vy_cmd = 0.0f;
}

float dx1 = 0;
float dy1 = 0;

// ==========================================
// 6. �жϻص����������߼�
// ==========================================
void pit_handler_0(void)
{
    if(get_flag == 1)
    {
        if(motor_init_flag == 1)
        {
            Cascade_Control(0.0f, 100.0f, 0.0f);
            dy1 = 100.0f - curr_y_pos;    
            if(fabs(dy1) < 0.6f)
            {
                reset_distance_integrator();
                motor_stop_all();            
                motor_init_flag = 0;
            }
        }
		
//		if(path_data_ready_flag==0&&motor_init_flag==0&&open_init_flag==1)
//		{
//		Cascade_Control(0.0f, 0.0f, 0.0f);
//		}
		
        
        if(motor_init_flag == 0)
        {
            CarControl();
        }
        get_flag = 0;
    }
}
