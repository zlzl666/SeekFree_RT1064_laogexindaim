#ifndef _my_encoder_h_
#define _my_encoder_h_

#include "zf_common_headfile.h"
#include "math.h"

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
/*************************全局变量声明*************************/
extern int16_t encoder_data_1;  // 左前
extern int16_t encoder_data_2;  // 右前
extern int16_t encoder_data_3;  // 右后
extern int16_t encoder_data_4;  // 左后
extern float encoder_raw_1;
extern float encoder_raw_2;
extern float encoder_raw_3;
extern float encoder_raw_4;

/*************************函数声明*************************/

void my_encoder_init(void);
void get_encoder(void);
#endif
