#include "zf_common_headfile.h"
#define IPS200_TYPE     (IPS200_TYPE_PARALLEL8)                                 // 并口两寸屏 这里宏定义填写 IPS200_TYPE_PARALLEL8
                                                                          // SPI 两寸屏 这里宏定义填写 IPS200_TYPE_SPI
void ALL_init(void)
{
// ips200_set_dir(IPS200_PORTAIT);
// ips200_init(IPS200_TYPE);       //使用调试串口时需关闭	
 //wireless_uart_init();//无线串口初始化
 my_encoder_init();
 my_imu963ra_init();
 my_motor_init();
CarGlobalPos_Init();
UART_Init();
		// 此处中断优先级代码
		  interrupt_set_priority(PIT_IRQn, 1);
		  //interrupt_set_priority(LPUART8_IRQn , 2);  	//无线串口
//		interrupt_set_priority(LPUART1_IRQn,0);
//		interrupt_set_priority(LPUART4_IRQn,0);
		// 此处中断优先级代码
	
	
		// 此处中断初始化代码
	  pit_ms_init(PIT_CH2, 10);	  //串口
  	  pit_ms_init(PIT_CH0, 1);	  //
  	  pit_ms_init(PIT_CH1, 1);	  //

		// 此处中断初始化代码
			interrupt_global_enable(0);//中断使能

	 
}