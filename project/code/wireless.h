#ifndef _WIRELESS_H_
#define _WIRELESS_H_
#include "zf_common_headfile.h"

void parse_data(uint8 *buf, uint8 len);
void parse_single_char(uint8 *buf, uint8 len);
void judge_parse(uint8 *buf, uint8 len);
void printf_wireless(void);
void receive_wireless(void);
void pit_handler_2 (void);

extern uint8_t print_wireless_flag;
extern  int16_t   x ;
extern  int16_t   y ;
extern  uint8_t rx_flag;
extern char c1;
extern uint8_t judge_flag;
extern uint8_t uart_rx_irq_flag;
extern char data_buffer_tx[32];
#endif
