#include "zf_common_headfile.h"

uint8 data_buffer_rx[32];
char data_buffer_tx[32];
uint8 data_len;
uint8_t rx_flag = 0;
uint8_t tx_flag = 0;
int16_t x = 0;     //注意一下看看有没有问题
int16_t y = 0;
char c1;
uint8_t judge_flag = 0;
uint8_t uart_rx_irq_flag=0;
uint8_t print_wireless_flag = 0;
// 定义协议帧结构体
typedef struct 
{
    uint8 head;    // 帧头（比如 0xAA）
    uint16 value;  // 数据段
    uint8 check;   // 校验位
} ProtocolFrame;

ProtocolFrame frame;  // 定义结构体变量

//判断函数
void judge_parse(uint8 *buf, uint8 len)
{	 uint8 i = 0;
 for(i = 0; i < len; i++)
	{
	if(buf[i] == '(')
		{
		judge_flag=1;
		return ;
		}
        
	}
}

// 【核心解析函数】提取单字符（容错：跳过空格、括号）
void parse_single_char(uint8 *buf, uint8 len)
{
    uint8 i = 0;
    c1 = 0;

    // 遍历缓冲区，找到第一个有效字符（非空格、非括号）
    for(i = 0; i < len; i++)
    {
        if(buf[i] != ' ' && buf[i] != '(' && buf[i] != ')' && buf[i] != '\r' && buf[i] != '\n')
        {
            c1 = buf[i]; // 直接保存有效字符
            break;
        }
    }
}

void parse_data(uint8 *buf, uint8 len)
{
    uint8 i = 0;
    uint8 temp_buf[16];
    uint8 index = 0;

    // 初始化，避免残留值
    x = 0;
    y = 0;
    memset(temp_buf, 0, sizeof(temp_buf));

    // 1. 查找'('起始位
    for(i=0; i<len; i++)
    {
        if(buf[i] == '(')
        {
            index = 0;
            i++; // 跳过'('，指向数字起始位

            // 2. 循环读取第一个数字（直到','）
            while(i < len && buf[i] != ',' && index < 15) // 限制index防止越界
            {
                temp_buf[index++] = buf[i++];
            }
            temp_buf[index] = '\0';
            x = atoi((char *)temp_buf); // 解析x

            i++; // 跳过','，指向第二个数字起始位
            index = 0;
            memset(temp_buf, 0, sizeof(temp_buf));

            // 3. 循环读取第二个数字（直到')'）
            while(i < len && buf[i] != ')' && index < 15)
            {
                temp_buf[index++] = buf[i++];
            }
            temp_buf[index] = '\0';
            y = atoi((char *)temp_buf); // 解析y

            break; // 解析完成，退出循环
        }
    }
}


void printf_wireless(void)
{	//printf("x=%f, y=%f\r\n", curr_x_pos, curr_y_pos); // 解析后的串口值
	func_float_to_str(data_buffer_tx ,Angle_now,2);
	//sprintf(data_buffer_tx, "%f,%f", Angle_now,target_angle);
	wireless_uart_send_string(data_buffer_tx);
	wireless_uart_send_string("\r\n");
	return ;
}
void receive_wireless(void)
{
	 data_len = wireless_uart_read_buffer(data_buffer_rx, 32);                    // 查看是否有消息 默认缓冲区是 WIRELESS_UART_BUFFER_SIZE 总共 64 字节
        if(data_len != 0)                                                       // 收到了消息 读取函数会返回实际读取到的数据个数
        {     judge_parse(data_buffer_rx, data_len);
				
				if(judge_flag==1)
				{
				parse_data(data_buffer_rx, data_len);
				parse_single_char(data_buffer_rx, data_len);
				wireless_uart_send_buffer(data_buffer_rx, data_len); 
				}
				else
				{
				parse_single_char(data_buffer_rx, data_len);
				wireless_uart_send_buffer(data_buffer_rx, data_len);
				}
		//uart_rx_irq_flag=1;
			rx_flag=1;
			 memset(data_buffer_rx, 0, 32);
        }
		return ;
}



// ===================== 定时器中断函数【仅置标志位】=====================//

void pit_handler_2(void)
{
	//print_wireless_flag = 1;  // 标记需要打印
   // printf_wireless();
	//receive_wireless();
	}
	