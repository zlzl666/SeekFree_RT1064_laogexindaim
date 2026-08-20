#include "zf_common_headfile.h"
#include "My_uart.h"
#include <stdlib.h>


		uint8_t is_path_frame = 0;
        uint8_t is_control_frame = 0;
/************************* 模块内部私有变量（外部不可访问） *************************/
// 串口接收相关
 uint8_t  uart_rx_byte = 0;
 uint8_t  line_buf[LINE_BUF_MAX_LEN] = {0};
 uint16_t line_buf_idx = 0;
 uint8_t  line_ready_flag = 0;

// 协议解析状态机
typedef enum {
    RECV_STATE_IDLE,        // 空闲，等待帧头
    RECV_STATE_RECV_DATA,   // 帧头匹配，接收数据中
} RecvState_t;
 RecvState_t recv_state = RECV_STATE_IDLE;

// 路径数据存储
	PathPoint_t path_point_buf[PATH_POINT_MAX_NUM] = {0};
	uint16_t path_point_total = 0;
	uint16_t path_point_current = 0;                     // 当前正在执行的路径点序号
	uint8_t  path_data_ready_flag = 0;

/************************* 新增控制指令相关变量（完全独立） *************************/
// 控制指令接收状态（独立于路径点状态）
typedef enum {
    CONTROL_RECV_STATE_IDLE,        // 空闲，等待控制帧头
    CONTROL_RECV_STATE_RECV_DATA,   // 控制帧头匹配，接收指令数据
} ControlRecvState_t;
ControlRecvState_t control_recv_state = CONTROL_RECV_STATE_IDLE;

ControlCmd_t control_cmd = {0};    // 控制指令缓冲区
uint8_t      control_cmd_ready = 0;// 控制指令就绪标志

	
	
	
	
/************************* 模块内部私有函数声明 *************************/
static void Sokoban_Parse_Line(uint8_t *line_str);
static void Control_Parse_Line(uint8_t *line_str); // 新增控制指令解析函数

// ==================== 串口接收中断服务函数（逐飞库适配版） ====================
// 更换串口号时，必须同步修改函数名：
// UART1 → UART1_IRQHandler

void UART1_IRQHandler(void)
{
    // 获取当前串口的LPUART外设指针
   // LPUART_Type *uart = LPUART1;
    // 1. 校验是否为“接收数据寄存器非空”中断（逐飞库未封装，直接用SDK）
    
        // 2. 读取接收到的单字节（使用逐飞库函数）
        uart_rx_byte = uart_read_byte(UART_PORT);
        
        // 3. 缓冲区溢出保护
        if(line_buf_idx < LINE_BUF_MAX_LEN - 1)
        {
            line_buf[line_buf_idx++] = uart_rx_byte;
            
            // 检测行结束符 \r\n，标记行就绪
            if(line_buf_idx >= 2)
            {
                if(line_buf[line_buf_idx-2] == '\r' && line_buf[line_buf_idx-1] == '\n')
                {
                    line_buf[line_buf_idx] = '\0'; // 补字符串结束符
                    line_ready_flag = 1;
                }
            }
        }
        else
        {
            // 溢出时重置行缓冲区
            line_buf_idx = 0;
            memset(line_buf, 0, LINE_BUF_MAX_LEN);
        }
        
      
        
    
}

// ==================== 模块初始化函数（逐飞库适配版） ====================
void UART_Init(void)
{
    // 1. 初始化串口（逐飞库4参数版本：串口号、波特率、TX引脚、RX引脚）
    uart_init(UART_PORT, UART_BAUDRATE, UART_TX_PIN, UART_RX_PIN);
    
    // 2. 使能串口接收中断（逐飞库专用函数，内部已包含中断使能）
    uart_rx_interrupt(UART_PORT, 1); // 1=使能，0=禁用
    
    // 3. 配置中断优先级（逐飞库通用函数）
   
    
        interrupt_set_priority(LPUART1_IRQn, 6);
      // __enable_irq();
    
    // 4. 重置所有状态和缓存
    UART_Reset();
}

// ==================== 模块周期处理函数（无需修改） ====================
void UART_Loop(void)
{
    // 检测到完整行，执行解析
    if(line_ready_flag == 1)
    {
		is_path_frame = 0;
        is_control_frame = 0;
       if(strstr((char*)line_buf, SOKOBAN_FRAME_HEADER) != NULL)
        {
			 is_path_frame = 1;
            // 原有路径点解析逻辑
            Sokoban_Parse_Line(line_buf);
        }
        else if(strstr((char*)line_buf, CONTROL_FRAME_HEADER) != NULL)
        {
			is_control_frame = 1;
            // 新增控制指令解析逻辑
            Control_Parse_Line(line_buf);
       }
		
	 if(recv_state == RECV_STATE_RECV_DATA || is_path_frame)
        {
            // 路径帧头行 + 接收状态下的所有行，都进入路径解析
            Sokoban_Parse_Line(line_buf);
        }
        if(control_recv_state == CONTROL_RECV_STATE_RECV_DATA || is_control_frame)
        {
            // 控制帧头行 + 接收状态下的所有行，都进入控制解析
            Control_Parse_Line(line_buf);
        }
	   
        
        // 解析完成，重置行缓冲区
        line_ready_flag = 0;
        line_buf_idx = 0;
        memset(line_buf, 0, LINE_BUF_MAX_LEN);
    }
}

// ==================== 数据就绪检查接口（无需修改） ====================
uint8_t UART_IsDataReady(void)
{
    return path_data_ready_flag;
}

// ==================== 获取路径点总数接口（无需修改） ====================
uint16_t UART_GetPathPointCount(void)
{
    return path_point_total;
}

// ==================== 获取指定路径点接口（无需修改） ====================
uint8_t UART_GetPathPoint(uint16_t index, PathPoint_t *point)
{
    // 校验参数合法性
    if(point == NULL || index >= path_point_total || path_data_ready_flag == 0)
    {
        return 1;
    }
    
    // 拷贝坐标数据
    point->x = path_point_buf[index].x;
    point->y = path_point_buf[index].y;
    
    return 0;
}

// ==================== 模块重置接口（无需修改） ====================
void UART_Reset(void)
{
    // 重置接收状态
    recv_state = RECV_STATE_IDLE;
    
    // 重置行缓冲区
    line_buf_idx = 0;
    line_ready_flag = 0;
    memset(line_buf, 0, LINE_BUF_MAX_LEN);
    
    // 重置路径数据
    path_point_total = 0;
	  path_point_current = 0;
    path_data_ready_flag = 0;
    memset(path_point_buf, 0, sizeof(path_point_buf));
	
	// 新增控制指令重置
    control_recv_state = CONTROL_RECV_STATE_IDLE;
    memset(&control_cmd, 0, sizeof(ControlCmd_t));
    control_cmd_ready = 0;
}

// ==================== 新增控制指令对外接口（独立） ====================
// 判断是否有新的控制指令
uint8_t UART_IsControlCmdReady(void)
{
    return control_cmd_ready;
}

// 获取控制指令（复制到用户缓冲区）
uint8_t UART_GetControlCmd(ControlCmd_t *cmd)
{
    if(cmd == NULL || control_cmd_ready == 0 || control_cmd.cmd_valid == 0)
    {
        return 1; // 失败
    }
    memcpy(cmd, &control_cmd, sizeof(ControlCmd_t));
    return 0; // 成功
}

// 清除控制指令就绪标志
void UART_ClearControlCmd(void)
{
    control_cmd_ready = 0;
    control_cmd.cmd_valid = 0;
}





// ==================== 内部核心行解析函数（无需修改） ====================
static void Sokoban_Parse_Line(uint8_t *line_str)
{
    // 1. 严格匹配帧头
    if(strcmp((char*)line_str, SOKOBAN_FRAME_HEADER"\r\n") == 0)
    {
        // 收到帧头，重置模块，进入数据接收状态
        UART_Reset();
        recv_state = RECV_STATE_RECV_DATA;
        return;
    }

    // 2. 严格匹配帧尾
    if(strcmp((char*)line_str, SOKOBAN_FRAME_TAIL"\r\n") == 0)
    {
        // 收到帧尾，标记数据就绪，回到空闲状态
        recv_state = RECV_STATE_IDLE;
        path_data_ready_flag = 1;
        return;
    }

    // 3. 数据接收状态：解析STEP路径行
    if(recv_state == RECV_STATE_RECV_DATA)
    {
        // 匹配STEP前缀
        char *step_ptr = strstr((char*)line_str, SOKOBAN_STEP_PREFIX);
        if(step_ptr != NULL)
        {
            // 定位冒号后的坐标数据段
            char *colon_ptr = strchr(step_ptr, ':');
            if(colon_ptr == NULL) return; // 无冒号，格式错误，丢弃
            colon_ptr++; // 跳过冒号，指向坐标起始位置

            // 按逗号分割，解析数字，两两分组为坐标点
            char *token = strtok(colon_ptr, ",");
            int32_t temp_coord[2] = {0};
            uint8_t  coord_idx = 0;

            while(token != NULL && path_point_total < PATH_POINT_MAX_NUM)
            {
                // 字符串转整数
                temp_coord[coord_idx++] = atoi(token);

                // 凑齐2个数字，存入路径点数组
                if(coord_idx >= 2)
                {
                    path_point_buf[path_point_total].x = temp_coord[0];
                    path_point_buf[path_point_total].y = temp_coord[1];
                    path_point_total++;
                    coord_idx = 0;
                }

                // 取下一个数字
                token = strtok(NULL, ",");
            }
        }
    }
}


// ==================== 新增控制指令解析函数（独立逻辑） ====================
static void Control_Parse_Line(uint8_t *line_str)
{
    // 1. 匹配控制指令帧头
    if(strcmp((char*)line_str, CONTROL_FRAME_HEADER"\r\n") == 0)
    {
        // 重置控制指令状态（不影响路径点状态）
        control_recv_state = CONTROL_RECV_STATE_RECV_DATA;
        memset(&control_cmd, 0, sizeof(ControlCmd_t));
        control_cmd_ready = 0;
        return;
    }

    // 2. 匹配控制指令帧尾
    if(strcmp((char*)line_str, CONTROL_FRAME_TAIL"\r\n") == 0)
    {
        control_recv_state = CONTROL_RECV_STATE_IDLE;
        control_cmd_ready = 1; // 控制指令就绪
        return;
    }

    // 3. 接收控制指令数据
    if(control_recv_state == CONTROL_RECV_STATE_RECV_DATA)
    {
        char *cmd_ptr = strstr((char*)line_str, CONTROL_CMD_PREFIX);
        if(cmd_ptr != NULL)
        {
            char *colon_ptr = strchr(cmd_ptr, ':');
            if(colon_ptr == NULL) return;
            colon_ptr++;

            // 解析格式：CMD:1,100 → cmd_id=1, cmd_param=100
            char *token = strtok(colon_ptr, ",");
            if(token != NULL)
            {
                control_cmd.cmd_id = atoi(token);
                token = strtok(NULL, ",");
                if(token != NULL)
                {
                    control_cmd.cmd_param = atoi(token);
                    control_cmd.cmd_valid = 1; // 指令有效
                }
            }
        }
    }
}




