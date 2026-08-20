#ifndef __MY_UART_H
#define __MY_UART_H




#include "zf_common_headfile.h"
#include <stdint.h>



// ###########################################################################
// ########################## 可配置参数（按需修改） ##########################
// ###########################################################################
// 串口号选择：RT1064支持UART_1~UART_8（UART7部分引脚可用）
#define UART_PORT     UART_1
// 串口波特率：必须与上位机完全一致
#define UART_BAUDRATE 115200
// 串口TX引脚：参考zf_driver_uart.h的uart_tx_pin_enum枚举
#define UART_TX_PIN   UART1_TX_B12
// 串口RX引脚：参考zf_driver_uart.h的uart_rx_pin_enum枚举
#define UART_RX_PIN   UART1_RX_B13
// 中断优先级：RT1064范围0-15，数值越小优先级越高，建议6-10
#define UART_IRQ_PRIO 6

// 缓冲区配置
#define LINE_BUF_MAX_LEN      256   // 单行数据最大长度
#define PATH_POINT_MAX_NUM    200   // 最大支持的路径点总数
// ###########################################################################
// ########################## 配置结束，以下无需修改 ##########################
// ###########################################################################

/************************* 协议固定标识 *************************/
#define SOKOBAN_FRAME_HEADER  "@SOKOBAN_START"
#define SOKOBAN_FRAME_TAIL    "@SOKOBAN_END"
#define SOKOBAN_STEP_PREFIX   "STEP"

// 新增控制指令相关宏（自定义）
#define CONTROL_FRAME_HEADER    "CONTROL_HEAD"  // 控制帧头
#define CONTROL_FRAME_TAIL      "CONTROL_TAIL"  // 控制帧尾
#define CONTROL_CMD_PREFIX      "CMD"           // 控制指令前缀
#define CONTROL_BUF_MAX_LEN     32              // 控制指令缓冲区大小

/************************* 对外数据类型 *************************/
// 路径坐标点结构体
typedef struct {
    int32_t x;  // 网格X坐标
    int32_t y;  // 网格Y坐标
} PathPoint_t;

// 新增控制指令结构体（自定义）
typedef struct {
    uint8_t cmd_id;    // 指令ID：1-启动，2-停止，3-调速等
    uint16_t cmd_param;// 指令参数：如速度值、延时值等
    uint8_t cmd_valid; // 指令有效标志
} ControlCmd_t;


/************************* 对外接口函数声明 *************************/
/**
 * @brief  SOKOBAN协议模块初始化（初始化串口+中断+状态）
 * @note   请在main函数初始化阶段调用一次
 */
void UART_Init(void);

/**
 * @brief  模块周期处理函数（必须在主循环中持续调用，建议1ms一次）
 * @note   内部处理行数据解析，无数据时无额外开销
 */
void UART_Loop(void);

/**
 * @brief  检查是否收到完整的路径数据（帧尾匹配完成）
 * @retval 1=数据就绪可读取，0=无就绪数据
 */
//uint8_t UART_DataReady(void);

/**
 * @brief  获取解析到的路径点总数量
 * @retval 路径点总数（0=无数据）
 */
uint16_t UART_GetPathPointCount(void);

/**
 * @brief  获取指定序号的路径坐标点
 * @param  index  路径点序号（从0开始）
 * @param  point  输出参数，存储坐标点的结构体指针
 * @retval 0=读取成功，1=序号越界/数据未就绪
 */
uint8_t UART_GetPathPoint(uint16_t index, PathPoint_t *point);

/**
 * @brief  重置模块，清空所有缓存数据和状态，准备接收新的帧
 * @note   路径执行完成后建议调用，避免旧数据干扰
 */
void UART_Reset(void);
 uint8_t UART_IsDataReady(void);
void UART1_IRQHandler(void);


// 新增控制指令接口
uint8_t UART_IsControlCmdReady(void);  // 判断是否有新控制指令
uint8_t UART_GetControlCmd(ControlCmd_t *cmd); // 获取控制指令
void UART_ClearControlCmd(void);        // 清除控制指令标志

		//全局变量定义
extern uint8_t  uart_rx_byte ;
extern uint8_t  line_buf[LINE_BUF_MAX_LEN] ;
extern uint16_t line_buf_idx;
extern uint8_t  line_ready_flag ;
extern uint8_t  path_data_ready_flag;
extern	PathPoint_t path_point_buf[PATH_POINT_MAX_NUM] ;
extern	uint16_t path_point_total ;
extern	uint16_t path_point_current ;


#endif