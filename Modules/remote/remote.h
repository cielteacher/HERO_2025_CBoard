/**
 * @file    remote.h
 * @author  yao
 * @date    1-May-2020
 * @brief   遥控器模块头文件
 */

#ifndef __remote_H
#define __remote_H

#include "RMLibHead.h"
#include "stdlib.h"
#include "WatchDog.h"
#include "bsp_usart.h"

RMLIB_CPP_BEGIN

extern USARTInstance *remote_uart;

#define RC_FRAME_LENGTH 21u
#define REMOTE_CONTROLLER_STICK_OFFSET 1024

// 获取按键操作
#define KEY_PRESS 0
#define KEY_STATE 1
#define KEY_PRESS_WITH_CTRL 1
#define KEY_PRESS_WITH_SHIFT 2

/**@brief 去除遥控器摇杆死区 */
#define deadline_limit(value, dealine)                     \
	{                                                      \
		if ((value) <= (dealine) && (value) >= -(dealine)) \
			value = 0;                                     \
	}

typedef enum {
    REMOTE_INPUT = 2,       
    KEY_MOUSE_INPUT = 1,   
    STOP = 0,                
} InputMode_e;
typedef	struct
	{
		int16_t ch[4];
		uint8_t mode_sw;
        uint8_t pause;
        uint8_t fn_1;
        uint8_t fn_2;
        uint16_t wheel;
        uint8_t trigger;
	} rc_t;
typedef	struct
	{
		int16_t x;
		int16_t y;
		int16_t z;
		uint8_t last_press_l;
		uint8_t last_press_r;
		uint8_t last_press_m;
		uint8_t press_l;
		uint8_t press_r;
		uint8_t press_m;
	} mouse_t;
	
typedef union
{   
    struct 
    {
		uint16_t W: 1;
		uint16_t S: 1;
		uint16_t A: 1;
		uint16_t D: 1;
		uint16_t Shift: 1;
		uint16_t Ctrl: 1;
		uint16_t Q: 1;
		uint16_t E: 1;
		uint16_t R: 1;
		uint16_t F: 1;
		uint16_t G: 1;
		uint16_t Z: 1;
		uint16_t X: 1;
		uint16_t C: 1;
		uint16_t V: 1;
		uint16_t B: 1;
    };
    uint16_t keys;
} Key_t;

#define Key_W 0
#define Key_S 1
#define Key_D 2
#define Key_A 3
#define Key_Shift 4
#define Key_Ctrl 5
#define Key_Q 6
#define Key_E 7
#define Key_R 8
#define Key_F 9
#define Key_G 10
#define Key_Z 11
#define Key_X 12
#define Key_C 13
#define Key_V 14
#define Key_B 15


/**
 * @brief 遥控器整体数据结构体
 */
#pragma pack(1)

typedef struct {
	float Key_CH[4];    //!<@brief Ò£¿ØÆ÷CHÒ£¸ÐÊý¾Ý
	float Mouse_Ch[3];  // !<@brief Êó±êÊý¾Ý
	rc_t rc;  /*Ò£¿ØÆ÷Êý¾Ý*/
    mouse_t mouse;  /*Êó±êÊý¾Ý*/
    Key_t key[3];
    Key_t Lastkey[3];
	uint8_t key_count[3][16];
    InputMode_e RemoteMode;
	uint8_t online_cnt;   /*!< online count */
	WatchDog_TypeDef *Remote_dog;
	uint16_t crc16; 
} RC_Ctl_t;

#pragma pack()

typedef struct {
    uint32_t received;
    uint32_t sent;
    uint32_t dropped_queue_full;
    uint32_t dropped_invalid;
    uint32_t dropped_send_error;
    uint32_t uart_ready_timeout;
    uint32_t dma_start_timeout;
    uint32_t len_clamped;
} QuantaTxStats_t;

/**
 * @brief 遥控器数据接收函数
 * @param[in] RxMsg 遥控器串口原始数据
 */
void Remote_Rx(uint8_t *RxMsg);

/**
 * @brief 遥控器数据归零
 */
void RemoteClear(void);

/**
 * @brief 停止模式控制回调函数
 */
void STOPControlProcess(void);

/**
* @brief  获取遥控器指针
*/
RC_Ctl_t *get_remote_control_point(void);

/**
* @brief  遥控器初始化函数 因为只有一个遥控器 不需要返回指针
*/
void Remote_Init(void);
const QuantaTxStats_t *Quanta_GetTxStats(void);
/**
 * @brief 遥控器接收任务
 */
void Task_Remote(void *pvParameters);


RMLIB_CPP_END

#endif