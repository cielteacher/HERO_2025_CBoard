#include "remote.h"
#include "Referee_unpack.h"
#include "PID.h"
//uint8_t Remote_flag = 0;
//uint8_t Usart1_Remote_Dma[2][RC_FRAME_LENGTH + 1];
#include "usb_task.h"
#include "queue.h"
#include "task.h"
RC_Ctl_t RC_CtrlData;
USARTInstance *remote_uart;
TaskHandle_t Task_Remote_Handle;
uint8_t Quanta_Seq;
uint8_t Quanta_BUFF[512];
extern ReceiveQuantaData_t	ReceiveQuantaData;

#define QUANTA_CUSTOM_CMD_ID       ((uint16_t)0x0310)
#define QUANTA_CUSTOM_LEN_SIZE     ((uint16_t)sizeof(uint16_t))
#define QUANTA_CUSTOM_FRAME_DATA_MAX_LEN ((uint16_t)300U)
#define QUANTA_CUSTOM_MAX_LEN      ((uint16_t)(QUANTA_CUSTOM_FRAME_DATA_MAX_LEN - QUANTA_CUSTOM_LEN_SIZE))
#define QUANTA_FRAME_HEADER_SIZE   ((uint16_t)sizeof(PACK_HEAD_t))
#define QUANTA_FRAME_CMD_SIZE      ((uint16_t)sizeof(uint16_t))
#define QUANTA_FRAME_CRC16_SIZE    ((uint16_t)sizeof(uint16_t))
#define QUANTA_FRAME_MAX_LEN       (QUANTA_FRAME_HEADER_SIZE + QUANTA_FRAME_CMD_SIZE + QUANTA_CUSTOM_LEN_SIZE + QUANTA_CUSTOM_MAX_LEN + QUANTA_FRAME_CRC16_SIZE)
#define QUANTA_TX_QUEUE_DEPTH      16U
#define QUANTA_UART_READY_TIMEOUT_MS 10U
#define QUANTA_DMA_START_TIMEOUT_MS  10U
#define QUANTA_UART_TX_TIMEOUT_MS    10U
#define QUANTA_TX_MIN_INTERVAL_MS    5U

static HAL_StatusTypeDef Quanta_Send(const uint8_t *data);
static QueueHandle_t Quanta_TxQueue;
static StaticQueue_t Quanta_TxQueueControl;
static uint8_t Quanta_TxQueueStorage[QUANTA_TX_QUEUE_DEPTH * sizeof(ReceiveQuantaData_t)] __attribute__((section(".ccmram"), aligned(4)));
static ReceiveQuantaData_t Quanta_TxPacket __attribute__((section(".ccmram"), aligned(4)));
static ReceiveQuantaData_t Quanta_DroppedPacket __attribute__((section(".ccmram"), aligned(4)));
static QuantaTxStats_t Quanta_TxStats;
static TickType_t Quanta_LastTxTick;

uint8_t Quanta_TxQueuePush(const ReceiveQuantaData_t *data)
{
    if ((Quanta_TxQueue == NULL) || (data == NULL))
    {
        Quanta_TxStats.dropped_invalid++;
        return 0U;
    }

    Quanta_TxStats.received++;

    if (xQueueSend(Quanta_TxQueue, data, 0U) == pdPASS)
    {
        return 1U;
    }

    if (xQueueReceive(Quanta_TxQueue, &Quanta_DroppedPacket, 0U) == pdPASS)
    {
        Quanta_TxStats.dropped_queue_full++;
    }
    else
    {
        Quanta_TxStats.dropped_invalid++;
        return 0U;
    }

    if (xQueueSend(Quanta_TxQueue, data, 0U) == pdPASS)
    {
        return 1U;
    }

    Quanta_TxStats.dropped_invalid++;
    return 0U;
}

const QuantaTxStats_t *Quanta_GetTxStats(void)
{
    return &Quanta_TxStats;
}

/**
* @brief  遥控器数据接收回调函数
*/
__weak void STOPControlProcess(void)
{
	memset(&RC_CtrlData.key, 0, sizeof(RC_CtrlData.key) );
	memset(&RC_CtrlData.key_count, 0, sizeof(RC_CtrlData.key_count) );
    return;
}

/**
 * @brief 遥控器模式控制回调函数
 */
void RemoteControlProcess(void)
{
	RC_CtrlData.RemoteMode = REMOTE_INPUT;

	RC_CtrlData.Key_CH[0]  = (float )(RC_CtrlData.rc.ch[0] - REMOTE_CONTROLLER_STICK_OFFSET)/ 660;
	RC_CtrlData.Key_CH[1]  = (float )(RC_CtrlData.rc.ch[1] - REMOTE_CONTROLLER_STICK_OFFSET)/ 660;
	RC_CtrlData.Key_CH[2]  = (float )(RC_CtrlData.rc.ch[2] - REMOTE_CONTROLLER_STICK_OFFSET)/ 660;
	RC_CtrlData.Key_CH[3]  = (float )(RC_CtrlData.rc.ch[3] - REMOTE_CONTROLLER_STICK_OFFSET)/ 660;

	deadline_limit(RC_CtrlData.Key_CH[0] , 0.05f);
	deadline_limit(RC_CtrlData.Key_CH[1] , 0.05f);
	deadline_limit(RC_CtrlData.Key_CH[2] , 0.05f);
	deadline_limit(RC_CtrlData.Key_CH[3] , 0.05f);
}

/**
 * @brief 键鼠模式控制回调函数
 */
void MouseKeyControlProcess(void)
{
	RC_CtrlData.RemoteMode=KEY_MOUSE_INPUT;

	limit (RC_CtrlData.mouse. x,660,-660);
	limit (RC_CtrlData.mouse. y,660,-660);
	limit (RC_CtrlData.mouse. z,660,-660);

	RC_CtrlData.Mouse_Ch[0]=(float)(RC_CtrlData.mouse. x)/660;
	RC_CtrlData.Mouse_Ch[1]=(float)(RC_CtrlData.mouse. y)/660;
	RC_CtrlData.Mouse_Ch[2]=(float)(RC_CtrlData.mouse. z)/660;

	deadline_limit(RC_CtrlData.Mouse_Ch[0],0.005f);
	deadline_limit(RC_CtrlData.Mouse_Ch[1],0.005f);
	deadline_limit(RC_CtrlData.Mouse_Ch[2],0.005f);
}

void Remote_Rx(uint8_t *RxMsg) {
    if(RxMsg[0]!= 0xA9 || RxMsg[1]!= 0x53)  return;
    /* Channel 0, 1, 2, 3 */
	RC_CtrlData.rc.ch[0] = (RxMsg[2] | (RxMsg[3] << 8)) & 0x07FF ;
    RC_CtrlData.rc.ch[1] = ((RxMsg[3] >> 3) | (RxMsg[4] << 5)) & 0x07FF ;
    RC_CtrlData.rc.ch[2] = ((RxMsg[4] >> 6) | (RxMsg[5] << 2) | (RxMsg[6] << 10)) & 0x07FF ;
    RC_CtrlData.rc.ch[3] = ((RxMsg[6] >> 1) | (RxMsg[7] << 7)) & 0x07FF ;

    RC_CtrlData.rc.mode_sw = (RxMsg[7] >> 4 & 0x0003);
    RC_CtrlData.rc.pause   = (RxMsg[7] >> 6 & 0x0001);
    RC_CtrlData.rc.fn_1    = (RxMsg[7] >> 7 & 0x0001);
	RC_CtrlData.rc.fn_2    = (RxMsg[8]      & 0x0001);
	RC_CtrlData.rc.wheel   =((RxMsg[8] >> 1) | (RxMsg[9]<<7))& 0x07FF;
	RC_CtrlData.rc.trigger = (RxMsg[9] >> 4 & 0x0001);

    /* Mouse axis: X, Y, Z */
    RC_CtrlData.mouse.x = (int16_t)(RxMsg[10] | (RxMsg[11] << 8));
    RC_CtrlData.mouse.y = (int16_t)(RxMsg[12] | (RxMsg[13] << 8));
    RC_CtrlData.mouse.z = (int16_t)(RxMsg[14] | (RxMsg[15] << 8));

    /* Mouse Left, Right Is Press  */
    RC_CtrlData.mouse.press_l = RxMsg[16]    & 0x0003;
    RC_CtrlData.mouse.press_r = RxMsg[16]>>2 & 0x0003;
    RC_CtrlData.mouse.press_m = RxMsg[16]>>4 & 0x0003;

    /* KeyBoard value */
    *(uint16_t * ) & (RC_CtrlData.key[KEY_PRESS]) = (uint16_t)(RxMsg[17] | RxMsg[18] << 8 );
    RC_CtrlData.crc16   =  (RxMsg[19]  | (RxMsg[20]<<8)) &  0x07FF;

    if (RC_CtrlData.key[KEY_PRESS].Ctrl) // ctrl键按下
        RC_CtrlData.key[KEY_PRESS_WITH_CTRL] = RC_CtrlData.key[KEY_PRESS];
    else
        memset(&RC_CtrlData.key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (RC_CtrlData.key[KEY_PRESS].Shift) // shift键按下
        RC_CtrlData.key[KEY_PRESS_WITH_SHIFT] = RC_CtrlData.key[KEY_PRESS];
    else
        memset(&RC_CtrlData.key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = RC_CtrlData.key[KEY_PRESS].keys,                     // 当前按键是否按下
        key_last = RC_CtrlData.Lastkey[KEY_PRESS].keys,                     // 上一次按键是否按下
        key_with_ctrl = RC_CtrlData.key[KEY_PRESS_WITH_CTRL].keys,          // 当前ctrl组合键是否按下
        key_with_shift = RC_CtrlData.key[KEY_PRESS_WITH_SHIFT].keys,        //  当前shift组合键是否按下
        key_last_with_ctrl = RC_CtrlData.Lastkey[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = RC_CtrlData.Lastkey[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            RC_CtrlData.key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            RC_CtrlData.key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            RC_CtrlData.key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

     memcpy(&RC_CtrlData.Lastkey, &RC_CtrlData.key, sizeof(RC_CtrlData.key));

    switch (RC_CtrlData.rc.mode_sw) {
        case REMOTE_INPUT:
            //遥控器控制模式
            RemoteControlProcess();
            break;

        case KEY_MOUSE_INPUT:
            //键鼠控制模式
		    MouseKeyControlProcess();
            break;
        case STOP:
			RC_CtrlData.RemoteMode = STOP;
            STOPControlProcess();
            break;
    }
    RC_CtrlData.mouse.last_press_l = RC_CtrlData.mouse.press_l;
    RC_CtrlData.mouse.last_press_r = RC_CtrlData.mouse.press_r;
	Feed_Dog(RC_CtrlData.Remote_dog);
}

/**
* @brief  获取遥控器指针
*/
RC_Ctl_t *get_remote_control_point(void)
{
    return &RC_CtrlData;
}

/**
* @brief  看门狗丢失函数
*/
void RCLostCallback(void * id)
{
	memset(&RC_CtrlData.key, 0, sizeof(RC_CtrlData.key) );
	memset(&RC_CtrlData.key_count, 0, sizeof(RC_CtrlData.key_count) );
}

/**@brief 遥控器数据乱码检测 */
uint8_t REMOTE_IfDataError( void *id)
{
	if ( (RC_CtrlData.rc.mode_sw != 0 && RC_CtrlData.rc.mode_sw != 1 && RC_CtrlData.rc.mode_sw != 2)
	|| (RC_CtrlData.rc.pause != 0 && RC_CtrlData.rc.pause != 1)
	|| (RC_CtrlData.rc.fn_1 != 0  && RC_CtrlData.rc.fn_1 != 1)
	|| (RC_CtrlData.rc.fn_2 != 0  && RC_CtrlData.rc.fn_2 != 1)
	|| (RC_CtrlData.rc.trigger != 0  && RC_CtrlData.rc.trigger != 1)
	|| (RC_CtrlData.rc.ch[1] > 1684 || RC_CtrlData.rc.ch[0] < 364)
	|| (RC_CtrlData.rc.ch[2] > 1684 || RC_CtrlData.rc.ch[1] < 364)
	|| (RC_CtrlData.rc.ch[3] > 1684 || RC_CtrlData.rc.ch[2] < 364)
	|| (RC_CtrlData.rc.wheel > 1684 || RC_CtrlData.rc.wheel < 364))
		return 0;
	else
		return 1;
}

/**@brief 遥控器初始化 */
void Remote_Init() {
	WatchDog_Init_config RC_Dog = {
		.watch_callback = RCLostCallback,
		.feed_callback = REMOTE_IfDataError,
		.dog_name = "RemoteDog",
		.owner_id = &RC_CtrlData,
		.Max_num = 30,
	};
   RC_CtrlData.RemoteMode = STOP;
   RC_CtrlData.Remote_dog = WatchDog_Init(RC_Dog);

	USART_Init_Config_s remote_config = {
			.data_len = (RC_FRAME_LENGTH),
			.usart_handle = &huart1,
		    .module_callback = Remote_Rx,
	};
	remote_uart = USARTRegister(&remote_config);
    Quanta_TxQueue = xQueueCreateStatic(QUANTA_TX_QUEUE_DEPTH, sizeof(ReceiveQuantaData_t), Quanta_TxQueueStorage, &Quanta_TxQueueControl);
    xTaskCreate((TaskFunction_t)Task_Remote,            "Task_Remote",            128*2, NULL, 7, &Task_Remote_Handle);
}

void Task_Remote(void *pvParameters)
{
	for(;;)
	{
        if (Quanta_TxQueue == NULL)
        {
            vTaskDelay(1);
            continue;
        }

        if (xQueueReceive(Quanta_TxQueue, &Quanta_TxPacket, portMAX_DELAY) != pdPASS)
        {
            continue;
        }

        if (Quanta_TxPacket.frame_header.sof == RECEIVE_SOF &&
            (Quanta_TxPacket.frame_header.id & 0x0FU) == RECEIVE_CAPABILITIES_DATA_ID &&
            Quanta_TxPacket.eof == RECEIVE_EOF)
        {
            TickType_t now = xTaskGetTickCount();
            TickType_t elapsed = now - Quanta_LastTxTick;

            if (elapsed < pdMS_TO_TICKS(QUANTA_TX_MIN_INTERVAL_MS))
            {
                vTaskDelay(pdMS_TO_TICKS(QUANTA_TX_MIN_INTERVAL_MS) - elapsed);
            }

            if (Quanta_Send(Quanta_TxPacket.data.custom_byte_block) == HAL_OK)
            {
                Quanta_TxStats.sent++;
                Quanta_LastTxTick = xTaskGetTickCount();
            }
            else
            {
                Quanta_TxStats.dropped_send_error++;
            }
        }
        else
        {
            Quanta_TxStats.dropped_invalid++;
        }
	}
}
static HAL_StatusTypeDef Quanta_Send(const uint8_t *data)
{
    /*
     * 0x0310 Robot -> Custom Client frame, byte-exact layout:
     *
     * byte 0       : SOF      = 0xA5
     * byte 1       : data_len low  = 0x2C   // 300 = 0x012C
     * byte 2       : data_len high = 0x01
     * byte 3       : seq
     * byte 4       : CRC8(header[0..3])
     * byte 5       : cmd_id low  = 0x10     // 0x0310 little-endian
     * byte 6       : cmd_id high = 0x03
     * byte 7..306  : data[0..299]
     * byte 307..308: CRC16(frame[0..306]), little-endian
     *
     * Total: 309 bytes.
     */

    enum
    {
        QUANTA_FRAME_LEN  = 309,
        QUANTA_DATA_LEN   = 300,
        QUANTA_DATA_START = 7,
        QUANTA_CRC16_POS  = 307
    };

    TickType_t start_tick;

    if (data == NULL)
    {
        return HAL_ERROR;
    }

    if (sizeof(Quanta_BUFF) < QUANTA_FRAME_LEN)
    {
        return HAL_ERROR;
    }

    start_tick = xTaskGetTickCount();
    while (huart1.gState != HAL_UART_STATE_READY)
    {
        if ((xTaskGetTickCount() - start_tick) > pdMS_TO_TICKS(QUANTA_UART_READY_TIMEOUT_MS))
        {
            Quanta_TxStats.uart_ready_timeout++;
            return HAL_BUSY;
        }
        vTaskDelay(1);
    }

    memset(Quanta_BUFF, 0, sizeof(Quanta_BUFF));

    /* Header: A5 2C 01 seq crc8 */
    Quanta_BUFF[0] = 0xA5;
    Quanta_BUFF[1] = 0x2C;          // data_len = 300 low byte
    Quanta_BUFF[2] = 0x01;          // data_len = 300 high byte
    Quanta_BUFF[3] = Quanta_Seq;
    append_CRC8_check_sum(Quanta_BUFF, 5);

    /* cmd_id = 0x0310, little-endian */
    Quanta_BUFF[5] = 0x10;
    Quanta_BUFF[6] = 0x03;

    /* payload: exactly 300 raw bytes, no inner length field */
    memcpy(&Quanta_BUFF[QUANTA_DATA_START], data, QUANTA_DATA_LEN);

    /* CRC16 over bytes 0..306, stored little-endian at 307..308 */
    {
        append_CRC16_check_sum(Quanta_BUFF, QUANTA_CRC16_POS+2);
//        Quanta_BUFF[QUANTA_CRC16_POS]     = (uint8_t)(crc16 & 0xFF);
//        Quanta_BUFF[QUANTA_CRC16_POS + 1] = (uint8_t)((crc16 >> 8) & 0xFF);
    }

    if (HAL_UART_Transmit(&huart1, Quanta_BUFF, QUANTA_FRAME_LEN, QUANTA_UART_TX_TIMEOUT_MS) != HAL_OK)
    {
        Quanta_TxStats.dropped_send_error++;
        return HAL_BUSY;
    }

    Quanta_Seq++;
    return HAL_OK;
}