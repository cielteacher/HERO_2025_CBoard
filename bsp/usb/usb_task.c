#include "usb_task.h"

#include <stdbool.h>
#include <string.h>

#include "CRC.h"
#include "cmsis_os.h"
#include "ins_task.h"
#include "usb_debug.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_conf.h"
#include "WatchDog.h"
#include "bsp_dwt.h"
#include "Referee_unpack.h"
#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t usb_high_water;
#endif

#define USB_TASK_CONTROL_TIME 2 // ms USB任务执行频率

#define USB_OFFLINE_THRESHOLD 100 // ms USB离线时间阈值
#define USB_CONNECT_CNT       10

// clang-format off
// 发送时间间隔，每次发送经过以下时间后发送消息
#define SEND_DURATION_Imu         1   // ms
#define SEND_DURATION_Cap         100  // ms
#define SEND_DURATION_Debug       5   // ms
#define SEND_DURATION_RobotInfo   10  // ms
#define SEND_DURATION_Pid         10  // ms
#define SEND_DURATION_AllRobotHp  10  // ms
#define SEND_DURATION_GameStatus  10  // ms
#define SEND_DURATION_RobotMotion 10  // ms
// clang-format on

#define USB_RX_DATA_SIZE 512 // byte
#define USB_RECEIVE_LEN  128 // byte
#define HEADER_SIZE      3   // byte
extern Gimbal_ctrl_cmd_t gimbal_control;
extern uint8_t quanta_status;
// ##send_name 是一个预处理器操作符，用于将 send_name 的值与 字符 连接
// 检查是否已经过了一定的时间间隔， 超过时间间隔后，发送消息
#define CheckDurationAndSend(send_name)                                                                                \
    do                                                                                                                 \
    {                                                                                                                  \
        if ((HAL_GetTick() - LAST_SEND_TIME.##send_name) >= SEND_DURATION_##send_name)                                 \
        {                                                                                                              \
            LAST_SEND_TIME.##send_name = HAL_GetTick();                                                                \
            UsbSend##send_name##Data();                                                                                \
        }                                                                                                              \
    } while (0)

// 记录通信时间戳
static float USB_DWT_CNT = 0, IMU_DWT_CNT = 0;

static const Imu_t *IMU;
static const ChassisSpeedVector_t *FDB_SPEED_VECTOR;
// 视觉接收全局变量

WatchDog_TypeDef *UsbDog;
ReceiveVisionData_t ReceiveVisionData;
 ReceiveQuantaData_t ReceiveQuantaData;
// 陀螺仪数据接收
static attitude_t *ins;
// 判断USB连接状态用到的一些变量
bool USB_OFFLINE = true;
static uint32_t RECEIVE_TIME = 0;
static uint32_t LATEST_RX_TIMESTAMP = 0;
static uint32_t CONTINUE_RECEIVE_CNT = 0;

// 数据发送结构体
// clang-format off
static SendDataImu_s         SEND_DATA_IMU;             // 发送IMU数据
static SendCapabilitiesData_s Send_Capabilities_Data;
// clang-format on

// 数据接收结构体
// static ReceiveDataVirtualRc_s RECEIVE_VIRTUAL_RC_DATA;  // 机器人虚拟遥控器结构体

// 机器人控制指令数据
// static RobotCmdData_t ROBOT_CMD_DATA;
// static RC_ctrl_t VIRTUAL_RC_CTRL;

// 发送数据间隔时间
typedef struct
{
    uint32_t Imu;
    uint32_t Cap;
} LastSendTime_t;
static LastSendTime_t LAST_SEND_TIME;

uint8_t a = 10;
/*******************************************************************************/
/* Main Function                                                               */
/*******************************************************************************/

static void UsbSendData(void);
static void UsbSendCapabilitiesData(void);
static void UsbReceiveData(void);
static void UsbInit(void);

/*******************************************************************************/
/* Send Function                                                               */
/*******************************************************************************/

static void UsbSendImuData(void);
static void UsbSendDebugData(void);
static void UsbSendRobotInfoData(void);
static void UsbSendAllRobotHpData(void);
static void UsbSendGameStatusData(void);
static void UsbSendRobotMotionData(void);
static void UsbOfflineCaback(void *id); //!< @brief  虚拟串口离线回调函数

/*******************************************************************************/
/* Receine Function                                                               */
/*******************************************************************************/
void VisionDataReceive(uint8_t *data, uint8_t id);
/******************************************************************/
/* Task                                                           */
/******************************************************************/

float send_tims, send_tim, last_tim;
float last_receive_tim;
/**
 * @brief      USB任务主函数
 * @param[in]  argument: 任务参数
 * @retval     None
 */
void Task_Usb(void *pvParameters)
{
    vTaskDelay(10); // µȴýUSBɨ±¸³õʼ»¯ͪ³ɍ
    UsbInit();
    while (1)
    {
        //		if(cnt++ >= 2) {
        //            cnt = 0;
        last_tim = DWT_GetTimeline_ms() - send_tim;
        send_tim = DWT_GetTimeline_ms(); // DWT_GetDeltaT((void *)&USB_DWT_CNT) * 1000.0f;
        UsbSendData();
        send_tims = DWT_GetTimeline_ms() - send_tim;
        //		}

        UsbReceiveData();
        //        if (HAL_GetTick() - RECEIVE_TIME > USB_OFFLINE_THRESHOLD) {
        //            USB_OFFLINE = true;
        //            CONTINUE_RECEIVE_CNT = 0;
        //        } else if (CONTINUE_RECEIVE_CNT > USB_CONNECT_CNT) {
        //            USB_OFFLINE = false;
        //        } else {
        //            CONTINUE_RECEIVE_CNT++;
        //        }

        vTaskDelay(USB_TASK_CONTROL_TIME);

        // #if INCLUDE_uxTaskGetStackHighWaterMark
        //         usb_high_water = uxTaskGetStackHighWaterMark(NULL);
        // #endif
    }
}

/*******************************************************************************/
/* Main Function                                                               */
/*******************************************************************************/

/**
 * @brief      USB初始化
 * @param      None
 * @retval     None
 */
static void UsbInit(void)
{
    // 订阅数据
    // IMU = Subscribe(IMU_NAME);                        // 获取IMU数据指针
    // FDB_SPEED_VECTOR = Subscribe(CHASSIS_FDB_SPEED_NAME);  // 获取底盘速度矢量指针

    // 数据置零
    memset(&LAST_SEND_TIME, 0, sizeof(LastSendTime_t));

    // 1.初始化IMU数据包
    SEND_DATA_IMU.frame_header.sof = SEND_SOF;
    SEND_DATA_IMU.frame_header.len = (uint8_t)(sizeof(SendDataImu_s));
    SEND_DATA_IMU.frame_header.id = SEND_IMU_DATA_ID;
    SEND_DATA_IMU.eof = SEND_EOF;
    Send_Capabilities_Data.frame_header.sof = SEND_SOF;
    Send_Capabilities_Data.frame_header.len = (uint8_t)(sizeof(SendCapabilitiesData_s));
    Send_Capabilities_Data.frame_header.id = SEND_Capabilities_DATA_ID;
    Send_Capabilities_Data.eof = SEND_EOF;
    // 获取陀螺仪数据
    ins = INS_Init();

    /* 初始化虚拟串口看门狗 */
    WatchDog_Init_config UsbConfig = {
        .watch_callback = UsbOfflineCaback,
        .dog_name = "USBDOG",
        .owner_id = 0,
        .Max_num = 10,
    };
    UsbDog = WatchDog_Init(UsbConfig);
}

/**
 * @brief      用USB发送数据
 * @param      None
 * @retval     None
 */
static void UsbSendData(void)
{
    // 发送Imu数据
    //    CheckDurationAndSend(Imu);
    if ((HAL_GetTick() - LAST_SEND_TIME.Imu) >= SEND_DURATION_Imu)
    {
        LAST_SEND_TIME.Imu = HAL_GetTick();
        SEND_DATA_IMU.time_stamp = HAL_GetTick();
        UsbSendImuData();
    }
    if ((HAL_GetTick() - LAST_SEND_TIME.Cap) >= SEND_DURATION_Cap)
    {
        LAST_SEND_TIME.Cap = HAL_GetTick();
        Send_Capabilities_Data.time_stamp = HAL_GetTick();
        UsbSendCapabilitiesData();
    }
}

/**
 * @brief      USB接收数据
 * @param      None
 * @retval     None
 */
static void UsbReceiveData(void)
{
    typedef enum
    {
        USB_RX_WAIT_SOF = 0,
        USB_RX_READ_IGNORED_LEN,
        USB_RX_READ_ID,
        USB_RX_READ_BODY,
    } UsbRxState_e;

    static UsbRxState_e state = USB_RX_WAIT_SOF;
    static uint8_t frame_buf[USB_RX_DATA_SIZE];
    static uint16_t frame_index = 0U;
    static uint16_t target_frame_len = 0U;
    static uint8_t frame_id = 0U;

    static uint8_t rx_buf[USB_RECEIVE_LEN];
    uint32_t len;

#define USB_RX_RESET()                                                                                                 \
    do                                                                                                                 \
    {                                                                                                                  \
        state = USB_RX_WAIT_SOF;                                                                                       \
        frame_index = 0U;                                                                                              \
        target_frame_len = 0U;                                                                                         \
        frame_id = 0U;                                                                                                 \
    } while (0)

#define USB_RX_START_NEW_FRAME(ch_)                                                                                    \
    do                                                                                                                 \
    {                                                                                                                  \
        frame_buf[0] = (ch_);                                                                                          \
        frame_index = 1U;                                                                                              \
        target_frame_len = 0U;                                                                                         \
        frame_id = 0U;                                                                                                 \
        state = USB_RX_READ_IGNORED_LEN;                                                                               \
    } while (0)

#define USB_RX_RESET_OR_RESYNC(ch_)                                                                                    \
    do                                                                                                                 \
    {                                                                                                                  \
        if ((ch_) == RECEIVE_SOF)                                                                                      \
        {                                                                                                              \
            USB_RX_START_NEW_FRAME(ch_);                                                                               \
        }                                                                                                              \
        else                                                                                                           \
        {                                                                                                              \
            USB_RX_RESET();                                                                                            \
        }                                                                                                              \
    } while (0)

    do
    {
        len = USB_Read(rx_buf, sizeof(rx_buf));

        for (uint32_t i = 0U; i < len; i++)
        {
            uint8_t ch = rx_buf[i];

            switch (state)
            {
            case USB_RX_WAIT_SOF:
                if (ch == RECEIVE_SOF)
                {
                    USB_RX_START_NEW_FRAME(ch);
                }
                break;

            case USB_RX_READ_IGNORED_LEN:
                frame_buf[frame_index++] = ch;
                state = USB_RX_READ_ID;
                break;

            case USB_RX_READ_ID:
                frame_buf[frame_index++] = ch;
                frame_id = ch & 0x0FU;

                if (frame_id == RECEIVE_VISION_DATA_ID)
                {
                    target_frame_len = sizeof(ReceiveVisionData_t);
                }
                else if (frame_id == RECEIVE_CAPABILITIES_DATA_ID)
                {
                    target_frame_len = sizeof(ReceiveQuantaData_t);
                }
                else
                {
                    USB_RX_RESET_OR_RESYNC(ch);
                    break;
                }

                if ((target_frame_len <= frame_index) || (target_frame_len > USB_RX_DATA_SIZE))
                {
                    USB_RX_RESET_OR_RESYNC(ch);
                    break;
                }

                state = USB_RX_READ_BODY;
                break;

            case USB_RX_READ_BODY:
                if (frame_index >= USB_RX_DATA_SIZE)
                {
                    USB_RX_RESET_OR_RESYNC(ch);
                    break;
                }

                frame_buf[frame_index++] = ch;

                if (frame_index == target_frame_len)
                {
                    if (ch == RECEIVE_EOF)
                    {
                        VisionDataReceive(frame_buf, frame_id);
                        USB_RX_RESET();
                        break;
                    }

                    USB_RX_RESET_OR_RESYNC(ch);
                    break;
                }

                break;

            default:
                USB_RX_RESET();
                break;
            }
        }
    } while (len == sizeof(rx_buf));

#undef USB_RX_RESET
#undef USB_RX_START_NEW_FRAME
#undef USB_RX_RESET_OR_RESYNC
}
/*******************************************************************************/
/* Send Function                                                               */
/*******************************************************************************/

/**
 * @brief 发送IMU数据
 * @param duration 发送周期
 */
static void UsbSendImuData(void)
{
    if (ins->ins_dog->state != Dog_Online)
    {
        return;
    };
    if (Real_time_shooting.initial_speed == 0)
        SEND_DATA_IMU.data.bullet_speed = -SHOOT_SPEED * 0.10472 * 0.03f;
    else
        SEND_DATA_IMU.data.bullet_speed = Real_time_shooting.initial_speed;
    SEND_DATA_IMU.data.yaw = ins->Yaw * PI / 180.0f;
    SEND_DATA_IMU.data.pitch = -ins->Pitch * PI / 180.0f;
    SEND_DATA_IMU.data.roll = ins->Roll * PI / 180.0f;

    SEND_DATA_IMU.data.yaw_vel = ins->gyro[2];
    SEND_DATA_IMU.data.pitch_vel = ins->gyro[0];
    SEND_DATA_IMU.data.roll_vel = ins->gyro[1];
    if (Robot_state.robot_id == 6) // red:0 blue:1
        SEND_DATA_IMU.data.self_color = 0;
    else if (Robot_state.robot_id == 106)
        SEND_DATA_IMU.data.self_color = 1;
    else
        SEND_DATA_IMU.data.self_color = 1;
    USB_Transmit((uint8_t *)&SEND_DATA_IMU, sizeof(SendDataImu_s));
}

static void UsbSendCapabilitiesData(void)
{
    if (gimbal_control.mode == GIMBAL_AIM_MODE)
        Send_Capabilities_Data.data.following = 1;
    else
        Send_Capabilities_Data.data.following = 0;
    Send_Capabilities_Data.data.power_rune = 0;
    Send_Capabilities_Data.data.quanta = 1;
    USB_Transmit((uint8_t *)&Send_Capabilities_Data, sizeof(SendCapabilitiesData_s));
}
/*******************************************************************************/
/* Receive Function                                                            */
/*******************************************************************************/
/* 自瞄数据接收 */
void VisionDataReceive(uint8_t *data, uint8_t id)
{
    if (id == 0x02){
        memcpy(&ReceiveVisionData, data, sizeof(ReceiveVisionData_t));
    }
    if (id == 0x04)
    {
        ReceiveQuantaData_t quanta_data;

        memcpy(&quanta_data, data, sizeof(quanta_data));
        taskENTER_CRITICAL();
        memcpy(&ReceiveQuantaData, &quanta_data, sizeof(ReceiveQuantaData_t));
        taskEXIT_CRITICAL();
        Quanta_TxQueuePush(&quanta_data);

    }

    Feed_Dog(UsbDog);
}

// 虚拟串口数据丢失处理
void UsbOfflineCaback(void *id)
{
    //  Aim_Rx.Rx_State = 0;
}
