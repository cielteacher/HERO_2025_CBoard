#include "Gimbal.h"

#include "DJIMotor.h"
#include "DMmotor.h"
#include "pub_sub.h"
#include "ins_task.h"
#include "remote.h"
#include "PID.h"

#include "controller.h"
#include "usb_typdef.h"
#include "usb_task.h"
#define YAW 0
#define PITCH 1
#define MIDDLE 0
#define GYRO 1
#define MECH 2

/* 云台部分 */
extern  Gimbal_ctrl_cmd_t gimbal_control;
DMMotor_Instance_1_4 *pitch_motor;
DJIMotor_Instance *yaw_motor;     
extern float MID_YAW_Angle,MID_PITCH_Angle;
extern ReceiveVisionData_t ReceiveVisionData;
float yaw_angle,pitch_angle,yaw_angle_ref,pitch_angle_ref;
//  功能函数
static attitude_t *ins;
static RC_Ctl_t *rc_data;
static void Gimbal_GYRO_Calc(void);   /** 云台陀螺仪模式  **/ 
static void Gimbal_MECH_Calc(void);
static void Gimbal_Aim_Calc(void);
static void Gimbal_MIDDLE_Calc(void); /** 云台机械模式  **/ 
static void Gimbal_STOP(void);        /** 云台停止模式 **/ 
static void Gimbal_SystemCalc(float Gimbal_pitch, float Gimbal_yaw); /** 云台电机系统辨识模式 **/

static PID_Smis Gimbal_Pos_PID[2][4] = {{{.Kp = 35.0f, .Ki = 0.0f, .Kd = -60.0f, .interlimit = 2000, .outlimit = 25000, .DeadBand = 0.01f, .inter_threLow = 5, .inter_threUp = 10},        // YAW轴陀螺仪
										 {.Kp = 80.0f, .Ki = 0, .Kd = -10.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 5, .inter_threUp = 10 },       // YAW轴机械
									     {.Kp = 2.0f, .Ki = 0, .Kd = .0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 5, .inter_threUp = 10  },   // YAW轴归中
							             {.Kp = 60.0f, .Ki = 0.0f, .Kd = -65.0f,  .interlimit = 2000, .outlimit = 25000, .DeadBand = 0.01f, .inter_threLow = 5, .inter_threUp = 10}},      // YAW轴自瞄

                                        {{.Kp = 50.0f,  .Ki = 0, .Kd = -50.0f, .interlimit = 2000, .outlimit = 25000, .DeadBand = 0.01f, .inter_threLow = 5, .inter_threUp = 10},   // PITCH轴陀螺仪
                                         {.Kp = 35.0f , .Ki = 0, .Kd = -5.0f,.interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 5, .inter_threUp = 10},   // PITCH轴机械
										 {.Kp = 3.0f , .Ki = 0, .Kd = -6.0f,.interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 5, .inter_threUp = 10},   // PITCH轴归中
							             {.Kp = 420.0f,  .Ki = 0.0f, .Kd = -160.0f,.interlimit = 2000, .outlimit = 25000, .DeadBand = 0.1, .inter_threLow = 5, .inter_threUp = 10}}};   // PITCH轴自瞄
						     
static PID Gimbal_Speed_PID[2][4] = {{{.Kp = 40.0f, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 1000, .outlimit = 25000, .DeadBand = 0.5, .inter_threLow = 15, .inter_threUp = 100},
							          {.Kp = 6.0f, .Ki = 1.50f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 10, .inter_threLow = 10, .inter_threUp = 100},
									  {.Kp = 1.0f, .Ki = 1.50f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 10, .inter_threLow = 10, .inter_threUp = 100},
							          {.Kp = 180.0f, .Ki = 0.0f,  .Kd = -15.0f, .interlimit = 1000, .outlimit = 25000, .DeadBand = 0, .inter_threLow = 5, .inter_threUp = 50}},
								  
                                    {{.Kp = -18.0f, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 1000, .outlimit = 25000, .DeadBand = 0, .inter_threLow = 15, .inter_threUp = 100},
									 {.Kp = 3.0f, .Ki = 0.0f,  .Kd = 0.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 10, .inter_threLow = 10, .inter_threUp = 100},
                                     {.Kp = 2.0f,  .Ki = 0.70f,  .Kd = 0.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0, .inter_threLow = 5, .inter_threUp = 10},
							         {.Kp = -14.0f,  .Ki = 0.0f,  .Kd  = 11.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 10, .inter_threLow = 5, .inter_threUp = 10}}};
/* 位置环PID为底盘跟随解算旋转速度 */
static PID_Smis Chassis_Rotate_PIDS = {.Kp = 1.5f, .Ki = 0, .Kd = -2.5f, .interlimit = 1500, .outlimit = 4000*PI, .DeadBand = 5, .inter_threLow = 500, .inter_threUp = 2000};     // 底盘跟随   位置环
static PID Chassis_Rotate_PID = { .Kp = 4.0f, .Ki = 0.0f, .Kd = 0, .interlimit = 3000 * PI, .outlimit = 12000*PI, .DeadBand = 0, .inter_threLow = 10*PI, .inter_threUp = 4000*PI};     // 速度环
// 前反馈
static FeedForward_Typedef FF_Mose_rotete = { .K1 = 30.0f, .K2 = 0.0f, .K3 = 0.0f, .OutMax = 8000 * PI, .DWT_CNT = 0};
static FeedForward_Typedef FF_Remote_rotete = { .K1 = 45.0f, .K2 = 0.0f, .K3 = 0.0f, .OutMax = 8000 * PI, .DWT_CNT = 0};
static FeedForward_Typedef GimbalYaw_FF = { .K1 = 0.0f, .K2 = 20.0f, .K3 = 0.0f , .OutMax = 3000, .DWT_CNT = 0};

void Gimbal_Init(void)
{
	ins = INS_Init();
	rc_data = get_remote_control_point();
	
Motor_Init_config_s pitch_config = {
	.motor_type = DM3507,
	.dog_init_config = {
		.dog_name = "Pitch",
		.GPIO_Pin = GPIO_PIN_13,
	},
	.can_init_config = {
		.can_handle = &hcan2,
		.tx_id = 1,
		.rx_id = 0x301,
	},
	.contruller_config = {
		.MotorCenter = Pitch_Mid,
		.setting_config = {
			.feedback_reverse_flag = FEEDBACK_NORMAL,
			.motor_reverse_flag =   MOTOR_NORMAL,   // 电机反转
			.angle_feedback_source = OTHER_FEED,    //云台为MID归中模式时使用机械角度
			.speed_feedback_source = OTHER_FEED,    // 云台初始化后使用 DJIMotorChangeFeed函数修改反馈类型使用IMU控制
			.close_loop_type = ANGLE_LOOP,
			.feedfoward_type = NONE_FEEDFORWARD,    // 不使用前馈类型 
			.control_mode = PID_MODEL,
		},
	},
	.other_angle_feedback_ptr = &ins->Pitch,
	.other_speed_feedback_ptr = &ins->gyro[0],
};

Motor_Init_config_s yaw_config = {
	.motor_type = GM6020,
	.dog_init_config = {
		.dog_name = "Yaw",
	    .GPIO_Pin = GPIO_PIN_13,
	},
	.can_init_config = {
		.can_handle = &hcan1,
		.tx_id = 1,
		.rx_id = 0x201,
	},
	.contruller_config = {
		.MotorCenter = Yaw_Mid,
		.setting_config = {
			.motor_reverse_flag = MOTOR_NORMAL,   // 电机不反转
			.feedback_reverse_flag = FEEDBACK_NORMAL,
			.angle_feedback_source = MOTOR_FEED,
			.speed_feedback_source = MOTOR_FEED,    // 云台初始化后使用 DJIMotorChangeFeed函数修改反馈类型使用IMU控制
			.close_loop_type = ANGLE_LOOP,          // 使用闭环类型 默认位置环位最外环
			.feedfoward_type = NONE_FEEDFORWARD, // 不使用前馈类型 
			.control_mode = PID_MODEL,
		},
	},
	.other_angle_feedback_ptr = &ins->ContinuousYaw,
	.other_speed_feedback_ptr = &ins->gyro[2],
};
    
	pitch_motor =  DMMotorInit_1_4(&pitch_config);
    yaw_motor   = DJI_Motor_create(&yaw_config);
}

void Gimbal_Task(void)
{
	yaw_angle_ref = gimbal_control.Mech_Ref.Yaw;
	pitch_angle_ref = gimbal_control.Mech_Ref.Pitch;
    yaw_angle = yaw_motor->measure.Angle_DEG;
	pitch_angle = pitch_motor->measure.Angle_DEG;
	// 检测是否有外设掉线
//	if ( yaw_motor->watchdog->state == Dog_Online && pitch_motor->watchdog->state == Dog_Online) {
	   switch (gimbal_control.mode) {
		// 启动电机
			case GIMBAL_ZERO_FORCE :
			    Gimbal_STOP();
			break;
        // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
			case GIMBAL_GYRO_MODE :
				Gimbal_GYRO_Calc();
			break;
				/* 机械控制模式  */
			case GIMBAL_MECH_MODE :
				Gimbal_MECH_Calc();
			break;
			case GIMBAL_AIM_MODE:
				Gimbal_Aim_Calc();
			break;
			case GIMBAL_MIDDLE :
				Gimbal_MIDDLE_Calc();
			break;
			case GIMBAL_SYSTEM_MODE :
				Gimbal_SystemCalc(0, 15000);
			break;				
			default :
			    Gimbal_STOP();
			break;
	}
  }	   
//	else
//		   Gimbal_STOP();
//}

float GimbalPitchOffset;
static void Gimbal_GYRO_Calc()
{
     /* 电机发送 */
    static int16_t can1_dji_send[4], can2_dm_send[4];
	
		/**  YAW轴解算  遥控器模式  **/
		PID_Control_Smis( ins->ContinuousYaw, gimbal_control.Gyro_Ref.Yaw, &Gimbal_Pos_PID[0][0], ins->gyro[2] - gimbal_control.Feedback_Speed.Yaw*0.8f); // 
		PID_Control( ins->gyro[2], -Gimbal_Pos_PID[0][0].pid_out - gimbal_control.Feedback_Speed.Yaw*3.0f , &Gimbal_Speed_PID[0][0]);  // 
		can1_dji_send[0] = (int16_t )Gimbal_Speed_PID[0][0].pid_out;  // 
 		DJIMotor_Transmit(&hcan1, 0x1FF, can1_dji_send);
		/**  PITCH轴解算 **/
		PID_Control_Smis( ins->Pitch, gimbal_control.Gyro_Ref.Pitch, &Gimbal_Pos_PID[1][0], ins->gyro[0]);
		PID_Control( ins->gyro[0], -Gimbal_Pos_PID[1][0].pid_out - gimbal_control.Feedback_Speed.Pitch, &Gimbal_Speed_PID[1][0]);
		if(ins->Pitch < 18.0f && ins->Pitch > -30.0f)
		    GimbalPitchOffset = 2500.0f * cos(fabs(ins->Pitch)*PI/180.0f);
		else GimbalPitchOffset = 0;
		can2_dm_send[0] = (int16_t)(GimbalPitchOffset + Gimbal_Speed_PID[1][0].pid_out); //(int16_t )Gimbal_Speed_PID[1][1].pid_out;
        DMMotor_Transmit(&hcan2, 0x3FE, can2_dm_send);
}

static void Gimbal_Aim_Calc()
{
     /* 电机发送 */
    static int16_t can1_dji_send[4], can2_dm_send[4];
	
		/**  YAW轴解算  遥控器模式  **/
		PID_Control_Smis(ins->ContinuousYaw, gimbal_control.Gyro_Ref.Yaw, &Gimbal_Pos_PID[0][3], ins->gyro[2] - gimbal_control.Feedback_Speed.Yaw*0.8f); // 
		PID_Control(ins->gyro[2], -Gimbal_Pos_PID[0][3].pid_out - gimbal_control.Feedback_Speed.Yaw*3.0f + ReceiveVisionData.data.Ref_Vyaw , &Gimbal_Speed_PID[0][3]);  // 
		can1_dji_send[0] = (int16_t )Gimbal_Speed_PID[0][3].pid_out + ReceiveVisionData.data.Ref_aYaw;  // 
 		DJIMotor_Transmit(&hcan1, 0x1FF, can1_dji_send);
		/**  PITCH轴解算 **/
		PID_Control_Smis( ins->Pitch, gimbal_control.Gyro_Ref.Pitch, &Gimbal_Pos_PID[1][3], ins->gyro[0]);
		PID_Control( ins->gyro[0], -Gimbal_Pos_PID[1][3].pid_out + ReceiveVisionData.data.Ref_Vpitch * 2, &Gimbal_Speed_PID[1][3]);
		if(ins->Pitch < 18.0f && ins->Pitch > -30.0f)
		    GimbalPitchOffset = 2500.0f * cos(fabs(ins->Pitch)*PI/180.0f);
		else GimbalPitchOffset = 0;
		can2_dm_send[0] = (int16_t)(GimbalPitchOffset + Gimbal_Speed_PID[1][3].pid_out + ReceiveVisionData.data.Ref_aPitch * 1.5); //(int16_t )Gimbal_Speed_PID[1][1].pid_out;
        DMMotor_Transmit(&hcan2, 0x3FE, can2_dm_send);
		
		PID_IoutReset(&Gimbal_Speed_PID[0][3]);
    	PID_IoutReset(&Gimbal_Speed_PID[1][3]);

}

static void Gimbal_MECH_Calc(){
	
	/* 电机发送 */
    static int16_t can1_dji_send[4], can2_dm_send[4];
    /**  YAW轴解算  **/ 	/**  PITCH轴解算 **/
    PID_Control_Smis( yaw_motor->measure.Angle_DEG, gimbal_control.Mech_Ref.Yaw, &Gimbal_Pos_PID[0][1], yaw_motor->measure.SpeedFilter);
    PID_Control( yaw_motor->measure.SpeedFilter, Gimbal_Pos_PID[0][1].pid_out, &Gimbal_Speed_PID[0][1]);
	can1_dji_send[0] = (int16_t )Gimbal_Speed_PID[0][1].pid_out;
	DJIMotor_Transmit(&hcan1,0x1FF,can1_dji_send);		
	PID_Control_Smis( pitch_motor->measure.Angle_DEG, gimbal_control.Mech_Ref.Pitch, &Gimbal_Pos_PID[1][1], pitch_motor->measure.SpeedFilter*PI/30 + gimbal_control.Feedback_Speed.Pitch);
	PID_Control( pitch_motor->measure.SpeedFilter*PI/30, Gimbal_Pos_PID[1][1].pid_out + gimbal_control.Feedback_Speed.Pitch, &Gimbal_Speed_PID[1][1]);
	can2_dm_send[0] = (int16_t )Gimbal_Speed_PID[1][1].pid_out;
	DMMotor_Transmit(&hcan2, 0x3FE, can2_dm_send);
	
}
static void Gimbal_MIDDLE_Calc()
{
	/* 电机发送 */
    static int16_t can1_dji_send[4], can2_dm_send[4];

    /**  YAW轴解算  **/ 	/**  PITCH轴解算 **/
		PID_Control_Smis( yaw_motor->measure.Continuous_Mechanical_angle, gimbal_control.Mech_Ref.Yaw, &Gimbal_Pos_PID[0][2], yaw_motor->measure.SpeedFilter);
		PID_Control( yaw_motor->measure.SpeedFilter, Gimbal_Pos_PID[0][2].pid_out, &Gimbal_Speed_PID[0][2]);
		can1_dji_send[0] = (int16_t)Gimbal_Speed_PID[0][2].pid_out;
		DJIMotor_Transmit(&hcan1,0x1FF,can1_dji_send);	
		PID_Control_Smis( pitch_motor->measure.Continuous_Mechanical_angle, gimbal_control.Mech_Ref.Pitch, &Gimbal_Pos_PID[1][2], pitch_motor->measure.SpeedFilter*PI/30 + gimbal_control.Feedback_Speed.Pitch);
		PID_Control( pitch_motor->measure.SpeedFilter*PI/30, Gimbal_Pos_PID[1][2].pid_out + gimbal_control.Feedback_Speed.Pitch, &Gimbal_Speed_PID[1][2]);
		can2_dm_send[0] = (int16_t)Gimbal_Speed_PID[1][2].pid_out;
		DMMotor_Transmit(&hcan2, 0x3FE, can2_dm_send);

}

static void Gimbal_STOP()
{      /* 电机发送 */
    static int16_t can1_dji_send[4], can2_dm_send[4];
//	if(ins->Pitch < 18.0f && ins->Pitch > -30.0f)
//		    GimbalPitchOffset = 2500.0f * cos(fabs(ins->Pitch)*PI/180.0f);
//		else GimbalPitchOffset = 0;
	can1_dji_send[0] = 0;
	can2_dm_send[0] = 0;

	DJIMotor_Transmit(&hcan1, 0x1FF, can1_dji_send);
	DMMotor_Transmit(&hcan2, 0x3FE, can2_dm_send);
	
	PID_IoutReset(&Gimbal_Speed_PID[0][0]);
	PID_IoutReset(&Gimbal_Speed_PID[0][1]);
	PID_IoutReset(&Gimbal_Speed_PID[0][2]);
	PID_IoutReset(&Gimbal_Speed_PID[1][0]);
	PID_IoutReset(&Gimbal_Speed_PID[1][1]);
	PID_IoutReset(&Gimbal_Speed_PID[1][2]);
}


/**
 * @brief  云台系统辨识模式
 * 
 * @param 根据不同的频率获得对应不同周期下sin信号,F低于50重复10周期，否则20周期
*/
__WEAK void get_F();
float Gimbal_direct = 0.0f, Gimbal_Speed = 0.0f;
uint8_t F_Change_flag = 0, T_cnt = 0;
static void Gimbal_SystemCalc(float Gimbal_pitch, float Gimbal_yaw)
{
    /* 电机发送 */
    static int16_t can1_dji_send[4], can2_dm_send[4], idx = 0, gimbalyaw_init;
	if(idx++  == 0 ) {
		 gimbalyaw_init = ins->ContinuousYaw;
	}
																											      
     if( F_Change_flag == 1 && fabs(ins->ContinuousYaw - gimbalyaw_init) <= 1.0f) {
		get_F();
		T_cnt = 0;
		F_Change_flag = 0;
	 }
	 
	/* 用于开环系统辨识 */
//	Gimbal_Speed = yaw_motor->measure.SpeedFilter;
//    can2_dm_send[0] = Gimbal_direct *Gimbal_pitch;
//    can1_dji_send[0] = Gimbal_direct * Gimbal_yaw;
 //   MotorSend(&hcan2, 0x1FF, can1_dji_send);
//    MotorSend(&hcan2, 0x3FE, can2_dm_send);
}


