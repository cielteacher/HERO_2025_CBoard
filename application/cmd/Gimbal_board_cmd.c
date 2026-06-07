#include "Gimbal_board_cmd.h"
#include "Task_Init.h"
 // module
#include "DJIMotor.h"
#include "DMmotor.h"
#include "IMU.h"
#include "remote.h"
#include "pub_sub.h"
#include "controller.h"
 // bsp
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "can_comm.h"
#include "CANDrive.h"
#include "ins_task.h"
#include "usb_task.h"
static uint16_t cnt = 0;
float Mouse_Sensitivity = 0.25f, Rotate_Feedforward = 0;
int aim_open_flag;
extern ReceiveVisionData_t ReceiveVisionData;
// cmd的private函数
void soft_rest(void);
void remote_mode_update(void);              //机器人遥控器模式更新函数
void mouse_key_mode_update(void);           //机器人键鼠模式更新函数
void send_cmd_and_data(void);               //发布指令和板间通信
void Mid_mode_upload();

// 其他功能函数
static	Robot_Status_e robot_state;                       // 机器人整体工作状态
static	Robot_Status_e last_robot_state;                  // 机器人整体工作状态
RC_Ctl_t *rc_data;   // 遥控器数据指针
static attitude_t *ins;
static int mid_flag=0;

   /* 云台部分 */
Gimbal_ctrl_cmd_t gimbal_control;             // 传递给云台的控制信息   
   /* 发射部分 */
Shoot_ctrl_cmd_t shoot_control;       // 传递给发射的控制信息
  /* PC接收部分 */
uint8_t Soft_Reset_Flag = 0; //软重启状态量
int16_t soft_reset_cnt = 0;
int8_t soft_reset = 0;
uint8_t quanta_status = 0;
extern WatchDog_TypeDef *UsbDog;
extern DJIMotor_Instance *yaw_motor;     
extern DMMotor_Instance_1_4 *pitch_motor;

float MID_YAW_Angle,MID_PITCH_Angle,MID_YAW_MchanicalAngle,MID_PITCH_MchanicalAngle;
float now_pitch_limit_up,now_yaw_limit_left,now_pitch_limit_down,now_yaw_limit_right;
void Gimbal_Cmd_Init()
{
    
	robot_state = ROBOT_READY; //     //初始化为ready
    last_robot_state = ROBOT_STOP;
	Soft_Reset_Flag = 0;
		
    rc_data = get_remote_control_point();
	ins     = INS_Init();
}
float an;
void Gimbal_board_CMD_Update()
{
    static uint16_t tim; // 用于云台归中
	// 判断云台模块  todo : 与PC通信
	  
	  // 软件重启
	  if (Soft_Reset_Flag > 0)
	       robot_state = ROBOT_STOP;
	  if (Soft_Reset_Flag == 1) {
		   static int16_t robot_stop_cnt = 0;
           robot_stop_cnt ++;
		  // 等待20ms使得电机全部下线
		   if(robot_stop_cnt >= 20) {
               Soft_Reset_Flag = 2;
		   }
	  } else if (Soft_Reset_Flag == 2) {
        //等待10ms使得can通信完成
        static int16_t can_wait_cnt = 0;
        can_wait_cnt++;
        if (can_wait_cnt == 10) 
             soft_rest();
	  }
	// 遥控器判断
	if ( rc_data->Remote_dog->state != Dog_Online)
	    robot_state = ROBOT_STOP;
	if ( rc_data->Remote_dog->state == Dog_Online && yaw_motor->watchdog->state == Dog_Online && robot_state == ROBOT_STOP && Soft_Reset_Flag == 0)  // 恢复任务
		    robot_state = ROBOT_READY;
	// 遥控器离线模式
	 if (robot_state == ROBOT_STOP)
	 {
          gimbal_control.mode = GIMBAL_ZERO_FORCE;
	      shoot_control.mode = SHOOT_STOP;
		  mid_flag =0;
	 }
     else if(robot_state == ROBOT_READY) {
			tim++;
			if (tim < 30)
			{
			gimbal_control.mode = GIMBAL_ZERO_FORCE;
			} else if (tim < 1000 ) {
				gimbal_control.mode = GIMBAL_MIDDLE;  // 云台归中 
				Mid_mode_upload();
			} else {
			    tim = 0;
			    robot_state = Robot_RUNNING;
		    } 
	 } else if(robot_state == Robot_RUNNING) {		 
		 /* 向底盘发送角度差 */
		switch (rc_data->RemoteMode) {
			case REMOTE_INPUT:        	// 遥控器控制模式
				remote_mode_update();break;
			case KEY_MOUSE_INPUT:
				mouse_key_mode_update();break;
			case STOP :    // 急停  todo : 修改为期望速度为零
				gimbal_control.mode  = GIMBAL_ZERO_FORCE;
				shoot_control.mode   = SHOOT_STOP;
			    gimbal_control.Gyro_Ref.Yaw   = ins->ContinuousYaw;  /* 陀螺仪模式 */
			    gimbal_control.Gyro_Ref.Pitch = ins->Pitch;
			    gimbal_control.Mech_Ref.Yaw = yaw_motor->measure.Angle_DEG;
				gimbal_control.Mech_Ref.Pitch = pitch_motor->measure.Angle_DEG;
			   break;
		}
	 }
	gimbal_control.last_mode = gimbal_control.mode;
}

/**  软件软重启  **/ 
void soft_rest()
{
    // 关闭所有中断
    __set_FAULTMASK(1); 
    // 复位
    NVIC_SystemReset();
}


// 机器人等级 用于适应不同功率
  static  float Level_Gain, chassis_offset;
  static  uint16_t SHOOTCHEAK_CNT = 0; // 底盘补偿角度
   
void remote_mode_update()
{
	int16_t left_right_ref = 0,forward_back_ref = 0;
		/* 云台前馈值 */
    gimbal_control.Feedback_Speed.Yaw = 0;
	gimbal_control.Feedback_Speed.Pitch = 0;
    
	/* 遥控器控制模式 */
	if(rc_data->rc.fn_2 == 0)
	{
		if(ins->ins_dog->state == Dog_Online)
		      gimbal_control.mode  = GIMBAL_GYRO_MODE;
		 else 
		        gimbal_control.mode = 0;
	}
     else if(rc_data->rc.fn_2 == 1)
	 {
		 if(ins->ins_dog->state == Dog_Online)
		 {				
			if(UsbDog->state == Dog_Online && ReceiveVisionData.data.dis >=0.2)
		  		gimbal_control.mode = GIMBAL_AIM_MODE;
			else
				  gimbal_control.mode = GIMBAL_GYRO_MODE;  
		 }else
		        gimbal_control.mode = 0;
	 }
	if(rc_data->rc.trigger == 1 && rc_data->rc.fn_1 == 1)
	{
	   if(gimbal_control.mode == GIMBAL_AIM_MODE)
	   {
			if(ReceiveVisionData.data.FireFlag == 1)
		      shoot_control.mode  = SHOOT_NOMAL;
            else	
              shoot_control.mode  = SHOOT_READY;				
	   }
	   if(gimbal_control.mode  == GIMBAL_GYRO_MODE)
		   shoot_control.mode  = SHOOT_NOMAL;
	   
		   	if(rc_data->rc.pause == 1)
		       shoot_control.bullet_mode = BULLET_SINGLE;
			else
               shoot_control.bullet_mode = BULLET_CONTINUE;		
			
	}else if(rc_data->rc.trigger == 0 && rc_data->rc.fn_1 == 1)
		   	shoot_control.mode  = SHOOT_READY;
	   else 
		  shoot_control.mode  = SHOOT_STOP;	 

	/* 陀螺仪模式 */
	if(gimbal_control.mode == GIMBAL_GYRO_MODE) {
        gimbal_control.Gyro_Ref.Yaw -= rc_data->Key_CH[3] * DR16_Rocker_Yaw_Resolution * 180.0f / PI * Mouse_Sensitivity*0.8f;
        gimbal_control.Feedback_Speed.Yaw -= rc_data->Key_CH[3] * DR16_Rocker_Yaw_Resolution * 1000.0f * Mouse_Sensitivity*0.8f;
        limit(gimbal_control.Gyro_Ref.Yaw, ins->ContinuousYaw + IMU_left_limit + yaw_motor->measure.Angle_DEG - MID_YAW_MchanicalAngle, ins->ContinuousYaw + IMU_right_limit + yaw_motor->measure.Angle_DEG - MID_YAW_MchanicalAngle);
        gimbal_control.Gyro_Ref.Pitch += rc_data->Key_CH[2] * DR16_Rocker_Pitch_Resolution * 180.0f / PI * Mouse_Sensitivity * 1.2f;
        gimbal_control.Feedback_Speed.Pitch -= rc_data->Key_CH[2] * DR16_Rocker_Pitch_Resolution * 1000.0f * Mouse_Sensitivity * 1.2f;
	    limit(gimbal_control.Gyro_Ref.Pitch,ins->Pitch + PITCH_up_limit - pitch_motor->measure.Angle_DEG + (Pitch_Mid *0.0439453125),ins->Pitch + PITCH_down_limit - pitch_motor->measure.Angle_DEG + (Pitch_Mid *0.0439453125));
	} else if(gimbal_control.mode == GIMBAL_AIM_MODE){
	   if(ReceiveVisionData.data.Ref_yaw - ins->Yaw < -240)
	      gimbal_control.Gyro_Ref.Yaw       = (ins->YawRoundCount + 1) * 360.0f + ReceiveVisionData.data.Ref_yaw;
       else if(ReceiveVisionData.data.Ref_yaw - ins->Yaw > 240) 
	      gimbal_control.Gyro_Ref.Yaw       = (ins->YawRoundCount - 1) * 360.0f + ReceiveVisionData.data.Ref_yaw;
       else		
		    gimbal_control.Gyro_Ref.Yaw       = ins->YawRoundCount * 360.0f + ReceiveVisionData.data.Ref_yaw;
		limit(gimbal_control.Gyro_Ref.Yaw, ins->ContinuousYaw + IMU_left_limit + yaw_motor->measure.Angle_DEG - MID_YAW_MchanicalAngle, ins->ContinuousYaw + IMU_right_limit + yaw_motor->measure.Angle_DEG - MID_YAW_MchanicalAngle);
		gimbal_control.Gyro_Ref.Pitch = -ReceiveVisionData.data.Ref_pitch;
	    limit(gimbal_control.Gyro_Ref.Pitch,ins->Pitch + PITCH_up_limit - pitch_motor->measure.Angle_DEG + (Pitch_Mid *0.0439453125),ins->Pitch + PITCH_down_limit - pitch_motor->measure.Angle_DEG + (Pitch_Mid *0.0439453125));
		gimbal_control.Feedback_Speed.Yaw = 0;
		gimbal_control.Feedback_Speed.Pitch = 0;
	}else{
		gimbal_control.Gyro_Ref.Yaw   = ins->ContinuousYaw;
		gimbal_control.Gyro_Ref.Pitch = ins->Pitch;
	}
	if(shoot_control.mode == SHOOT_CHEAKOUT) {
		 SHOOTCHEAK_CNT++;
		shoot_control.mode = SHOOT_READY;
		if(SHOOTCHEAK_CNT >= 500)  {
		    shoot_control.mode = SHOOT_NOMAL;
			if(SHOOTCHEAK_CNT > 525)
		         SHOOTCHEAK_CNT = 0;
		}
	}
	/** 机械模式控制 **/
	if(gimbal_control.mode == GIMBAL_MECH_MODE) {
		/* PITCH 轴角度控制 */
		gimbal_control.Mech_Ref.Pitch += rc_data->Key_CH[3] * DR16_Rocker_Pitch_Resolution * 180.0f / PI * Mouse_Sensitivity * 1.8f;
		gimbal_control.Feedback_Speed.Pitch += rc_data->Key_CH[3] * DR16_Rocker_Pitch_Resolution * 1000.0f * Mouse_Sensitivity * 1.8f;
		gimbal_control.Mech_Ref.Yaw += rc_data->Key_CH[2] * DR16_Rocker_Yaw_Resolution * 180.0f / PI * Mouse_Sensitivity * 8192.0f / 360.0f * 0.1;		
//		limit(gimbal_control.Mech_Ref.Pitch, IMU_UP_limit, IMU_DOWN_limit);
	} else {	
		gimbal_control.Mech_Ref.Yaw = yaw_motor->measure.Angle_DEG;
		gimbal_control.Mech_Ref.Pitch = pitch_motor->measure.Angle_DEG;	
	}
}


/**  键鼠控制  **/
float mouse_key_shift = 1.0f;
int16_t SHOOT_OFFSET = 0;
float delay_shoot_time;
uint8_t UI_refresh_flag;
void mouse_key_mode_update()
{
	int16_t left_right_ref = 0, forward_back_ref = 0, normal_action = 0;
	static uint8_t mouse_r_flag = 0;
	static int16_t key_f_flag = 0, last_key_x= 0, last_key_c= 0, last_key_e = 0, last_key_q = 0, last_key_v = 0, struck_const = 0, shoot_cnt = 0,key_e_flag = 0,key_q_flag = 0;
	Shoot_ctrl_cmd_t *shoot = &shoot_control;

	/* E键开启摩擦轮 */
	if(rc_data->key[KEY_PRESS].E && key_e_flag == 0)
	{
	if (shoot_control.mode ==  SHOOT_STOP)
			  shoot_control.mode = SHOOT_READY;
		 else
			 shoot_control.mode = SHOOT_STOP;
	   key_e_flag = 1;
	}
	if(rc_data->key[KEY_PRESS].E == 0)
    	key_e_flag = 0;
	
	if(rc_data->key[KEY_PRESS].Q && key_q_flag == 0)
	{
	  if(quanta_status == 0)
          quanta_status = 1;
	  else
          quanta_status = 0;
	   key_q_flag = 1;
	}
	if(rc_data->key[KEY_PRESS].Q == 0)
    	key_q_flag = 0;
	
	if (rc_data->mouse.press_r && mouse_r_flag == 0) {
		if (aim_open_flag == 0)
			  aim_open_flag =1;
		 else
			 aim_open_flag = 0;
	   mouse_r_flag = 1;
	}
	if(rc_data->mouse.press_r == 0)
    	mouse_r_flag = 0;
    if(aim_open_flag ==1)
	{
	  if(ins->ins_dog->state == Dog_Online && UsbDog->state == Dog_Online && ReceiveVisionData.data.dis >= 0.2)
		           gimbal_control.mode  = GIMBAL_AIM_MODE;
				else if(ins->ins_dog->state == Dog_Online)
				   gimbal_control.mode  = GIMBAL_GYRO_MODE;
				else  
				   gimbal_control.mode  = 0;
	           if (shoot_control.mode ==  SHOOT_STOP)
			      shoot_control.mode = SHOOT_READY;
	}else {
	     if(ins->ins_dog->state == Dog_Online)
				   gimbal_control.mode  = GIMBAL_GYRO_MODE;
		 else
				   gimbal_control.mode  = 0;
	}
	
	    /* ÍÓÂÝÒÇÄ£Ê½ */
	if((shoot_control.mode == SHOOT_READY || shoot_control.mode == SHOOT_NOMAL) && gimbal_control.mode != GIMBAL_AIM_MODE)
	{
		if(rc_data->mouse.press_l == 1)
		{
		  shoot_control.mode = SHOOT_NOMAL;
		  shoot_control.bullet_mode = BULLET_CONTINUE;	
		}
		else
		  shoot_control.mode = SHOOT_READY;
               
	}else if((shoot_control.mode == SHOOT_READY || shoot_control.mode == SHOOT_NOMAL) && gimbal_control.mode == GIMBAL_AIM_MODE)
    { 
//		if(ReceiveVisionData.data.FireFlag ==1 && rc_data->mouse.press_l ==1 )
		if(rc_data->mouse.press_l == 1)
		{
		 shoot_control.mode = SHOOT_NOMAL;
		 shoot_control.bullet_mode = BULLET_CONTINUE;	
		}
		else
		 shoot_control.mode = SHOOT_READY;			
	}

	 
	 if(rc_data->key_count[KEY_PRESS_WITH_CTRL][Key_V] != last_key_v && struck_const == 0) {
	     shoot_control.mode= SHOOT_STUCKING;
		 struck_const = 1;
	     last_key_v = rc_data->key_count[KEY_PRESS_WITH_CTRL][Key_V] ;
	 }
	 if(struck_const) {
		  struck_const ++;
		  shoot_control.mode = SHOOT_STUCKING;
	      if(struck_const >= 400)
			  struck_const =0;
	 }
	 	/* Ctrl云台减速 */
	if(rc_data->key[KEY_PRESS].Ctrl) {
		Mouse_Sensitivity = 0.1f;
	} else Mouse_Sensitivity = 0.25f;
	
	/* Z键刷新UI */
	if(rc_data->key[KEY_PRESS].Z) {
		soft_reset ++;
		if(soft_reset >= 100)
			UI_refresh_flag = 1;
	} else {
		soft_reset = 0;
		    UI_refresh_flag = 0;
	}

//	/* 鼠标右键开启摩擦轮 发射控制 */
//	if (rc_data->mouse.press_r && mouse_r_flag == 0) {
//		if (shoot->mode ==  SHOOT_STOP)
//			  shoot->mode = SHOOT_READY;
//		 else
//			 shoot->mode = SHOOT_STOP;
//	   mouse_r_flag = 1;
//	}
//	
//	if(rc_data->mouse.press_r == 0)
//    	mouse_r_flag = 0;
	
	/* 陀螺仪模式 */
	if(gimbal_control.mode == GIMBAL_GYRO_MODE ) {
        gimbal_control.Gyro_Ref.Yaw -= rc_data->Mouse_Ch[0] * Mouse_Sensitivity * 2.0f;
        gimbal_control.Feedback_Speed.Yaw = 0;//+rc_data->Mouse_Ch[0] * DR16_Rocker_Yaw_Resolution;
	    limit(gimbal_control.Gyro_Ref.Yaw, ins->ContinuousYaw +IMU_left_limit+yaw_motor->measure.Angle_DEG-MID_YAW_MchanicalAngle, ins->ContinuousYaw +IMU_right_limit+yaw_motor->measure.Angle_DEG-MID_YAW_MchanicalAngle);
        gimbal_control.Gyro_Ref.Pitch += rc_data->Mouse_Ch[1] * Mouse_Sensitivity * 1.0f;
        gimbal_control.Feedback_Speed.Pitch = 0;// rc_data->Mouse_Ch[1];
	    limit(gimbal_control.Gyro_Ref.Pitch,ins->Pitch + PITCH_up_limit - pitch_motor->measure.Angle_DEG + (Pitch_Mid *0.0439453125),ins->Pitch + PITCH_down_limit - pitch_motor->measure.Angle_DEG + (Pitch_Mid *0.0439453125));
	}else if(gimbal_control.mode == GIMBAL_AIM_MODE){
		if(ReceiveVisionData.data.Ref_yaw - ins->Yaw < -240)
	      gimbal_control.Gyro_Ref.Yaw       = (ins->YawRoundCount + 1) * 360.0f + ReceiveVisionData.data.Ref_yaw;
       else if(ReceiveVisionData.data.Ref_yaw - ins->Yaw > 240) 
	      gimbal_control.Gyro_Ref.Yaw       = (ins->YawRoundCount - 1) * 360.0f + ReceiveVisionData.data.Ref_yaw;
       else		
		    gimbal_control.Gyro_Ref.Yaw       = ins->YawRoundCount * 360.0f + ReceiveVisionData.data.Ref_yaw;
		limit(gimbal_control.Gyro_Ref.Yaw, ins->ContinuousYaw +IMU_left_limit+yaw_motor->measure.Angle_DEG-MID_YAW_MchanicalAngle, ins->ContinuousYaw +IMU_right_limit+yaw_motor->measure.Angle_DEG-MID_YAW_MchanicalAngle);
		gimbal_control.Gyro_Ref.Pitch = -ReceiveVisionData.data.Ref_pitch;
	    limit(gimbal_control.Gyro_Ref.Pitch,ins->Pitch + PITCH_up_limit - pitch_motor->measure.Angle_DEG + (Pitch_Mid *0.0439453125),ins->Pitch + PITCH_down_limit - pitch_motor->measure.Angle_DEG + (Pitch_Mid *0.0439453125));
		gimbal_control.Feedback_Speed.Yaw = 0;
		gimbal_control.Feedback_Speed.Pitch = 0;
	} else {
		gimbal_control.Gyro_Ref.Yaw   = ins->ContinuousYaw;
		gimbal_control.Gyro_Ref.Pitch = ins->Pitch;
	}	
	/** 机械模式控制 **/
	if(gimbal_control.mode == GIMBAL_MECH_MODE) {
		/* PITCH 轴角度控制 */
		gimbal_control.Mech_Ref.Pitch -= rc_data->Mouse_Ch[1] * DR16_Rocker_Pitch_Resolution * 180.0f / PI * Mouse_Sensitivity * 1.8f * 2;
		gimbal_control.Feedback_Speed.Pitch =0;//-= rc_data->Mouse_Ch[1] * DR16_Rocker_Pitch_Resolution * 1000.0f * Mouse_Sensitivity * 1.8f;
		/*机械角度模式 YAW轴控制*/
	    gimbal_control.Mech_Ref.Yaw -= rc_data->Mouse_Ch[0] * 180.0f / PI * Mouse_Sensitivity * 8192.0f / 360.0f;
//		limit(gimbal_control.Mech_Ref.Pitch, IMU_UP_limit, IMU_DOWN_limit);
	} else {
		gimbal_control.Mech_Ref.Pitch = pitch_motor->measure.Angle_DEG;
		gimbal_control.Mech_Ref.Yaw = yaw_motor->measure.Angle_DEG;
	}
}


void Mid_mode_upload()
{
  		gimbal_control.Mech_Ref.Pitch = Pitch_Mid;
	    if(mid_flag ==0)
	    {	
            gimbal_control.Mech_Ref.Yaw = QuickCentering(yaw_motor->measure.MchanicalAngle,Yaw_Mid) + 8192*yaw_motor->measure.round;
            mid_flag =1;
	    }
	    gimbal_control.Gyro_Ref.Yaw = ins->ContinuousYaw;
        gimbal_control.Gyro_Ref.Pitch = ins->Pitch;	
		MID_YAW_Angle = ins->ContinuousYaw;
        MID_PITCH_Angle = ins->Pitch;	
		MID_YAW_MchanicalAngle = yaw_motor->measure.Angle_DEG;
		MID_PITCH_MchanicalAngle = pitch_motor->measure.Angle_DEG;
}
