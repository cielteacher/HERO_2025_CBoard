#include "Shoot.h"
#include "RMQueue.h"
#include "motor.h"
#include "PID.h"
#include "user_lib.h"
#include "Referee_unpack.h"
#include "usb_typdef.h"

/*  发射部分 */
extern int16_t SHOOT_OFFSET;
extern Shoot_ctrl_cmd_t shoot_control;   
float fire_speed_nofil[3] = {0};

DJIMotor_Instance *friction_r, *friction_l, *loader;
/* 用于发射 */
static float Angle_Target = 0;      //!< @brief 拨弹盘期望角度
static float RAMP_Angle_Target = 0; //!< @brief 拨弹盘期望斜坡角度
static uint32_t cooldown_start; // 冷却起始时间点
static uint32_t cooldown_tim;   // 冷却时间
// 补偿控制            
//RMQueue_Handle *bullet_speed_queue;
uint8_t Add_Angle_Flag = 0;  
static uint32_t shoot_time;  // 发射时间计数
static uint16_t buttle_cnt;
static uint16_t last_bullet_cnt;
static float shoot_speed_reduce;
float  SHOOT_SPEED_SLOW=0;
/**  其他功能函数  **/
static void Shoot_load_Update(void);     // 拨弹盘控制
static void Shoot_friction_Update(void); // 摩擦轮控制
static void Shoot_Calc(void);
static void Shoot_STOP(void);
float Thermal_control_arbitration(power_heat_data_t *Real_time_chassis_power_and_shoot_heat,robot_status_t *Robot_state);
static Smc shoot_smc[4];
static PID Shoot_Speed_PID[2] = {{.Kp = 15, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 16000, .DeadBand = 0.50f, .inter_threLow = 500, .inter_threUp = 1000},            //摩擦轮左
                                 {.Kp = 15, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 16000, .DeadBand = 0.50f, .inter_threLow = 500, .inter_threUp = 1000}};                 //摩擦轮右

							  
static PID_Smis Pluck_Place_PIDS = {.Kp = 8.0f, .Ki = 0, .Kd = 0.4f, .interlimit = 3000, .outlimit = 16000, .DeadBand = 0.1f, .inter_threLow = 500, .inter_threUp = 1000};         //拨弹盘单发位置环
static PID Pluck_Continue_PID = {.Kp = 8.0f, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 4000, .outlimit = 15000, .DeadBand = 0.0f, .inter_threLow = 20, .inter_threUp = 5000};                   //拨弹盘单发速度环
static PID Pluck_Speed_PID = {.Kp = 10, .Ki = 0, .Kd = 0, .interlimit = 3000, .outlimit = 15000, .DeadBand = 5.0f, .inter_threLow = 500, .inter_threUp = 1000};               //拨弹盘连发模式

void Shoot_Init()
{
//    SMC_SetConfig(&shoot_smc[0].config, 3.0f, 20, 100, ReachingLaw_sqrt, 15000);
//    SMC_SetConfig(&shoot_smc[1].config, 3.0f, 20, 100, ReachingLaw_sqrt, 15000);    
//    SMC_SetConfig(&shoot_smc[2].config, 6.0f, 40, 200, ReachingLaw_sqrt, 15000);
Motor_Init_config_s loader_config = {
	.motor_type = M2006,
	.dog_init_config = {
		.dog_name = "loader",
		.GPIO_Pin = GPIO_PIN_1,
	},
	.can_init_config = {
		.can_handle = &hcan1,
		.tx_id = 2,
		.rx_id = 0x202,
	}
};
	loader = DJI_Motor_create(&loader_config);

Motor_Init_config_s friction_r_config = {
	.motor_type = RM3508,
	.dog_init_config = { 
		.dog_name = "fire_r",
		.GPIO_Pin = GPIO_PIN_1,
	},
	.can_init_config = {
		.can_handle = &hcan1,
		.tx_id = 3,
		.rx_id = 0x203,
	}
};
  friction_r = DJI_Motor_create(&friction_r_config);
  
   Motor_Init_config_s friction_l_config = {
	.motor_type = RM3508,
	.dog_init_config = {
		.dog_name = "fire_l",
	    .GPIO_Pin = GPIO_PIN_1,
	},
	.can_init_config = {
		.can_handle = &hcan1,
		.tx_id = 4,
		.rx_id = 0x204,
	}
};
  friction_l = DJI_Motor_create(&friction_l_config);
  
  cooldown_start = cooldown_tim = 0;
}

static float abs_deltaSpeed;

static void Shoot_load_Update()
{
	static int16_t load_delta_pos = 1620;
	static int16_t can1_send[4];
    static uint16_t  Stuck_time   = 0;//!< @brief 检测卡弹的时间 连发计时
    static float Stuck_Angle_Target = 0;                 //!< @brief 拨弹盘卡弹退弹期望角度
    static const uint16_t Stuck_thre = 300;              //!< @brief 卡弹阈值，卡弹超过此时间便认为卡弹
    static float Last_Target_Pluck = 0, Off_Angle = 0;   //!< @brief 发弹补偿
	static float Target_Continue_Speed = 0;
    
	
    /* 暂停模式 */
	abs_deltaSpeed = fabs(loader->measure.SpeedFilter);
	if (shoot_control.mode == SHOOT_STOP) 
	{
		shoot_control.bullet_mode = BULLET_HOLDON;
		/** 卡弹时间清零  **/
		Stuck_time = 0; 
		Angle_Target = loader->measure.Angle_DEG;
		PID_Control(loader->measure.SpeedFilter,0,&Pluck_Continue_PID);
		can1_send[1] = (int16_t )Pluck_Continue_PID.pid_out;
        limit(can1_send[1], M2006_LIMIT, -M2006_LIMIT);
		DJIMotor_Transmit(&hcan1, 0x200, can1_send);
	}
	else 
	{
		if(shoot_control.mode == SHOOT_STUCKING) 
		{
		    if(Stuck_time < Stuck_thre) 
			{
				Stuck_time = Stuck_thre;
			} else { 
				Stuck_time ++;
			}
		}		
        if(shoot_control.mode == SHOOT_READY)
         	Add_Angle_Flag = 1;		
		/** 判断卡弹时间 **/ 
		 if(Stuck_time >= Stuck_thre)
		 	 shoot_control.mode = SHOOT_STUCKING;
		 /** 卡弹检测 **/
		/* 卡弹时可能卡在摩擦轮中 */
		if(shoot_control.mode == SHOOT_READY) 
		 {
			 if(abs(friction_l->measure.Speed) < 500 && abs(friction_r->measure.Speed) < 500)
				 Stuck_time ++;
			 else
				 Stuck_time = 0;
		 }
		 else if(shoot_control.bullet_mode == BULLET_CONTINUE && shoot_control.mode == SHOOT_NOMAL) 
		 {
		     if (abs_deltaSpeed <= 200.0f)  // 连发时速度很小
				Stuck_time ++;
			 else if(abs_deltaSpeed > 500 && Stuck_time > 30)
				Stuck_time = 0;
	     }		 
	     /** 卡弹反转  **/
	     if(shoot_control.mode == SHOOT_STUCKING) 
	     {
		   Angle_Target = loader->measure.Angle_DEG;
		   Stuck_Angle_Target = PLUCK_SPEED * 0.3f;
//		   SMC_Calc(&shoot_smc[2],Stuck_Angle_Target,loader->measure.SpeedFilter);
		   PID_Control(loader->measure.SpeedFilter,Stuck_Angle_Target,&Pluck_Continue_PID);
		   can1_send[1] = (int16_t )Pluck_Continue_PID.pid_out;
           limit(can1_send[1], M2006_LIMIT, -M2006_LIMIT);
		   DJIMotor_Transmit(&hcan1, 0x200, can1_send);
	       Stuck_time ++;
			
		   if(Stuck_time >= Stuck_thre * 1.2f)
		   {
		       Stuck_time = 0;
			   shoot_control.mode = SHOOT_READY;
		   }
	     }
		 else if(shoot_control.bullet_mode == BULLET_SINGLE && shoot_control.mode == SHOOT_NOMAL && Add_Angle_Flag == 1)
		 {
		   Add_Angle_Flag = 0;
		   Angle_Target = Angle_Target + load_delta_pos;
		   PID_Control_Smis(loader->measure.Angle_DEG,Angle_Target,&Pluck_Place_PIDS,loader->measure.SpeedFilter);
		   PID_Control(loader->measure.SpeedFilter,Pluck_Place_PIDS.pid_out,&Pluck_Speed_PID);
		   can1_send[1] = (int16_t )Pluck_Speed_PID.pid_out;
           limit(can1_send[1], M2006_LIMIT, -M2006_LIMIT);
		   DJIMotor_Transmit(&hcan1, 0x200, can1_send);
		 }
		 else if(shoot_control.bullet_mode == BULLET_SINGLE && shoot_control.mode == SHOOT_NOMAL && Add_Angle_Flag == 0)
		 {
		   PID_Control_Smis(loader->measure.Angle_DEG,Angle_Target,&Pluck_Place_PIDS,loader->measure.SpeedFilter);
		   PID_Control(loader->measure.SpeedFilter,Pluck_Place_PIDS.pid_out,&Pluck_Speed_PID);
		   can1_send[1] = (int16_t )Pluck_Speed_PID.pid_out;
           limit(can1_send[1], M2006_LIMIT, -M2006_LIMIT);
		   DJIMotor_Transmit(&hcan1, 0x200, can1_send);
		 }
	     else if (shoot_control.bullet_mode == BULLET_CONTINUE && shoot_control.mode == SHOOT_NOMAL) /* 未卡弹 */
	     {
		  Angle_Target = loader->measure.Angle_DEG;
		  Target_Continue_Speed = Thermal_control_arbitration(&Real_time_chassis_power_and_shoot_heat,&Robot_state);
		  PID_Control(loader->measure.SpeedFilter,Target_Continue_Speed,&Pluck_Continue_PID);
		  can1_send[1] = (int16_t )Pluck_Continue_PID.pid_out;
          limit(can1_send[1], M2006_LIMIT, -M2006_LIMIT);
		  DJIMotor_Transmit(&hcan1, 0x200, can1_send);
	     }
		 else if( shoot_control.mode == SHOOT_READY)
		 {
		  Angle_Target = loader->measure.Angle_DEG;
		  PID_Control(loader->measure.SpeedFilter,0,&Pluck_Continue_PID);
		  can1_send[1] = (int16_t )Pluck_Continue_PID.pid_out;
          limit(can1_send[1], M2006_LIMIT, -M2006_LIMIT);
		  DJIMotor_Transmit(&hcan1, 0x200, can1_send);
		 }
     }
}

void Shoot_friction_Update()
{   
	static int16_t can1_send[4];
		// 电机控制
       if (shoot_control.mode == SHOOT_STOP){
		RAMP_Angle_Target = 0;
		PID_Control(friction_l->measure.SpeedFilter,0,&Shoot_Speed_PID[0]);
		PID_Control(friction_r->measure.SpeedFilter,0,&Shoot_Speed_PID[1]);
		can1_send[3] = (int16_t )Shoot_Speed_PID[0].pid_out;
		can1_send[2] = (int16_t )Shoot_Speed_PID[1].pid_out;
        limit(can1_send[3] , RM3508_LIMIT, -RM3508_LIMIT);
        limit(can1_send[2] , RM3508_LIMIT, -RM3508_LIMIT);
//		SMC_Calc(&shoot_smc[0], 0, friction_l->measure.SpeedFilter);
//		SMC_Calc(&shoot_smc[1], 0, friction_r->measure.SpeedFilter);
//		can1_send[3] = (int16_t )shoot_smc[0].output;
//		can1_send[2] = (int16_t )shoot_smc[1].output;
//        limit(can1_send[2] , RM3508_LIMIT, -RM3508_LIMIT);
//        limit(can1_send[3] , RM3508_LIMIT, -RM3508_LIMIT);
//	} else if (shoot_control.mode == SHOOT_STUCKING) {  // SHOOT_SPEED
//            /*发射机构电机全退弹*/
//	    PID_Control(friction_l->measure.SpeedFilter,-SHOOT_SPEED*0.2f,&Shoot_Speed_PID[0]);
//		PID_Control(friction_r->measure.SpeedFilter, SHOOT_SPEED*0.2f,&Shoot_Speed_PID[1]);
//		can1_send[3] = (int16_t )Shoot_Speed_PID[0].pid_out;
//		can1_send[2] = (int16_t )Shoot_Speed_PID[1].pid_out;
//        limit(can1_send[3] , RM3508_LIMIT, -RM3508_LIMIT);
//        limit(can1_send[2] , RM3508_LIMIT, -RM3508_LIMIT);
//		SMC_Calc(&shoot_smc[0],  SHOOT_SPEED*0.2f, friction_l->measure.SpeedFilter);
//		SMC_Calc(&shoot_smc[1], -SHOOT_SPEED*0.2f, friction_r->measure.SpeedFilter);
//		can1_send[3] = (int16_t )shoot_smc[0].output;
//		can1_send[2] = (int16_t )shoot_smc[1].output;
//        limit(can1_send[2] , RM3508_LIMIT, -RM3508_LIMIT);
//        limit(can1_send[3] , RM3508_LIMIT, -RM3508_LIMIT);
	} else {
		RAMP_Angle_Target = RAMP_float(SHOOT_SPEED, RAMP_Angle_Target, 15);
	    PID_Control(friction_l->measure.SpeedFilter, RAMP_Angle_Target,&Shoot_Speed_PID[0]);
		PID_Control(friction_r->measure.SpeedFilter,-RAMP_Angle_Target,&Shoot_Speed_PID[1]);
		can1_send[3] = (int16_t )Shoot_Speed_PID[0].pid_out;
		can1_send[2] = (int16_t )Shoot_Speed_PID[1].pid_out;
        limit(can1_send[3] , RM3508_LIMIT, -RM3508_LIMIT);
        limit(can1_send[2] , RM3508_LIMIT, -RM3508_LIMIT);
//		SMC_Calc(&shoot_smc[0],  SHOOT_SPEED, friction_l->measure.SpeedFilter);
//		SMC_Calc(&shoot_smc[1], -SHOOT_SPEED, friction_r->measure.SpeedFilter);
//		can1_send[3] = (int16_t )shoot_smc[0].output;
//		can1_send[2] = (int16_t )shoot_smc[1].output;
//        limit(can1_send[2] , RM3508_LIMIT, -RM3508_LIMIT);
//        limit(can1_send[3] , RM3508_LIMIT, -RM3508_LIMIT);
	}
	DJIMotor_Transmit(&hcan1, 0x200, can1_send);
}

int32_t test_pluck_target, test_pluck_now;
void Shoot_Upeadt() 
{
	// 发弹计数及弹速显示
	static float last_bullet_speed_fdb, init = 0;

	/* 电机在线检测 */
	if (loader->watchdog->state != Dog_Online)
	{
	    shoot_control.mode = SHOOT_STOP;
	}else 
	{
		Shoot_load_Update();
		Shoot_friction_Update();
	}

//    /* 弹频控制 */
//	if (shoot_control.bullet_speed_fdb != last_bullet_speed_fdb) {
//		buttle_cnt ++;
//		shoot_time = HAL_GetTick();
//		last_bullet_speed_fdb = shoot_control.bullet_speed_fdb;
//	} 


    // 记录摩擦轮速度
	fire_speed_nofil[0] =  friction_l->measure.SpeedFilter;
	fire_speed_nofil[1] = -friction_r->measure.SpeedFilter;

	
	test_pluck_now = loader->measure.Angle_DEG;
	test_pluck_target = loader->motor_controller.ref_position;
}

//static void Shoot_Calc()
//{
//    static int16_t can1_send[4]; //, can2_send[4];
//	/**  摩擦轮控制  **/
//		SMC_Calc(&shoot_smc[0],  SHOOT_SPEED, friction_l->measure.SpeedFilter);
//		SMC_Calc(&shoot_smc[1], -SHOOT_SPEED, friction_r->measure.SpeedFilter);
//		can1_send[3] = (int16_t )shoot_smc[0].output;
//		can1_send[2] = (int16_t )shoot_smc[1].output;
//        limit(can1_send[2] , RM3508_LIMIT, -RM3508_LIMIT);
//        limit(can1_send[3] , RM3508_LIMIT, -RM3508_LIMIT);
//	
//	DJIMotor_Transmit( &hcan1, 0x200, can1_send);
//}

//static void Shoot_STOP()
//{
//	static int16_t can1_send[4];
//    can1_send[1] = 0;
//    can1_send[2] = 0;
//    can1_send[3] = 0;	
//}

float Thermal_control_arbitration(power_heat_data_t *Real_time_chassis_power_and_shoot_heat,robot_status_t *Robot_state)
{
	if(Real_time_chassis_power_and_shoot_heat->shooter_17mm_1_barrel_heat <= Robot_state->shooter_barrel_heat_limit * 0.6)
	{
		if(Robot_state->robot_level <= 3)
           return -PLUCK_SPEED * 0.5;
		if(Robot_state->robot_level <= 6 && Robot_state->robot_level > 3)
           return -PLUCK_SPEED * 0.7;
		else
			return -PLUCK_SPEED;
	}
	else if(Real_time_chassis_power_and_shoot_heat->shooter_17mm_1_barrel_heat <= Robot_state->shooter_barrel_heat_limit * 0.8)		
	 return (float)(Robot_state->shooter_barrel_cooling_value)/10/8*60*36 * 1.2;
	else	
	 return (float)(Robot_state->shooter_barrel_cooling_value)/10/8*60*36 * 0.8;
}

