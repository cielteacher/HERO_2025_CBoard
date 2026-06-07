#include "Referee_UI.h"
#include "Referee_unpack.h"
#include "pub_sub.h"
#include "robot_def.h"
#include "SuperCAP.h"
#include "arm_math.h"
#include "remote.h"
#include "usb_task.h"
#include "DJIMotor.h"
#include "DMmotor.h"
extern Gimbal_action_t Communication_Action_Tx;
extern  Shoot_ctrl_cmd_t shoot_control;       // 传递给发射的控制信息
extern uint8_t UI_refresh_flag;
extern ReceiveVisionData_t ReceiveVisionData;
extern int aim_open_flag;
extern DMMotor_Instance_1_4 *pitch_motor;
extern DJIMotor_Instance *yaw_motor;
extern DJIMotor_Instance *friction_r, *friction_l, *loader;
char String_dis[] = "dis:";
char String_Yaw[] = "Yaw:";
char String_Pitch[] = "Pitch:";
char String_Online[] = "On";
char String_Offline[] = "Off";
char String_Shoot[] = "SHOOT:";
char String_fire[] = "Fire!";
Float_Data dis_num;
String_Data Shoot_String[8];// 0: dis
Graph_Data Shoot_Line[6];
Graph_Data Shoot_Rectangle[3];//???
extern Referee_data_t Referee_SendData;
Graph_Data shoot_Centre; //发射机构状态
Graph_Data shoot_Rectangle;

Graph_Data airport_Centre;

Graph_Data airport_Rectangle;//自瞄框
Graph_Data airport_Line; 
Graph_Data heat_line;
Graph_Data projectile_allowance_line;
int  UI_sign = 0;
String_Data Sentry_String[1];


String_Data RPY[3];


#define ROBOT_ID 6

void Task_Referee_UI(void *pvParameters)
{
    static portTickType currentTime;
    for (;;)
    {
        currentTime = xTaskGetTickCount();    
        if(Referee_SendData.refree_status == Device_Online || UI_sign >= 6){                                                                                   
            if(UI_refresh_flag == 1)
                  UI_STATE = INIT;
              if(UI_STATE == INIT || UI_sign <= 5){
                  UI_Init();
                  UI_STATE = INITING;
                  UI_sign++;				  
              }
              else if(UI_STATE == MOVEING)
                  UI_Move();
              UI_Refresh();
        }
        vTaskDelayUntil(&currentTime, 40);
    }
}
int a1,b1;

void UI_Init()
{
  
    Char_Draw(&Shoot_String[0],"dis",UI_Graph_ADD, 2 , UI_Color_Orange, 50,sizeof(String_dis),5,1335,820,String_dis);
    Circle_Draw(&shoot_Centre, "CAT", UI_Graph_ADD, 1, UI_Color_White, 4 ,960, 540, 78);    
    Rectangle_Draw(&airport_Rectangle, "aim", UI_Graph_ADD, 1, UI_Color_Green, 2, 750, 719 , 1192, 435);
	Float_Draw(&dis_num,"num",UI_Graph_ADD,4,UI_Color_Cyan,50,4,5,1570,820,-1*1000);
    Arc_Draw(&heat_line,"h1",UI_Graph_ADD,3,UI_Color_Orange,218,(Referee_SendData.shooter_barrel_heat_limit*1.0-Referee_SendData.heat_now_remain*1.0)*101.0/Referee_SendData.shooter_barrel_heat_limit+218.0,5,858,542,287,355);
	Arc_Draw(&projectile_allowance_line,"a1",UI_Graph_ADD,3,UI_Color_Yellow,141-(Referee_SendData.Ammo_remain/750.0*100),142,5,1062,542,287,355);
	Char_Draw(&Shoot_String[1],"s1",UI_Graph_ADD, 5 , UI_Color_Main, 40,sizeof(String_Yaw),5,46,827,String_Yaw);
    Char_Draw(&Shoot_String[2],"s2",UI_Graph_ADD, 5 , UI_Color_Main, 40,sizeof(String_Pitch),5,2,752,String_Pitch);
	Char_Draw(&Shoot_String[3],"s3",UI_Graph_ADD, 5 , UI_Color_Cyan, 40,sizeof(String_Offline),5,250,827,String_Offline);
	Char_Draw(&Shoot_String[4],"s4",UI_Graph_ADD, 5 , UI_Color_Cyan, 40,sizeof(String_Offline),5,250,752,String_Offline);
	Char_Draw(&Shoot_String[5],"s5",UI_Graph_ADD, 5 , UI_Color_Main, 40,sizeof(String_Shoot),5,1,680,String_Shoot);
	Char_Draw(&Shoot_String[6],"s6",UI_Graph_ADD, 5 , UI_Color_Cyan, 40,sizeof(String_Offline),5,250,680,String_Offline);
	Char_Draw(&Shoot_String[7],"s7",UI_Graph_ADD, 5 , UI_Color_Purplish_red, 40,sizeof(String_fire),5,840,860,String_fire);
	Line_Draw(&Shoot_Line[0], "sh1",UI_Graph_ADD, 6 , UI_Color_Main, 2,960,142,960,568);
    Line_Draw(&Shoot_Line[1], "sh2",UI_Graph_ADD, 6 , UI_Color_Main, 2,907,517,1009,517);
	Line_Draw(&Shoot_Line[2], "sh3",UI_Graph_ADD, 6 , UI_Color_Main, 2,907,479,1009,479);
	Line_Draw(&Shoot_Line[3], "sh4",UI_Graph_ADD, 6 , UI_Color_Main, 2,960,142,960,568);
	Line_Draw(&Shoot_Line[4], "sh5",UI_Graph_ADD, 6 , UI_Color_Main, 2,816,297,1100,297);
	Line_Draw(&Shoot_Line[5], "sh6",UI_Graph_ADD, 6 , UI_Color_Main, 2,905,259,1009,259);
}
uint32_t flag;
void UI_Move()
{
                switch(shoot_control.mode){
                    case SHOOT_ZERO_FORCE:
                        Circle_Draw(&shoot_Centre, "CAT",UI_Graph_Change, 1, UI_Color_White, 4 ,960, 540, 78);    
                    case SHOOT_STOP:
                        Circle_Draw(&shoot_Centre, "CAT", UI_Graph_Change, 1, UI_Color_White, 4 ,960, 540, 78);
                    break;
                    case SHOOT_READY:
                        Circle_Draw(&shoot_Centre, "CAT", UI_Graph_Change, 1, UI_Color_Yellow, 4 ,960, 540, 78);
                    break;
                    case SHOOT_NOMAL:
                         Circle_Draw(&shoot_Centre, "CAT", UI_Graph_Change, 1, UI_Color_Purplish_red, 4 ,960, 540, 78);
                    break;
                    case SHOOT_STUCKING:
                        Circle_Draw(&shoot_Centre, "CAT", UI_Graph_Change, 1, UI_Color_Black,4 ,960, 540, 78);
                    break;
                    case SHOOT_CHEAKOUT:
                        Circle_Draw(&shoot_Centre, "CAT", UI_Graph_Change, 1, UI_Color_Orange,4 ,960, 540, 78);
                    break;

                    default:break;
                }
				switch(aim_open_flag){
					case 0:
						Rectangle_Draw(&airport_Rectangle, "aim", UI_Graph_Change, 1, UI_Color_Green, 2,750, 719 , 1192, 435);
                    break;
					case 1:
						Rectangle_Draw(&airport_Rectangle, "aim", UI_Graph_Change, 1, UI_Color_Purplish_red, 2,750, 719 , 1192, 435);
                    break;	
                    default:break;					
					}
				if(yaw_motor->watchdog->state == Dog_Online)
				  	Char_Draw(&Shoot_String[3],"s3",UI_Graph_Change, 5 , UI_Color_Green, 40,sizeof(String_Online),5,250,827,String_Online);
				else
					Char_Draw(&Shoot_String[3],"s3",UI_Graph_Change, 5 , UI_Color_Cyan, 40,sizeof(String_Offline),5,250,827,String_Offline);
				if(pitch_motor->watchdog->state == Dog_Online)
				  	Char_Draw(&Shoot_String[4],"s4",UI_Graph_Change, 5 , UI_Color_Green, 40,sizeof(String_Online),5,250,752,String_Online);
				else
					Char_Draw(&Shoot_String[4],"s4",UI_Graph_Change, 5 , UI_Color_Cyan, 40,sizeof(String_Offline),5,250,752,String_Offline);
				if(friction_l->watchdog->state == Dog_Online && friction_r->watchdog->state == Dog_Online && loader->watchdog->state == Dog_Online)
					Char_Draw(&Shoot_String[6],"s6",UI_Graph_Change, 5 , UI_Color_Green, 40,sizeof(String_Online),5,250,680,String_Online);
				else 
					Char_Draw(&Shoot_String[6],"s6",UI_Graph_Change, 5 , UI_Color_Cyan, 40,sizeof(String_Offline),5,250,680,String_Offline);
			    if(ReceiveVisionData.data.FireFlag == 0)
					Char_Draw(&Shoot_String[7],"s7",UI_Graph_Del, 5 , UI_Color_Purplish_red, 40,sizeof(String_fire),5,840,860,String_fire);
				else if(ReceiveVisionData.data.FireFlag == 1)
					Char_Draw(&Shoot_String[7],"s7",UI_Graph_ADD, 5 , UI_Color_Purplish_red, 40,sizeof(String_fire),5,840,860,String_fire);
			flag = (Referee_SendData.shooter_barrel_heat_limit*1.0-Referee_SendData.heat_now_remain*1.0)*101.0/Referee_SendData.shooter_barrel_heat_limit+218.0;
	        Float_Draw(&dis_num,"num",UI_Graph_Change,4,UI_Color_Cyan,50,4,5,1570,820,ReceiveVisionData.data.dis*1000);
		    Arc_Draw(&heat_line,"h1",UI_Graph_Change,3,UI_Color_Orange,218,(Referee_SendData.shooter_barrel_heat_limit*1.0-Referee_SendData.heat_now_remain*1.0)*101.0/Referee_SendData.shooter_barrel_heat_limit+218.0,5,858,542,287,355);
	        Arc_Draw(&projectile_allowance_line,"a1",UI_Graph_Change,3,UI_Color_Yellow,141-(Referee_SendData.Ammo_remain/750.0*100),142,5,1062,542,287,355);
}


void UI_Refresh()
{
    static uint8_t cnt = 0;
    if(UI_STATE == INITING){//???
        switch(cnt++){
            case 0: UI_Delete(UI_Data_Del_ALL, 9);break;
            case 1: UI_Delete(UI_Data_Del_ALL, 8);break;
            case 2: UI_Delete(UI_Data_Del_ALL, 7);break;
            case 3: UI_Delete(UI_Data_Del_ALL, 6);break;
            case 4: UI_Delete(UI_Data_Del_ALL, 5);break;
            case 5: UI_Delete(UI_Data_Del_ALL, 4);break;
            case 6: UI_Delete(UI_Data_Del_ALL, 3);break;
            case 7: UI_Delete(UI_Data_Del_ALL, 2);break;
            case 8: UI_Delete(UI_Data_Del_ALL, 1);break;
            case 9: UI_Delete(UI_Data_Del_ALL, 0);break;
            case 10: Graph_ReFresh(2,shoot_Centre, heat_line); break;
			case 11: Char_ReFresh(Shoot_String[0]); break;
			case 12: Char_ReFresh(Shoot_String[1]); break;  
			case 13: Char_ReFresh(Shoot_String[2]); break;
			case 14: Char_ReFresh(Shoot_String[3]); break;  
			case 15: Char_ReFresh(Shoot_String[4]); break;
			case 16: Char_ReFresh(Shoot_String[5]); break;  
			case 17: Char_ReFresh(Shoot_String[6]); break;
			case 18: Char_ReFresh(Shoot_String[7]); break;  			
            case 19: Graph_ReFresh(2, dis_num, airport_Rectangle); break;
            case 20: Graph_ReFresh(7, projectile_allowance_line,Shoot_Line[0],Shoot_Line[1],Shoot_Line[2],Shoot_Line[3],Shoot_Line[4],Shoot_Line[5]); break;      			
            case 21: UI_STATE = MOVEING; cnt=0; break;                     
            default: break;
        }
    }
    if(UI_STATE == MOVEING){
        switch(cnt++){
            case 0: Graph_ReFresh(5, shoot_Centre, projectile_allowance_line,airport_Rectangle,heat_line,dis_num); break;
			case 1: Char_ReFresh(Shoot_String[3]);break;
			case 2: Char_ReFresh(Shoot_String[4]);break;
			case 3: Char_ReFresh(Shoot_String[6]);break;
			case 4: Char_ReFresh(Shoot_String[7]);cnt = 0;break;
            default: break;
        }
    }
}