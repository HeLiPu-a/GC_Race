#include "auto_state.h"

void auto_stater::ac_catch_ball(){
	static uint8_t action_count = 0;
	diff_chas->servo_ctrl_auto(cam->cmd.action_sign);
	if (cam->cmd.action_sign) 
	{
		action_count++;
		if(action_count > 2){
			ac_state = catched;
		}
	}
	else {
		diff_chas->chassis_ctrl(cam->cmd.linear,cam->cmd.w);
		action_count = 0;
	}
}
	
void auto_stater::ac_goto_point(){
	static bool set = false;
	switch (ac_state){
	
		case start:
			if(!set)
			{
				diff_chas->goto_point_set(&mid_point);
				set = true;
			}
			if(diff_chas->point_set==true){
				diff_chas->chassis_dis_ctrl ();
			}else{
				ac_state = searching;
				diff_chas->chassis_ctrl(0.0f,0.0f);
				set = false;
			}
			break;
		case catched:
			if(!set)
			{
				diff_chas->goto_point_set(&mid_point);
				set = true;
			}
			if(diff_chas->point_set==true){
				diff_chas->chassis_dis_ctrl ();
			}else{
				ac_state = goto_front;
				diff_chas->chassis_ctrl(0.0f,0.0f);
				set = false;
			}
			break;
		case goto_front:
			if(!set)
			{
				diff_chas->goto_point_set(&front_area_point);
				set = true;
			}
			if(diff_chas->point_set==true){
				diff_chas->chassis_dis_ctrl ();
			}else{
				ac_state = goto_area;
				diff_chas->chassis_ctrl(0.0f,0.0f);
				set = false;
			}
			break;
		case goto_area:
			if(!set)
			{
				diff_chas->goto_point_set(&ball_area_point);
				set = true;
			}
			if(diff_chas->point_set==true){
				diff_chas->chassis_dis_ctrl ();
			}else{
				ac_state = try_put_ball;
				diff_chas->chassis_ctrl(0.0f,0.0f);
				set = false;
			}
			break;		
		case ok:
			if(diff_chas->Now_Location.x < -0.7){
				diff_chas->chassis_ctrl_auto(-1,diff_chas->GYR->Yaw_angle);
			}else{
				ac_state = next_round;
				diff_chas->chassis_ctrl(0.0f,0.0f);
				set = false;
			}
			break;					
		default:
			break;
	
	}
}

void auto_stater::ac_state_change(){
	static uint8_t sign = 1;
	static bool set = 1;
	ac_goto_point();
	switch (ac_state){
		case searching:
			if(cam->get_cmd()){

				ac_catch_ball();
			}else{
//				if(diff_chas->GYR->Yaw_angle+PI > PI && diff_chas->GYR->Yaw_angle+PI < 1.25*PI)
//				{
//					sign = -1;
//				}
//				else if(diff_chas->GYR->Yaw_angle+PI > 1.75*PI || diff_chas->GYR->Yaw_angle+PI < 2*PI)
//				{
//					sign = -1;
//				}
//				diff_chas->anglur_vel_ctrl(3*sign);
				diff_chas->chassis_ctrl(0,0);
			}
		break;
		case next_round:
			if(!set)
			{
				diff_chas->goto_point_set(&mid_point);
				set = true;
			}
			if(diff_chas->point_set==true){
				diff_chas->chassis_dis_ctrl ();
			}else{
				ac_state = searching;
				diff_chas->chassis_ctrl(0.0f,0.0f);
				set = false;
			}
			break;		
		case try_put_ball:
			if(fAngle[0] > 0.43 || 1){
				diff_chas->servo_ctrl_auto(false);
				//diff_chas->Now_Location.y = 0.9;
				diff_chas->chassis_ctrl(0.0f,0.0f);
				ac_state = ok;
			}else{
				diff_chas->chassis_ctrl_auto(-0.7,-PI/2);
			}
			break;
		}
}
