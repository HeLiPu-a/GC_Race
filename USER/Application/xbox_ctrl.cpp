#include "xbox_ctrl.h"

extern DetectBtn DetectBtn1;

xbox_controler::xbox_controler(DetectBtn* xbox_r,xbox* xbox){

	xbox_btn_data = xbox_r;
	joy_stick_data = xbox;

}
//		cmdL = int(1000*(xbox1.joy.RightTrigger-xbox1.joy.LeftTrigger)+750*xbox1.joy.normalizedRX);
//		cmdR = int(1000*(xbox1.joy.RightTrigger-xbox1.joy.LeftTrigger)-750*xbox1.joy.normalizedRX);
//			cmd_vel.L=int(Low_Speed*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger)
//									+Low_Speed*joy_stick_data->joy.normalizedLX/2);
//			cmd_vel.R=int(Low_Speed*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger)
//									-Low_Speed*joy_stick_data->joy.normalizedLX/2);
bool xbox_controler::pub_vel(){
	if(xbox_btn_data->detectButtonEdge(
			&xbox_btn_data->left_r_btn,0)){
			state_ = Mid;
	}
	else if(xbox_btn_data->detectButtonEdge(
			&xbox_btn_data->down_r_btn,0)){
			state_ = Low;
	}
	else if(xbox_btn_data->detectButtonEdge(
			&xbox_btn_data->up_r_btn,0)){
			state_ = High;
	}
	else if(xbox_btn_data->detectButtonEdge(
			&xbox_btn_data->right_r_btn,0)){
			state_ = auto_ctrl;
	}
	else if(joy_stick_data->xbox_msgs.B.btn==1){
			cmd_vel.L=0;
			cmd_vel.R=0;//ÊÖÉ²
		  cmd_vel.linear= 0;
		  cmd_vel.w=0;
			return true;
	}
	
	if (xbox_btn_data->detectButtonEdge(
			&xbox_btn_data->x_r_btn,0)){
			ball_catch = true;
	}
	if (xbox_btn_data->detectButtonEdge(
			&xbox_btn_data->y_r_btn,0)){
			test = true;
	}
	if (xbox_btn_data->detectButtonEdge(
			&xbox_btn_data->y_r_btn,1)){
			test = false;
	}
			
	switch (state_)
	{
		case Low:
			cmd_vel.linear=Low_linear*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger);
			cmd_vel.w=Low_w*joy_stick_data->joy.normalizedLX;
			break;
		case Mid:
			cmd_vel.linear=Mid_linear*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger);
			cmd_vel.w=Mid_w*joy_stick_data->joy.normalizedLX;
			break;
		case High:
			cmd_vel.linear=High_linear*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger);
			cmd_vel.w=High_w*joy_stick_data->joy.normalizedLX;
			break;
		case auto_ctrl:
			
			return false;
			break;
		
		default:
			break;
			
	}
	
	return true;
}
