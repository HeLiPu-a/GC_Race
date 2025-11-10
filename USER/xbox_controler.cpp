#include "xbox_controler.h"

xbox_controler::xbox_controler(DetectBtn* xbox_r,xbox* xbox){

	xbox_btn_data = xbox_r;
	joy_stick_data = xbox;

}
//		cmdL = int(1000*(xbox1.joy.RightTrigger-xbox1.joy.LeftTrigger)+750*xbox1.joy.normalizedRX);
//		cmdR = int(1000*(xbox1.joy.RightTrigger-xbox1.joy.LeftTrigger)-750*xbox1.joy.normalizedRX);
void xbox_controler::pud_vel(){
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
			
	switch (state_)
	{
		case Low:
			cmd_vel.L=int(Low_Speed*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger)
									+Low_Speed*joy_stick_data->joy.normalizedLX/2);
			cmd_vel.R=int(Low_Speed*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger)
									-Low_Speed*joy_stick_data->joy.normalizedLX/2);
			break;
		case Mid:
			cmd_vel.L=int(Mid_Speed*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger)
									+Mid_Speed*joy_stick_data->joy.normalizedLX/2);
			cmd_vel.R=int(Mid_Speed*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger)
									-Mid_Speed*joy_stick_data->joy.normalizedLX/2);
			break;
		case High:
			cmd_vel.L=int(High_Speed*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger)
									+High_Speed*joy_stick_data->joy.normalizedLX/2);
			cmd_vel.R=int(High_Speed*(joy_stick_data->joy.RightTrigger-joy_stick_data->joy.LeftTrigger)
									-High_Speed*joy_stick_data->joy.normalizedLX/2);
			break;
		case auto_ctrl:
			
			//return false;
			break;
		
		default:
			break;
			
	}
	//return true;
}
