#include "Host.h"

Host::Host(UART_HandleTypeDef *huartx):SerialDevice(huartx)
{
	huart_ = huartx;
	update_sign = false;
}

void Host::handleReceiveData(uint8_t byte)
{
	switch (state_){
		case HEAD1:
			if (byte == 'h'){
				state_ = HEAD2;
				memset(data_buff, 0, sizeof(data_buff));
			}
			break;
		case HEAD2:
			if (byte == 'd') 
			{	state_ = DATA;
				rxIndex_ = 0;}
			else{
				state_ = HEAD1;
			}
			break;
		case DATA:
			if (byte == 'e') 
				{
					state_ = END1;
				}
			else if(rxIndex_ > 63){
					state_ = HEAD1;
			}
			else {
					data_buff[rxIndex_]=byte;
					rxIndex_++;
			}
			break;
		case END1:
			if(byte=='n'){
				state_ = END2;
			}else{
				state_ = HEAD1;
			}
			break;
		case END2:
			update_sign = true;
			state_ = HEAD1;
			break;
	}
	if(update_sign) get_cmd();
}

bool Host::get_cmd(){
	if(update_sign){
		cmd.w = float((float(data_buff[0])/255)*2*float(data_buff[1]) - float(data_buff[1]));
		if(cmd.w<5 && cmd.w > -5) cmd.w = 0;
		cmd.linear = float((float(data_buff[2])/255)*float(data_buff[3]));
		if (cmd.linear<0.2) cmd.linear=0;
		cmd.action_sign = data_buff[4];
		update_sign = false;
		return true;
	}else{
		return false;
	}

}

