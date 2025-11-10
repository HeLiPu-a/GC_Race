#ifndef __HOST_H
#define __HOST_H

#ifdef __cplusplus
extern "C"
{
#endif

/*在此处引用外部文件：       begin*/	
#include "SerialDevice.h"
#include <string.h>
/*引用外部文件end*/		
	
#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

typedef struct  Host_cmd 
{
    /* data */
    float distance;//距离
    bool action_sign;//动作执行标识
    float  w;//角速度
    float linear;//速度
}Host_cmd ;



class Host:public SerialDevice
{
	public:
		UART_HandleTypeDef* huart_;
		Host_cmd cmd;
		uint8_t debug_byte;
		uint8_t data_buff[64];
		uint8_t rxIndex_;
		bool update_sign;
		Host(UART_HandleTypeDef *huartx);
		void handleReceiveData(uint8_t byte);
		bool get_cmd();
	
		enum uart_state 
		{
			HEAD1,
			HEAD2,
			DATA,
			END1,
			END2,
		};
		uart_state state_ = HEAD1;
		
};

#endif

#endif