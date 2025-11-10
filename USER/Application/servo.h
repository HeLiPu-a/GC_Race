#ifndef __SERVO_H
#define __SERVO_H

#ifdef __cplusplus
extern "C"
{
#endif

/*在此处引用外部文件：begin*/	
#include "tim.h"
/*引用外部文件end*/		
	
#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

class servo
{
	public:
		TIM_HandleTypeDef *servo_tim;
		uint32_t PWM_pin;
	  float Max_Angle;
		float Now_Angle;
	  float input_Angle;
	
		servo(TIM_HandleTypeDef *pPWM_htimx,uint32_t PWM_channel,float max_angle){
			servo_tim = pPWM_htimx;
			PWM_pin = PWM_channel;
			Max_Angle = max_angle/2;
		};
		
		bool set_angle(float angle);
		bool reset();
};




#endif
#endif