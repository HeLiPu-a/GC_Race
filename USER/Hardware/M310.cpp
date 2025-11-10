#include "M310.h"

#define K 10
M310::M310(TIM_HandleTypeDef *pPWM_htimx, TIM_HandleTypeDef *pEncoder_htimy, 
           uint32_t PWM_channelx,uint32_t PWM_channely,
           uint32_t Encoder_channelx,uint32_t Encoder_channely,
					 pid *pPID_handle)
{
  TIM_info.pPWM_htimx = pPWM_htimx;
  TIM_info.pEncoder_htimy = pEncoder_htimy;
  TIM_info.PWM_x = PWM_channelx;
  TIM_info.PWM_y = PWM_channely;
  TIM_info.Encoder_x = Encoder_channelx;
  TIM_info.Encoder_y = Encoder_channely;
	pM310_pid = pPID_handle;
	
}

void M310::GetSpeed()
{
	  int16_t count = __HAL_TIM_GetCounter(TIM_info.pEncoder_htimy);
		Pause_Count += count;
		this_count = count;
    M310_info.current_speed = (float)count * 14.0f;
		Now_Speed = M310_info.current_speed * 0.01833;
    __HAL_TIM_SET_COUNTER(TIM_info.pEncoder_htimy,0);
}

void M310::SetSpeed(float speed)
{
	  GetSpeed();
    M310_info.target_speed = speed;
	  float result = pM310_pid->calculate(M310_info.target_speed,
			                                  M310_info.current_speed);
	  __HAL_TIM_SET_COMPARE(TIM_info.pPWM_htimx,TIM_info.PWM_x,33000+result);
	  __HAL_TIM_SET_COMPARE(TIM_info.pPWM_htimx,TIM_info.PWM_y,33000-result);
}

void M310::M_Init()
{
	HAL_TIM_PWM_Start(TIM_info.pPWM_htimx,TIM_info.PWM_x);
  HAL_TIM_PWM_Start(TIM_info.pPWM_htimx,TIM_info.PWM_y);
  HAL_TIM_Encoder_Start(TIM_info.pEncoder_htimy,TIM_info.Encoder_x);
	HAL_TIM_Encoder_Start(TIM_info.pEncoder_htimy,TIM_info.Encoder_y); 
	Pause_Count = 0;
//		HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
//  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
//////	HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_1);
//////  HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_2);
//  HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_1);
//	HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_2); 
}