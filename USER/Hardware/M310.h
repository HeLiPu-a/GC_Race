#ifndef __M310_H
#define __M310_H
#ifdef __cplusplus
extern "C"
{
#endif

/*在此处引用外部文件：       begin*/	
#include "tim.h"
#include "pid.h"
/*引用外部文件end*/	

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
/*在此处进行宏定义：         begin*/	
/*宏定义end*/	


/*在此处进枚举类型定义：         begin*/	
typedef struct M310_Info
{
	float current_speed;
  float target_speed;
}M310_Info_t;
typedef struct TIM_Info
{
	TIM_HandleTypeDef *pPWM_htimx;
	TIM_HandleTypeDef *pEncoder_htimy;
	uint32_t PWM_x;
	uint32_t PWM_y;
	uint32_t Encoder_x;
	uint32_t Encoder_y;
}TIM_Info_t;
/*枚举定义end*/	


/*在此处进行类和结构体的定义：begin*/	

class M310
{
public:
	pid *pM310_pid;
	M310_Info_t M310_info;
  TIM_Info_t TIM_info;
	int16_t Pause_Count;
	int16_t Now_Speed;
	int16_t this_count;

	M310(TIM_HandleTypeDef *pPWM_htimx, TIM_HandleTypeDef *pEncoder_htimy, 
       uint32_t PWM_channelx,    uint32_t PWM_channely,
       uint32_t Encoder_channelx,uint32_t Encoder_channely,
       pid *pid_handle);

	void M_Init();
  void SetSpeed(float speed);
  void GetSpeed();
     
};

/*类和结构体定义end*/	

/*在此处进行函数定义：       begin*/	

/*函数定义end*/	

#endif

#endif 
