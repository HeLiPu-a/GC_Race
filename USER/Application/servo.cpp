#include "servo.h"

bool servo::set_angle(float angle)
{
	input_Angle = angle;
	// 计算PWM值
	float a,b;
	
	b = 1825 - (angle / Max_Angle * 115);
	// 设置PWM比较值
  __HAL_TIM_SET_COMPARE(servo_tim, PWM_pin, (uint32_t)b);
	
	// 确保定时器正在运行
  HAL_TIM_PWM_Start(servo_tim, PWM_pin);
	return true;
}

bool servo::reset()
{
  // 设置PWM比较值
  __HAL_TIM_SET_COMPARE(servo_tim, PWM_pin, 1825);
	
	// 确保定时器正在运行
  HAL_TIM_PWM_Start(servo_tim, PWM_pin);
	return true;
}


