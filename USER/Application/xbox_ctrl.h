#ifndef __XBOX_CTRL_H
#define __XBOX_CTRL_H

#ifdef __cplusplus
extern "C"
{
#endif

/*在此处引用外部文件：       begin*/	
#include "Detect_btn.h"
#include "pid_init.h"
#include <stdint.h>
/*引用外部文件end*/		
	
#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

#define High_Speed 1200
#define Mid_Speed  800
#define Low_Speed  500
#define High_linear 3
#define Mid_linear  2
#define Low_linear  1 
#define High_w 40
#define Mid_w  30
#define Low_w  20

typedef struct
{
	int L;
	int R;
	float linear;
	float w;
}twist;


class xbox_controler
{
	public:
		xbox_controler(DetectBtn *xbox_r,xbox *xbox);
		bool pub_vel();
		DetectBtn* xbox_btn_data;
		xbox *joy_stick_data;
	  twist cmd_vel;

		bool ball_catch = false;
		bool test = false;
		enum ctrl_state 
		{
			High,
			Mid,
			Low,
			auto_ctrl
		};
		ctrl_state state_ = Mid;
};

#endif

#endif