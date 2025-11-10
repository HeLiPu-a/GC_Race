#ifndef __XBOX_CONTROLER_H
#define __XBOX_CONTROLER_H

#ifdef __cplusplus
extern "C"
{
#endif

/*在此处引用外部文件：       begin*/	
#include "Start.h"
#include "xbox_hid.h"
#include "Detect_btn.h"
#include <stdint.h>
/*引用外部文件end*/		
	
#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

#define High_Speed 1300
#define Mid_Speed  900
#define Low_Speed  500


typedef struct
{
	int L;
	int R;
	float w;
}twist;


class xbox_controler
{
	public:
		xbox_controler(DetectBtn *xbox_r,xbox *xbox);
		void pud_vel();
		DetectBtn* xbox_btn_data;
		xbox *joy_stick_data;
	  twist cmd_vel;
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