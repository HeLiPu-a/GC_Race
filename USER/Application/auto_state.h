#ifndef __AUTO_STATE_H_
#define __AUTO_STATE_H_

#ifdef __cplusplus
extern "C" 
{
#endif
#include "Host.h"
#include "diff_chassis_ctrl.h"

#ifdef __cplusplus
}
#endif


//extern Vector2D mid_point(0.0f,1.5f);
//extern Vector2D front_area_point(0.75f,1.2f);
//extern Vector2D ball_area_point(0.8f,1.2f);


#ifdef __cplusplus
class auto_stater
{
	public:
		enum ctrl_state 
		{
			start,
			searching,
			catched,
			goto_mid,
			goto_front,
			goto_area,
			try_put_ball,
			ok,
			next_round,
		};
		Host* cam;
		diff_chassis* diff_chas;
		auto_stater(Host* maixcam,diff_chassis* chassis){
			diff_chas = chassis;
			cam = maixcam;
			
			mid_point.x=0.0f;
			mid_point.y=1.5f;
			
			front_area_point.x=-0.75f;
			front_area_point.y=1.2f;
			
			ball_area_point.x=-0.8f;
			ball_area_point.y=1.2f;
	}
	Vector2D mid_point;
	Vector2D front_area_point;
	Vector2D ball_area_point;
	ctrl_state ac_state = start;
	void ac_catch_ball();
	void ac_goto_point();
	void ac_state_change();	
};
	
#endif
#endif