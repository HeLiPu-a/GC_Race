#ifndef PID_INIT_H
#define PID_INIT_H
#ifdef __cplusplus
extern "C"
{
#endif
#include "pid.h"
	
void PID_Init(void);

#ifdef __cplusplus
}
#endif
#ifdef __cplusplus
extern pid_param_t wheel_param;
extern pid_func_t wheel_func ;
extern pid mypid_front;
extern pid mypid_left;
extern pid mypid_right;
extern pid mypid_angle;
extern pid mypid_dis;

extern pid_param_t position_pid_param;
extern pid_func_t position_pid_func;
extern pid position_pid;
#endif
#endif
