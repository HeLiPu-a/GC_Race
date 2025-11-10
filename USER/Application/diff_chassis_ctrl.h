#ifndef __DIFF_CHASSIS_CTRL_H
#define __DIFF_CHASSIS_CTRL_H

#ifdef __cplusplus
extern "C"
{
#endif

/*在此处引用外部文件：begin*/	
#include "pid_init.h"
#include "GYRO_fuc.h"
#include "M310.h"
#include "xbox_ctrl.h"
#include "servo.h"
#include <stdio.h>
#include <math.h>
#include "Vector2D.h"
#include "TrapezoidalPlanner.h"
/*引用外部文件end*/		
	
#ifdef __cplusplus
}
#endif
#ifdef __cplusplus
#define pi 3.14159
#define radius 0.05 //车体旋转半径
#define wheel 0.024 //轮子半径(m)
#define perimeter 0.01833 //周长
#define encoder_pulse 13//一圈编码器的脉冲
#define DOWN 93
#define UP 	 0
class diff_chassis
{
	public:
		M310* Left_Motor;
		M310* Right_Motor;
		servo* right_servo;
		servo* left_servo;
		GYRO* GYR;
		pid* angle_pid;
		pid* dis_pid;
	
		Vector2D Last_Location;
		Vector2D Now_Location;
		Vector2D Target_Point;
	
		TrapezoidalPlanner Planner;//梯形规划规划器，没用到，用不好
	
		float base_angle;
		float L,R;
		float dis_sum;
	  volatile uint32_t last_time = 0; 
		bool use_angle_pid;
		bool point_set = false;
		bool auto_sign = false;
	
		float max_velocity = 2;//自动时的参数
		float max_acceleration = 5;
		float max_deceleration = 5;
		double Auto_Distance;
		double Auto_Angle;
		float pos;
	
	
		diff_chassis(M310* LMotor,M310* RMotor,GYRO* gyr,
									servo *Right_servo,servo *Left_servo,
									pid* Angle_pid,pid* Dis_pid
									,bool angle_pid_sign){
		Left_Motor = LMotor;
		Right_Motor = RMotor;
		GYR = gyr;
		right_servo = Right_servo;
		left_servo = Left_servo;
		angle_pid = Angle_pid;
		dis_pid = Dis_pid;
		use_angle_pid = angle_pid_sign;};
									
		
		//传入目标速度
		bool linear_vel_ctrl(float vel);
		//传入目标角速度
		bool anglur_vel_ctrl(float w);
		//bool dis_vel_ctrl(float dis);
		//计算角度差时的辅助函数
		float angleDifference(float a, float b);
		
		void chassis_ctrl(float vel,float w);//手动控制时调用这个
		void chassis_ctrl_auto(float linear_vel,float angle);//自动控制时调用这个
		
		void stop();
		
		void chassis_dis_ctrl();//位置环控制，注意要先调用goto_point_set设置目标点
		uint8_t goto_point_set(Vector2D* target_point);//规划前先调用此函数设置目标点才能使用chassis_dis_ctrl()
		
		void servo_ctrl(bool *sign);//舵机控制，传入true反转状态
		void servo_ctrl_auto(bool sign);//舵机控制。自动时调用，传入true放下，false抬升
		
		void update_location();//位置更新，遥控时调用。
		void update_location_auto();//位置更新，自动控制时由chassis_ctrl_auto函数调用。
		
		//int goto_point();
		void calculateWheelSpeeds(float target_angle, float current_angle, 
													float base_speed, float *left_speed, float *right_speed);
		//解算底盘速度，不使用角度环时使用
		void calculate_target_angle_and_distance(double current_angle, double x1, double y1, 
																					double x2, double y2, double *target_angle, double *distance);
		//计算到目标点的规划的目标角度及距离，goto_point_set函数调用（已更改，应该对了）
		enum ctrl_state 
		{
			linear,
			anglur,
			Auto,
		};
		
		enum servo_state 
		{
			up,
			down,
		};
		ctrl_state state_ = anglur;
		servo_state servo_state = up;

};





#endif
#endif