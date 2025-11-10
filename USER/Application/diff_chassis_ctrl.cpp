#include "diff_chassis_ctrl.h"

void diff_chassis::chassis_ctrl(float vel,float w)
{
	if(w<-0.01 || w>0.01){
		anglur_vel_ctrl(w);
	}
	else
	{
		linear_vel_ctrl(vel);
	}
}

void diff_chassis::stop()
{
	base_angle = GYR->Yaw_angle;//设定角度
	update_location();
	Left_Motor->SetSpeed(0);
	Right_Motor->SetSpeed(0);	
}

void diff_chassis::update_location()
{
	if(state_ == linear){
		Last_Location = Now_Location;
		Now_Location.x = float(Left_Motor->Pause_Count+Right_Motor->Pause_Count) / 2 * sin(base_angle) / encoder_pulse  * perimeter / 10;
		Now_Location.y = float(Left_Motor->Pause_Count+Right_Motor->Pause_Count) / 2 * cos(base_angle) / encoder_pulse  * perimeter / 10;
		Now_Location = Now_Location + Last_Location;
		Left_Motor->Pause_Count=0;
		Right_Motor->Pause_Count=0;
	}
}

void diff_chassis::update_location_auto()
{		//自动控制时调用这个更新当前点位
		Last_Location = Now_Location;
		Now_Location.x = float(Left_Motor->Pause_Count+Right_Motor->Pause_Count) / 2 * sin(base_angle) / encoder_pulse  * perimeter / 10;
		Now_Location.y = float(Left_Motor->Pause_Count+Right_Motor->Pause_Count) / 2 * cos(base_angle) / encoder_pulse  * perimeter / 10;
		Now_Location = Now_Location + Last_Location;
		Left_Motor->Pause_Count=0;
		Right_Motor->Pause_Count=0;
}
//自动控制时调用这个控制底盘前进方向及速度
void diff_chassis::chassis_ctrl_auto(float linear_vel,float angle){
	base_angle = angle;//设定角度
	update_location_auto();
	if(use_angle_pid && (linear_vel > 0.001||linear_vel < -0.001)){
		float diff = angle_pid->angle_calculate(base_angle,GYR->Yaw_angle);
		if(diff > 0.835 || diff < -0.835){
			L = - diff;
			R = diff;
		}else{
			L = linear_vel - diff;
			R = linear_vel + diff;
		}
		Left_Motor->SetSpeed((L/perimeter));
		Right_Motor->SetSpeed((R/perimeter));	
	}
}

bool diff_chassis::linear_vel_ctrl(float vel)
{
//	float L=0.0,R=0.0;
	if(state_ == anglur){
		base_angle = GYR->Yaw_angle;//设定角度
		state_ = linear;
	}else if(vel < 0.001 && vel > -0.001 && auto_sign == false){
		base_angle = GYR->Yaw_angle;//设定角度
	}
	update_location();

	if(use_angle_pid && (vel > 0.001||vel < -0.001)){
		float diff = angle_pid->angle_calculate(base_angle,GYR->Yaw_angle);
		if(diff > 0.835 || diff < -0.835){
			L = - diff;
			R = diff;
		}else{
			L = vel - diff;
			R = vel + diff;
		}
		Left_Motor->SetSpeed(int((L/perimeter)));
		Right_Motor->SetSpeed(int((R/perimeter)));
		return true;
	}
	//如果不使用角度环就会进入这里解算差速底盘
	else if(vel > 0.001||vel < -0.001){
		calculateWheelSpeeds(base_angle,GYR->Yaw_angle,vel,&L,&R);
		Left_Motor->SetSpeed((L/perimeter));//计算目标rpm
		Right_Motor->SetSpeed((R/perimeter));//计算目标脉冲
		return true;
	}
}

bool diff_chassis::anglur_vel_ctrl(float w)
{
	update_location();
	if(state_ == linear) state_ = anglur;
	float linear_vel = w*radius;
	Left_Motor->SetSpeed((linear_vel/perimeter));//计算目标rpm
	Right_Motor->SetSpeed(-(linear_vel/perimeter));//计算目标rpm
	return true;
}
//舵机控制，手动时使用
void diff_chassis::servo_ctrl(bool *sign)
{
	if(*sign){
		if(servo_state == up)
		{
			right_servo->set_angle(DOWN);
			left_servo->set_angle(-DOWN);
			servo_state = down;
			last_time = HAL_GetTick();
		}else if(servo_state == down){
			right_servo->set_angle(UP);
			left_servo->set_angle(-UP);
			servo_state = up;
			last_time = HAL_GetTick();
		}
	}
	*sign = false;
}

void diff_chassis::servo_ctrl_auto(bool sign)
{
	if(sign){
		right_servo->set_angle(DOWN);
		left_servo->set_angle(-DOWN);
		servo_state = down;
		last_time = HAL_GetTick();
		}else{
		right_servo->set_angle(UP);
		left_servo->set_angle(-UP);
		servo_state = up;
		last_time = HAL_GetTick();
		}
}

// 辅助函数，用于计算两个角度之间的最小差值
float diff_chassis::angleDifference(float a, float b) {
    float diff = fmod(a - b + pi, 2 * pi) - pi;
    if (diff < -pi) {
        diff += 2 * pi;
    } else if (diff > pi) {
        diff -= 2 * pi;
    }
    return diff;
}

// 计算两个轮子的速度
void diff_chassis::calculateWheelSpeeds(float target_angle, float current_angle, 
													float base_speed, float *left_speed, float *right_speed) {
    // 计算目标角度和当前角度之间的差值
    float delta_theta = angleDifference(target_angle, current_angle);

    // 根据差值计算旋转速度的比例因子
    float rotation_factor = delta_theta / pi;

    // 计算两个轮子的速度
    *left_speed = base_speed * (1 - rotation_factor);
    *right_speed = base_speed * (1 + rotation_factor);
}

uint8_t diff_chassis::goto_point_set(Vector2D* target_point){
	Target_Point.x = target_point->x;
	Target_Point.y = target_point->y;
	point_set = true;
	calculate_target_angle_and_distance((double)GYR->Yaw_angle, (double)Now_Location.x, (double)Now_Location.y, 
																					(double)Target_Point.x, (double)Target_Point.y, &Auto_Angle, &Auto_Distance);
//	if(Planner.speed_pulse_plan_start(max_velocity,Auto_Distance+0.4,max_acceleration,max_deceleration,0,0.3))
//	{
//		return 1;
//	}else{
//		return 0;
//	}
	return 1;
}

//原使用梯形规划时使用，已放弃
//int diff_chassis::goto_point(){
//	if(point_set){
//		pos = Auto_Distance - (Target_Point-Now_Location).magnitude();
//		float linear_vel_cmd =Planner.speed_pulse_plan_setpos(pos);
//		chassis_ctrl_auto(linear_vel_cmd,base_angle);
//		if(linear_vel_cmd < 0.001 && linear_vel_cmd > -0.001){
//			point_set = false;
//			chassis_ctrl_auto(0,base_angle);
//			return 0;
//		}else{
////			chassis_ctrl_auto(0,base_angle);
//			return 1;

//		}
//	}else{
//		return -1;
//	}
//}

void diff_chassis::chassis_dis_ctrl(){
	if(point_set){
		dis_sum += (Now_Location - Last_Location).magnitude();
		float linear_vel_cmd = dis_pid->dis_calculate(Auto_Distance,dis_sum);
		if(dis_sum > Auto_Distance || (dis_sum - Auto_Distance <0.08 && dis_sum - Auto_Distance > -0.08)){
			point_set = false;
			dis_sum = 0;
			chassis_ctrl_auto(0,base_angle); 
		}else{
			chassis_ctrl_auto(linear_vel_cmd,Auto_Angle); 
		}
	}
}

void diff_chassis::calculate_target_angle_and_distance(double current_angle, double x1, double y1, 
																					double x2, double y2, double *target_angle, double *distance) {
    // 计算两点之间的距离
    *distance = sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));

    // 计算目标角度
    double dx = x2 - x1;
    double dy = y2 - y1;
    *target_angle = -(atan2(dy, dx)+ PI/2);

    // 将目标角度限制在-pi到pi之间
    *target_angle = fmod(*target_angle + PI, 2 * PI);
    if (*target_angle >= PI) {
        *target_angle -= 2 * PI;
    }
}