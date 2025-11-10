#include "Start.h"
//#define VOFA_DEBUG
//#define motor_handle &M_Right
//电机C
M310 M_Left(&htim1,&htim4,
            TIM_CHANNEL_1,TIM_CHANNEL_2,
            TIM_CHANNEL_1,TIM_CHANNEL_2,
            &mypid_left);
//电机B
M310 M_Right(&htim9,&htim3,
            TIM_CHANNEL_2,TIM_CHANNEL_1,
            TIM_CHANNEL_1,TIM_CHANNEL_2,
            &mypid_right);
//舵机实例化
servo servoL(&htim12,TIM_CHANNEL_1,180);
servo servoR(&htim12,TIM_CHANNEL_2,180);
//mpu实例化
GYRO GYRO1(&huart4);
//手柄相关实例化
xbox xbox1(&huart5);
DetectBtn DetectBtn1(&xbox1);
xbox_controler xbox_vel(&DetectBtn1,&xbox1);
//debug串口
SerialDevice Debug_Port(&huart6);
//底盘控制器
diff_chassis chassis(&M_Left,&M_Right,&GYRO1,&servoL,&servoR,
											&mypid_angle,&mypid_dis,true);
//上位机
Host maixcam(&huart2);
//关键点位 
Vector2D start(0.0f,0.5f);
Vector2D mid(0.0f,1.2f);
Vector2D mid_point(-0.5f,1.2f);
Vector2D front_area_point(-0.85f,1.2f);
Vector2D ball_area_point(-1.1f,1.2f);
//auto_stater auto_ctrler(&maixcam,&chassis);

/* 速度映射 */
uint16_t Spe_map = 50;
uint16_t W_map   = 30;
//动作状态机函数
void first_action();//开始时撞开球，只执行一次
void catch_ball_action();//放球
void back_action();//放球后后退开始下一轮抓球

#ifdef VOFA_DEBUG 

VOFA vofa_debug(&huart1);

static void VOFA_set_pid(M310* motor)
{
	wheel_param.Kp = vofa_debug.rxData_.RxFloat_buf[1];
	wheel_param.Ki = vofa_debug.rxData_.RxFloat_buf[2];
	wheel_param.Kd = vofa_debug.rxData_.RxFloat_buf[3];
	wheel_param.Integral_Separation = vofa_debug.rxData_.RxFloat_buf[4];
	wheel_param.deadzone = vofa_debug.rxData_.RxFloat_buf[5];
	wheel_param.i_max = vofa_debug.rxData_.RxFloat_buf[6];
	(*motor).pM310_pid->Set_PID(&wheel_param);
	//如果用手柄设置速度的话就要屏蔽掉这个，否则VOFA会和手柄冲突
	(*motor).SetSpeed(vofa_debug.rxData_.RxFloat_buf[0]);//
}

static void VOFA_establish_channels(M310* motor)
{	

		vofa_debug.SendFloat((*motor).M310_info.current_speed);
	  vofa_debug.SendFloat((*motor).M310_info.target_speed);
	/* 需要保证这一个函数在最后才被调用 */
	vofa_debug.VOFA_SendEND();
}

#endif

#if 1
	double x_v =0;
	double y_v =0;
	double z_v =0;
	double x_dis =0;
	double y_dis =0;
	double z_dis =0;
	uint32_t current_time = HAL_GetTick();
	double dt = 0;
#endif

extern "C" void before_Start_tasks(void)
{
	M_Left.M_Init();
	M_Right.M_Init();
	GYR_Init();
	xbox1.startUartReceiveIT();
  /* 初始化can邮箱 */

	/* 初始化各个电机的PID参数 */
	//芜湖 已简化8
	
	/* 开启串口中断 */
	
	maixcam.startUartReceiveIT();
	GYRO1.startUartReceiveIT();
	servoL.reset();
	servoR.reset();
	chassis.base_angle = chassis.GYR->Yaw_angle;
#ifdef VOFA_DEBUG
	vofa_debug.startUartReceiveIT();
	vofa_debug.rxData_.RxFloat_buf[1] = 14;
	vofa_debug.rxData_.RxFloat_buf[2] = 1.475;
	vofa_debug.rxData_.RxFloat_buf[3] = 0.400;
	vofa_debug.rxData_.RxFloat_buf[4] = 80;
	vofa_debug.rxData_.RxFloat_buf[5] = 0; 
	vofa_debug.rxData_.RxFloat_buf[5] = 14950; 
#endif
	
}
char flag = 0;
bool catch_ball = false,catch_once = false;
bool before = false;

extern "C" void Start_tasks(void)
{
#ifdef VOFA_DEBUG
  VOFA_set_pid(motor_handle);
#endif	
	  GYRO1.Get_Data();
#if 1
	  dt = ((double)(HAL_GetTick()-current_time))/1000;
	
	  x_v += (GYRO1.X_Acc-0.0147 ) *dt*9.8;
	  y_v += (GYRO1.Y_Acc+0.0125)*dt*9.8;
	  z_v += (GYRO1.Z_Acc-0.98)*dt*9.8;
	  x_dis += x_v*dt;
	  y_dis += y_v*dt;
	  z_dis += z_v*dt;
#endif 
	  current_time = HAL_GetTick();
		static char wait_cnt;
		if(xbox_vel.test){
			//测试判断
			if(chassis.point_set==true)
			{
				chassis.chassis_dis_ctrl ();
			}else{
				xbox_vel.test = false;
			}
		} 
		
		else if(xbox_vel.pub_vel()){//手柄控制
			chassis.chassis_ctrl(xbox_vel.cmd_vel.linear,xbox_vel.cmd_vel.w);
			chassis.servo_ctrl(&xbox_vel.ball_catch);
		}
		//下面是自动的状态判别
		else if(!before){
			first_action();//只执行一次
		}
		
		else if(catch_ball){
			catch_ball_action();
		}
		
		else if(catch_once){
			back_action();
		}
		
		else if(!catch_once){
			if (maixcam.cmd.action_sign) 
			{
				chassis.linear_vel_ctrl(0.5);
				if(wait_cnt >= 150){
					catch_ball = true;
					wait_cnt = 0;
					chassis.servo_ctrl_auto(maixcam.cmd.action_sign);
				}else{
					wait_cnt++;
				}
			}
			else
			{
				chassis.chassis_ctrl(maixcam.cmd.linear,maixcam.cmd.w);
			}
		}
		
		else{
			chassis.stop();
		}


#ifdef VOFA_DEBUG
  VOFA_establish_channels(motor_handle);
#endif

}
//动作函数在这里写

void first_action(){
	static char move_flag;
	Vector2D turn_pi(0.0,chassis.Now_Location.y+0.2);
	if(!before){
		if(!chassis.point_set){
			  chassis.stop();
	    switch (move_flag){
	    case 0:
				  chassis.goto_point_set(&start);
	     break;
	    case 1:
				  chassis.goto_point_set(&mid);
					chassis.servo_ctrl_auto(true);
	     break;
	    case 2:
				  chassis.goto_point_set(&start);
	     break;
				case 3:
				  chassis.goto_point_set(&turn_pi);
	     break;
				case 4:
       chassis.servo_ctrl_auto(false);
				  before =true;
				  move_flag = 0;
				  chassis.stop();
      break;
      default:
					chassis.stop();
      break;
    }
			if(!before) move_flag++;
		}
		else{
			chassis.chassis_dis_ctrl();
		}
	}
}

void catch_ball_action(){
  if(!chassis.point_set){
		 chassis.stop();
	  switch (flag){
		  case 0:
				chassis.goto_point_set(&mid_point);
		  break;
		
		  case 1:
				chassis.goto_point_set(&front_area_point);
		  break;
		
		  case 2:
				chassis.goto_point_set(&ball_area_point);
		  break;
		
			 case 3:
				chassis.servo_ctrl_auto(false);
				catch_ball =false;
				catch_once =true;
				flag = 0;
				chassis.stop();
		  break;
			 
		  default:
				chassis.stop();
		  break;
		  }
		 if(catch_ball) flag++;
		}
 else{
		chassis.chassis_dis_ctrl();
	}
}

void back_action(){
	static int back_cnt=0,sign =1;
	chassis.servo_ctrl_auto(false);
	if (catch_once){
		if(sign==1){
			chassis.linear_vel_ctrl(-1);
		}else if(!chassis.point_set && sign==0){
			chassis.stop();
		}
		
		back_cnt++;
		
		if(back_cnt >= 500 && !chassis.point_set && sign!=0){
			chassis.goto_point_set(&mid_point);
			sign = 0;
		}
		
		if(chassis.point_set && back_cnt >= 510){
			chassis.chassis_dis_ctrl();
		}else if(!chassis.point_set && back_cnt >= 510){
			chassis.stop();
			sign = 1;
			back_cnt=0;
			catch_once = false;
		}
	}
}
