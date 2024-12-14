#include "Start.h"
#define VOFA_DEBUG

M310 M_Left(&htim1,&htim4,
            TIM_CHANNEL_1,TIM_CHANNEL_2,
            TIM_CHANNEL_1,TIM_CHANNEL_2,
            &mypid_left);
M310 M_Right(&htim9,&htim3,
            TIM_CHANNEL_1,TIM_CHANNEL_2,
            TIM_CHANNEL_1,TIM_CHANNEL_2,
            &mypid_left);
GYRO GYRO1(&huart5);

/* 速度映射 */
uint16_t Spe_map = 50;
uint16_t W_map   = 30;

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

static void VOFA_establish_channels()
{	

		vofa_debug.SendFloat(M_Left.M310_info.current_speed);
	  vofa_debug.SendFloat(M_Left.M310_info.target_speed);
	/* 需要保证这一个函数在最后才被调用 */
	vofa_debug.VOFA_SendEND();
}

#endif

extern "C" void before_Start_tasks(void)
{
	M_Left.M_Init();
	M_Right.M_Init();
	GYR_Init();
  /* 初始化can邮箱 */

	/* 初始化各个电机的PID参数 */
	//芜湖 已简化
	
	/* 开启串口中断 */
	
	GYRO1.startUartReceiveIT();
	
#ifdef VOFA_DEBUG
	vofa_debug.startUartReceiveIT();
	vofa_debug.rxData_.RxFloat_buf[1] = 18.175;
	vofa_debug.rxData_.RxFloat_buf[2] = 1;
	vofa_debug.rxData_.RxFloat_buf[3] = 0.900;
	vofa_debug.rxData_.RxFloat_buf[4] = 30;
	vofa_debug.rxData_.RxFloat_buf[5] = 1700; 
#endif
	
}

extern "C" void Start_tasks(void)
{
#ifdef VOFA_DEBUG
  VOFA_set_pid(&M_Left);
#endif
//		M_Left.SetSpeed(-2000);
//    M_Right.SetSpeed(1000);
	    GYRO1.Get_Data();
	
//	if(DetectBtn1.chasis_control_Mode == robot_ctrl)
//		{
//			chasis1.robot_cal(xbox1.joy.normalizedLX * Spe_map,
//	                      xbox1.joy.normalizedLY * Spe_map,
//	                      xbox1.joy.normalizedRX * W_map);
//		}
//		else if(DetectBtn1.chasis_control_Mode == world_ctrl)
//		{
//			chasis1.world_cal(xbox1.joy.normalizedLX * Spe_map,
//	                      xbox1.joy.normalizedLY * Spe_map,
//	                      xbox1.joy.normalizedRX * W_map,
//									      action1.GetDeltaData()->D_zAngle);
//		}
//		else if(DetectBtn1.chasis_control_Mode == auto_ctrl)
//		{
//			point_track1.SetTargetPoint(1000,1000);  //设置目标点位置
//			//使用斜边模长求出斜边方向的目标速度
//   		point_track1.point_track_(&action1);
//			float target_speed_result = position_pid.caculate(point_track1.point_track_info.distan_error,0); 
//   
//      //将斜边方向的目标速度乘以夹角求出x方向的目标速度;
//	    point_track1.target_speed.target_speed_x = target_speed_result * \
//			                                           cos(point_track1.point_track_info.alfa);         
//      point_track1.target_speed.target_speed_y = target_speed_result * \
//			                                           sin(point_track1.point_track_info.alfa);
//	    //将速度交给运动解算
//	    chasis1.world_cal(point_track1.target_speed.target_speed_x,
//                        point_track1.target_speed.target_speed_y,
//                        0,
//	    					        action1.GetDeltaData()->D_zAngle);
//		}
//		
//	front_3508.set_current(mypid_front.caculate(front_3508.Set_Point(chasis1.front_wheel_spe),front_3508.rxdata.RPM));
//  left_3508.set_current(mypid_left.caculate(left_3508.Set_Point(chasis1.left_wheel_spe),left_3508.rxdata.RPM));
//	right_3508.set_current(mypid_right.caculate(right_3508.Set_Point(chasis1.right_wheel_spe),right_3508.rxdata.RPM));

//	/* 需要保证这一个函数在所有电机计算完PID之后才被调用 */
//	M3508::Send_Motor_data(&hcan1,0x200);

#ifdef VOFA_DEBUG
  VOFA_establish_channels();
#endif


}


///* 按键判断任务，每3ms判断一次 判断速度高于回传速度（回传是130Hz左右)*/
//extern "C" void xbox_detectbtn_tasks(void)
//{
//	/* 在非急停的状态下检查是否加速减速 */
//	if(DetectBtn1.detectButtonEdge(&DetectBtn1.x_r_btn) && \
//		 Spe_map >= 100 && DetectBtn1.Stop_Flag == Move)
//	{
//    Spe_map -= 50;
//	}
//	if(DetectBtn1.detectButtonEdge(&DetectBtn1.b_r_btn) && \
//		Spe_map <= 200 && DetectBtn1.Stop_Flag == Move)
//	{
//	  Spe_map += 50;
//	}
//	
//	/* 检查是否急停 */
//	if(DetectBtn1.detectButtonEdge(&DetectBtn1.RB_r_btn) && \
//		DetectBtn1.Stop_Flag == Move)
//	{//只有在运动状态按下才有效，避免和长按的冲突
//		DetectBtn1.Stop_Flag = Stop;
//		Spe_map = 0;
//		W_map   = 0;
//	}
//	//长按两秒解锁并恢复初始速度
//	if( DetectBtn1.detectButtonPress(&DetectBtn1.RB_press_btn,2000) )
//	{
//		Spe_map = 50;
//		W_map   = 30;
//		DetectBtn1.Stop_Flag = Move;
//	}
//	
//	/* 检查是否更新原点 */
//	if(DetectBtn1.detectButtonEdge(&DetectBtn1.xbox_r_btn))
//	{
//		action1.delta_posture.record_angle = action1.getdata()->zAngle;
//		action1.delta_posture.record_x     = action1.getdata()->xPos;
//		action1.delta_posture.record_y     = action1.getdata()->yPos;
//	}
//	
//	/* 检查是否切换底盘控制模式 */
//	switch ( DetectBtn1.detectButtonEdge(&DetectBtn1.Select_r_btn,2) )
//	{
//		case robot_ctrl:
//			DetectBtn1.chasis_control_Mode = robot_ctrl;
//		break;
//		case world_ctrl:
//			DetectBtn1.chasis_control_Mode = world_ctrl;
//		break;
//		case auto_ctrl:
//			DetectBtn1.chasis_control_Mode = auto_ctrl;
//		break;
//	}
////	if(DetectBtn1.detectButtonEdge(&DetectBtn1.Select_r_btn),2)
////	{
//// 		if(DetectBtn1.chasis_control_Mode == robot_ctrl)
////		{
////			DetectBtn1.chasis_control_Mode = world_ctrl;
////		}
////		else if(DetectBtn1.chasis_control_Mode == robot_ctrl
////		{
////			DetectBtn1.chasis_control_Mode = robot_ctrl;
////		}
////	}
//  
//	
//	/* 当30ms没有接收到M3508返回的信息，视为掉线，防止留在缓冲数组的数据经ki不断累加
//	进而导致重新给电机上电时，疯狂旋转	*/
//	M3508::stop_flag ++;
//	if(M3508::stop_flag >= 5)
//	{
//		M3508::stop_flag = 10;
//		front_3508.rxdata.RPM = 0;
//		left_3508.rxdata.RPM = 0;
//		right_3508.rxdata.RPM = 0;
//	} 
//}   



//extern "C" void point_track_tasks(void)
//{
//	 
////   point_track1.SetTargetPoint(1000,1000);  //设置目标点位置
////   //使用斜边模长求出斜边方向的目标速度
////  point_track1.point_track_(&action1);
////	float target_speed_result = position_pid.caculate(point_track1.point_track_info.distan_error,0); 
////   
////   //将斜边方向的目标速度乘以夹角求出x方向的目标速度;
////	point_track1.target_speed.target_speed_x = target_speed_result * cos(point_track1.point_track_info.alfa);         
////  point_track1.target_speed.target_speed_y = target_speed_result * sin(point_track1.point_track_info.alfa);
////	
////	//将速度交给运动解算
////	chasis1.world_cal(point_track1.target_speed.target_speed_x,
////                    point_track1.target_speed.target_speed_y,
////                    0,
////						        action1.GetDeltaData()->D_zAngle);
////   
////   front_3508.set_current (mypid_front.caculate(front_3508.Set_Point(chasis1.front_wheel_spe),front_3508.rxdata.RPM));
////   left_3508.set_current  (mypid_left.caculate(left_3508.Set_Point(chasis1.left_wheel_spe),left_3508.rxdata.RPM));
////	 right_3508.set_current (mypid_right.caculate(right_3508.Set_Point(chasis1.right_wheel_spe),right_3508.rxdata.RPM));

////	/* 需要保证这一个函数在所有电机计算完PID之后才被调用 */
////	M3508::Send_Motor_data(&hcan1,0x200);
//}