#include "pid_init.h"

//typedef struct
//{
//    float Kp;                  // 比例增益
//    float Ki;                  // 积分增益
//    float Kd;                  // 微分增益
//    float Integral_Separation; // 积分分离
//    float deadzone;            // 死区
//    float i_max;               // 积分限幅
//    float output_max;          // 输出限幅
//    float dt;                  // 步长


// M3508的PID初始化
pid_param_t wheel_param = {.Kp = 50, 
                          .Ki = 0.1, 
                          .Kd = 0.900, 
                          .Integral_Separation = 1700,
                          .deadzone = 50,
                          .i_max = 3000,
                          .output_max = 30000, 
                          .dt = 4};

pid_param_t position_param = {.Kp = 0.1, 
                              .Ki = 0.2, 
                              .Kd = 3.500, 
                              .Integral_Separation = 300,
                              .deadzone = 100,
                              .i_max = 20,
                              .output_max = 200, 
                              .dt = 10};

pid_func_t wheel_func= {true, true, true,true};
pid mypid_left(&wheel_param,&wheel_func);
pid mypid_right(&wheel_param,&wheel_func);
// 位置环PID初始化

pid_func_t position_pid_func = {true, true, true,true};
pid position_pid(&position_param, &position_pid_func);
