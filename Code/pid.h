#ifndef __pid_H
#define __pid_H

#include "zf_common_headfile.h"


typedef struct
{
  float kp;                       //比例系数Proportional
  float ki;                       //积分系数Integral
  float kd;                       //微分系数Derivative
//  float ti;                       //积分时间常数
//  float td;                       //微分时间常数
//  float period;                                       //采样周期
  float ek;                       //当前误差
  float ek1;                      //前一次误差e(k-1)
  float ek2;                      //再前一次误差e(k-2)
  float location_sum;             //累计积分位置
  float out;                                          //PID输出值
}PID_LocTypeDef;


extern PID_LocTypeDef PID_speed3;
extern PID_LocTypeDef PID_speed2;
extern PID_LocTypeDef PID_speed4;

extern PID_LocTypeDef PID_speed_set;
extern PID_LocTypeDef PID_speed_set_H;
extern PID_LocTypeDef PID_speed_set_L;
extern PID_LocTypeDef PID_cam_set;
extern PID_LocTypeDef PID_cam_set_1;
extern PID_LocTypeDef PID_cam_set_2;
extern PID_LocTypeDef PID_cam;
extern PID_LocTypeDef PID_gyro;
extern PID_LocTypeDef PID_gyro_speed;
extern PID_LocTypeDef PID_gyro_set_1;
extern PID_LocTypeDef PID_gyro_set_2;
extern PID_LocTypeDef PID_speed2;
extern PID_LocTypeDef PID_speed3;
extern PID_LocTypeDef PID_speed4;
extern PID_LocTypeDef color_x_PID;
extern PID_LocTypeDef color_h_PID;
extern PID_LocTypeDef alol_PID;
extern PID_LocTypeDef acc_gyro_PID;     //角速度PID
extern PID_LocTypeDef PID_mid;



extern float PID_location(float setvalue, float actualvalue, PID_LocTypeDef *PID);
extern float PID_increment(float setvalue, float actualvalue, PID_LocTypeDef *PID);
extern float PID_increment_gryo(float setvalue, float actualvalue, PID_LocTypeDef *PID);
extern float PID_increment_speed(float setvalue, float actualvalue, PID_LocTypeDef *PID);
float PID_increment_color(float setvalue, float actualvalue, PID_LocTypeDef *PID);

void pid_init();
void speed3_Pid_Init(PID_LocTypeDef * pid);          //速度pid参数初始化PID_LocTypeDef
void speed2_Pid_Init(PID_LocTypeDef * pid);           //速度pid参数初始化PID_LocTypeDef
void speed4_Pid_Init(PID_LocTypeDef * pid);           //速度pid参数初始化PID_LocTypeDef
void acc_gyro_pid_init(PID_LocTypeDef * pid);     //角速度PID
void mid_pid_init(PID_LocTypeDef * pid);       //角速度PID
void alol_Pid_Init(PID_LocTypeDef * pid) ; //角度pid控制舵向角稳定
void speed_Pid_ctrl();                  //速度pid控制电机速度稳定
float PID_increment_mid(float setvalue, float actualvalue, PID_LocTypeDef *PID);

void color_x_Pid_init(PID_LocTypeDef * pid);
void color_h_Pid_init(PID_LocTypeDef * pid);   
void alol_Pid_ctrl();                   //角速度PID控制
float constrain_float(float amt, float low, float high);

#endif
