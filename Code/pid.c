#include "zf_common_headfile.h"
#include "pid.h"
#include "define.h"

#define PID_LIMIT_MIN -150      //PID输出最低值
#define PID_LIMIT_MAX 150 //PID输出最大值
#define PID_I_LIMIT_MIN -30        //角度pid
#define PID_I_LIMIT_MAX 30       //PID输出最大值
#define PID_color_LIMIT_MIN  -30   //色块位置pid
#define PID_color_LIMIT_MAX  30

float alol_set = 0;           //全向角度设定
float alol_real = 0;		//全向角度真实值
float alol_pid = 0;     //pid得到alol值

//由于全量输出，每次输出均与过去状态有关，计算时要对ek累加，计算量大
/*三个电机pid参数*/
PID_LocTypeDef PID_speed3;
PID_LocTypeDef PID_speed2;
PID_LocTypeDef PID_speed4;
PID_LocTypeDef PID_mid;
//PID_LocTypeDef PID_speed2;
//PID_LocTypeDef PID_speed3;
//PID_LocTypeDef PID_speed4;
PID_LocTypeDef acc_gyro_PID;     //角速度PID

PID_LocTypeDef alol_PID;
PID_LocTypeDef color_x_PID;
PID_LocTypeDef color_h_PID;
//PID_LocTypeDef color_h_PID;
/*三个设定值*/
PID_LocTypeDef PID_speed_set;
PID_LocTypeDef PID_speed_set_H;
PID_LocTypeDef PID_speed_set_L;
PID_LocTypeDef PID_cam;
PID_LocTypeDef PID_cam_set;
PID_LocTypeDef PID_cam_set_1;
PID_LocTypeDef PID_cam_set_2;
PID_LocTypeDef PID_gyro;
PID_LocTypeDef PID_gyro_speed;
PID_LocTypeDef PID_gyro_set_1;
PID_LocTypeDef PID_gyro_set_2;

void pid_init()
{
	speed3_Pid_Init(&PID_speed3);
	speed2_Pid_Init(&PID_speed2);
	speed4_Pid_Init(&PID_speed4);
	alol_Pid_Init(&alol_PID); 
	color_x_Pid_init(&color_x_PID);
	color_h_Pid_init(&color_h_PID);
	acc_gyro_pid_init(&acc_gyro_PID);
	mid_pid_init(&PID_mid);
}

void speed3_Pid_Init(PID_LocTypeDef * pid)           //速度pid参数初始化PID_LocTypeDef
{
	  pid->kp = 3.5;                       //比例系数Proportional
	  pid->ki = 0.01;                       //积分系数Integral
	  pid->kd = 0;                       //微分系数Derivative                                   //采样周期
	  pid->ek = 0;                       //当前误差
	  pid->ek1 = 0;                      //前一次误差e(k-1)
	  pid->ek2 = 0;                      //再前一次误差e(k-2)
	  pid->location_sum = 0;             //累计积分位置
	  pid->out = 0;                                          //PID输出值
}
void speed2_Pid_Init(PID_LocTypeDef * pid)           //速度pid参数初始化PID_LocTypeDef
{
	  pid->kp = 3.5;                       //比例系数Proportional
	  pid->ki = 0.01;                       //积分系数Integral
	  pid->kd = 0;                       //微分系数Derivative                                   //采样周期
	  pid->ek = 0;                       //当前误差
	  pid->ek1 = 0;                      //前一次误差e(k-1)
	  pid->ek2 = 0;                      //再前一次误差e(k-2)
	  pid->location_sum = 0;             //累计积分位置
	  pid->out = 0;                                          //PID输出值
}
void speed4_Pid_Init(PID_LocTypeDef * pid)           //速度pid参数初始化PID_LocTypeDef
{
	  pid->kp = 3.5;                       //比例系数Proportional
	  pid->ki = 0.01;                       //积分系数Integral
	  pid->kd = 0;                       //微分系数Derivative                                   //采样周期
	  pid->ek = 0;                       //当前误差
	  pid->ek1 = 0;                      //前一次误差e(k-1)
	  pid->ek2 = 0;                      //再前一次误差e(k-2)
	  pid->location_sum = 0;             //累计积分位置
	  pid->out = 0;                                          //PID输出值
}

void alol_Pid_Init(PID_LocTypeDef * pid)           //速度pid参数初始化PID_LocTypeDef
{
	  pid->kp = 30;                       //比例系数Proportional
	  pid->ki = 0.00;                       //积分系数Integral
	  pid->kd = 10;                       //微分系数Derivative                                     //采样周期
	  pid->ek = 0;                       //当前误差
	  pid->ek1 = 0;                      //前一次误差e(k-1)
	  pid->ek2 = 0;                      //再前一次误差e(k-2)
	  pid->location_sum = 0;             //累计积分位置
	  pid->out = 0;                                          //PID输出值
}

void color_x_Pid_init(PID_LocTypeDef * pid)              //色块位置x pid
{
	  pid->kp = 0.5;                    //比例系数Proportional
	  pid->ki = 0.005;                       //积分系数Integral
	  pid->kd = 0.75;                       //微分系数Derivative                                     //采样周期
	  pid->ek = 0;                       //当前误差
	  pid->ek1 = 0;                      //前一次误差e(k-1)
	  pid->ek2 = 0;                      //再前一次误差e(k-2)
	  pid->location_sum = 0;             //累计积分位置
	  pid->out = 0;    
}

void color_h_Pid_init(PID_LocTypeDef * pid)              //色块位置x pid
{
	  pid->kp = 1.0;                       //比例系数Proportional
	  pid->ki = 0.005;                       //积分系数Integral
	  pid->kd = 1.5;                       //微分系数Derivative                                     //采样周期
	  pid->ek = 0;                       //当前误差
	  pid->ek1 = 0;                      //前一次误差e(k-1)
	  pid->ek2 = 0;                      //再前一次误差e(k-2)
	  pid->location_sum = 0;             //累计积分位置
	  pid->out = 0;    
}

void mid_pid_init(PID_LocTypeDef * pid)        //角速度PID
{
	  pid->kp = 1.5;                       //比例系数Proportional
	  pid->ki = 0;                       //积分系数Integral
	  pid->kd = 0.15;                       //微分系数Derivative                                     //采样周期
	  pid->ek = 0;                       //当前误差
	  pid->ek1 = 0;                      //前一次误差e(k-1)
	  pid->ek2 = 0;                      //再前一次误差e(k-2)
	  pid->location_sum = 0;             //累计积分位置
	  pid->out = 0; 
}

void acc_gyro_pid_init(PID_LocTypeDef * pid)        //角速度PID
{
	  pid->kp = 0.20;                       //比例系数Proportional
	  pid->ki = 0;                       //积分系数Integral
	  pid->kd = 0.15;                       //微分系数Derivative                                     //采样周期
	  pid->ek = 0;                       //当前误差
	  pid->ek1 = 0;                      //前一次误差e(k-1)
	  pid->ek2 = 0;                      //再前一次误差e(k-2)
	  pid->location_sum = 0;             //累计积分位置
	  pid->out = 0; 
}

//增量式PID
//pidout+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
//setvalue : 设置值（期望值）
//actualvalue: 实际值
float e_i_real = 0;
float e_i_sped = 0;
float PID_increment_speed(float setvalue, float actualvalue, PID_LocTypeDef *PID)
{
    PID->ek =setvalue-actualvalue;
    e_i_sped = PID->ki*PID->ek;
    PID->out += PID->kp*(PID->ek-PID->ek1) + e_i_sped + PID->kd*(PID->ek-2*PID->ek1+PID->ek2) ;
	  PID->ek2 = PID->ek1;
	  PID->ek1 = PID->ek;
    return PID->out;
}


float PID_increment_color(float setvalue, float actualvalue, PID_LocTypeDef *PID)
{
	
    PID->ek =setvalue-actualvalue;	
	if(fabs(PID->ek)>5)
    PID->out += PID->kp*(PID->ek-PID->ek1)+PID->ki*PID->ek+PID->kd*(PID->ek-2*PID->ek1+PID->ek2);

    PID->ek2 = PID->ek1;

    PID->ek1 = PID->ek;
	
    return PID->out;
}

float PID_increment_gryo(float setvalue, float actualvalue, PID_LocTypeDef *PID)
{
	
    PID->ek =setvalue-actualvalue;
//	if(fabs(PID->ek)<3)
//	alol_PID.kp = 0.25;
//	else
//	alol_PID.kp = 1;
    PID->out += PID->kp*(PID->ek-PID->ek1)+PID->ki*PID->ek+PID->kd*(PID->ek-2*PID->ek1+PID->ek2);

    PID->ek2 = PID->ek1;

    PID->ek1 = PID->ek;

//    if(PID->out<PID_I_LIMIT_MIN)  PID->out=PID_I_LIMIT_MIN;

//    if(PID->out>PID_I_LIMIT_MAX)  PID->out=PID_I_LIMIT_MAX;//限幅

    return PID->out;
}

float PID_increment_mid(float setvalue, float actualvalue, PID_LocTypeDef *PID)
{
	
    PID->ek =setvalue-actualvalue;
//	if(fabs(PID->ek)<3)
//	alol_PID.kp = 0.25;
//	else
//	alol_PID.kp = 1;
    PID->out = PID->kp*(PID->ek-PID->ek1)+PID->ki*PID->ek+PID->kd*(PID->ek-2*PID->ek1+PID->ek2);

    PID->ek2 = PID->ek1;

    PID->ek1 = PID->ek;
    return PID->out;
}

//位置式PID
//pwm=Kp*e(k)+Ki*∑e(k)+Kd[e（k）-e(k-1)]
//setvalue : 设置值（期望值）
//actualvalue: 实际值
float PID_location(float setvalue, float actualvalue, PID_LocTypeDef *PID)
{
    PID->ek =setvalue-actualvalue;
    PID->location_sum += PID->ek;                         //计算累计误差值
//    if((PID->ki!=0)&&(PID->location_sum>(PID_LIMIT_MAX/PID->ki))) PID->location_sum=PID_LIMIT_MAX/PID->ki;
//    if((PID->ki!=0)&&(PID->location_sum<(PID_LIMIT_MIN/PID->ki))) PID->location_sum=PID_LIMIT_MIN/PID->ki;//积分限幅

    PID->out=PID->kp*PID->ek+(PID->ki*PID->location_sum)+PID->kd*(PID->ek-PID->ek1);
    PID->ek1 = PID->ek;

    return PID->out;
}