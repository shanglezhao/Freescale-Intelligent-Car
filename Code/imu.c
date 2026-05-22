#include "zf_common_headfile.h"
#include "define.h"
#include "math.h"
#include "imu.h"

float angle_acc = 0;
float angle_gryo = 0;
float alol_move = 0;
float acc_ratio = 4.90;      //加速度计比例
float gyro_ratio = 0.45;    //陀螺仪比例,结合示波器调参
float dt = 0.005;           //采样周期,赶紧实际情况填写
float angle_bianhua = 0;
float acc_gyro = 0;       //角速度
float set_acc_gyro = 0;
int imura_zeroBiasFlag = 0;

float z_gyro_pre =0, z_gyro_last = 0, z_gyro_now = 0, z_gyro = 0, yaw1 = 0, angle_z = 0;

arhs_source_param_t  source_data; // 原始数据
gyro_zero_param_t   Gyro_Bias;	 // 陀螺仪数据(校准使用)


#define alpha           0.3f
#define WINDOW_SIZE 10

void imu_init(void)
	{
		imu963ra_init();//初始化
		imura_zeroBias();
	}

void imura_zeroBias()               //消除零点漂移
{
//	Gyro_Bias.Xdata = imu963ra_gyro_transition(imu963ra_gyro_x);
//	Gyro_Bias.Ydata = imu963ra_gyro_transition(imu963ra_gyro_y);
	Gyro_Bias.Zdata = (int)(imu963ra_gyro_transition(imu963ra_gyro_z)/0.5)*0.5;
	acc_gyro = Gyro_Bias.Zdata;     //当前角速度
	
//	seekfree_assistant_oscilloscope_struct oscilloscope_data1;
//    oscilloscope_data1.channel_num = 2;	    // 设置为3个通道，通道数量最大为8个
//	oscilloscope_data1.data[0] = Gyro_Bias.Zdata;
//	oscilloscope_data1.data[1] = 100;
//	oscilloscope_data1.data[2] = ;
//	seekfree_assistant_oscilloscope_send(&oscilloscope_data1);
}

float angle_old=0;
float angle_err=0;

float get_angle_err(float set_angle)  //输入设定角度 获得角度差
{
   angle_old = angle_z;
   return angle_err = set_angle-angle_old;
}

void get_pose()         //
{
   angle_bianhua = 0 ;
   z_gyro_pre = z_gyro_last;
   z_gyro_last = z_gyro;
   z_gyro_now = Gyro_Bias.Zdata;             
   z_gyro = 0.3f * z_gyro_last + 0.5f * z_gyro_now + 0.2 * z_gyro_pre;//利用给角速度不同权值，减小角速度误差
   yaw1 = -z_gyro * dt;        //角度变化量
   angle_bianhua =  yaw1;
   if(fabs(yaw1) < 0.001) yaw1 = 0;//滤波
   angle_z += yaw1;    
   alol_real = angle_z ;//计算实际航向角
}

void gyro_coord()
{
	// 采集陀螺仪数据
	imu963ra_get_gyro();
	imu963ra_get_acc();
	imura_zeroBias();             //消除零点漂移
	get_pose();
}
