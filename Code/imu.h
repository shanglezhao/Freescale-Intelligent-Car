#ifndef __imu_H
#define __imu_H

#include "zf_common_headfile.h"


typedef struct {
   float gyro_x;
   float gyro_y;
   float gyro_z;
   float acc_x;
   float acc_y;
   float acc_z;
   float mag_x;
   float mag_y;
   float mag_z;
}arhs_source_param_t;


typedef struct {                  //Ω«ÀŸ∂»X,Y,Z÷·
   float Xdata;
   float Ydata;
   float Zdata;
}gyro_zero_param_t;

extern arhs_source_param_t source_data;
extern float z_gyro_last,z_gyro_now,angle_z;
extern float angle;
extern float imu_Dat_old;
extern float imu_Dat;
extern float x_v;
extern float y_v;
extern float set_acc_gyro;
extern uint8 imu_init_flag;


void get_velocity();
void imura_zeroBias(void);
void get_pose();
void gyro_coord();
void imu_init(void);
float get_imu(float dat);
float angle_get(float angle_m, float gyro_m);
void imu_init(void);
void angle_calc();


#endif
