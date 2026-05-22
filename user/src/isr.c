/*********************************************************************************************************************
* RT1064DVL6A Opensourec Library 即（RT1064DVL6A 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
* 
* 本文件是 RT1064DVL6A 开源库的一部分
* 
* RT1064DVL6A 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
* 
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
* 
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
* 
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
* 
* 文件名称          isr
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          IAR 8.32.4 or MDK 5.33
* 适用平台          RT1064DVL6A
* 店铺链接          https://seekfree.taobao.com/
* 
* 修改记录
* 日期              作者                备注
* 2022-09-21        SeekFree            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "isr.h"
#include "encoder.h"
#include "pid.h"
#include "define.h"
#include "imu.h"
#include "Vehicle_Move.h"
#include <stdio.h>

#define  z   5
#define xunji  0
#define find   1//发现色块，开始定位
#define dinwei 2// 定位成功，开始分类识别
#define classify 3 //分类识别成功
#define move   4//开始移动到色块附近某一角度
#define turn   5//移动完成，开始推箱子
#define push   6//移动完成，开始推箱子
#define back   7//推箱子完成返回赛道

int Mode= 3;//选择模式
int run_flag = 1;
float pid_speed3 = 0;//pid传出速度
float pid_speed2 = 0;//pid传出速度
float pid_speed4 = 0;//pid传出速度
float  pid_acc_gyro = 0; //角速度PID
float pid_mid = 0;

/*串级PID分时*/
int cnt1 = 0;
int cnt2 = 0;
int cnt3 = 0;
int cnt = 0;

float distance = 0;//距离
float Side_length = 80;
float color_x_pid = 0;     
float color_h_pid = 0;  
float err_x = 0;
float err_h = 0;

int alol_state = 0;      //角度状态
int state;               //车子状态

float acc_gyro_set = 0; //角速度设定值
float acc_gyro_real = 0;//角速度实际值

float set_speed2 = 0 ;//内环速度设定速度
float set_speed3 = 0 ;
float set_speed4 = 0 ;
int flag = 0 ;

void pwm_dir_set(pwm_channel_enum pwm_pin, int32 duty ,gpio_pin_enum dir_pin);
void Move();
void alol_pid_move();
void color_x_move();
void err_pid_move();

void CSI_IRQHandler(void)
{
    CSI_DriverIRQHandler();     // 调用SDK自带的中断函数 这个函数最后会调用我们设置的回调函数
    __DSB();                    // 数据同步隔离
}

void PIT_IRQHandler(void)
{
    if(pit_flag_get(PIT_CH0))
    {
	if(Color_Flag ==0)
	{
	Color_X = 160;
	Color_Y = 130;
	}
	if(Color_X<100 || Color_X>200 )
	Color_X = 160;	
	if(Color_Y<70 || Color_Y>170 )
	Color_Y = 130;	
	gyro_coord();
	encoder_handler ();//编码器速度处理	
	cnt1++;
	cnt2++;
	cnt3++;	
	cnt++ ;
//	state = find;
	switch(state)
    {
		case xunji:
		{
			set_speed2 = start_speed2+1.2*pid_mid;
			set_speed3 = start_speed3+1.2*pid_mid;
			set_speed4 = start_speed4-0.5*pid_mid;
			if(Color_Flag == 1 && Color_Y>110&& Color_Y!=130  )
			{
				state = find;
				alol_set = alol_real ;
			}
		}
		break;

		case find:
			{
			set_speed2 = 1*pid_acc_gyro+0.7*color_x_pid-0.7*color_h_pid;
			set_speed3 = 1*pid_acc_gyro+0.7*color_x_pid+0.7*color_h_pid;
			set_speed4 = 0.5*pid_acc_gyro-1.4*color_x_pid;
			if(fabs(160-Color_X)<6&&fabs(160-Color_X)>1 &&fabs(130-Color_Y)<6 &&fabs(130-Color_Y)>1)                //色块定位到大概位置，定位成功
			{
				state = dinwei;
			}
			}
		break;   															//发现色块，开始定位

		case dinwei:{
			set_speed2 = 0;
			set_speed3 = 0;
			set_speed4 = 0;
			run_flag = 0 ;
			state = classify;                                        //定位成功，开始分类
		}
		break; 
																	// 定位成功，开始分类识别
		case classify:{                                             //分类成功，选择推箱子方向
			if(1)
			{
				alol_state = 1;
				alol_set = alol_real ;              // 分类完成后将小车当前角度设置为设定角度
				alol_move = -75;                       //设定全向移动角度，从左侧推
				
			}
			else 
			{
				alol_state = 2;
				alol_move = 45;                                     //设定全向移动角度，从右侧推
			}
			
			if(alol_state!=0)
			{
			state =	move;
			run_flag = 1 ;
			}
		}
		break; 
																	//分类识别成功
			
		case move:
		{
			if(alol_state == 1)                     //移向左侧
			{
			set_speed2 = 1*pid_acc_gyro+start_speed2;
			set_speed3 = 1*pid_acc_gyro+start_speed3;
			set_speed4 = 0.2*pid_acc_gyro+start_speed4;

			distance += 130*0.05;
				if(distance > 900 )
				{				
				state = turn;
				distance = 0 ;
				alol_move = 0;                                     //设定全向移动角度,水平向右推
				alol_set = alol_real+90;
				}	
			}
			else if(alol_state == 2)                     //移向右侧
			{

			}
		}break;
		case turn:
		{
			if(alol_state == 1)                     //移向左侧
			{

				if(fabs(alol_real-alol_set)>2&& flag == 0)
				{
				set_speed2 = 1*pid_acc_gyro;
				set_speed3 = 1*pid_acc_gyro;
				set_speed4 = 1*pid_acc_gyro;
				}
			
				if(fabs(alol_real-alol_set)<2)
				{
				flag = 1;
				}
				if(flag)                //第二次色块定位
				{		
				set_speed2 = 1*pid_acc_gyro+0.7*color_x_pid;
				set_speed3 = 1*pid_acc_gyro+0.7*color_x_pid;
				set_speed4 = 0.5*pid_acc_gyro-1.4*color_x_pid;
				if(fabs(160-Color_X)>1&&fabs(160-Color_X)<8)                
				{
					state = push;
					alol_move = 0 ;
					flag = 0 ;	
				}
				}
			}
			else if(alol_state == 2)                     //移向右侧
			{

			}
		break; 
		}
																	//开始移动到色块附近某一角度
		case push:{
//			set_speed2 = 0;
//			set_speed3 = 0;
//			set_speed4 = 0;
			if(alol_state == 1)                     //移向左侧
			{
			set_speed2 = 1*pid_acc_gyro+start_speed2;
			set_speed3 = 1*pid_acc_gyro+start_speed3;
			set_speed4 = 0.5*pid_acc_gyro+start_speed4;
			distance += fabs(130)*0.05;
			if(distance > 1500)
				{ 	
				state = back;
				alol_move = -45;                                     //设定全向移动角度,返回赛道
				distance = 0 ;
				alol_set = alol_real-90 ;
				}
			}
			else if(alol_state == 2)                     //移向右侧
			{

			}
		}
		break;   
																//移动完成，开始推箱子
		case back:{
			if(alol_state == 1)                     //移向左侧,返回赛道
			{
				if(fabs(alol_real-alol_set)>2&& flag == 0)   //车子恢复色块识别前姿态角
				{
				set_speed2 = 1*pid_acc_gyro;
				set_speed3 = 1*pid_acc_gyro;
				set_speed4 = 1*pid_acc_gyro;
				}
			
				if(fabs(alol_real-alol_set)<3)    
				{
				flag = 1;
				}
			if(flag)                         //车子全向移动回赛道
			{
			set_speed2 = 1*pid_acc_gyro+start_speed2;
			set_speed3 = 1*pid_acc_gyro+start_speed3;
			set_speed4 = 0.5*pid_acc_gyro+start_speed4;
			distance += fabs(130)*0.05;
			if(distance > 300)
				{ 
				state = xunji;
				distance = 0 ;
				alol_move = 0 ;
				}
			}
			}
		}
		break; 
		default:break;  
	}
//	    if(cnt == 400)
//		{
//		alol_set += 90;
//		cnt = 0 ;
//		}
//		set_speed2 = 1*pid_acc_gyro+start_speed2;
//		set_speed3 = 1*pid_acc_gyro+start_speed3;
//		set_speed4 = 0.5*pid_acc_gyro+start_speed4;
//		set_speed2 = 1*pid_acc_gyro;
//		set_speed3 = 1*pid_acc_gyro;
//		set_speed4 = 0.5*pid_acc_gyro;
//		distance += fabs(130)*0.05;
//		if(distance > 1000)
//		{ 
//			alol_set += 90;
//			distance = 0;
//		} 
//                                                        //推箱子完成返回赛道
	if(cnt1 ==1)  //内环
	{
		 pid_speed3 = PID_increment_speed(set_speed3,real_speed3,&PID_speed3);
		 pid_speed2 = PID_increment_speed(set_speed2,real_speed2,&PID_speed2);
		 pid_speed4 = PID_increment_speed(set_speed4,real_speed4,&PID_speed4);
		 pid_speed2 = func_limit_ab(pid_speed2,-110,110);
		 pid_speed3 = func_limit_ab(pid_speed3,-110,110);
		 pid_speed4 = func_limit_ab(pid_speed4,-110,110);

		 duty2 = pid_speed2;
		 duty3 = pid_speed3;
		 duty4 = pid_speed4;

		 Move();
		 cnt1=0;
	}

	if(cnt2 == 3)  //中环
	{
		/*巡线*/
//		if(state == xunji)
//		{
		pid_mid = PID_increment_speed(err,0,&PID_mid);
		pid_mid = func_limit_ab(pid_mid,-40,40);

		
		acc_gyro_real = acc_gyro+alol_pid;
		pid_acc_gyro = -PID_increment_speed(0,acc_gyro_real, &acc_gyro_PID);
		pid_acc_gyro = func_limit_ab(pid_acc_gyro,-120,120);
		
		cnt2 =0;
	}
	
		if(cnt3 == 6)  //外环
	{
		    
//		if(state == move || state == push || state == back)
//		{
		alol_pid  = PID_increment_gryo(alol_set,alol_real,&alol_PID);
		alol_pid =  func_limit_ab(alol_pid,-600,600);
		if(fabs(alol_set-alol_real)<0.5)
		alol_pid = 0;
//		}

//		if(state == find)
//		{
		if(fabs(160-Color_X)>5)
		color_x_pid = PID_increment_color(0,160-Color_X,&color_x_PID);//色块水平位置PID
		else color_x_pid = 0;

		if(fabs(130-Color_Y)>5)
		color_h_pid = -PID_increment_color(0,130-Color_Y,&color_h_PID);//色块水平位置PID
		else color_h_pid = 0;
		
		color_x_pid =  func_limit_ab(color_x_pid,-120,120);
		color_h_pid =  func_limit_ab(color_h_pid,-70,70);
//		}
			
		cnt3 =3;
	}
	

	

//	/*duty2>0正转，duty3>0正转*/
//    if( Mode ==1)        //速度环
//	{        
//		pid_speed3 = PID_increment_speed(set_speed3+1.0*err,real_speed3,&PID_speed3);
//		pid_speed2 = PID_increment_speed(set_speed2+1.0*err,real_speed2,&PID_speed2);
//		pid_speed4 = PID_increment_speed(set_speed4+2.5*err,real_speed4,&PID_speed4);
//		pid_speed2 = func_limit_ab(pid_speed2,-100,100);
//		pid_speed3 = func_limit_ab(pid_speed3,-100,100);
//		pid_speed4 = func_limit_ab(pid_speed4,-100,100);
//		duty2 = pid_speed2;
//		duty3 = pid_speed3;
//		duty4 = pid_speed4;
////		duty2 = -20;
////		duty3 = 20;
////		duty4 = 0;
//		Move();
//	}

//	if( Mode ==6)        //色块识别定位
//	{   
//		if(Color_Flag == 1)		
//		{
//			alol_state++;
//			if(alol_state == 1)        //将第一次检测到色块角度作为目标舵向角
//			alol_set = alol_real;
//			run_flag = 1 ;
//			duty2 = 0.8*alol_pid+color_x_pid+z;			
//			duty3 =0.8*alol_pid+color_x_pid+z;
//			duty4 =0.8*alol_pid-color_x_pid+z;	
////			duty2 = color_x_pid+z;
////			duty3 =color_x_pid+z;
////			duty4 =-color_x_pid+z;	
//			Move();
//		}
//		else
//		{
//	      alol_state = 0;
//		  run_flag = 0 ;
//		}	
//	if(Color_Flag == 0)
//			Mode = 2;
//	}
//	if( Mode ==7)        //赛到循迹
//	{
//		pid_speed3 = PID_increment_speed(set_speed3,real_speed3,&PID_speed3);
//		pid_speed2 = PID_increment_speed(set_speed2,real_speed2,&PID_speed2);
//		pid_speed4 = PID_increment_speed(set_speed4,real_speed4,&PID_speed4);
//		pid_speed2 = func_limit_ab(pid_speed2,-90,90);
//		pid_speed3 = func_limit_ab(pid_speed3,-90,90);
//		pid_speed4 = func_limit_ab(pid_speed4,-90,90);
//		
//		duty2 = pid_speed2 +1.80*err +z;
//		duty3 = pid_speed3 +1.80*err +z;
//		duty4 = pid_speed4 -3*err +z;
//		Move();
//	}

//	seekfree_assistant_oscilloscope_struct oscilloscope_data1;
//    oscilloscope_data1.channel_num = 3;	    // 设置为3个通道，通道数量最大为8个
//	oscilloscope_data1.data[0] = alol_real;
//	oscilloscope_data1.data[1] =  alol_set;
//	oscilloscope_data1.data[2] =  alol_pid;
//	seekfree_assistant_oscilloscope_send(&oscilloscope_data1);
					/*示波器观察速度，单位cm/s*/
//		seekfree_assistant_oscilloscope_struct oscilloscope_data1;
//		oscilloscope_data1.channel_num = 2;	    // 设置为3个通道，通道数量最大为8个
////		oscilloscope_data1.data[0] = duty2;
////		oscilloscope_data1.data[1] = duty3;
////		oscilloscope_data1.data[2] = duty4;
//		oscilloscope_data1.data[0] = alol_set;
//		oscilloscope_data1.data[1] = alol_real;
////		oscilloscope_data1.data[2] = alol_pid;
////		oscilloscope_data1.data[0] = real_speed2;
////		oscilloscope_data1.data[1] = real_speed3;
////		oscilloscope_data1.data[2] = real_speed4;
////		oscilloscope_data1.data[3] = duty2;
////		oscilloscope_data1.data[4] = duty3;
////	    oscilloscope_data1.data[5] = duty4;
////	    oscilloscope_data1.data[6] = set_speed4;
//		seekfree_assistant_oscilloscope_send(&oscilloscope_data1);
	
        pit_flag_clear(PIT_CH0);
    }
	
	
    if(pit_flag_get(PIT_CH1))
    {
//		encoder_handler ();//编码器速度处理
        pit_flag_clear(PIT_CH1);
    }
    
    if(pit_flag_get(PIT_CH2))
    {
	 
//	alol_pid  = PID_increment_gryo(alol_set,alol_real,&alol_PID);
//	if(Color_Flag==1&&Color_X>10&&Color_X<310&&Color_H>10&&Color_H<230)
//	 {
//	 color_x_pid = PID_increment_color(160,Color_X,&alol_PID);//色块水平位置PID
//	 color_h_pid = PID_increment_color(0,Color_H-85,&alol_PID);//色块竖直位置PID
//	 }
		
//	 if(Color_Flag==1&&Color_X>10&&Color_X<310&&Color_H>10&&Color_H<230)
//	 {
//	 color_x_pid = PID_increment_color(160,Color_X,&alol_PID);//色块水平位置PID
//	 color_h_pid = PID_increment_color(0,Color_H-85,&alol_PID);//色块竖直位置PID
//	 }
	 
        pit_flag_clear(PIT_CH2);
    }
    
    if(pit_flag_get(PIT_CH3))
    {
        pit_flag_clear(PIT_CH3);
    }

    __DSB();
}

void LPUART1_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART1))
    {
        // 接收中断
    #if DEBUG_UART_USE_INTERRUPT                        // 如果开启 debug 串口中断
        debug_interrupr_handler();                      // 调用 debug 串口接收处理函数 数据会被 debug 环形缓冲区读取
    #endif                                              // 如果修改了 DEBUG_UART_INDEX 那这段代码需要放到对应的串口中断去
        
    }
        
    LPUART_ClearStatusFlags(LPUART1, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART2_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART2))
    {
        // 接收中断
        
    }
        
    LPUART_ClearStatusFlags(LPUART2, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART3_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART3))
    {
        // 接收中断
        
    }
        
    LPUART_ClearStatusFlags(LPUART3, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART4_IRQHandler(void) //与MCX通信串口
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART4))
    {
		extern void uart_rx_interrupt_handler();
        uart_rx_interrupt_handler();
    }
        
    LPUART_ClearStatusFlags(LPUART4, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART5_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART5))
    {
        // 接收中断
        if(NULL != camera_uart_handler)
        {
            camera_uart_handler();
        }
    }
        
    LPUART_ClearStatusFlags(LPUART5, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART6_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART6))
    {
        // 接收中断
        
    }
        
    LPUART_ClearStatusFlags(LPUART6, kLPUART_RxOverrunFlag);    // 不允许删除
}


void LPUART8_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART8))
    {
        // 接收中断
        if(NULL != wireless_module_uart_handler)
        {
            wireless_module_uart_handler();
        }
        
    }
        
    LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag);    // 不允许删除
}


void GPIO1_Combined_0_15_IRQHandler(void)
{
    if(exti_flag_get(B0))
    {
        exti_flag_clear(B0);// 清除中断标志位
    }
    
}


void GPIO1_Combined_16_31_IRQHandler(void)
{
    if(exti_flag_get(B16))
    {
        exti_flag_clear(B16); // 清除中断标志位
    }

    
}

void GPIO2_Combined_0_15_IRQHandler(void)
{
    // 勿删除此IF语句
    if(NULL != flexio_camera_vsync_handler)
    {
        flexio_camera_vsync_handler();
    }
    
    
    if(exti_flag_get(C0))
    {
        exti_flag_clear(C0);// 清除中断标志位
    }

}


void GPIO2_Combined_16_31_IRQHandler(void)
{
    // -----------------* ToF INT 更新中断 预置中断处理函数 *-----------------
    tof_module_exti_handler();
    // -----------------* ToF INT 更新中断 预置中断处理函数 *-----------------
    
    if(exti_flag_get(C16))
    {
        exti_flag_clear(C16); // 清除中断标志位
    }
    
    
}




void GPIO3_Combined_0_15_IRQHandler(void)
{

    if(exti_flag_get(D4))
    {
        exti_flag_clear(D4);// 清除中断标志位
    }
}


void speed_pid_move()
{
	alol_pid  = PID_increment_gryo(alol_set,alol_real,&alol_PID);
	duty2 =alol_pid+z;
	duty3 =alol_pid+z;
	duty4 =alol_pid+z;
	Move();
}

void alol_pid_move()
{
	alol_pid  = PID_increment_gryo(alol_set,alol_real,&alol_PID);
	duty2 =alol_pid+z;
	duty3 =alol_pid+z;
	duty4 =alol_pid+z;
	Move();
}
	

void color_x_move()
{
	color_x_pid = PID_increment_color(0,160-Color_X,&alol_PID);//色块水平位置PID
	duty2 =color_x_pid+z;
	duty3 =color_x_pid+z;
	duty4 =-color_x_pid+z;
	Move();
}


void err_pid_move()
{
	color_x_pid = PID_increment_color(0,160-Color_X,&alol_PID);//色块水平位置PID
	duty2 =0.8*err;
	duty3 =0.8*err;
	duty4 =-0.8*err;
	Move();
}

/*
中断函数名称，用于设置对应功能的中断函数
Sample usage:当前启用了周期定时器中断
void PIT_IRQHandler(void)
{
    //务必清除标志位
    __DSB();
}
记得进入中断后清除标志位
CTI0_ERROR_IRQHandler
CTI1_ERROR_IRQHandler
CORE_IRQHandler
FLEXRAM_IRQHandler
KPP_IRQHandler
TSC_DIG_IRQHandler
GPR_IRQ_IRQHandler
LCDIF_IRQHandler
CSI_IRQHandler
PXP_IRQHandler
WDOG2_IRQHandler
SNVS_HP_WRAPPER_IRQHandler
SNVS_HP_WRAPPER_TZ_IRQHandler
SNVS_LP_WRAPPER_IRQHandler
CSU_IRQHandler
DCP_IRQHandler
DCP_VMI_IRQHandler
Reserved68_IRQHandler
TRNG_IRQHandler
SJC_IRQHandler
BEE_IRQHandler
PMU_EVENT_IRQHandler
Reserved78_IRQHandler
TEMP_LOW_HIGH_IRQHandler
TEMP_PANIC_IRQHandler
USB_PHY1_IRQHandler
USB_PHY2_IRQHandler
ADC1_IRQHandler
ADC2_IRQHandler
DCDC_IRQHandler
Reserved86_IRQHandler
Reserved87_IRQHandler
GPIO1_INT0_IRQHandler
GPIO1_INT1_IRQHandler
GPIO1_INT2_IRQHandler
GPIO1_INT3_IRQHandler
GPIO1_INT4_IRQHandler
GPIO1_INT5_IRQHandler
GPIO1_INT6_IRQHandler
GPIO1_INT7_IRQHandler
GPIO1_Combined_0_15_IRQHandler
GPIO1_Combined_16_31_IRQHandler
GPIO2_Combined_0_15_IRQHandler
GPIO2_Combined_16_31_IRQHandler
GPIO3_Combined_0_15_IRQHandler
GPIO3_Combined_16_31_IRQHandler
GPIO4_Combined_0_15_IRQHandler
GPIO4_Combined_16_31_IRQHandler
GPIO5_Combined_0_15_IRQHandler
GPIO5_Combined_16_31_IRQHandler
WDOG1_IRQHandler
RTWDOG_IRQHandler
EWM_IRQHandler
CCM_1_IRQHandler
CCM_2_IRQHandler
GPC_IRQHandler
SRC_IRQHandler
Reserved115_IRQHandler
GPT1_IRQHandler
GPT2_IRQHandler
PWM1_0_IRQHandler
PWM1_1_IRQHandler
PWM1_2_IRQHandler
PWM1_3_IRQHandler
PWM1_FAULT_IRQHandler
SEMC_IRQHandler
USB_OTG2_IRQHandler
USB_OTG1_IRQHandler
XBAR1_IRQ_0_1_IRQHandler
XBAR1_IRQ_2_3_IRQHandler
ADC_ETC_IRQ0_IRQHandler
ADC_ETC_IRQ1_IRQHandler
ADC_ETC_IRQ2_IRQHandler
ADC_ETC_ERROR_IRQ_IRQHandler
PIT_IRQHandler
ACMP1_IRQHandler
ACMP2_IRQHandler
ACMP3_IRQHandler
ACMP4_IRQHandler
Reserved143_IRQHandler
Reserved144_IRQHandler
ENC1_IRQHandler
ENC2_IRQHandler
ENC3_IRQHandler
ENC4_IRQHandler
TMR1_IRQHandler
TMR2_IRQHandler
TMR3_IRQHandler
TMR4_IRQHandler
PWM2_0_IRQHandler
PWM2_1_IRQHandler
PWM2_2_IRQHandler
PWM2_3_IRQHandler
PWM2_FAULT_IRQHandler
PWM3_0_IRQHandler
PWM3_1_IRQHandler
PWM3_2_IRQHandler
PWM3_3_IRQHandler
PWM3_FAULT_IRQHandler
PWM4_0_IRQHandler
PWM4_1_IRQHandler
PWM4_2_IRQHandler
PWM4_3_IRQHandler
PWM4_FAULT_IRQHandler
Reserved171_IRQHandler
GPIO6_7_8_9_IRQHandler*/







































void pwm_dir_set(pwm_channel_enum pwm_pin, int32 duty ,gpio_pin_enum dir_pin)
{
	 if(duty>=0)           //前进
    {
        gpio_set_level(dir_pin, 0);
        pwm_set_duty(pwm_pin,duty);
    }
    else                        //后退
    {
        gpio_set_level(dir_pin, 1);
        pwm_set_duty(pwm_pin,-duty);
    }
}

void Move()
{
//	    ips200_draw_line(0,190, 240-1,190, RGB565_BLACK);
//		ips200_show_string(0,192,"Run:");
//		ips200_show_int(80,192,run_flag,3);
//		ips200_show_string(110,192,"duty");
//		ips200_show_int(180,192,duty2,3);
	if(run_flag==0)
	{
		pwm_dir_set(PWM2,0 ,DIR2);
		pwm_dir_set(PWM1,0,DIR1);
		pwm_dir_set(PWM3,0,DIR3);
	}
	else
	{
		func_limit_ab(duty2,-100,100);
		func_limit_ab(duty3,-100,100);
		func_limit_ab(duty4,-100,100);
		pwm_dir_set(PWM2,duty2 ,DIR2);
		pwm_dir_set(PWM1,-duty3 ,DIR1);
		pwm_dir_set(PWM3,duty4 ,DIR3);
	}
}
//		seekfree_assistant_oscilloscope_struct oscilloscope_data1;
//		oscilloscope_data1.channel_num = 6;	    // 设置为3个通道，通道数量最大为8个
////		oscilloscope_data1.data[0] = PID_speed2.out;
////		oscilloscope_data1.data[1] = PID_speed3.out;
////		oscilloscope_data1.data[2] = PID_speed4.out;
//		oscilloscope_data1.data[0] = real_speed2;
//		oscilloscope_data1.data[1] = real_speed3;
//		oscilloscope_data1.data[2] = real_speed4;
////		oscilloscope_data1.data[3] = alol_pid;
//		oscilloscope_data1.data[3] = set_speed2;
//	    oscilloscope_data1.data[4] = set_speed3;
//	    oscilloscope_data1.data[5] = set_speed4;
//		seekfree_assistant_oscilloscope_send(&oscilloscope_data1);
//		speed_Pid_ctrl();//速度PID
//		gyro_coord();     //获取实时角度
//		speed_Pid_ctrl();//速度PID

//		alol_Pid_ctrl();  //角度PID
//		if(car_start==1)//开关低电平，停车
//		{
//		speed_Pid_ctrl();//速度PID
//		}
			/*示波器观察速度，单位cm/s*/
//		seekfree_assistant_oscilloscope_struct oscilloscope_data1;	
//		oscilloscope_data1.channel_num = 3;	    // 设置为3个通道，通道数量最大为8个
//		oscilloscope_data1.data[0] = set_speed2;
//		oscilloscope_data1.data[1] = set_speed3;
//		oscilloscope_data1.data[2] = set_speed4;
//		seekfree_assistant_oscilloscope_send(&oscilloscope_data1);
		
		
		
				/*示波器观察速度，单位cm/s*/
//		seekfree_assistant_oscilloscope_struct oscilloscope_data1;
//		oscilloscope_data1.channel_num = 6;	    // 设置为3个通道，通道数量最大为8个
//		oscilloscope_data1.data[0] = PID_speed2.out;
//		oscilloscope_data1.data[1] = PID_speed3.out;
//		oscilloscope_data1.data[2] = PID_speed4.out;
////		oscilloscope_data1.data[0] = real_speed2;
////		oscilloscope_data1.data[1] = real_speed3;
////		oscilloscope_data1.data[2] = real_speed4;
////		oscilloscope_data1.data[3] = alol_pid;
//		oscilloscope_data1.data[3] = set_speed2;
//	    oscilloscope_data1.data[4] = set_speed3;
//	    oscilloscope_data1.data[5] = set_speed4;
//		seekfree_assistant_oscilloscope_send(&oscilloscope_data1);



//	if( Mode ==8)        //角速度环    
//	{
//		duty2 = pid_speed2 +0.85*err +z;
//		duty3 = pid_speed3 +0.85*err +z;
//		duty4 = pid_speed4 -0.85*err +z;
//		Move();
//	}
//	if( Mode ==2)        //舵向角环
//	{       
//		alol_pid = func_limit_ab(alol_pid,-30,30);
//		duty2 = alol_pid;
//		duty3 = alol_pid;
//		duty4 = alol_pid;
//		Move();
//		if(Color_Flag == 1)
////			Mode = 6;
//	}
//	    if( Mode ==3)        //速度环加舵向角环
//	{   
//		duty2 = pid_speed2 + 0.6*alol_pid+z;
//		duty3 = pid_speed3 + 0.6*alol_pid+z;
//		duty4 = pid_speed4 + 0.6*alol_pid+z;
//		Move();
//	}
//	    if( Mode ==4)        //全向移动矩形
//	{      
//		 pid_speed3 = PID_increment_speed(set_speed3,real_speed3,&PID_speed3);
//		 pid_speed2 = PID_increment_speed(set_speed2,real_speed2,&PID_speed2);
//		 pid_speed4 = PID_increment_speed(set_speed4,real_speed4,&PID_speed4);
//		   distance +=alol_speed_set*0.005;
//		  if(distance>Side_length)
//           {
//		 if(((int)alol_move)%360==0)
//			alol_move = 0;
//			alol_move += 90;
//            distance = 0;
//		   }
//		duty2 = alol_pid+pid_speed2+z;
//		duty3 = alol_pid+pid_speed3+z;
//		duty4 = alol_pid+pid_speed4+z;
//		Move();  

//	}
//	if( Mode ==5)        //全向移动圆形
//	{      
//		distance +=30*0.005;		
//		 if(distance>2)
//           {
//               alol_move += 4;
//               distance = 0;
//           }
//		duty2 = 0.8*alol_pid+pid_speed2+z;
//		duty3 = 0.8*alol_pid+pid_speed3+z;
//		duty4 = 0.8*alol_pid+pid_speed4+z;
//		Move();   

//	}
