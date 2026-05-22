#ifndef _define_h
#define _define_h

#include "zf_common_headfile.h"
#include "math.h"


#define Key1 B0    //按键上E2
#define Key2 B12    //按键下E3
#define Key3 D8    //按键加E5
#define Key4 A8    //按键减E4
#define Key5 D11    //按键减E4
#define FMQ  C13    //蜂鸣器

//串口
#define UART_INDEX              (DEBUG_UART_INDEX   )                           // 默认 UART_3
#define UART_BAUDRATE           (DEBUG_UART_BAUDRATE)                           // 默认 115200
#define UART_TX_PIN             (DEBUG_UART_TX_PIN  )                           // 默认 UART3_MAP0_TX_B10
#define UART_RX_PIN             (DEBUG_UART_RX_PIN  )                           // 默认 UART3_MAP0_RX_B11
#define UART_PRIORITY           (USART3_IRQn)


//LED
#define LED1_PIN        (D1)
#define LED2_PIN        (D3)
#define LED3_PIN        (D8)

//有刷
#define MAX_DUTY            (80            )                                   // 最大 MAX_DUTY% 占空比
#define DIR1                 (D3)																								//逆时针第二个轮子
#define PWM1                 (PWM2_MODULE3_CHA_D2)
#define DIR2                 (C8)                                               
#define PWM2                 (PWM2_MODULE1_CHB_C9)
#define DIR3                 (C11)                  
#define PWM3                 (PWM2_MODULE2_CHA_C10)


#define LED       (D4)
//定时器中断
#define PIT1       TIM1_PIT
#define PIT2       TIM2_PIT
#define PIT3       TIM3_PIT
#define PIT4       TIM4_PIT
#define PIT5       TIM5_PIT
#define PIT6       TIM6_PIT
#define PIT7       TIM7_PIT

//编码器

#define ENCODER_1                       (QTIMER1_ENCODER1)
#define ENCODER_1_LSB                   (QTIMER1_ENCODER1_CH1_C0)
#define ENCODER_1_DIR                   (QTIMER1_ENCODER1_CH2_C1)
                                        
#define ENCODER_2                       (QTIMER1_ENCODER2)
#define ENCODER_2_LSB                   (QTIMER1_ENCODER2_CH1_C2)
#define ENCODER_2_DIR                   (QTIMER1_ENCODER2_CH2_C24)
                                        
#define ENCODER_3                       (QTIMER2_ENCODER1)
#define ENCODER_3_LSB                   (QTIMER2_ENCODER1_CH1_C3)
#define ENCODER_3_DIR                   (QTIMER2_ENCODER1_CH2_C4)
                                        
#define ENCODER_4                       (QTIMER2_ENCODER2)
#define ENCODER_4_LSB                   (QTIMER2_ENCODER2_CH1_C5)
#define ENCODER_4_DIR                   (QTIMER2_ENCODER2_CH2_C25)


//标志位
extern int Mode;
extern int run_flag;
extern int stop_flag;
extern int runflag_delay;



//变量
extern float angle_gryo ;
extern float duty2;
extern float duty3;
extern float duty4;

extern float alol_speed_set ;           //全向移动速度设定
extern float alol_speed_real;		//全向移动速度真实值
extern float alol_distance_count;	//全向移动距离

extern float alol_set ;           //全向角度设定
extern float alol_real;		//全向角度真实值
extern float alol_move;		//航向角
extern float alol_pid;     //pid得到alol值
extern float acc_gyro;

extern float encoder_data_2;
extern float encoder_data_3;
extern float encoder_data_4;
extern float distance_record;
extern float pid_speed;//pid传出速度
extern float set_speed;//车子合速度设定
extern float real_alol;//车子舵向角实际值

extern float set_speed2 ;//内环速度设定速度
extern float set_speed3 ;
extern float set_speed4 ;

extern float start_speed2 ;//初始设定分速度
extern float start_speed3 ;
extern float start_speed4 ;

extern float real_speed2;//实际分速度
extern float real_speed3;
extern float real_speed4;

extern float Vc ;
extern float Vx ;
extern float Vy ;
extern float Vz ;

//图像处理
extern int err;
extern int image_flag;
extern uint8  preThreshold;                //图像二值化阈值
extern uint8  Pixle[MT9V03X_H][MT9V03X_W];                    //二值画数组
extern int16 mid_side[MT9V03X_H+30];        //中线
extern uint8 inflectpoint_Lx[20];//左边界拐点坐标记录
extern uint8 inflectpoint_Ly[20];
extern uint8 inflectpoint_Llx[20];

extern uint8 inflectpoint_Rx[20];//右边界拐点坐标记录
extern uint8 inflectpoint_Ry[20];
extern uint8 inflectpoint_Rlx[20];
extern int16 L_side[MT9V03X_H+30];//左边界
extern int16 R_side[MT9V03X_H+30];//右边界
extern int16 mid_side[MT9V03X_H+30];//中线
extern int P_lost_Lhang[120];//记录左边界丢线行
extern int P_lost_Rhang[120];
extern int head;
extern int head_wide;
extern int headline;//摄像头识别前瞻
extern int continental_L ;
extern int continental_R ;
extern int S_continental_L ;
extern int S_continental_R ;
//元素
extern int cross_flag;//十字标志位
extern int cross_state; //十字状态
extern int island_flag_L ;//左环标志位
extern int island_flag_R ;//右环标志位
extern int island_process ; //环岛进行中
extern float island_angle;     //环岛角度判断
extern float angle_bianhua;    //角度变量
extern int zero_flag;     //直弯道标志位
extern int stop_flag;     //停车点位 0 停车 1发车，2终点停车
extern int stop_state;    //斑马线状态机，0时为第一次发车，否则下一次斑马检测为停止
extern int16 CROSS_L_side[MT9V03X_H+30]; //十字左补线边界
extern int16 CROSS_R_side[MT9V03X_H+30]; //十字右补线边界
extern int16 CROSS_M_side[MT9V03X_H+30]; //十字补线中线
extern int16 ISland_L_side[MT9V03X_H+30]; //环岛左补线边界
extern int16 ISland_R_side[MT9V03X_H+30]; //环岛右补线边界
extern int16 ISland_M_side[MT9V03X_H+30]; //环岛补线中线
extern int Island_headline;//环岛前瞻
extern int cross_flag_num ;

//     MCXVision                       %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%55
/*串口接收数组*/
extern char color_flag[64];
extern char color_x[64];
extern char color_h[64];
extern uint8 color_data_buffer[64];
extern int color_x_err;         //色块中心坐标决定色块水平位置误差      设定中心值160-实际中心值Color_X
extern int color_H_err;         //色块高度决定色块竖直方向误差          设定高度100-实际高度值Color_H
extern int Color_X;
extern int Color_Y;
extern int Color_Flag;
extern float color_x_pid;     
extern float color_h_pid;     
#endif 

