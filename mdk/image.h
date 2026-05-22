#ifndef CODE_IMG_PROCESS_H_
#define CODE_IMG_PROCESS_H_
#include "zf_device_mt9v03x_dvp.h"
#include "zf_common_headfile.h"

#define Max(a,b) a >= b? a:b
#define Min(a,b) a <= b? a:b

//typedef struct Point{
//    uint8 row;
//    uint8 column;
//}Point_coordinate;

typedef struct P
{
    uint8 left_row;
    uint8 right_row;
    uint8 flag;
    float k_up;
    float k_down;
    float xita;
    uint8 straight_l_up;         //判断是否为直线
    uint8 straight_r_up;
    uint8 straight_l_down;
    uint8 straight_r_down;
}Bend_Point;

#define BEEP_PIN   C13       //定义蜂鸣器引脚

extern float  Yaw,Pitch;
extern uint8 ByroadFlag;
extern uint8 LeftRoundFlag;
extern uint8 StraightFlag;
extern uint8 RightRoundFlag;
extern uint8 CrossFlag,CrossFlag2;
extern uint8 RampFlag;
extern uint8 road_count;
extern uint8 ZebraFlag;

extern int MAD,LAD,RAD;
extern uint8 straight_l,straight_r;

extern uint8 chaoshengbo_mode;

extern float Error,Last_piancha;

extern uint8 qianzhan;

extern float kp_m,kd_m;

extern uint8 valid_row;

extern int speedl_set,speedr_set;

extern uint16 ranging_counter;
extern int16 temp1,temp2;
extern int volatile distance,distance_r;
extern int16 set;
extern int16 target;
extern uint8 road_count;
extern uint8 B_Data;

extern float Speed_K;

extern float  KP,KD;

extern int16 motorL,motorR;

extern int SteerPwm;

extern uint8 distance_start;


extern int sum_l,sum_r;
extern int16 roung_count_l,roung_count_r;

extern float kd_alpha;


extern uint8 direction;

extern uint16 ranging_counter,ranging_flage;

extern uint8 high_speed;


//extern float  Error,my_piancha,Last_piancha;//上次的偏差

void Get_road_one(void);

void Get_Road(void);//图像处理

void Read_IMG (void);//读取图像

void TrackBothEdge(void);//寻找两边界

int mosv_test(int x,int y);

uint8 Left_angle_detect(uint8 row);//检测左角点

uint8 Right_angle_detect(uint8 row);//检测右角点

void Left_and_Right_detect(Bend_Point* Point);

void Byroad(void);//三岔

void Zebra(void);

void search_break_point(void);

int My_abs(int a);

void Straight_Cross(void);

void Cross(void);//十字

float LIMIT( float x,float min,float max );

void straight_judge_Left(void);

void LeftRound(void);//左圆环

void Display(void);  //显示中线

uint8 RightStraightLineCount(uint8 start_row,uint8 final_row);//右边界直线判断

uint8 Middle_LineCount(uint8 start_row,uint8 final_row);//中线直线判断

uint8 LeftStraightLineCount(uint8 start_row,uint8 final_row);//左边界直线判断

float erchengfa(int startline,int endline,uint8 type);//直线判断




#endif /* CODE_IMG_PROCESS_H_ */
