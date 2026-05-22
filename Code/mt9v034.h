#ifndef __mt9v034_H
#define __mt9v034_H

#include "zf_common_headfile.h"

typedef struct {
    uint8 x; // 列坐标
    uint8 y; // 行坐标
} Point;
extern float angle_gryo;

void camera_xs();//摄像头显示
void init_parameter();
void Get_01_Value(unsigned char mode);//图像二值化

int GetOSTU(unsigned char tmImage[MT9V03X_H][MT9V03X_W]);//大津法计算二值化均值

int err_cal();

//void ImageProcess(void);//图像处理
void element_check(); //元素检测
void cross_pointer_justify();  //十字拐点判断
void Add_line_duijiao2(int hang_start,int hang_end,uint8 l[],uint8 r[],uint8 type,uint8 l_or_r) ;//从上往下补线
void Add_line_duijiao2(int hang_start,int hang_end,uint8 l[],uint8 r[],uint8 type,uint8 l_or_r) ;//从上往下补线

void stop_juisty(uint8 imageInput[MT9V03X_H][MT9V03X_W]);//斑马线判断，标志发车
void mid_side_get();
void island_check();        //环岛状态机
void L_island_Point_juisty();           /*左环岛拐点判断*/
uint8 Left_Straightline_Count(uint8 start_row,uint8 end_row);        //直线判断偏差行数
uint8 Right_Straightline_Count(uint8 start_row,uint8 end_row);
uint8 midvalue_get();//获取中点最终值
uint8 ImageGetSide1(uint8 imageInput[MT9V03X_H][MT9V03X_W]);//种子法计算中点数组
void	Read_IMG ();
void Get_road_one();
void width_count();
void show();

void  L_island_handle();      //左环处理
void  R_island_handle();        //右环处理
void  cross_handle();        //十字处理
void  zhidao_handle();         //直弯道处理
void  search_longest_white_col(void);

/*判断某边边线在给定范围内是不是丢线      1左边    2右边*/              
uint8 lost_line(uint8 start,uint8 final,uint8 type);
/*使用二乘法计算某段边线的斜率*/
float erchengfa(uint8 startline,uint8 endline,uint8 type);
/*数据类型转换*/
int intTostr(int m, char str[]);
//最小二乘法       type = 1为左拟合，type为2为右拟合
void linear_fit(int start_row,int end_row,float *k, float *b,int type) ;
/*无线串口传路宽*/
void img_printf(void);

/*找连续白行*/
uint8 find_longest_white_row(uint8 start_row,uint8 select );
/********************十字补线************************/
/********
 * arc_count[0]底部丢线计数
 * arc_count[1]底部第一次跳变行所在
 * arc_count[2]圆环下半部分计数
 * arc_count[3]圆环下半部分跳变所在行
 * arc_count[4]圆环中间不变计数
 * arc_count[5]圆环中间跳变所在行
 * arc_count[6]圆环上半部分计数
 * arc_count[7]圆环上半部分跳变所在行
*******/
uint8 find_arc(uint8 start_row,uint8 end_row,uint8 select);
void connect_tow_l(int hang_start,int hang_end,int p[]);
void connect_tow_r(int hang_start,int hang_end,int p[]);

#endif
