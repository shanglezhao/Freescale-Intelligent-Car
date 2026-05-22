#include "zf_common_headfile.h"
#include "define.h"
#include "encoder.h"
#include "math.h"
//#define ENCODER_1                   (QTIMER1_ENCODER1)
//#define ENCODER_1_A                 (QTIMER1_ENCODER1_CH1_C0)
//#define ENCODER_1_B                 (QTIMER1_ENCODER1_CH2_C1)
#define WINDOW_SIZE 20  // 定义窗口大小
/*实际值*/
float alol_speed_real = 0;//全向移动速度实际值

float encoder_data_2 = 0;
float encoder_data_3 = 0;
float encoder_data_4 = 0;

float real_speed2;//实际分速度
float real_speed3;
float real_speed4;

/*设定值*/
float alol_speed_set = 130;//全向速度设定
float start_speed2 = 0.0;//实际分速度
float start_speed3 = 0;
float start_speed4 = 0;

/*数据滤波*/
int encoder_data_queue [3][WINDOW_SIZE]; // 存储最近的编码器数据,三个
int index[3] ; // 当前三个编码器数据索引
int count[3] ; // 记录已接收的数据数量

void encoder_init(void)
{
	init_encoder_data_queue();
//    encoder_dir_init(ENCODER_1, ENCODER_1_LSB, ENCODER_1_DIR);                  // 初始化编码器模块与引脚 方向编码器模式
    encoder_dir_init(ENCODER_2, ENCODER_2_LSB, ENCODER_2_DIR);                  // 初始化编码器模块与引脚 方向编码器模式
    encoder_dir_init(ENCODER_3, ENCODER_3_LSB, ENCODER_3_DIR);                  // 初始化编码器模块与引脚 方向编码器模式
    encoder_dir_init(ENCODER_4, ENCODER_4_LSB, ENCODER_4_DIR);                  // 初始化编码器模块与引脚 方向编码器模式
	
    interrupt_global_enable(0);
    if(1)
    {
		
        system_delay_ms(100);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PIT 的中断处理函数 这个函数将在 PIT 对应的定时器中断调用 详见 isr.c
// 参数说明     void
// 返回参数     void
// 使用示例     pit_handler();
//-------------------------------------------------------------------------------------------------------------------

void encoder_handler (void)
{
	
    encoder_data_2 = encoder_get_count(ENCODER_2);                              // 获取编码器计数
    encoder_clear_count(ENCODER_2);                                             // 清空编码器计数
    
    encoder_data_3 = encoder_get_count(ENCODER_3);                              // 获取编码器计数
    encoder_clear_count(ENCODER_3);                                             // 清空编码器计数
	
    encoder_data_4 = encoder_get_count(ENCODER_4);                              // 获取编码器计数
    encoder_clear_count(ENCODER_4);                                             // 清空编码器计数

	start_speed2 = (2/3.0)*cos(3.1415*(150-alol_move)/180)*alol_speed_set;
	start_speed3 = (2/3.0)*cos(3.1415*(30-alol_move)/180) *alol_speed_set;
	start_speed4 = (2/3.0)*cos(3.1415*(270-alol_move)/180)*alol_speed_set;
	
	real_speed3 = moving_average(encoder_data_3,0);//   
	real_speed2 = moving_average(encoder_data_2,1);//
	real_speed4 = -moving_average(encoder_data_4,2);//

	/*反求全向速度*/
	if(fabs(real_speed3)>20)
    alol_speed_real = real_speed3/(2/3.0)/cos(3.1415*(30-alol_move)/180);
	else     alol_speed_real = 0;

//		/*示波器观察速度，单位cm/s*/
//	seekfree_assistant_oscilloscope_struct oscilloscope_data1;
//    oscilloscope_data1.channel_num = 1;	    // 设置为3个通道，通道数量最大为8个
//	oscilloscope_data1.data[0] = alol_speed_real;
////	oscilloscope_data1.data[1] = alol_speed_set;
//	seekfree_assistant_oscilloscope_send(&oscilloscope_data1);
//        oscilloscope_data1.data[0] = set_speed2;
//		oscilloscope_data1.data[1] = real_speed2;
//		oscilloscope_data1.data[3] = set_speed3;
//		oscilloscope_data1.data[4] = real_speed3;
//		seekfree_assistant_oscilloscope_send(&oscilloscope_data1);
}


// 初始化队列c	
void init_encoder_data_queue() {
	for(int j = 0; j<3 ;j++)
    {
	for (int i = 0; i < WINDOW_SIZE; i++) {
        encoder_data_queue[j][i] = 0;
    }
	}	
	for(int j = 0; j<3 ;j++)
	{
		index[j] = 0; // 当前三个编码器数据索引
		count[j] = 0;
	}
}

// 计算移动平均
float moving_average(int new_data,int j) 
{
    encoder_data_queue [j][index[j]] = new_data; // 更新队列
	
    index[j] = (index[j] + 1) % WINDOW_SIZE; // 循环索引

    if (count[j] < WINDOW_SIZE) {
        count[j]++; // 记录有效数据数量
    }

    // 计算平均值
    float sum = 0;
    for (int i = 0; i < count[j]; i++) 
	{
        sum += encoder_data_queue[j][i];
    }
    return sum / count[j]; // 返回移动平均值
}
