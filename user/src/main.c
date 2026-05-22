#include "zf_common_headfile.h"
#include "Vehicle_Move.h"
#include "encoder.h"
#include "imu.h"
#include "mt9v034.h"
#include "pid.h"
#include "define.h"

#define PIT_CH1                         (PIT_CH1 )                                 // 使用的周期中断编号 如果修改 需要同步对应修改周期中断编号与 isr.c 中的调用
#define PIT_CH0                      (PIT_CH0 )                                 // 使用的周期中断编号 如果修改 需要同步对应修改周期中断编号与 isr.c 中的调用
#define PIT_CH2                         (PIT_CH2 )  
#define IPS200_TYPE     (IPS200_TYPE_SPI)                                 // 并口两寸屏 这里宏定义填写 IPS200_TYPE_PARALLEL8  SPI 两寸屏 这里宏定义填写 IPS200_TYPE_SPI


/*串口4，与总钻风通信*/
#define UART4_INDEX              (UART_4   )                             
#define UART4_BAUDRATE           (115200)                                
#define UART4_TX_PIN             (UART4_TX_C16  )                        
#define UART4_RX_PIN             (UART4_RX_C17  )                        
#define UART4_PRIORITY           (LPUART4_IRQn)   
#define SWITCH2             (C26)

char color_flag[64];
char color_x[64];
char color_Y[64];
uint8 color_data_buffer[64];
int Color_X = 160;
int Color_Y = 120;
int Color_Flag;

int car_start = 0;
//int run_flag = 0;

void state_check();
void MCX_message();

int main(void)
{
    clock_init(SYSTEM_CLOCK_600M);  // 不可删除
    debug_init();                   // 调试端口初始化  
	
    system_delay_ms(300);           //等待主板其他外设上电完成
	
	// 初始化字符串
    color_flag[0] = '\0';
    color_x[0] = '\0';
    color_Y[0] = '\0';
	gpio_init(SWITCH2, GPI, GPIO_HIGH, GPI_PULL_UP);
	Move_Init();//初始化驱动PWM
	imu_init();
    wireless_uart_init();
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIRELESS_UART);	// 设置逐飞助手使用无线串口进行收发
	
    uart_init(UART4_INDEX, UART4_BAUDRATE, UART4_TX_PIN, UART4_RX_PIN);             // 初始化串口4
    uart_rx_interrupt(UART4_INDEX, ZF_ENABLE);                                   // 开启 UART_INDEX 的接收中断
    interrupt_set_priority(UART4_PRIORITY, 0);                                   // 设置对应 UART_INDEX 的中断优先级为 0
	
	ips200_set_dir(IPS200_PORTAIT);//屏幕方向
    ips200_set_font(IPS200_8X16_FONT);//字体大小
    ips200_set_color(RGB565_BLACK,RGB565_WHITE);//字体，背景颜色
    ips200_init(IPS200_TYPE_PARALLEL8);//选择IPS200屏幕类型
	
	encoder_init();
	mt9v03x_init();
	pid_init();
//	
	/*定时器初始化*/
	pit_ms_init(PIT_CH0,5);//角度采集时间
//	
//	pit_ms_init(PIT_CH1,13);//速度采集时间
//	pit_ms_init(PIT_CH2,7);//
    interrupt_global_enable(0);
	while(1)
	{   
		camera_xs();

	}
}

void state_check()
{
    if(!gpio_get_level(SWITCH2))                // SWITCH1/SWITCH2 ON
        {
			car_start = 1;
		}
		else 			
			car_start = 0;
}

void uart_rx_interrupt_handler (void)
{ 
    static uint8_t RxState = 0; // 定义表示当前状态机状态的静态变量
    static uint8_t i = 0; // 用于存储数据的索引
    uint8 get_data = 0; // 接收数据变量
    uint32 temp_length = 0;
    // 检查是否有接收到的数据
    if (uart_query_byte(UART4_INDEX, &get_data))
    {
//        fifo_write_buffer(&uart_data_fifo, &get_data, 1); // 将数据写入 uart_data_fifo
        // 处理接收到的数据
        if (get_data == 'A') {
            // 如果接收到 'A'，重置索引并开始接收数据
            i = 0;
            color_data_buffer[i++] = get_data; // 存储 'A'
        } else if (i > 0) {
            // 如果已经开始接收数据，继续存储
            color_data_buffer[i++] = get_data;
            // 检查是否接收到 'B'，如果是，则处理完整数据包
            if (get_data == 'D') {       
//				wireless_uart_send_buffer(color_data_buffer, sizeof(color_data_buffer)); // 发送完整数据包
                i = 0; // 重置索引以准备接收下一个数据包
            }
        }
    }
   	MCX_message();
}


void MCX_message()
{

    // 找到 A, B, C, D 的位置
    char *posA = (char *)memchr(color_data_buffer, 'A', sizeof(color_data_buffer));
    char *posB = (char *)memchr(color_data_buffer, 'B', sizeof(color_data_buffer));
    char *posC = (char *)memchr(color_data_buffer, 'C', sizeof(color_data_buffer));
    char *posD = (char *)memchr(color_data_buffer, 'D', sizeof(color_data_buffer));

    // 提取 AB 之间的数字
    if (posA && posB && (posB - posA > 1)) {
        strncpy(color_flag, posA + 1, posB - posA - 1);
        color_flag[posB - posA - 1] = '\0'; // 结束字符串
    }
//	wireless_uart_send_string(color_flag); // 发送完整数据包
//	wireless_uart_send_string("\r\n");
	
	
    // 提取 BC 之间的数字
    if (posB && posC && (posC - posB > 1)) {
        strncpy(color_x, posB + 1, posC - posB - 1);
        color_x[posC - posB - 1] = '\0'; // 结束字符串
    }
//	wireless_uart_send_string(color_x); // 发送完整数据包; // 发送完整数据包
//	wireless_uart_send_string("\r\n");
    
	// 提取 CD 之间的数字
    if (posC && posD && (posD - posC > 1)) {
        strncpy(color_Y, posC + 1, posD - posC - 1);
        color_Y[posD - posC - 1] = '\0'; // 结束字符串
    }
		Color_Flag=func_str_to_int(color_flag);
		Color_X=func_str_to_int(color_x);
		Color_Y=func_str_to_int(color_Y);
//	wireless_uart_send_string(color_H); // 发送完整数据包; // 发送完整数据包
//	wireless_uart_send_string("\r\n");
}