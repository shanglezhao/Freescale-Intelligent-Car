#include "zf_common_headfile.h"
#include "Vehicle_Move.h"

#define MAX_DUTY            (50             )                                   // 最大 MAX_DUTY% 占空比
#define DIR1                 (C8)                                               //无线串口对面逆时针第一个轮子
#define PWM1                 (PWM2_MODULE1_CHB_C9)
#define MAX_DUTY            (50             )                                   // 最大 MAX_DUTY% 占空比
#define DIR2                 (D3)																								//逆时针第二个轮子
#define PWM2                 (PWM2_MODULE3_CHA_D2)
#define MAX_DUTY            (50             )                                   // 最大 MAX_DUTY% 占空比
#define DIR3                 (C11)                                              //逆时针第二个轮子
#define PWM3                 (PWM2_MODULE2_CHA_C10)

int8 duty1 = 0;
int8 duty2 = 0;
int8 duty3 = 0;

bool dir = true;

void Move_Init()
{
	  duty1 = 0;
    duty2 = 0;
    duty3 = 0;
	  gpio_init(DIR1, GPO, GPIO_HIGH, GPO_PUSH_PULL);                              // GPIO 初始化为输出 默认上拉输出高
		gpio_init(DIR2, GPO, GPIO_HIGH, GPO_PUSH_PULL);                              // GPIO 初始化为输出 默认上拉输出高
		gpio_init(DIR3, GPO, GPIO_HIGH, GPO_PUSH_PULL);                              // GPIO 初始化为输出 默认上拉输出高3
	
    pwm_init(PWM1, 17000, 0);                                                // PWM 通道 1 初始化频率 17KHz 占空比初始为 0
    pwm_init(PWM2, 17000, 0);                                                // PWM 通道 2 初始化频率 17KHz 占空比初始为 0
	  pwm_init(PWM3, 17000, 0);                                                // PWM 通道 3 初始化频率 17KHz 占空比初始为 0
	
    interrupt_global_enable(0);
}

void Front()
{
	  duty1 = 40;
    duty2 = 40;
    duty3 = 40;
    while(1)
    {
        if(duty1>= 0)                                                           // 正转
        {
            gpio_set_level(DIR1, GPIO_HIGH);                                     // DIR输出高电平
            pwm_set_duty(PWM1, duty1 * (PWM_DUTY_MAX / 100));                     // 计算占空比
        }
        else                                                                    // 反转
        {
            gpio_set_level(DIR1, GPIO_LOW);                                            // DIR输出低电平
            pwm_set_duty(PWM1, (-duty1) * (PWM_DUTY_MAX / 100));                  // 计算占空比
        }
				if(duty2>= 0)                                                           // 正转
        {
            gpio_set_level(DIR2, GPIO_HIGH);                                     // DIR输出高电平
            pwm_set_duty(PWM2, duty2 * (PWM_DUTY_MAX / 100));                     // 计算占空比
        }
        else                                                                    // 反转
        {
            gpio_set_level(DIR2, GPIO_LOW);                                            // DIR输出低电平
            pwm_set_duty(PWM2, (-duty2) * (PWM_DUTY_MAX / 100));                  // 计算占空比
        }
				if(duty3>= 0)                                                           // 正转
        {
            gpio_set_level(DIR3, GPIO_HIGH);                                     // DIR输出高电平
            pwm_set_duty(PWM3, duty3 * (PWM_DUTY_MAX / 100));                     // 计算占空比
        }
        else                                                                    // 反转
        {
            gpio_set_level(DIR3, GPIO_LOW);                                            // DIR输出低电平
            pwm_set_duty(PWM3, (-duty3) * (PWM_DUTY_MAX / 100));                  // 计算占空比
        }
						
        system_delay_ms(50);
    }
}
