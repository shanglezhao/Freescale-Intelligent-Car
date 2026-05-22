#include "zf_common_headfile.h"


int    UART1_ASCII_Serial_RxPacket[6];			//定义接收数据包数组
uint8_t UART1_ASCII_Serial_RxFlag;					//定义接收数据包标志位

char    UART4_ASCII_Serial_RxPacket1[15];			//接收串口四数据
char    UART4_ASCII_Serial_RxPacket2[30];			//定义接收数据包数组
uint8_t UART4_ASCII_Serial_RxFlag;					//定义接收数据包标志位

uint8 RxDataty;
int stop_search=7;
uint8 detect_finish=0;

//void Serial_SendArray(char *Array, uint16_t Length)
//{
//	uint16_t i;
//	for (i = 0; i < Length; i ++)		//遍历数组
//	{
//		uart_write_byte(UART_1,Array[i]);		//依次调用Serial_SendByte发送每个字节数据
//	}
//}
///**
//  * 函    数：次方函数（内部使用）
//  * 返 回 值：返回值等于X的Y次方
//  */
//uint32_t Serial_Pow(uint32_t X, uint32_t Y)
//{
//	uint32_t Result = 1;	//设置结果初值为1
//	while (Y --)			//执行Y次
//	{
//		Result *= X;		//将X累乘到结果
//	}
//	return Result;
//}


///**
//  * 函    数：串口发送数字
//  * 参    数：Number 要发送的数字，范围：0~4294967295
//  * 参    数：Length 要发送数字的长度，范围：0~10
//  * 返 回 值：无
//  */
//void Serial_SendNumber(uart_index_enum uart_n,uint32_t Number, uint8_t Length)
//{
//	uint8_t i;
//	for (i = 0; i < Length; i ++)		//根据数字长度遍历数字的每一位
//	{
//		uart_write_byte(uart_n,Number / Serial_Pow(10, Length - i - 1) % 10 + '0');	//依次调用Serial_SendByte发送每位数字
//	}
//}

//int X_ERR=0,Y_ERR=0;

//void Receive_X_Y(int *Array,uint8_t Length)
//{
//	int i,x=0,y=0;
//	for (i = 0; i < Length; i ++)		
//	{
//	  x+=(Array[i] - '0')*Serial_Pow(10, Length - i - 1);	
//	}
//	for (i = Length; i < 2*Length; i ++)		
//	{
//	  y+=(Array[i] - '0')*Serial_Pow(10, 2*Length - i - 1);	
//	}
//	
//	X_ERR=x;//-152+x;
//	Y_ERR=y;//179-y;

//}


//uint8_t judgment=0;

//void openart_retrieval_check(void)
//{
//	if(judgment==0)
//	{
//		uart_write_string(UART_1, "1"); //向mcx摄像头发送'1',让mcx做目标检测，看周围是否有卡片
//	}
//	else if(judgment==1)
//	{
//		uart_write_string(UART_1, "2");//向mcx摄像头已经检索到周围有卡片，单片机发送一次'2'，mcx向rt1064传送一次坐标点信息
//	
//	}
//	else if(judgment==2)//车已经跑到目标位置，通过串口四发送‘2‘，索要卡片分类模型，识别卡片具体内容
//	{
//		
//		uart_write_string(UART_4, "2");
//	
//	}
//	else if(judgment==3)//车已经跑到目标位置，通过串口四发送‘3‘，识别字母
//	{
//		uart_write_string(UART_4, "3");
//	}
//	

//}


//void Receive_Type_test(char *Array)
//{
//	int max_count = 0; // 最大元素出现次数
//	char max_element = Array[0]; // 假设最大元素是数组的第一个元素
//	int count; // 当前元素出现的次数
//	// 遍历数组中的每个唯一元素
//	for (int i = 1; i < 4; i++) 
//	{
//		count = 0; // 每次循环重置计数器
//		// 计算当前元素出现的次数
//		for (int j = 1; j <4; j++)
//		{
//			if(Array[i]==max_element)
//			{
//				break;
//			}
//			if (Array[i] == Array[j]) 
//			{
//				count++;
//			}
//		}
//		// 更新最大元素和其出现次数
//		if (count > max_count)
//		{
//			max_count = count;
//			max_element = Array[i];
//		}
//	}
//		RxDataty=max_element;
//	
//}


//uint8_t Find_obj=0;
//void UART1_ASCII_packet(void)
//{
//	static uint8_t RxState = 0;		//定义表示当前状态机状态的静态变量
//	static uint8_t pRxPacket = 0;	//定义表示当前接收数据位置的静态变量
//	char RxData = uart_read_byte(UART_1);		//读取数据寄存器，存放在接收的数据变量
//	
//	if (RxData == 'Q'&& UART1_ASCII_Serial_RxFlag == 0 )//收到Q表示找到卡片
//	{
//		RxState = 0;
//		judgment=1;
//		Find_obj=1;  
//	}		
//		if (RxData == 'q')
//	{
//		RxState = 0;
//		pRxPacket = 0;			//数据包的位置归零
//	}		
//	
//	if (RxState == 0)
//	{
//		if (RxData == 'W'&& UART1_ASCII_Serial_RxFlag == 0 )
//		{
//			RxState = 1;
//			pRxPacket = 0;			//数据包的位置归零
//		}
//	}
//	else if (RxState == 1)
//	{

//		if (RxData == 'P')			//如果收到第一个包尾
//		{
//			RxState = 2;			//置下一个状态
//		}
//		else						//接收到了正常的数据
//		{
//			UART1_ASCII_Serial_RxPacket[pRxPacket] = RxData;		//将数据存入数据包数组的指定位置
//			pRxPacket ++;			//数据包的位置自增
//		}
//	}
//	/*当前状态为2，接收数据包第二个包尾*/
//	else if (RxState == 2)
//	{
//		if (RxData == 'S')			//如果收到第二个包尾
//		{
//			RxState = 0;			//状态归0
//			UART1_ASCII_Serial_RxFlag = 1;		//接收数据包标志位置1，成功接收一个数据包
//		}
//	}
//}

//void UART4_ASCII_packet(void)
//{
//	static uint8_t RxState = 0;		//定义表示当前状态机状态的静态变量
//	
// static  uint8_t pRxPacket = 0;
// char RxData=uart_read_byte(UART_4);		//读取数据寄存器，存放在接收的数据变量

//	/*使用状态机的思路，依次处理数据包的不同部分*/

//	/*当前状态为0，接收数据包包头*/
//	if (RxState == 0)
//	{
//		if (RxData == 'X' && UART4_ASCII_Serial_RxFlag == 0)		//如果数据确实是包头，并且上一个数据包已处理完毕
//		{
//			RxState = 1;			//置下一个状态
//			
//		}
//	}
//	/*当前状态为1，接收数据包数据，同时判断是否接收到了第一个包尾*/
//	else if (RxState == 1)
//	{
//		if (RxData == 'Y')			//如果收到第一个包尾
//		{
//			RxState = 2;			//置下一个状态
//		}
//		else						//接收到了正常的数据
//		{
//			UART4_ASCII_Serial_RxPacket1[pRxPacket] = RxData;		//将数据存入数据包数组的指定位置
//			pRxPacket ++;			//数据包的位置自增
//		}
//	}
//	/*当前状态为2，接收数据包第二个包尾*/
//	else if (RxState == 2)
//	{
//		if (RxData == 'Z')			//如果收到第二个包尾
//		{
//			RxState = 0;			//状态归0
//			if(pRxPacket==4)
//			{
//				pRxPacket=0;
//				UART4_ASCII_Serial_RxFlag = 1;		//接收数据包标志位置1，成功接收一个数据包
//			}

//		}
//	}

//}


//void LPUART1_IRQHandler(void)
//{
//	 
//			 if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART1))
//    {
//				UART1_ASCII_packet();
//			if(UART1_ASCII_Serial_RxFlag==1)
//			{
//				Receive_X_Y(UART1_ASCII_Serial_RxPacket,3);
//				UART1_ASCII_Serial_RxFlag=0;
//			}
//    }
//        // 接收中断
//    #if DEBUG_UART_USE_INTERRUPT                        // 如果开启 debug 串口中断
//        debug_interrupr_handler();                      // 调用 debug 串口接收处理函数 数据会被 debug 环形缓冲区读取
//    #endif                                              // 如果修改了 DEBUG_UART_INDEX 那这段代码需要放到对应的串口中断去
//		
//        
//    LPUART_ClearStatusFlags(LPUART1, kLPUART_RxOverrunFlag);    // 不允许删除
//}

//void LPUART4_IRQHandler(void)
//{
//	
//    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART4))
//    {
//			UART4_ASCII_packet();//接收14个字母
//			if(UART4_ASCII_Serial_RxFlag==1)
//			{
//				Receive_Type_test(UART4_ASCII_Serial_RxPacket1);//统计字母出现次数最多RxDataty
//				judgment=5;
//				detect_finish=1;
//				UART4_ASCII_Serial_RxFlag=0;
//			}

//			  flexio_camera_uart_handler();
//        gps_uart_callback();
//    }
//        
//    LPUART_ClearStatusFlags(LPUART4, kLPUART_RxOverrunFlag);    // 不允许删除
//}


