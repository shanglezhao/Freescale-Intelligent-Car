#include "zf_common_headfile.h"
#include "mt9v034.h"
#include "define.h"
#include "imu.h"

#define ROAD_START_ROW   110                               //扫线起始行    MT9V03X_W  188    MT9V03X_H  (120)     
#define ROAD_END_ROW      20                                //扫线结束行      188列			120行

#define head_line     50   //前瞻
#define head_end     90   

#define  MaxValue    0.26  //灰度差比和阈值

int white_thres = 0;        //白色阈值

//路宽
uint8 myroad_width[120]={
	35 ,35, 35 ,36 ,37, 37, 38, 38, 39, 40,
	43, 45, 46, 47, 49, 49, 49, 51, 52, 56, 
	59, 59, 59, 59, 60 ,60, 62, 63, 63, 64,
	65,67, 69 ,69 ,71 ,73 ,73, 75, 76 ,77,
	79, 80, 81, 83 ,83, 85, 87 ,87, 89 ,91, 
	91, 93, 95, 95, 97 ,99 ,99 ,101, 102 ,103,
	105 ,106 ,107, 109, 110 ,112 ,113, 114, 116, 117,
	118, 120, 121 ,122 ,124, 126 ,126 ,128 ,130, 130,
	132 ,132, 134 ,136, 137 ,138, 140, 141, 142 ,144,
	145, 146, 147, 149 ,150, 151, 153 ,154 ,155 ,157,
	157, 159 ,161, 161 ,163, 165, 165 ,167, 168 ,169,
	171 ,172 ,173, 173 ,175 ,176, 176 ,177 ,177, 178
};     //路宽
uint8 image[MT9V03X_H][MT9V03X_W];    //灰度图像

/*斑马线相关*/
#define BLACK_THRESHOLD 7            //斑马线黑线阈值
#define WHITE_THRESHOLD 6             //斑马线黑线间白色间距阈值
#define REQUIRED_ZEBRA_LINES 4        //
#define MIN_ZEBRA_WIDTH 6 // 最小斑马线宽度
#define MAX_ZEBRA_GAP 6   // 最大斑马线间隔
int stop_flag = 0;     //停车点位 0 停车 1发车，2终点停车
int stop_state = 0;    //斑马线状态机，0时为第一次发车，否则大于某些值下一次斑马检测为停止
int zebra_count = 0 ;        //检测到斑马线计数


//////////////
uint8 start_flag = 0;
int err = 0;
int image_flag = 1;
int zero_flag = 0;     //直弯道标志位


//////////	
/*十字元素拐点判断*/
uint8 L_down_flag = 0; //左下拐点标志位
uint8 L_up_flag = 0;
uint8 R_down_flag = 0;
uint8 R_up_flag = 0;
Point L_down_point;
Point L_up_point;
Point R_down_point;
Point R_up_point;
int cross_state; //十字状态
float k1,k2;        //十字拐点补线斜率
float b1,b2;    
int16 CROSS_R_side[MT9V03X_H+30]; //十字左补线边界
int16 CROSS_R_side[MT9V03X_H+30]; //十字右补线边界
int16 CROSS_M_side[MT9V03X_H+30]; //十字补线中线
//元素       赛道宽155
int cross_flag;//十字标志位
int cross_flag_num ;
float angle_change = 0;

int max_white_col = 0; //最大白色列
int max_white_row = 0;
int dynamic_end_line;      //动态截至行

////////////////////
/*环岛*/
uint8 island_L_flag = 0;   
uint8 island_M_flag = 0;
uint8 island_H_flag = 0;
uint8 island_exit_flag = 0;

int island_flag_L = 0 ;//左环标志位        1识别到环
int island_state = 0 ;  //环岛状态 
int island_flag_R = 0 ;//右环标志位
int island_process = 0;
Point island_L_point;
Point island_M_point;
Point island_H_point;
Point island_exit_point ; //出环拐点
float k3,k4;        //环岛补点
float b3,b4;
Point island_find_point;//补线找点

int16 ISland_R_side[MT9V03X_H+30]; //环岛左补线边界
int16 ISland_R_side[MT9V03X_H+30]; //环岛右补线边界
int16 ISland_M_side[MT9V03X_H+30]; //环岛补线中线

int Island_headline;//环岛前瞻
int island_flag_L ;//左环标志位
int island_flag_R ;//右环标志位    


uint8   mid_weight[120]=            //中线权重
		{
			1,1,1,1,1,1,1,1,1,1,
			1,1,1,1,1,1,1,1,1,1,
			1,1,1,1,1,1,1,1,1,1,
			1,1,1,1,1,1,1,1,1,1,
			1,1,1,1,1,1,1,1,1,1,
			6,6,6,6,6,6,6,6,6,6,
			6,7,8,9,10,11,12,13,14,15,
			6,7,8,9,10,11,12,13,14,15,
			6,6,6,6,6,6,6,6,6,6,
			1,1,1,1,1,1,1,1,1,1,
			1,1,1,1,1,1,1,1,1,1,
			1,1,1,1,1,1,1,1,1,1,	
		};
//int headline;//摄像头识别前瞻
int seed;


/*边界相关*/
int  LeftStart_line = 94;    //搜线
int  RightStart_line = 94;
int16   mid_side[MT9V03X_H+30];//中线
int16 L_side[MT9V03X_H+30];//左边界
int16 R_side[MT9V03X_H+30];//右边界
uint8 L_side_Flag[MT9V03X_H+30] = {0};
uint8 R_side_Flag[MT9V03X_H+30] = {0};		
int16 mid_side[MT9V03X_H+30];//中线
uint8   lost_point_L;                   //左边界丢点数量
uint8   lost_point_R;                   //右边界丢点数量
int     lost_point_LR = 0 ;			    //左右边界同时丢点数
uint8   White_Point_Sum[MT9V03X_W];                //每一列白点个数数组


void init_parameter()            //变量初始化
{
	L_down_point.x = 0;
	L_down_point.y = 0;
	
	L_up_point.x = 0;
	L_up_point.y = 0;
	
	R_down_point.x = 0;
	R_down_point.y = 0;
	
	R_up_point.x = 0;
	R_up_point.y = 0;
	
	island_L_point.x = 0;
	island_L_point.y = 0;
	
	island_M_point.x = 0;
	island_M_point.y = 0;
	
	island_H_point.x = 0;
	island_H_point.y = 0;

	island_exit_point.x = 0;
	island_exit_point.y = 0;
	
	island_find_point.x = 0;
	island_find_point.y = 0;
	
	lost_point_L = 0;
	lost_point_R = 0;
	lost_point_LR = 0;
	
	for(int i = 0;i<MT9V03X_H+30-1;i++)             //边界标志位清除
	{	L_side_Flag[i] = 0;
		R_side_Flag[i] = 0 ;
	}
}
void camera_xs()//摄像头处理程序                           
{
    ips200_clear();
    while(1)
    {

		init_parameter();
        if(mt9v03x_finish_flag)//一次图像采集完成
        {
			Read_IMG ();                //灰度图像存入数组image
			
			Get_road_one();            //获取白色阈值    
			
			ImageGetSide1(image);     // 灰度差比和扫线判断边界
			
//			img_printf();              //传出赛道宽度
			
//			stop_juisty(image);         /*斑马线判断*/
			
//			element_check();             //判断元素
			
			if(island_flag_R==0&&zero_flag==0&&cross_flag==0)
			   L_island_handle();
			
			if(island_flag_L==0&&zero_flag==0&&cross_flag==0)
			   R_island_handle();
			
			if(island_flag_R==0&&island_flag_L==0&&zero_flag==0&&lost_point_LR>30)
			   cross_handle();
			
//			if(island_flag_R==0&&island_flag_L==0&&cross_flag==0)
//			   zhidao_handle();           //根据元素进行相应中线获取
			
			err = err_cal();         // 返回对应 中值误差
//			err = func_limit_ab(err,-30,30);//err限制在[-60,60]
			
			
			show();
			
		if(start_flag ==1)    //检测斑马线发车
		{
			run_flag = 1;
		}
		else if(start_flag ==2)    //第二次检测斑马线停车
		{
			run_flag = 0;
		}
            mt9v03x_finish_flag=0;
		}
		
    }
}
  
void Read_IMG (void)            //压缩图像为60*94
{
    uint8 i=0,j=0;
    for(i=0;i<MT9V03X_H;i+=1)
    {

        for(j=0;j<MT9V03X_W;j+=1)
        {
            image[i][j]=mt9v03x_image[i][j];
        }

        mid_side[i] = 94;
        L_side[i]=0;
        R_side[i]=188;

        L_side_Flag[i] =0;
        R_side_Flag[i]=0;
    }
    lost_point_R=0;
    lost_point_L=0;
	lost_point_LR = 0;
}


uint16 Left_last_edge = 0;
uint16 Right_last_edge = 0;

uint8 start_row_one = 0;
uint8 last_row_one = 0;
uint8 first_flag = 0;


void Get_road_one(void)
{
    uint8 white_thres=0,temp=0;

    for(uint8 i=0;i<60;i++)
    {
        if(image[ROAD_START_ROW][i]>temp)
            temp = image[ROAD_START_ROW][i];
    }
    white_thres = temp-20;

    //阈值限值
    if(white_thres<80)
        white_thres = 80;
    if(white_thres>140)
    white_thres = 140;

}

//显示边界等信息
void show()
{
		ips200_show_gray_image(0, 0,image[0], MT9V03X_W, MT9V03X_H, MT9V03X_W , MT9V03X_H , 0);
		for (int i = ROAD_START_ROW; i >ROAD_END_ROW; i--) 
		{
//			ips200_draw_point(L_side[i], i, RGB565_BLACK);
//			if(R_side[i]<180)
//			ips200_draw_point(R_side[i], i, RGB565_BLACK);
//			if(mid_side[i]<180&&mid_side[i]>5)
//			ips200_draw_point(mid_side[i], i, RGB565_RED);
		}
		ips200_draw_line(0, 130, 240-1,130, RGB565_BLACK);
        ips200_show_string(0, 132,"err:");
        ips200_show_int(40 ,132,err,6);
//		ips200_show_string(40,272,"is:");
//		ips200_show_int(60,272,island_L_flag,6);
//		ips200_show_int(75,272,island_M_flag,6);
//		ips200_show_int(90,272,island_H_flag,6);
//		ips200_show_int(100,272,island_exit_flag,6);
//			ips200_show_string(0,252,"L:");
//			ips200_show_int(20,252,lost_point_L,6);
//			ips200_show_string(50,252,"R:");
//			ips200_show_int(70,252,lost_point_R,6);
////        ips200_show_string(0, 152,"L:");
//		ips200_show_string(0 ,152,"Zhi");
//        ips200_show_int(40 ,152,zero_flag,1);
//		ips200_show_string(0 ,172,"Rcir");
//        ips200_show_int(40 ,172,island_flag_R,1);
//		ips200_show_string(0,192,"Lcir");
//		ips200_show_int(40,192,island_flag_L,6);
        ips200_show_string(0,212,"islan");
        ips200_show_int(60,212,island_flag_L,6);
		ips200_show_string(0,232,"state");
        ips200_show_int(60,232,island_state,6);
//		ips200_show_string(0,232,"Mid");
//        ips200_show_int(60,232,err_cal(),6);
//		ips200_show_string(0,252,"stop:");
//        ips200_show_int(60,252,stop_flag,6);
//		ips200_show_string(0,232,"L:");
//        ips200_show_int(20,232,lost_point_L,6);
//		ips200_show_string(60,232,"R:");
//        ips200_show_int(80,232,lost_point_R,6);
//		ips200_show_string(0,292,"sto:");
//        ips200_show_int(60,292,stop_state,6);

		ips200_draw_line(0, 150, 240-1,150, RGB565_BLACK);
        ips200_show_string(0, 152,"angle:");
		ips200_show_float(50,154,alol_real, 3, 1);
//		
//		ips200_draw_line(0,170, 240-1,170, RGB565_BLACK);
//        ips200_show_string(0, 172,"color_flag:");
//		ips200_show_int (100,172,Color_Flag,1);
//		
		ips200_draw_line(0,190, 240-1,190, RGB565_BLACK);
		ips200_show_string(0,192,"Color_X:");
		ips200_show_int(80,192,Color_X,3);
		ips200_show_string(110,192,"Color_Y:");
		ips200_show_int(180,192,Color_Y,3);
}

/*种子生长法提取边界*/
uint8 ImageGetSide1(uint8 imageInput[MT9V03X_H][MT9V03X_W])
{
       uint8 i = 0, j = 0;
    lost_point_R = 0;
    lost_point_L = 0;
	/*根据边界连续特性 寻找边界*/
    int temp;
	LeftStart_line = 94;
	RightStart_line = 94;
    for(int row=ROAD_START_ROW;row>=ROAD_END_ROW;row--)
    {
            for(int line=LeftStart_line;line>1;line--)//左边缘
            {

                    temp = ((image[row][line] - image[row][line-8])*1000)/(image[row][line] + image[row][line-8]);
                    if(temp>MaxValue*1000)
                    {
                        L_side[row] = line - 3;
                        L_side_Flag[row]=1;
                        break;
                    }
            }

            for(int line=RightStart_line;line<MT9V03X_W-2;line++)//右边缘
            {

                    temp = ((image[row][line] - image[row][line+8])*1000)/(image[row][line] + image[row][line+8]);
                    if(temp>MaxValue*1000)
                    {
                        R_side[row] = line + 3;
                        R_side_Flag[row]=1;
//						ips200_draw_point(R_side[row],row, RGB565_BLACK);            //
                        break;
                    }
            }

	 //  从下往上扫		
		if(row<ROAD_START_ROW &&stop_flag==0 &&row>ROAD_END_ROW)
		{
			if(fabs(image[row][(R_side[row]+L_side[row])/2]-image[row+2][(R_side[row+2]+L_side[row+2])/2])>40)//||image[row][(R_side[row]+L_side[row])/2]<130
			{
				L_side_Flag[row]=0;
				R_side_Flag[row]=0;
			}
			if(L_side[row]>R_side[row+1]||L_side[row+1]>R_side[row])
			{
				L_side_Flag[row]=0;
				R_side_Flag[row]=0;
			}
			if(fabs(R_side[row]-R_side[row+1])>=10)
				R_side_Flag[row]=0;
			if(fabs(L_side[row]-L_side[row+1])>=10)
				L_side_Flag[row]=0;
			if(image[row][L_side[row]+4]<80)
				L_side_Flag[row]=0;
			if(image[row][R_side[row]-4]<80)
				R_side_Flag[row]=0;
		}

        if (L_side_Flag[row] == 1 && R_side_Flag[row] == 1) //中线判断，没有丢线
        {
		//   myroad_width[i] = R_side[row] - L_side[row];       //动态获取路宽
             mid_side[row] = (R_side[row] + L_side[row]) *0.5 ;
        }
        else if (L_side_Flag[row] == 1 && R_side_Flag[row] == 0) //丢了右线,没有丢左线
        {
              mid_side[row] = L_side[row] + (myroad_width[row]/2)+10;
			  lost_point_R ++;
        }
        else if (L_side_Flag[row] == 0 && R_side_Flag[row] == 1) //丢了左线
        {
              mid_side[row] = R_side[row] - (myroad_width[row]/2) - 10;
			  lost_point_L ++;
        }
        else if (L_side_Flag[row] == 0 && R_side_Flag[row] == 0) //两边都丢
        {
			lost_point_L ++;
			lost_point_R ++;
			lost_point_LR ++;
             mid_side[row] = 90;
        }  

		if(L_side_Flag[row]==1)                            //起点设置
		 {
			LeftStart_line = L_side[row] + 20;
		 }
		 else
		 {
			 if(L_side_Flag[row+2]==1&&R_side_Flag[row+2]==1)
			 {
				 LeftStart_line = mid_side[row+1];
			 }
			 else
			 {
				 LeftStart_line = mid_side[row] + 20;
			 }
		 }


		 if(R_side_Flag[row]==1)
		 {
				 RightStart_line = R_side[row] - 20;
		 }
		 else
		 {
			 if(L_side_Flag[row+2]==1&&R_side_Flag[row+2]==1)
			 {
				 RightStart_line = mid_side[row+1];
			 }
			 else
			 {
				 RightStart_line = mid_side[row] -20;
			 }
		 }
         if(RightStart_line>170)
           RightStart_line = 94;
         if(LeftStart_line<10)
           LeftStart_line = 94;  

        //*!!!------截止行------!!!*//10
//        if (!dynamic_end_line && row >= 20 && row <= 100 && (((image[row + 4][mid[row + 4]] - image[row][mid[row]]) << 10) / (image[row + 4][mid[row + 4]] + image[row][mid[row]])) > MaxValue ) //pro_threshold
//        {
//            dynamic_end_line = row + 4;
//            break;
//        }
    }
        return 0;
} 


void stop_juisty(uint8 imageInput[MT9V03X_H][MT9V03X_W]) 
{
    uint8 zebra_row = 0;
	
    for (int i = ROAD_START_ROW; i >= ROAD_END_ROW; i--) {
        uint8 zebra_line_count = 0;
        uint8 black_count = 0;
        uint8 white_count = 0;

        for (int j = 0; j < MT9V03X_W - 1; j++) {
            if (imageInput[i][j] <white_thres) { // 黑色
                black_count++;
                if (white_count >= 7 ) {
                    // 如果之前有白色区域，且间隔在允许范围内，则认为找到了一条斑马线
                        zebra_line_count++;
                }
                white_count = 0; // 重置白色计数
            } 
			else 
			{ // 白色
                if (black_count >= 7) {
                    // 如果之前有黑色区域，则认为找到了一条斑马线
                        zebra_line_count++;
                }
                black_count = 0; // 重置黑色计数
                white_count++; // 增加白色计数
            }
        }

        // 检查当前行斑马线的数量
        if (zebra_line_count >= 8) {
            zebra_row++;
        }
    }

    if (zebra_row >= 10) {
		zebra_count++;
		if(stop_state <20)
		{
			stop_flag = 1; /*发车状态*/
			start_flag = 1;
		}
	else if(stop_state > 150)
           start_flag = 2; /*终点停车状态*/
    }
	else stop_flag = 0;
}




void cross_handle()
{
	    uint8 row;
    uint8 num = 0; //拐点数
    int left1[120]={0},right1[120]={0};
    for(int row=110;row>=5;row--)
    {
        left1[row]=3;
        right1[row]=185;
    }

    for(row=ROAD_START_ROW;row>ROAD_END_ROW;row--)//左下拐点
    {
        if(  
//		   row>dynamic_end_line+10
             L_side_Flag[row]==1
            &&L_side_Flag[row+6] ==1 && L_side_Flag[row-6] == 0
            &&L_side_Flag[row+5] ==1 && L_side_Flag[row-5] == 0
            &&L_side_Flag[row+4] ==1 && L_side_Flag[row-4] == 0
            &&L_side_Flag[row+3] ==1 && L_side_Flag[row-3] == 0
            &&Left_Straightline_Count(row,row+15)<5
            &&lost_point_LR>30
            &&row<50
        )
        {
            L_down_point.x = row;
            L_down_flag=1;
            num++;
            break;
        }
        else L_down_flag=0;
     }
    for(row=ROAD_START_ROW;row>ROAD_END_ROW;row--)//左上拐点
    {
        if(
            L_side_Flag[row]==1 //图像从下往上，先丢线，在不丢线
           &&L_side_Flag[row-4]==1
           &&L_side_Flag[row-5]==1
           &&L_side_Flag[row-6]==1
           &&L_side_Flag[row+4]==0
           &&L_side_Flag[row+5]==0
           &&L_side_Flag[row+6]==0
          &&Left_Straightline_Count(row,row-10)<3
          )
        {
            L_up_point.x = row;
            L_up_flag=1;
            num++;
            break;
        }
        else  L_up_flag=0;
    }
   //右边参考左边举一反三
    for(row=ROAD_START_ROW;row>ROAD_END_ROW;row--)//右下拐点
    {
        if( 
			R_side_Flag[row+6]==1
           &&R_side_Flag[row+4]==1
           &&R_side_Flag[row+2]==1
           &&R_side_Flag[row]==1
           &&R_side_Flag[row-6]==1
           &&R_side_Flag[row-4]==1
           &&R_side_Flag[row-2]==1
           &&Right_Straightline_Count(row,row+15)<5
           &&lost_point_LR>30
           &&row<50
           )
        {
            R_down_point.x = row;
            R_down_flag=1;
            num++;
            break;
        }
        else R_down_flag=0;
    }
    for(row=ROAD_START_ROW;row>ROAD_END_ROW;row--)//右上拐点
    {
        if(  R_side_Flag[row]==1
           &&R_side_Flag[row-2]==1
           &&R_side_Flag[row-4]==1
           &&R_side_Flag[row-6]==1
           &&R_side_Flag[row+2]==0
           &&R_side_Flag[row+4]==0
           &&R_side_Flag[row+6]==0
           &&Right_Straightline_Count(row,row-10)<4
           )
        {
            R_up_point.x = row;
            R_up_flag=1;
            num++;
            break;
        }
        else R_up_flag=0;
    }
     //任意找到上下一组两个拐点判断为十字，也可以写成任意找到两个及以上拐点判断为十字
     if((fabs(L_up_point.x - R_up_point.x)<10||fabs(L_down_point.x - R_down_point.x)<10)&&num>=2
		&&lost_point_LR>30)
        {
            if(cross_flag==0)
            {
                cross_flag=1;
            }
        }

     //出十字
    if(lost_point_LR<5&& num <=1)
    {
        cross_flag=0;
    }
    //十字补线
    if(cross_flag==1)
    {
        for(row=ROAD_START_ROW;row>ROAD_END_ROW;row--)
        {
            left1[row]=L_side[row];
            right1[row]=R_side[row];
        }
        if(R_down_flag==1&&L_down_flag==1&&R_up_flag==1&&L_up_flag==1)
        {
            connect_tow_l(L_down_point.x+1,L_up_point.x-1,left1);
            connect_tow_r(R_down_point.x+1,R_up_point.x-1,right1);

        }
        else if(R_down_flag==1&&L_down_flag==1&&R_up_flag==0&&L_up_flag==0)
        {
            connect_tow_l(L_down_point.x+2,60,left1);
            connect_tow_r(R_down_point.x+2,60,right1);
        }
        else if(R_up_flag==1&&L_up_flag==1&&R_down_flag==0&&L_down_flag==0)
        {
            connect_tow_r(ROAD_START_ROW,R_up_point.x-1,right1);
            connect_tow_l(ROAD_START_ROW,L_up_point.x-1,left1);
        }
        else if(R_up_flag==1&&L_up_flag==1&&R_down_flag==1&&L_down_flag==0)
        {
            connect_tow_r(R_up_point.x,R_up_point.x-2,right1);
            connect_tow_l(ROAD_START_ROW,L_up_point.x-2,left1);
        }
        else if(R_up_flag==1&&L_up_flag==1&&R_down_flag==0&&L_down_flag==1)
        {
            connect_tow_r(ROAD_START_ROW,R_up_point.x-2,right1);
            connect_tow_l(L_down_point.x,L_up_point.x-2,left1);
        }

        for(row=ROAD_START_ROW;row>ROAD_END_ROW;row--)
        {
            if(left1[row]<0)left1[row]=0;
            if(left1[row]>188)left1[row]=188;
            if(right1[row]<0)right1[row]=0;
            if(right1[row]>188)right1[row]=188;

            if(left1[row]!=0&&right1[row]!=188)
            {
                mid_side[row]=(left1[row]+right1[row])/2;
            }
            else if(left1[row]!=0&&right1[row]==188)
            {
                mid_side[row]=left1[row]+myroad_width[row]/2;
            }
            else if(left1[row]==0&&right1[row]!=188)
            {

                if(right1[row]>myroad_width[row]/2)
                    mid_side[row]=right1[row]-myroad_width[row]/2;
                else
                    mid_side[row]=0;
            }

            else mid_side[row]=mid_side[row+1];

        }

        for(row=50;row>10;row--)
        {
            if(left1[row]<0)left1[row]=0;
            if(left1[row]>94)left1[row]=94;
            if(right1[row]<0)right1[row]=0;
            if(right1[row]>94)right1[row]=94;
            L_side[row]=left1[row];
            R_side[row]=right1[row];
        }
        //图像显示

    }
//    else {BEEP_Off();}
//    if(cross_flag==1)//防止误判圆环
//    {
//        if(island_L_flag==1||(island_L_flag==2&&round_in==0))island_L_flag=0;
//        else if(island_R_flag==1||(island_R_flag==2&&round_in==0))island_R_flag=0;
//    }	
}

void cross_pointer_justify()          //十字拐点判断
{
	R_down_flag = 0;
	R_up_flag = 0;
	L_down_flag = 0;
	L_up_flag = 0;
	for(int row = ROAD_START_ROW; row >=ROAD_END_ROW; row--)
		{
		            //左下拐点
            if( L_down_flag!=1
				&&L_side_Flag[row]==1
               &&L_side_Flag[row+6] ==1 && L_side_Flag[row-6] == 0
               &&L_side_Flag[row+5] ==1 && L_side_Flag[row-5] == 0
               &&L_side_Flag[row+4] ==1 && L_side_Flag[row-4] == 0
			   &&Left_Straightline_Count(row,row+15)<5
               )
            {
			   L_down_flag = 1;
			   L_down_point.x = row;
			   L_down_point.y = L_side[row];

            }
            //左上角点
            if(L_up_flag!=1&&L_side_Flag[row]==1
               &&L_side_Flag[row+6]==0&&L_side_Flag[row-6]==1
               &&L_side_Flag[row+5]==0&&L_side_Flag[row-5]==1
               &&L_side_Flag[row+4]==0&&L_side_Flag[row-4]==1
               &&Left_Straightline_Count(row-15,row)<5
               )
            {
				L_up_flag = 1;
				L_up_point.x = row;
			    L_up_point.y = L_side[row];
//				for(int i=0;i<15;i++)
//				{
//			   ips200_draw_point(R_side[row+i],row+i, RGB565_BLUE);            //        //
//				}
            }
    //        //右下拐点
            if(R_down_flag!=1&&
				R_side_Flag[row]==1
				&&R_side_Flag[row+6]==1&&R_side_Flag[row-6]==0
                &&R_side_Flag[row+5]==1&&R_side_Flag[row-5]==0
                &&R_side_Flag[row+4]==1&&R_side_Flag[row-4]==0
               &&Right_Straightline_Count(row+15,row)<5
			)
            {
				R_down_flag = 1;
				R_down_point.x = row;
			    R_down_point.y = R_side[row];
//				for(int i=0;i<15;i++)
//				{
//			   ips200_draw_point(R_side[row+i],row+i, RGB565_BLUE);            //        //
//				}
            }
    //        //右上拐点
            if(R_up_flag!=1&&
				R_side_Flag[row]==1
               &&R_side_Flag[row+6]==0&&R_side_Flag[row-6]==1
               &&R_side_Flag[row+5]==0&&R_side_Flag[row-5]==1
               &&R_side_Flag[row+4]==0&&R_side_Flag[row-4]==1
               &&Right_Straightline_Count(row-15,row)<5
               )
            {
				R_up_flag = 1;
				R_up_point.x = row;
			    R_up_point.y = R_side[row];
//				for(int i=0;i<15;i++)
//				{
//			   ips200_draw_point(R_side[row+i],row+i, RGB565_BLUE);            //        //
//				}
            }
		}
	/*左边界补线*/
	if(L_down_flag == 1&&L_up_flag ==1)    
	{
		linear_fit(ROAD_START_ROW,L_down_point.x,&k1,&b1,1);
	}
	else if(L_down_flag == 1&&L_up_flag == 0)
	{
		linear_fit(ROAD_START_ROW,L_down_point.x,&k1,&b1,1);
	}
	else if(L_down_flag == 0&&L_up_flag == 1)
	{
		linear_fit(L_up_point.x,ROAD_END_ROW,&k1,&b1,1);
	}
	
	/*右边界补线*/
	if(R_down_flag == 1&&R_up_flag ==1)    
	{
		linear_fit(ROAD_START_ROW,R_down_point.x,&k2,&b2,2);
	}
	else if(R_down_flag == 1&&R_up_flag == 0)
	{
		linear_fit(ROAD_START_ROW,R_down_point.x,&k2,&b2,2);
	}
	else if(R_down_flag == 0&&R_up_flag == 1)
	{
		linear_fit(R_up_point.x,ROAD_END_ROW,&k2,&b2,2);
	}
}


/********************十字补线************************/
void connect_tow_l(int hang_start,int hang_end,int p[])
{
  float temp=0;
  int hang;
  if((hang_end>0)&&(hang_start>0)&&(hang_start<=ROAD_START_ROW)&&(hang_end<=ROAD_START_ROW))    //防止数组数量不足卡死
    {
      if(hang_start>hang_end&&hang_start!=hang_end)
        {
            if(p[hang_start]>=0)
              {
                  temp=-(float)(p[hang_start]-p[hang_end])/(float)(hang_start-hang_end);
                  for(hang=hang_start;hang>hang_end;hang--)
                  p[hang]=(int)(p[hang_start]+temp*(hang_start-hang));

              }
        }
    }
}

void connect_tow_r(int hang_start,int hang_end,int p[])
{
  float temp=0;
  int hang;
  if((hang_end>0)&&(hang_start>0)&&(hang_start<=ROAD_START_ROW)&&(hang_end<=ROAD_START_ROW))    //防止数组数量不足卡死
    {
      if(hang_start>hang_end&&hang_start!=hang_end)
        {
               if(p[hang_start]<=188)
                {
                   temp=-(float)(p[hang_start]-p[hang_end])/(float)(hang_start-hang_end);
                   for(hang=hang_start;hang>hang_end;hang--)
                   p[hang]=(int)(p[hang_start]+temp*(hang_start-hang));
                }



        }
    }
}


/*左环岛处理*/
int same_err = 0 ;   //出环保持同样的打脚

void L_island_handle()
{
	island_L_flag = 0;
	island_M_flag = 0;
	island_H_flag = 0;
	island_exit_flag = 0;
	int count_L = 0;
	int count_M = 0;
	int count_H = 0;
	int count_exit = 0;

	if(island_flag_L)
	angle_change += fabs(angle_bianhua); //检测角度变化
	for(int i = ROAD_START_ROW-3; i >=ROAD_END_ROW+3; i--)
		{
			/*左环下角点*///下黑上白为左下拐点,且点左右俩侧均为白色
			if(i<90&&i>20&&
			(L_side_Flag[i+5] == 1&&L_side_Flag[i+4] == 1&& L_side_Flag[i+3] == 1
			&&L_side_Flag[i-5] == 0&& L_side_Flag[i-4] ==0&& L_side_Flag[i-3] ==0)
			&& island_L_flag != 1
            && lost_point_L>30
            && lost_point_R<10
            &&Left_Straightline_Count(i,i+20)<6
            &&Right_Straightline_Count(i-20,i+20)<6
			)
			{  
				count_L++;
				if(count_L>5)
				{
				island_L_flag = 1;
			    island_L_point.x = i+1;
			    island_L_point.y = L_side[i];
				}
            ips200_draw_line(0, island_L_point.x, 240-1,island_L_point.x, RGB565_BLUE);
			}

			/*左环中角点*///根据边界趋势判断
			if(
				(
				L_side[i+5]<L_side[i+4] 
				&& L_side[i+4]<L_side[i+3] 
				&& L_side[i+3]<L_side[i+2] 
				&& L_side[i+2]<L_side[i+1] 
                
				&& L_side[i-1]>L_side[i+1] 
				&& L_side[i-2]>L_side[i-1] 
				&& L_side[i-3]>L_side[i-2] 
				&& L_side[i-4]>L_side[i-3] 
                && L_side_Flag[i] ==1
				)
				&& island_M_flag!=1
                &&Left_Straightline_Count(i-10,i+10)>8
                &&Right_Straightline_Count(i-20,i+20)<8
			)
			{  
				count_M++;
				if(count_M>3)
				{
				island_M_flag = 1;
			    island_M_point.x = i;
			    island_M_point.y = L_side[i];
				}
              ips200_draw_line(0, island_M_point.x, 240-1,island_M_point.x, RGB565_BLUE);
			}
			
			/*左环上角点*///上黑下白为左上拐点,且点左右俩侧均为白色
			if(
			L_side_Flag[i]== 0&&
			L_side_Flag[i-5] == 1&&L_side_Flag[i-4] == 1&& L_side_Flag[i-3] == 1
			&&L_side_Flag[i+4] == 0&& L_side_Flag[i+3] ==0&& L_side_Flag[i+2] ==0
			&& island_H_flag != 1
            &&lost_point_L-lost_point_R>20
			)
			{  
				count_H++;
				if(count_H>4)
				{
				island_H_flag = 1;
			    island_H_point.x = i;
			    island_H_point.y = L_side[i];
                ips200_draw_line(0, island_H_point.x, 240-1,island_H_point.x, RGB565_BLUE);
                }
			}

			/*出环点*////上黑下白为左上拐点,且点左右俩侧均为白色
			if(lost_point_LR>30&&
				(R_side_Flag[i+5] == 1&&R_side_Flag[i+4] == 1&& R_side_Flag[i+3] == 1
				&&R_side_Flag[i-5] == 0&& R_side_Flag[i-6] ==0&& R_side_Flag[i-7] ==0)
			  &&island_exit_flag != 1
			  )
			  {
				 count_exit++;
				 if(count_exit>5)
				 {
				island_exit_flag = 1;
			    island_exit_point.x = i;
			    island_exit_point.y = R_side[i];
				 }
                 ips200_draw_line(0, island_exit_point.x, 240-1,island_exit_point.x, RGB565_BLUE);
			  }
	}
	
    //判断左环标志位
    if(lost_point_L>30&&lost_point_L<10&&(island_L_flag||island_M_flag))
    {
        island_flag_L = 1 ;
    }
    

    /*状态1和2,右边-路宽*/
	if(island_state==0&&island_L_flag==1&&lost_point_L>30&&lost_point_R<10 )    //检测到环下点拉线直行，选择
	{
		island_state = 1; //准备进入圆环	
	}	
	else if(island_state==1&&island_M_flag == 1)    //进入环岛
	{
		island_state = 2; //准备进入圆环	
	}	
    
    /*状态3,左边-路宽*/
	else if(island_state==2&&(island_H_flag == 1||island_M_flag == 0)) //准备拉线入圆
	{
		if(R_side_Flag[20] ==1 )
		k3 = (island_H_point.y-R_side_Flag[20])/(island_H_point.x-20);
		else k3 = 2;
		b3 = island_H_point.y- k3*island_H_point.x;
		island_state = 3; //拉线进入圆环
	}

    /*检测入环转向角，大于某一值则入环，正常循迹*/
	else if(island_state==3&&angle_change>20 )
	{
		island_state = 4; //进入圆环，不做处理
	}

    /*出环检测*/
	else if(island_state==4&&island_exit_flag ==1&&lost_point_LR>40&&angle_change>80)
	{
		island_state = 5; //拉线出圆环
	}

    /*右边界减去路宽出环*/
	else if(island_state==5&&lost_point_R<10&&lost_point_L>40)
	{
		island_state = 6;
		island_flag_L =0 ;    //直线出环
        angle_change = 0 ;
	}

    else if(island_state==6&&lost_point_L<10&&lost_point_R<10)
	{
		island_state = 7;
		island_flag_L =0 ;         //出环成功
        angle_change = 0 ;
	}
	for(int i = ROAD_START_ROW; i >=ROAD_END_ROW; i--)
		  {
			switch(island_state)
			{
				case 0:{
						 mid_side[i]=(L_side[i]+R_side[i])/2;
				}  break;
							
				case 1:{
							mid_side[i] = R_side[i]-myroad_width[i]/2+ 5;
				}	break;
				
				case 2:{
							mid_side[i] = R_side[i]-myroad_width[i]/2 +5;
				}	break;
				
				
				case 3:{  
							mid_side[i] = L_side[i]+myroad_width[i]/2-5;
				}break;
						
				case 4:{
//						mid_side[i]=(L_side[i]+R_side[i])/2;  //正常弯道不做处理
						}
							break;
						
				case 5:{
																//出环岛保持相同打脚
						}
						break;
				case 6:{
							mid_side[i] = R_side[i]-myroad_width[i]/2+6;; //出环岛右边补
							island_state = 0;
                            island_flag_L = 0 ;
						}
						break;
                case 7:{
							island_state = 0;
                            island_flag_L = 0 ;
						}
						break;
				default:break;
			}
	}
}


/*右环岛处理*/

void R_island_handle()
{
	island_L_flag = 0;
	island_M_flag = 0;
	island_H_flag = 0;
	island_exit_flag = 0;
	int count_L = 0;
	int count_M = 0;
	int count_H = 0;
	int count_exit = 0;

	if(island_flag_R)
	angle_change += fabs(angle_bianhua); //检测角度变化
	for(int i = ROAD_START_ROW-3; i >=ROAD_END_ROW+3; i--)
		{
			/*左环下角点*///下黑上白为左下拐点,且点左右俩侧均为白色
			if(i<90&&i>20&&
			(R_side_Flag[i+5] == 1&&R_side_Flag[i+4] == 1&& R_side_Flag[i+3] == 1
			&&R_side_Flag[i-5] == 0&& R_side_Flag[i-4] ==0&& R_side_Flag[i-3] ==0)
			&& island_L_flag != 1
            && lost_point_R>30
            && lost_point_L<10
            &&Left_Straightline_Count(i-20,i+20)<6
            &&Right_Straightline_Count(i,i+20)<6
			)
			{  
				count_L++;
				if(count_L>5)
				{
				island_L_flag = 1;
			    island_L_point.x = i+1;
			    island_L_point.y = R_side[i];
				}
            ips200_draw_line(0, island_L_point.x, 240-1,island_L_point.x, RGB565_BLUE);
			}

			/*右环中角点*///根据边界趋势判断
			if(
				(
				R_side[i+5]<R_side[i+4] 
				&& R_side[i+4]<R_side[i+3] 
				&& R_side[i+3]<R_side[i+2] 
				&& R_side[i+2]<R_side[i+1] 
                
				&& R_side[i-1]>R_side[i+1] 
				&& R_side[i-2]>R_side[i-1] 
				&& R_side[i-3]>R_side[i-2] 
				&& R_side[i-4]>R_side[i-3] 
                && R_side_Flag[i] ==1
				)
				&& island_M_flag!=1
                &&Left_Straightline_Count(i-20,i+20)<8
                &&Right_Straightline_Count(i-10,i+10)>8
			)
			{  
				count_M++;
				if(count_M>3)
				{
				island_M_flag = 1;
			    island_M_point.x = i;
			    island_M_point.y = R_side[i];
				}
              ips200_draw_line(0, island_M_point.x, 240-1,island_M_point.x, RGB565_BLUE);
			}
			
			/*左环上角点*///上黑下白为左上拐点,且点左右俩侧均为白色
			if(
			R_side_Flag[i]== 0&&
			R_side_Flag[i-5] == 1&&R_side_Flag[i-4] == 1&& R_side_Flag[i-3] == 1
			&&R_side_Flag[i+4] == 0&& R_side_Flag[i+3] ==0&& R_side_Flag[i+2] ==0
			&& island_H_flag != 1
            &&lost_point_R-lost_point_L>20
			)
			{  
				count_H++;
				if(count_H>4)
				{
				island_H_flag = 1;
			    island_H_point.x = i;
			    island_H_point.y = R_side[i];
                ips200_draw_line(0, island_H_point.x, 240-1,island_H_point.x, RGB565_BLUE);
                }
			}

			/*出环点*////上黑下白为左上拐点,且点左右俩侧均为白色
			if(lost_point_LR>30&&
				(L_side_Flag[i+5] == 1&&L_side_Flag[i+4] == 1&& L_side_Flag[i+3] == 1
				&&L_side_Flag[i-5] == 0&& L_side_Flag[i-6] ==0&& R_side_Flag[i-7] ==0)
			  &&island_exit_flag != 1
			  )
			  {
				 count_exit++;
				 if(count_exit>5)
				 {
				island_exit_flag = 1;
			    island_exit_point.x = i;
			    island_exit_point.y = L_side[i];
				 }
                 ips200_draw_line(0, island_exit_point.x, 240-1,island_exit_point.x, RGB565_BLUE);
			  }
	}
	
    //判断左环标志位
    if(lost_point_R>30&&lost_point_L<10&&(island_L_flag||island_M_flag))
    {
        island_flag_L = 1 ;
    }

    /*状态1和2,右边-路宽*/
	if(island_state==0&&island_L_flag==1&&lost_point_R>30&&lost_point_L<8 )    //检测到环下点拉线直行，选择
	{
		island_state = 1; //准备进入圆环	
	}	
	else if(island_state==1&&island_M_flag == 1)    //进入环岛
	{
		island_state = 2; //准备进入圆环	
	}	
    /*状态3,左边-路宽*/
	else if(island_state==2&&(island_H_flag == 1||island_M_flag == 0)) //准备拉线入圆
	{
		if(R_side_Flag[20] ==1 )
		k3 = (island_H_point.y-R_side_Flag[20])/(island_H_point.x-20);
		else k3 = 2;
		b3 = island_H_point.y- k3*island_H_point.x;
		island_state = 3; //拉线进入圆环
	}

    /*检测入环转向角，大于某一值则入环，正常循迹*/
	else if(island_state==3&&angle_change>20 )
	{
		island_state = 4; //进入圆环，不做处理
	}

    /*出环检测*/
	else if(island_state==4&&island_exit_flag ==1&&lost_point_LR>40&&angle_change>80)
	{
		island_state = 5; //拉线出圆环
	}

    /*右边界减去路宽出环*/
	else if(island_state==5&&lost_point_L<10&&lost_point_R>30)
	{
		island_state = 6;
        angle_change = 0 ;
	}
        /*右边界减去路宽出环*/
	else if(island_state==6&&lost_point_L<10&&lost_point_R<10)
	{
		island_state = 7;
		island_flag_R =0 ;         //出环成功
        angle_change = 0 ;
	}

	for(int i = ROAD_START_ROW; i >=ROAD_END_ROW; i--)
		  {
			switch(island_state)
			{
				case 0:{
						 mid_side[i]=(L_side[i]+R_side[i])/2;
				}  break;
							
				case 1:{
							mid_side[i] = L_side[i]+myroad_width[i]/2- 10;
				}	break;
				
				case 2:{
							mid_side[i] = L_side[i]-myroad_width[i]/2 -10;
				}	break;
				
				
				case 3:{  
							mid_side[i] = R_side[i]-myroad_width[i]/2+10;
				}break;
						
				case 4:{
//						mid_side[i]=(L_side[i]+R_side[i])/2;  //正常弯道不做处理
						}
							break;
						
				case 5:{
																//出环岛保持相同打脚
						}
						break;
				case 6:{
							mid_side[i] = L_side[i]+myroad_width[i]/2+6;; //出环岛右边补
							island_state = 0;
                            island_flag_L = 0 ;
						}
						break;
                case 7:{
							island_state = 0;
                            island_flag_R = 0 ;
						}
						break;
				default:break;
			}
	}
}

void element_check()
{
	/*十字检测*/
	if(lost_point_LR>20 )  //左右俩侧同时丢线,初步为十字
	{ 
	  cross_flag = 1;	
	  zero_flag = 0;
      		
	  stop_state++;  
	}
	/*左环检测*/
	else if( lost_point_L>25 && lost_point_R <5)
	{ 
	  cross_flag = 0;
	  island_flag_L = 1;
	  zero_flag = 0;	
	  stop_state++;
	  island_process = 1;       //进入环岛处理过程
	}
	/*右环检测*/
	else if( lost_point_L<5 && lost_point_R >25)
	{ 
	  cross_flag = 0;
	  island_flag_R = 1;
	  zero_flag = 0;	
	  stop_state++;
	  island_process = 1;
	}
//	else if(stop_flag == 1)
//	{
//	}
	/*直弯道行驶*/
	else 
	{ 
	  cross_flag = 0;
	  zero_flag = 1;
	}	
}


/*加权得到中点值*/
uint8 midvalue_last = 94;
uint8 midvalue_now = 94;


uint8 midvalue_get()       //中线加权
{
	uint8 midvalue = 0;
	uint16 weight_sum = 0;
	uint32 midvalue_sum = 0;
		for(int i=head_line;i<=head_end;i++)
		{
			midvalue_sum += mid_side[i];
			weight_sum += 1;
		}
	midvalue_now = (midvalue_sum /weight_sum) ;
	if(fabs(midvalue_now-midvalue_last)>10)
	midvalue = (uint8)(0.4*midvalue_last+0.6*midvalue_now);	
	else
	midvalue = (uint8)(0.3*midvalue_last+0.7*midvalue_now);
	midvalue_last = midvalue_now;
	return midvalue;
}

int err_cal()
{
    int i=0;
    int mid=0;
	mid = midvalue_get();
  //常规寻线
 if(island_state == 4)
 {
	 same_err = mid-90;   //出环保持同样的打脚
 }
 /*出环岛第5个状态保持相同打脚*/
 if(island_state == 5)
 return same_err;
 else
 return (mid-90);
}






void Vertical_Filtering(void)//纵向滤波         根据前瞻来择
{
    int threshold_ver = 20;

    for(uint8 row = 55;row >= 5;row--)
    {
        if(fabs(L_side[row-1]-L_side[row])>=threshold_ver
                && fabs(L_side[row+1]-L_side[row])>=threshold_ver)
            L_side[row] = 0.5*(L_side[row-1] + L_side[row+1]);

        if(fabs(R_side[row-1]-R_side[row])>=threshold_ver
                && fabs(R_side[row+1]-R_side[row])>=threshold_ver)
            R_side[row] = 0.5*(R_side[row-1] + R_side[row+1]);
    }
}


/*判断某边边线在给定范围内是不是丢线      0左边    1右边*/              
uint8 lost_line(uint8 start,uint8 final,uint8 type)
{
    uint8 i;
	uint8 num;    //丢线数
    if(type==0)
    {
        for(i=start;i<=final;i++)
        {
            if(L_side_Flag[i]==0)
            {
                num++;
            }
        }
        return num;
    }
    else
    {
        for(i=start;i<=final;i++)
        {
            if(R_side_Flag[i]==0)
            {
                num++;
            }
        }
        return num;
    }
}


/*使用二乘法计算某段边线的斜率*/
float erchengfa(uint8 startline,uint8 endline,uint8 type)
{
  uint8 i=0,num=0,start=0;
  int sumX=0,sumY=0,sumXY=0,sumX2=0;
  float a=0;

    start = startline;
    for(i=startline;i<=endline;i++)
    {
        if(type==0)
        {
            if(L_side_Flag[i]!=1) start = start + 1;
        }
        else if(type==1)
        {
            if(R_side_Flag[i]!=1) start = start + 1;
        }

    }

    if(start>=endline||endline-start < 2)    
	return  0.0f; //此处可能是判不到flag2的原因

    else
    {
        for(i=start;i<=endline;i++)
        {
            num++;
            sumX+=i;
            sumX2 += i*i;
            if(type==0)
            {
                sumXY += i*L_side[i];
              sumY+=L_side[i];
            }
            else if(type==1)
            {
                sumXY += i*R_side[i];
                sumY+=R_side[i];
            }
        }
        a = -(float)(num*sumXY - sumX*sumY)/(num*sumX2 - sumX*sumX);
        return a;
    }
}
/*左侧判断进入拐点侧有边界处是否为直线*/     //辅助判断拐点
uint8 Left_Straightline_Count(uint8 start_row,uint8 end_row)
{
    float Line_fitting_k=0;
    uint8 error_row=0;
    uint8 row=0;
    Line_fitting_k=(float)(R_side[start_row]-R_side[end_row])/(start_row-end_row);//负值
    if(L_side_Flag[start_row]==0||L_side_Flag[end_row]==0)
        error_row = 100;
    else
    {
      for(row=start_row-1;row<end_row;row++)
      if(fabs(L_side[row]-(Line_fitting_k*(row-start_row)+L_side[start_row]))>=8)
          error_row++;
    }
  return error_row;
}

/*右侧判断进入拐点侧有边界处是否为直线*/     //辅助判断拐点
uint8 Right_Straightline_Count(uint8 start_row,uint8 end_row)
{
    float Line_fitting_k=0;
    uint8 error_row=0;
    uint8 row=0;
    Line_fitting_k=(float)(R_side[start_row]-R_side[end_row])/(start_row-end_row);//负值
    if(R_side_Flag[start_row]==0||R_side_Flag[end_row]==0)
        error_row = 100;
    else
    {
      for(row=start_row-1;row<end_row;row++)
      if(fabs(R_side[row]-(Line_fitting_k*(row-start_row)+R_side[start_row]))>=5)
          error_row++;
    }
  return error_row;
}

/*无线串口传路宽*/
void img_printf(void)
{
    char bufff[20];
    wireless_uart_send_string("image_start\r\n");
    for (int i = ROAD_END_ROW; i < ROAD_START_ROW; i++)
    {
        intTostr(R_side[i] - L_side[i], bufff);
        wireless_uart_send_byte(bufff[0]);
        wireless_uart_send_byte(bufff[1]);
        wireless_uart_send_byte(bufff[2]);
        wireless_uart_send_string("  ,");
    }
    wireless_uart_send_string("image_start\r\n");
}

/*数据类型转换*/
int intTostr(int m, char str[])
{
    int i = 0;
    int j = 1;
    int k = 0;
    char c;
    if (m < 0)
        str[i++] = '-';
    m = m > 0 ? m : -m;
    while (m > 0)
    {
        str[i] = '0' + m % 10;
        m = m / 10;
        i++;

    }
    if (str[0] == '-')
        j = 1;
    else
        j = 0;
    k = i - 1;
    while (j < k)
    {
        c = str[j];
        str[j] = str[k];
        str[k] = c;
        j++;
        k--;
    }
    str[i] = '\0';
    return i - 1;
}

//最小二乘法       type = 1为左拟合，type为2为右拟合
void linear_fit(int start_row,int end_row,float *k, float *b,int type) 
{
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_x2 = 0.0;

	if(type ==1 )
    for (int i = start_row; i <=end_row; i--) {
        sum_x += i;
        sum_y += L_side[i];
        sum_xy += i *L_side[i];
        sum_x2 += i * i;
    }
	else if(type ==2)
	for (int i = start_row; i <=end_row; i--) {
        sum_x += i;
        sum_y += R_side[i];
        sum_xy += i *R_side[i];
        sum_x2 += i * i;
    }

    // 计算斜率 m 和截距 b
    *k = ((end_row-start_row+1) * sum_xy - sum_x * sum_y) / ((end_row-start_row+1) * sum_x2 - sum_x * sum_x);
    *b = (sum_y - (*k) * sum_x) /(end_row-start_row+1);
}


          /*寻找最长白列*/

uint8 start_col=0,end_col=0;
void search_longest_white_col(void)
{
      int  white_length_row[18],col_count=0;
      int  white_row_temp_max=59;
      static int  last_row[3]={0};
      int  sum_col=0;
      for(int i=0;i<18;i++)
      {
          white_length_row[i]=59;
      }

    start_col=(L_side[ROAD_START_ROW]>3)?L_side[ROAD_START_ROW]:5;
    end_col=(R_side[ROAD_START_ROW]<185)?R_side[ROAD_START_ROW]:185;
    for(int col=start_col; col<=end_col;col+=5)
    {
        for(int row=ROAD_START_ROW;row>ROAD_END_ROW;row--)//9
        {
             if(row<ROAD_START_ROW&&image[row][col]<40&&image[row-1][col]<40&&image[row][col-2]<40)//如果一开始是黑色像素直接不判断，没有白列
                 {
                  break;
                 }
             if (image[row][col]>=40&&((((int16_t)image[row][col] - (int16_t)image[row-4][col]))*1000 / (image[row][col] + image[row-2][col] + 1)) > MaxValue*1000)//灰度差比和找纵向跳变边界
             {
                  white_length_row[col_count]=row-1;
                  col_count++;
                  break;
             }
             else if(row<=9)
             {
                 white_length_row[col_count]=row;
                 col_count++;
                 break;
             }

        }
    }


           for(int i=0;i<18;i++)
           {
               if(white_length_row[i]<=white_row_temp_max)
                   white_row_temp_max=white_length_row[i];
           }
           int num=0;
           for(int i=0;i<18;i++)
           {
               if(white_length_row[i]==white_row_temp_max)
               {
                   sum_col+=(i+1)*5;
                   num++;
               }
           }


           if(num>=3)
           {
               for(int i=0;i<18;i++)
                 {
                     if(white_length_row[i]==white_row_temp_max)
                     {
                        sum_col=sum_col-(i+1)*5;
                        break;
                     }

                 }
               for(int i=17;i>0;i--)
                {
                    if(white_length_row[i]==white_row_temp_max)
                    {
                       sum_col=sum_col-(i+1)*5;
                       break;
                    }

                }
               last_row[2]=last_row[1];
               last_row[1]=last_row[0];
               last_row[0]=sum_col/(num-2);
               max_white_col=last_row[0]*0.6+last_row[1]*0.3+last_row[2]*0.1;

           }
           else
             {

                  last_row[2]=last_row[1];
                  last_row[1]=last_row[0];
                  last_row[0]=sum_col/num+3;
                  max_white_col=last_row[0]*0.6+last_row[1]*0.3+last_row[2]*0.1;

             }

                  max_white_row=white_row_temp_max;
		 }


/*找连续白行*/
uint8 find_longest_white_row(uint8 start_row,uint8 select )
{
    if(start_row>59)start_row=59;
    else if(start_row<1)start_row=1;
    if(select==0)
    {

        for(uint8 row=start_row;row>dynamic_end_line;row--)
        {
            if(L_side_Flag[row]==0&&R_side_Flag[row]==0)
            {
                return 93;
            }
            else if(L_side_Flag[row]==0&&R_side_Flag[row]==1)
            {
                if(R_side[row]>myroad_width[row]*1.2)
                {
                    return R_side[row];
                }
            }
            else if(row==dynamic_end_line-1)
                return 0;

        }

    }
    else if(select==1)
    {
        for(uint8 row=start_row;row>dynamic_end_line;row--)
			{
				if(R_side_Flag[row]==0&&L_side_Flag[row]==0)
				{
					return 93;
				}
				else if(R_side_Flag[row]==0&&L_side_Flag[row]==1)
				{
					if(94-L_side[row]>myroad_width[row]*1.2)
					{
						return 94-L_side[row];

					}
				}
				if(row==dynamic_end_line-1)
					return 0;
			}
    }
    return 0;
}

/*右边线用二乘法判断是不是直线*/
//其结果为认定不属于直线的行数，如果为100一定不是直线
uint8 RightStraightLineCount(uint8 start_row,uint8 final_row)
{
    float Line_fitting_k=0;
    uint8 row=0;
    uint8 error_row=0;
    Line_fitting_k=(float)(R_side[start_row]-R_side[final_row])/(start_row-final_row);
    if(R_side_Flag[start_row]==0||R_side_Flag[final_row]==0)
        error_row = 100;
    else
    {
        for(row=start_row-1;row<final_row;row++)
        if(fabs(R_side[row]-(Line_fitting_k*(row-start_row)+R_side[start_row]))>=5)
        error_row++;
    }
  return error_row;
}
/*左边线用二乘法判断是不是直线*/
uint8 LeftStraightLineCount(uint8 start_row,uint8 final_row)
{
    float Line_fitting_k=0;
    uint8 error_row=0;
    uint8 row=0;
    Line_fitting_k=(float)(L_side[start_row]-L_side[final_row])/(start_row-final_row);
    if(L_side_Flag[start_row]==0||L_side_Flag[final_row]==0)
        error_row = 100;
    else
    {
      for(row=start_row-1;row<final_row;row++)
      if(fabs(L_side[row]-(Line_fitting_k*(row-start_row)+L_side[start_row]))>=5)
          error_row++;
  }

  return error_row;

}


uint8 left_round_flag = 0; //
int16 road_left = 0;
int16 road_right = 0;
uint8 round_in = 0;
uint8 ready = 0;
float ready_angle = 0 ;     //入环前角度记录
int L_island_mid = 0 ;  //左环岛边线斜率突变行
//

//void L_island_handle()
//{
//    int count;
//    //直线进入
//    if(left_round_flag<2&&(lost_point_L-lost_point_R>20)&&lost_point_R<10)
//    {
//        for(int i = ROAD_START_ROW-3; i >=ROAD_END_ROW+3; i--)
//		{
//			
//			if(i<70&&i>15&&
//			(L_side_Flag[i+10] == 1&&L_side_Flag[i+8] == 1&& L_side_Flag[i+6] == 1
//            L_side_Flag[i+4] == 1&&L_side_Flag[i+2] == 1&& L_side_Flag[i] == 1
//            L_side_Flag[i-2] == 1&&L_side_Flag[i-4] == 1&& L_side_Flag[i-6] == 1&&L_side_Flag[i-8] == 0
//            )
//            &&Left_Straightline_Count(i,i+20)<6
//            &&Right_Straightline_Count(i-20,i+20)<6
//			)
//			{  
//				count++;
//				if(count>2)
//				{
//                    left_round_flag = 1;
//                    count = 0 ;
//				}
//            }

//			if(      L_side[i+8]<L_side[i+6] 
//                    && L_side[i+6]<L_side[i+4] 
//                    && L_side[i+4]<L_side[i+2] 
//                    && L_side[i+2]<L_side[i] 

//                    && L_side[i-2]<L_side[i] 
//                    && L_side[i-4]<L_side[i-2] 
//                    && L_side[i-6]<L_side[i-4] 
//                    && L_side[i-8]<L_side[i-6] 
//                    && L_side_Flag[i] ==1
//                    && i<60
//                    && i>20
//                    && left_round_flag == 1
//			)
//			{  
//              	count++;
//				if(count>2)
//				{
//                    left_round_flag = 2;
//                    round_in==1;
//                    ready_angle = alol_real;
//                    angle_change = 0;
//                    count = 0 ;
//				}
//              ips200_draw_line(0, island_M_point.x, 240-1,island_M_point.x, RGB565_BLUE);
//			}
//        }
//    }

//    //入环判断2
//	if(                                  
//		 (Right_Straightline_Count(30,80)<8||lost_point_R<10)
//		 &&(Left_StraightLine_Count(30,80)>15||lost_point_L>25)
//		 &&find_arc(20,100,0)
//	)
//	 {
//				 road_left=0;
//				 road_right=0;
//				 left_round_flag=2;
//				 cross_flag=0;
//				 angle_z= 0;
//				 round_in=1;
//                 ready_angle = alol_real;
//                 angle_change = 0;
//	//           BEEP_On();
//	 }

///*flag1补线*/   

//  if(left_round_flag==1)
//  {
//      for(int row=18;row<=100;row++)
//       {
//           mid_side[row] = R_side[row] - myroad_width[row]/2-6;
//           if(R_side[row] <myroad_width[row]/2-1)
//             mid_side[row]=0;
//       }
//   //相当于此处直接用正常扫线
//   if(road_left+road_right>30000)
//      {
//          road_left=0;
//          road_right=0;
//          left_round_flag=0;//可能是在这里清除的
//      }
//  }

////flag2 入环补线
//   if(left_round_flag==2)
//  {
//      if(L_side[60]>8&&
//		   ready==0)
//      {
//       ready=1;
//       }//40  

// //round_in补线
// /*
//      if(road_right+road_left>40000 )
//      {
//          if(angle_z>-20)
//          {
//              left_round_flag=0;//相当于保护防误判

//          }
//      }
//*/
//      if(fabs(alol_real-alol_ready)<30) //还未完全入环
//      {
//          if(round_in==0)
//          {
//              for(int row=20;row<=110;row++)
//              {
//                  mid_side[row] = R_side[row] - myroad_width[row]/2 -10;
//                  if(R_side[row] <myroad_width[row]/2-3)mid_side[row]=0;
//              }
//          }
//          if(round_in==1)
//          {
//              //方法一循左线
//              for(int row=50;row>18;row--)
//              {
//                   mid_side[row] = L_side[row] + myroadwidth[row]/2 - 8;//-4
//                   if(mid_side[row]>94)mid_side[row]=94;
//              }
//            }
//       }
//      else if(fabs(alol_real-alol_ready)>35)
//      {
//            //圆环中正常循迹,按正常赛道循迹
//            if(fabs(alol_real-alol_ready)>150)//武大跑的180
//            {
//                round_servo_flag=1;
//            }
//      }
//      /*出环阶段*/
//      else if((fabs(alol_real-alol_ready)>150 && fabs(alol_real-alol_ready<230))||lost_point_LR>30)  //出环阶段//350   230  235
//      {

//          uint8 left_point_flag=0;
//          close_line_flag=1;
//          for(int row=50;row>20;row--)
//          {
//             if(R_side_Flag[row]==1&&row>dynamic_end_line+5
//                &&R_side_Flag[row]==1&&R_side_Flag[row+2]==1&&R_side_Flag[row+4]==1
//                &&(R_side[row-2] - R_side[row])>0
//                &&(R_side[row-3] - R_side[row])>0
//                &&(R_side[row-4] - R_side[row])>0
//                &&(R_side[row-5] - R_side[row])>0
//                &&(R_side[row] - R_side[row+3])<0
//                &&(R_side[row] - R_side[row+2])<0
//                &&(R_side[row] - R_side[row+2])<0
//                &&(R_side[row-4] - R_side[row-2])*(R_side[row] - R_side[row+3])<=0
//                &&R_side[row]>30 && R_side[row]<93)
//                {
//                  left_round_rightpoint=row;
//                  left_point_flag=1;
//                  break;
//                }
//              else left_point_flag=0;
//          }

//                  unsigned char right2[60]={0};


//                 if(dynamic_end_line<20)
//                 {
//                     connect_left_round(left_round_rightpoint,20,right2);
//                     for(int row=left_round_rightpoint;row>=20;row--)
//                     {
//                             R_side[row]=right2[row];
//                             if(R_side[row]>width[row]/2)mid_side[row] = R_side[row]-width[row]/2+3;
//                             else mid_side[row]=0;

//                     }
//                 }

//                 else
//                 {
//                     connect_left_round(left_round_rightpoint,dynamic_end_line,right2);
//                     for(int row=left_round_rightpoint;row>dynamic_end_line;row--)
//                     {
//                              R_side[row]=right2[row];
//                              if(R_side[row]>width[row]/2)mid_side[row] = R_side[row]-width[row]/2+3;
//                              else mid_side[row]=0;

//                      }
//                 }
//      }
//      else if(angle_z<-angle_bs[1] &&angle_z>-335 )
//      {
//          round_servo_flag=2;
//      }
//      else if(angle_z<-335 )
//      {
//          road_left=0;
//          road_right=0;
//          round_in=0;
//          ready=0;
//          err_sum=0;
//          round_servo_flag=0;
//          times=0;
//          close_line_flag=0;
//          left_round_flag=3;
//      }
//   }
//  else if(left_round_flag==3)
//  {
//      if(road_right+road_left<20000)
//      {
//          for(row=20;row<=50;row++)
//          {
//              mid_side[row] = R_side[row] - myroad_width[row]/2;
//              if(mid_side[row]>94)mid_side[row]=94;
//              if(R_side[row]<myroad_width[row]/2)mid_side[row]=0;
//          }
//      }
//      else if(road_right+road_left>20000)
//      {
//          road_left=0;
//          road_right=0;
//          num_right++;
//          left_round_flag=0;
//          test_flag=0;
//          angle_z=0;
//          order_flag=1;
//      }
//  }
//}

///********
// * arc_count[0]底部丢线计数
// * arc_count[1]底部第一次跳变行所在
// * arc_count[2]圆环下半部分计数
// * arc_count[3]圆环下半部分跳变所在行
// * arc_count[4]圆环中间不变计数
// * arc_count[5]圆环中间跳变所在行
// * arc_count[6]圆环上半部分计数
// * arc_count[7]圆环上半部分跳变所在行
//*******/

//uint8 find_arc(uint8 start_row,uint8 end_row,uint8 select)
//{
//   int arc_count[8]={0};
//   if(start_row<dynamic_end_line)start_row=dynamic_end_line;

//   if(lost_point_L>20)
//   {
//       switch(select)
//           {
//               case 0:
//               {
//                   for(int row=end_row;row>=start_row;row--)
//                   {
//                      if(L_side_Flag[row]!=0&&L_side_Flag[row+2]!=0)
//                      {
//                          arc_count[1]=row;      //环下面开始行
//                          break;
//                      }
//                      else
//                      {
//                          arc_count[0]++;  //记录环下半部分丢线情况
//                          if(arc_count[0]>end_row-start_row-10)return 0;
//                      }
//                   }

//                   if(arc_count[1]!=0) 
//                   {
//                       for(int row=arc_count[1];row>=start_row;row--)
//                       {
//                          if(L_side_Flag[row]==1&&L_side[row]>L_side[row+2])
//                          {
//                             arc_count[2]++;    // 环下半部分计数
//                          }
//                          else
//                          {
//                             arc_count[3]=row;    
//                             break;
//                          }
//                       }

//                   }
//                   if(arc_count[3]!=0)       //环中间
//                   {
//                       for(int row=arc_count[3];row>=start_row;row--)
//                       {
//                          if(L_side_Flag[row]==1&&((L_side[row]==L_side[row+1])||(fabs(L_side[arc_count[3]]-L_side[row])<4)))
//                          {
//                             arc_count[4]++;
//                          }
//                          else
//                          {
//                             arc_count[5]=row;     //环中点行   
//                             break;
//                          }
//                       }
//                   }
//                   if(arc_count[5]!=0)
//                   {
//                       for(int row=arc_count[5];row>=start_row;row--)
//                       {
//                          if(L_side_Flag[row]==1&&L_side_Flag[row-2]==0)
//                          {
//                             if(L_side[row]<L_side[arc_count[5]])
//                             arc_count[7]=row;
//                             break;

//                          }
//                          else
//                          {
//                             arc_count[6]++;
//                          }
//                       }
//                   }
//                    for(int i=0;i<8;i++)
//                    {

////                        tool_[i]=arc_count[i];
//                    }
//                   if(arc_count[7]!=0&&L_side_Flag[arc_count[7]-4]==0)
//                   {

//                       if(arc_count[2]+arc_count[4]+arc_count[6]>30 && arc_count[6]<arc_count[2]
//                          &&arc_count[2]>=10
//                          &&Left_Straightline_Count(arc_count[5],arc_count[1])>5//&&LeftStraightLineCount(arc_count[3],arc_count[1])>4
//                          &&arc_count[3]<80
////                        /&&arc_count[4]>=2
//                         )//这个地方可能要修改
//                        return 1;
//                   }
//                   else return 0;
//                   return 0;//防止逻辑问题
//               }break;

//				/*右环 */
//               case 1:
//               {
//                   for(int row=end_row;row>=start_row;row--)
//                   {
//                      if(R_side_Flag[row]!=0&&R_side_Flag[row+1]!=0)
//                      {
//                          arc_count[1]=row;
//                          break;
//                      }
//                      else
//                      {
//                          arc_count[0]++;
//                          if(arc_count[0]>end_row-start_row-10)
//                          return 0;
//                      }
//                   }

//                   if(arc_count[1]!=0)
//                   {
//                       for(int row=arc_count[1];row>=start_row;row--)
//                       {
//                          if(R_side_Flag[row]==1&&R_side[row]<R_side[row+2])
//                          {
//                             arc_count[2]++;
//                          }
//                          else
//                          {
//                             arc_count[3]=row;
//                             break;
//                          }
//                       }

//                   }
//                   if(arc_count[3]!=0)
//                   {
//                       for(int row=arc_count[3];row>=start_row;row--)
//                       {
//                          if(R_side_Flag[row]==1&&((R_side[row]==R_side[row+1])||(abs(R_side[arc_count[3]]-R_side[row])<4)))
//                          {
//                             arc_count[4]++;
//                          }
//                          else
//                          {
//                             arc_count[5]=row;
//                             break;
//                          }
//                       }

//                   }
//                   if(arc_count[5]!=0)
//                   {
//                       for(int row=arc_count[5];row>=start_row;row--)
//                       {
//                          if(R_side_Flag[row]==1&&R_side_Flag[row-2]==0)
//                          {
//                             arc_count[7]=row;
//                             break;

//                          }
//                          else
//                          {
//							  if(R_side[row]>R_side[arc_count[5]])
//                             arc_count[6]++;

//                          }
//                       }
//                   }
////                     for(int i=0;i<8;i++)
////                     {
////                        tool_[i]=arc_count[i];
////                     }
//                   if(arc_count[7]!=0&&R_side_Flag[arc_count[7]-2]==0)
//                   {
//                       if(arc_count[2]+arc_count[4]+arc_count[6]>32 && arc_count[6]<arc_count[2]
//                          &&arc_count[2]>=10
//                          &&Right_Straightline_Count(arc_count[5],arc_count[1])>5
//                          &&arc_count[3]<43&&arc_count[4]>=2
//                         )//这个地方可能要修改
//                           return 1;
//                   }
//                   else return 0;
//                   return 0;//防止逻辑问题
//               }break;

//               default: return 0;
//           }
//   }
//}
///////////////////////////////////
///*中线计算*/
//void mid_side_get()
//{
//	if(cross_flag == 1 && island_flag_L!=1 && island_flag_R!=1)
//	  {
//		 cross_pointer_justify();         //十字拐点判断
////		ips200_show_string(0,240,"sto:");
////        ips200_show_int(70,240,L_up_flag,2);
////		ips200_show_int(85,240,R_up_flag,2);
////		ips200_show_int(70,260,L_down_flag,2);
////		ips200_show_int(85,260,R_down_flag,2);
//		for(int i = ROAD_START_ROW; i >=ROAD_END_ROW; i--)
//		  {
//			    ///////////////
//			  	/*十字左边界补线*/
//			if(L_down_flag || L_up_flag)
//			{
//					if(L_down_flag == 1&&L_up_flag ==1)    
//				{
//					if(i>L_up_point.x&&i<L_down_point.x) 
//					{ 
//						L_side[i] = (uint16)(k1*i+b1);//十字丢失点补线
//						ips200_draw_point(L_side[i],i, RGB565_BLUE);            //
//					}
//				}
//				else if(L_down_flag == 1&&L_up_flag == 0)
//				{
//					if(i<L_down_point.x) 
//					{ 
//						L_side[i] = (uint16)(k1*i+b1);//十字丢失点补线
//						ips200_draw_point(L_side[i],i, RGB565_BLUE);            //
//					}
//				}
//				else if(L_down_flag == 0&&L_up_flag == 1)
//				{
//					if(i>L_up_point.x) 
//					{ 
//						L_side[i] = (uint16)(k1*i+b1);//十字丢失点补线
//						ips200_draw_point(L_side[i],i, RGB565_BLUE);            //
//					}
//				}
//			}
//				/////////////////
//				/*十字右边界补线*/
//			if(R_down_flag || R_up_flag)
//			{
//					if(R_down_flag == 1&&R_up_flag ==1)    
//				{
//					if(i>R_up_point.x&&i<R_down_point.x) 
//					{ 
//						R_side[i] = (uint16)(k2*i+b2);//十字丢失点补线
//						ips200_draw_point(R_side[i],i, RGB565_BLUE);            //
//					}
//				}
//				else if(R_down_flag == 1&&R_up_flag == 0)
//				{
//					if(i<R_down_point.x) 
//					{ 
//						R_side[i] = (uint16)(k2*i+b2);//十字丢失点补线
//						ips200_draw_point(R_side[i],i, RGB565_BLUE);            //
//					}
//				}
//				else if(R_down_flag == 0&&R_up_flag == 1)
//				{
//					if(i>R_up_point.x) 
//					{ 
//						R_side[i] = (uint16)(k2*i+b2);//十字丢失点补线
//						ips200_draw_point(R_side[i],i, RGB565_BLUE);            //
//					}
//				}
//			}
//		mid_side[i]=(L_side[i]+R_side[i])/2;
//		}
//	}			
//	/*斑马线处中线处理*/
//else if ( stop_flag == 1 && island_flag_L!=1 && island_flag_R!=1){
//		
//		for(int i = ROAD_START_ROW; i >=ROAD_END_ROW; i--)
//		{
//			mid_side[i]= 47;//斑马线处出发点直接设置为直行
//		//					ips200_draw_point(mid_side[i],i, RGB565_BLACK);	
//		}
//	}		
//		///////////////
//		/*左圆环处理*/
//else if(island_flag_L==1)
//	{
//		L_island_Point_juisty(); //拐点判断
//		for(int i = ROAD_START_ROW; i >=ROAD_END_ROW; i--)
//		  {
//			switch(island_state)
//			{
//				case 0:{
//						mid_side[i]=(L_side[i]+R_side[i])/2;
//					    break;
//						}	
//				case 1:{
//							if(i<island_L_point.x) 
//							{ 
//								L_side[i] = (uint16)(k3*i+b3);//十字丢失点补线
//							}
//							mid_side[i] = L_side[i]+R_side[i];
//							ips200_draw_line(0, 150, 240-1,150, RGB565_BLACK);
//							ips200_show_string(0, 152,"K b:");
//							ips200_show_float(50,154,island_L_point.x, 3, 1);
//							ips200_show_float(70,154,b3, 3, 1);
//							break;
//						}
//				case 2:{
//							mid_side[i] = mid_side[i] = R_side[i]-myroad_width[i]/2;
//							break;
//						}
//				
//				case 3:{  
//							mid_side[i] = 30;
//							break;
//						}
//				case 4:{
//							mid_side[i]=(L_side[i]+R_side[i])/2;
//							break;
//						}
//				case 5:{
//							mid_side[i] = 50;
//							break;
//						}
//				case 6:{
//							mid_side[i] = 94;
//							island_state = 0;
//							break;
//						}
////				default:break;
//			}
//		}	
//	}					
//else
//		for(int i = ROAD_START_ROW; i >=ROAD_END_ROW; i--)
//		{
//			mid_side[i]=(L_side[i]+R_side[i])/2;
//		}
//		
//}	


















