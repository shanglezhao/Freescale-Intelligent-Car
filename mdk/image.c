#define ROAD_START_ROW   110                               //扫线起始行    MT9V03X_W  188    MT9V03X_H  (120)     
#define ROAD_END_ROW      5                                //扫线结束行      188列			120行
#define BLACK_THRESHOLD 7            //斑马线黑线阈值
#define WHITE_THRESHOLD 6             //斑马线黑线间白色间距阈值
#define REQUIRED_ZEBRA_LINES 4        //
#define MIN_ZEBRA_WIDTH 6 // 最小斑马线宽度
#define MAX_ZEBRA_GAP 6   // 最大斑马线间隔
#define head_line     20   
int white_threa = 0;        //白色阈值
int8 myroad_width[120]={0};     //路宽
int8 image[MT9V03X_H][MT9V03X_W];    //灰度图像

int err = 0;
int image_flag = 1;
int zero_flag = 0;     //直弯道标志位
int stop_flag = 0;     //停车点位 0 停车 1发车，2终点停车
int stop_state = 0;    //斑马线状态机，0时为第一次发车，否则大于某些值下一次斑马检测为停止
int zebra_count = 0 ;        //检测到斑马线计数
int island_flag_L = 0 ;//左环标志位        1识别到环
int island_state = 0 ;  //环岛状态 
int island_flag_R = 0 ;//右环标志位
int island_process = 0;
	
/*十字元素拐点判断*/
uint8 L_down_flag = 0; //左下拐点标志位
uint8 L_up_flag = 0;
uint8 R_down_flag = 0;
uint8 R_up_flag = 0;

uint8 start_flag = 0;


Point L_down_point;
Point L_up_point;
Point R_down_point;
Point R_up_point;

/*环岛上中下三点搜索*/
uint8 island_L_flag = 0;
uint8 island_M_flag = 0;
uint8 island_H_flag = 0;

Point island_L_point;
Point island_M_point;
Point island_H_point;

Point island_find_point;//补线找点

int cross_state; //十字状态
float k1,k2;        //十字拐点补线斜率
float b1,b2;        

float k3,k4;        //环岛补点
float b3,b4;

//uint8   preThreshold ;                //图像二值化阈值
//uint8   Pixle[MT9V03X_H][MT9V03X_W];               //二值化数组
int16   mid_side[MT9V03X_H+30];//中线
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
int head=0;
int head_wide;
//int headline;//摄像头识别前瞻
int seed;

int16 L_side[MT9V03X_H+30];//左边界
int16 R_side[MT9V03X_H+30];//右边界
uint8 L_side_Flag[MT9V03X_H+30] = {0};
uint8 R_side_Flag[MT9V03X_H+30] = {0};		
int16 mid_side[MT9V03X_H+30];//中线
uint8   lost_point_L;                   //左边界丢点数量
uint8   lost_point_R;                   //右边界丢点数量
int     lost_point_LR = 0 ;			    //左右边界同时丢点数
uint8   White_Point_Sum[MT9V03X_W];                //每一列白点个数数组
uint8   max_White_line=0;                           //最长白色列

uint8 inflectpoint_Lx[20]={0};//左边界拐点坐标记录
uint8 inflectpoint_Ly[20]={0};
uint8 inflectpoint_Llx[20]={0};

uint8 inflectpoint_Rx[20]={0};//右边界拐点坐标记录
uint8 inflectpoint_Ry[20]={0};
uint8 inflectpoint_Rlx[20]={0};

int P_lost_Lhang[120];//记录左边界丢线行
int P_lost_Rhang[120];

int continental_L = 1;
int continental_R = 1;
int S_continental_L = 1;
int S_continental_R = 1;

//元素       赛道宽155
int cross_flag;//十字标志位
int island_flag_L ;//左环标志位
int island_flag_R ;//右环标志位
int16 CROSS_L_side[MT9V03X_H+30]; //十字左补线边界
int16 CROSS_R_side[MT9V03X_H+30]; //十字右补线边界
int16 CROSS_M_side[MT9V03X_H+30]; //十字补线中线
int16 ISland_L_side[MT9V03X_H+30]; //环岛左补线边界
int16 ISland_R_side[MT9V03X_H+30]; //环岛右补线边界
int16 ISland_M_side[MT9V03X_H+30]; //环岛补线中线
int Island_headline;//环岛前瞻
int cross_flag_num ;
