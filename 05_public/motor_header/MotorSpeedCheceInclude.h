// 速度检测状态字。
// 通过 all 读取整组标志，通过 bit 区分检测信号、延时结束和周期计数条件。
/***************************************************************
文件功能：无编码器的转子速度检测程序
文件版本：VERSION 1.0
最新更新：2009.09.27
************************************************************/
#ifndef MOTOR_SPEED_CHECK_INCLUDE_H
#define MOTOR_SPEED_CHECK_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "SystemDefine.h"
#include "MotorInclude.h"
#include "MotorDefine.h"

/************************************************************/
/***********************结构体定义***************************/
struct FEISU_SIGNAL1 {     	// bits  description
    Uint16  UdcHigh:1;      // 表示母线电压过高
	Uint16  CHECK_GET:1; 	// 表示已经搜索到速度
    // REM2  保留位置，维持字段偏移。
    Uint16  REM2:1;   	
    // REM3  保留位置，维持字段偏移。
    Uint16  REM3:1;   // 
    // REM4  保留位置，维持字段偏移。
    Uint16  REM4:1;   // 
    // REM5  保留位置，维持字段偏移。
    Uint16  REM5:1;   // 
    // REM6  保留位置，维持字段偏移。
    Uint16  REM6:1;   //
    // REM7  保留位置，维持字段偏移。
    Uint16  REM7:1;   //
    // REM8  保留位置，维持字段偏移。
    Uint16  REM8:1;   //
    // REM9  保留位置，维持字段偏移。
    Uint16  REM9:1;   //
	// REM10  保留位置，维持字段偏移。
	Uint16  REM10:1;  //
	// REM11  保留位置，维持字段偏移。
	Uint16  REM11:1;  //
	// REM12  保留位置，维持字段偏移。
	Uint16  REM12:1;  //
	Uint16  SpdSig:1;  		// 速度的符号， 0: 表示反向， 1: 正向
	Uint16  CHECK_BIT14:1;  // 从停机频率开始追踪
	Uint16  CHECK_BIT15:1;  // 从最大频率开始追踪
};//转速跟踪标志1的bit位定义

union FEISU_SIG1_DEF {
   // all  整体访问联合体的存储区，可与具名字段对照。
   Uint16                all;
   // bit  按位访问同一存储区内的各个标志。
   struct FEISU_SIGNAL1  bit;
};

struct FEISU_SIGNAL2 {     // bits  description
    // FEISUS2REM0  保留位置，维持字段偏移。
    Uint16  FEISUS2REM0:1;  //
    // FEISUS2REM1  保留位置，维持字段偏移。
    Uint16  FEISUS2REM1:1;      // 
	// FEISUS2REM2  保留位置，维持字段偏移。
	Uint16  FEISUS2REM2:1; //get the speed already
    // FEISUS2REM3  保留位置，维持字段偏移。
    Uint16  FEISUS2REM3:1;   // 
    // FEISUS2REM4  保留位置，维持字段偏移。
    Uint16  FEISUS2REM4:1;   // 
    // FEISUS2REM5  保留位置，维持字段偏移。
    Uint16  FEISUS2REM5:1;   // 
    // AlmostOver  接近检测终点标志。
    Uint16  AlmostOver:1;   // 
    // DelayOver  延时完成标志。
    Uint16  DelayOver:1;   //
    // FEISUS2REM8  保留位置，维持字段偏移。
    Uint16  FEISUS2REM8:1;   //
    // FEISUS2REM9  保留位置，维持字段偏移。
    Uint16  FEISUS2REM9:1;   //
    // FEISUS2REM10  保留位置，维持字段偏移。
    Uint16  FEISUS2REM10:1;   //
	// FEISUS2REM11  保留位置，维持字段偏移。
	Uint16  FEISUS2REM11:1;  //
	// FEISUS2REM12  保留位置，维持字段偏移。
	Uint16  FEISUS2REM12:1;  //
	// FEISUS2REM13  保留位置，维持字段偏移。
	Uint16  FEISUS2REM13:1;  //
	// FEISUS2REM14  保留位置，维持字段偏移。
	Uint16  FEISUS2REM14:1;  //
	// TwoCyclesOver  两个检测周期已结束的标志。
	Uint16  TwoCyclesOver:1;  //
};//转速跟踪标志2的bit位定义

union FEISU_SIG2_DEF {
   // all  整体访问联合体的存储区，可与具名字段对照。
   Uint16                all;
   // bit  按位访问同一存储区内的各个标志。
   struct FEISU_SIGNAL2  bit;
};

typedef struct FEISU_STRUCT_DEF{
	// Case4Sig1  第四阶段第一信号。
	union 	FEISU_SIG1_DEF Case4Sig1;
	// Case4Sig2  第四阶段第二信号。
	union 	FEISU_SIG2_DEF Case4Sig2;
	Uint	CycleCnt;                   // 搜索次数计数器
	// UdcRiseCnt  母线电压上升计数。
	Uint	UdcRiseCnt;
	// UdcOvCnt  母线过压计数。
	Uint	UdcOvCnt;
	// GuoduCnt  过渡阶段计数。
	Uint	GuoduCnt;
	// VoltCNT  电压测量计数。
	Uint	VoltCNT;
	// AlmostCNT  接近目标的累计次数。
	Uint	AlmostCNT;
	// LowFreqCNT  低频阶段计数。
	Uint	LowFreqCNT;
	// UdcBak  VfOverUdcDeal 中写入值来自 m_Udc。
	Uint	UdcBak;
	// CheckMode  速度检测模式。
	Uint	CheckMode;
	int		SpeedLast;      // 停机频率
	// Speed5hz  5 Hz 对应速度。
	Uint	Speed5hz;
	// SpeedCheck  速度检测值。
	int		SpeedCheck;
	// SpeedMaxPu  最高速度的标幺值。
	int		SpeedMaxPu;
	// VoltCheck  检测电压。
	Uint	VoltCheck;
	// VoltCheckAim  检测目标电压。
	Uint	VoltCheckAim;
    // VoltTemp  电压暂存值。
    Uint    VoltTemp;
	// CurDelta  电流变化量。
	int		CurDelta;
	int		Ger4A;                      // 频率变化步长
	int     CsrWtOver;                  // 等待电流闭环结束
	// UdcDelta  母线电压变化量。
	int		UdcDelta;
	// UdcOld  上次保存的母线电压。
	Uint	UdcOld;
}FEISU_STRUCT;	//转速跟踪使用变量的结构定义

typedef struct FEISU_STRUCT_NEW_DEF{
	Uint  t_DetaTime;   // 追踪拖动开始计数器
	Uint  stop_time;    // 短接开始标志
	Uint  inh_mag ;     // 整个阶段计数器
	// the_endspeed  检测终点速度。
	int   the_endspeed;
	// open_cl  开闭环选择。
	int   open_cl;
	// wsre  速度检测中间量。
	int   wsre;
	// gDebugFlag  速度检测调试标志。
	int   gDebugFlag;
	// xisspeed  检测速度记录。
	Uint  xisspeed;
	int   jicicg;       // 短接后电流小标志
	// jicics  检测计数字段。
	int   jicics;
	// dbctime  检测计时字段。
	int   dbctime;
	Uint  xwjdbcbz;     // 循环奇偶判断计数器(4ms计数器)
	// gTheta  检测相角。
	int	  gTheta;
	// gThteta1  另一相角记录。
	int   gThteta1;
	// gWs  检测角速度。
	int   gWs;
	int   gWs_out;      // 短接后开始计数器
	// ang_amu  角度换算中间量。
	long  ang_amu;
	// Ialph  静止坐标系第一轴电流。
	int   Ialph;
	// Ibeta  静止坐标系第二轴电流。
	int   Ibeta;
    
    // 以下是功能码传递的参数
    //Uint  FreqAdd;      //F5-30
    //Uint  CurrentAmp;
    //Uint  PauseTime;
    //Uint  CurrP;
    //Uint  CurrUpperLim;
    // TimeTotal  检测累计时间。
    Uint  TimeTotal;
    // VoltageDec  电压递减量。
    Uint  VoltageDec;
}FEISU_STRUCT_NEW;//新转速跟踪使用变量的结构定义
/************************************************************/
/*******************供外部引用变量声明***********************/

/************************************************************/
/*******************供外部引用函数声明***********************/
// 速度检测的另一处理入口。
void RunCaseSpeedCheck2(void);

#ifdef __cplusplus
}
#endif /* extern "C" */


#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================


