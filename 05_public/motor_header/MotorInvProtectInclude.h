// 电机层的故障位掩码及保护计数器。上报时故障位拆为两个字，功能层再将其转换为故障编号。
/***************************************************************
文件功能：和电机,变频器保护相关的数据结构定义，变量申明
文件版本：VERSION 1.0
最新更新：20141114
************************************************************/
#ifndef MOTORINV_PROTECT_INCLUDE_H
#define MOTORINV_PROTECT_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "MotorInclude.h"
#include "SystemDefine.h"
#include "MotorDefine.h"

/*======================故障含义========================
	故障格式:性能传递给功能的故障代码按位进行取值 ，
	故障个数:性能最多可传递32个故障代码,因为定义的故障字为32位无符号
	故障类型                    故障代码            故障bit位
	ERROR_INVERTER_UNIT,	  // 1,  模块故障           0
	ERROR_OC_ACC,			  // 4 ，加速过电流 	    1      
	ERROR_OV_ACC,			  // 8 ，加速过电压,		2	
	ERROR_UV,				  // 12，欠压故障  			3
	ERROR_OL_INVERTER,		  // 13 ， 变频器过载		4

	ERROR_OL_MOTOR, 		  // 14，电机过载			5
	ERROR_OT_IGBT,			  // 15，模块过热			6
	ERROR_CURRENT_SAMPLE,	  // 17，电流检测故障		7 
	ERROR_MOTOR_SHORT_TO_GND, // 20，电机对地短路故障	8
	ERROR_TUNE, 			  // 21，调谐超时故障		9	

	ERROR_ENCODER,			  // 22, 编码器故障			10
	ERROR_LOSE_PHASE_INPUT,   // 23 ,输入缺相			11
	ERROR_LOSE_PHASE_OUTPUT,  // 24 ,输出缺相			12
	ERROR_CBC_HARDWARE, 	  // 33 ,逐波限流			13
	ERROR_LOSE_LOAD,		  // 34 ,掉载				14

	ERROR_BUFFER_RES,		  // 35 ,缓冲电阻过载故障	15  
	ERROR_CONTACTOR,		  // 36 ， 接触器故障		16 
	ERROR_INIT_POSITION,	  // 37 ，初始位置错误		17
	ERROR_RSVD, 			  // 38 ，保留				18
	ERROR_RSVD, 			  // 39 ，保留 				19

	ERROR_RSVD, 			  // 40 ，保留				20
	ERROR_RSVD, 			  // 41 ，保留				21
=======================================================*/


//故障代码
#define	 ERROR_INVERTER_UNIT		 1                //bit0
#define  ERROR_OVER_CUR              2                // 1 过流-4
#define  ERROR_OVER_UDC              4      		  // 2 过压-8
#define  ERROR_UNDER_UDC             8      		  // 3 欠压-12
#define  ERROR_INV_OVER_LAOD        16      		  // 4 变频器过载-13

#define  ERROR_MOTOR_OVER_LOAD      32      		// 5电机过载-14
#define  ERROR_INV_TEMPERTURE       64      		// 6变频器过热-15
#define  ERROR_CURRENT_CHECK        128     		// 7 电流零飘检测错误-17
#define  ERROR_SHORT_EARTH          256     		// 8 对地短路检测故障-20
#define  ERROR_TUNE_FAIL            512   			// 9 调谐失败 - 21

#define  ERROR_ENCODER              1024     		// 10 信号编码器故障22
#define  ERROR_INPUT_LACK_PHASE     2048      		// 11 输入缺相-23
#define  ERROR_OUTPUT_LACK_PHASE    4096      		// 12 输出缺相-24
#define  ERROR_TRIP_ZONE            8192     		// 13 逐波限流故障-33
#define  ERROR_LOAD_LOST            16384     		// 14 输出掉载－34


#define  ERROR_RESISTER_HOT   		32768     		// 15 缓冲电阻过热缓35
#define  ERROR_RESISTANCE_CONTACK   65536    // 16 冲电阻吸合故障-36

/*
ERROR_ENCODER 反馈信息说明 
infor = :
1	// （空载辨识） ab信号方向辨识出错；
2	// （空载辨识） uvw信号方向辨识出错；
3	// （空载辨识） 旋变信号方向辨识出错；
4	// （空载辨识） 没有侦测到Z信号（或旋变零点位置）；

5	// （带载辨识） ab信号方向辨识出错；
6	// （带载辨识） uvw信号方向辨识出错；
7	// （空载辨识） 旋变信号方向辨识出错；

9	异步机辨识编码器未接；
10	异步机辨识编码器线数错误；

11      uvw信号反短线；
12	uvw逻辑错误（编码器或者pg卡损坏）；
*/

/************************************************************/
/***********************结构体定义***************************/
struct FAULT_INFOR_MODE_STRUCT_DEF{
    Uint    Fault1:4;                       //故障信息只能设定为0－15之间的数
    // Fault2  SoftWareErrorDeal、HardWareOverUDCDeal、SynTunePGZero_Load 访问的成员。
    Uint    Fault2:4;
    // Fault3  GetUvwPhase、SynInitPosDetect、SynTunePGZero_No_Load 访问的成员。
    Uint    Fault3:4;
    // Fault4  OutputPhaseLoseDetect、RunCaseShortGnd、SynInitPosDetect 访问的成员。
    Uint    Fault4:4;
}; //定义各种故障的停机处理方式
typedef union FAULT_INFOR_MODE_UNION_DEF{
    // all  整体访问联合体的存储区，可与具名字段对照。
    Uint    all;
    // bit  按位访问同一存储区内的各个标志。
    struct  FAULT_INFOR_MODE_STRUCT_DEF bit;
}FAULT_STOP_MODE_UNION;
struct INV_ERROR_CODE_STRUCT{
    // ErrorCode1  第一组电机故障位。
    Uint    ErrorCode1;
    // ErrorCode2  第二组电机故障位。
    Uint    ErrorCode2;
};
union FAULT_CODE_UNION_DEF{
    // all  整体访问联合体的存储区，可与具名字段对照。
    Uint32  all;
    // ErrorCodeStruct  故障位图的分字访问视图。
    struct INV_ERROR_CODE_STRUCT  ErrorCodeStruct;
};
struct FAULT_CODE_INFOR_STRUCT_DEF{
    union FAULT_CODE_UNION_DEF ErrorCode;       //故障代码.故障信息存放方式参见故障定义，按bit位存放
    FAULT_STOP_MODE_UNION       ErrorInfo[5];    //故障信息.用于帮助定位故障位置.每一故障的故障信息由4个bit位组成.存放顺序同
                                                 //故障代码中的故障排列顺序一致。
	Uint32                      LastErrorCode;   //上次故障代码，用于输出电压相位切换    
};
typedef struct OVER_LOAD_PROTECT_DEF{
   // Cnt  CalCarrierWaveFreq、ParSend2Ms、OutputPhaseLoseDetect 访问的成员。
   int		Cnt;
   // FilterRealFreq  OverLoadProtect 访问的成员。
   long		FilterRealFreq;
   // FilterInvCur  OverLoadProtect 访问的成员。
   int		FilterInvCur;
   // FilterMotorCur  OverLoadProtect 访问的成员。
   int		FilterMotorCur;
   // InvShow  OverLoadProtect 中写入值来自 gLineCur.CurPer。
   u16      InvShow;
   // InvTotal  变频器过载累计量。
   BIT32_GROUP		InvTotal;
   // MotorTotal  电机过载累计量。
   BIT32_GROUP		MotorTotal;
}OVER_LOAD_PROTECT; 	//过载保护数据结构
typedef struct PHASE_LOSE_STRUCT_DEF{
   // Time  ResetSpeedGetReg、GetFeedSpeedQEP、CalCarrierWaveFreq 访问的成员。
   Ulong	Time;
   // TotalU  CBCLimitCurProtect 中判断条件为 TotalU > gCBCProtect.TotalV。
   Ulong	TotalU;
   // TotalV  OutputPhaseLoseDetect、OutputLoseAdd、OutputLoseReset 访问的成员。
   Ulong	TotalV;
   // TotalW  OutputPhaseLoseDetect、OutputLoseAdd、OutputLoseReset 访问的成员。
   Ulong	TotalW;
   // Cnt  CalCarrierWaveFreq、ParSend2Ms、OutputPhaseLoseDetect 访问的成员。
   Uint		Cnt;
   // errMaxCur  OutputPhaseLoseDetect 中写入值来自 m_Max。
   Uint     errMaxCur;
   // errMinCur  OutputPhaseLoseDetect 中写入值来自 m_Min。
   Uint     errMinCur;
}PHASE_LOSE_STRUCT; 	//输出缺相判断程序
typedef struct INPUT_LOSE_STRUCT_DEF{
   // Cnt  CalCarrierWaveFreq、ParSend2Ms、OutputPhaseLoseDetect 访问的成员。
   Uint		Cnt;
   Uint		UpCnt;          // PL高电平计数器
   // ErrCnt  TemperatureCheck 中判断条件为 ErrCnt >= 5。
   Uint		ErrCnt;
   Uint		CntRes;         // 充当时间计数器
   // UpCntRes  InputPhaseLoseDetect 中判断条件为 UpCntRes != 0。
   Uint		UpCntRes;
   Uint     ForeInvType;    //开始缺相保护的初始机型
}INPUT_LOSE_STRUCT; 	//输入缺相判断程序
typedef struct LOAD_LOSE_STRUCT_DEF {
	// ErrCnt  TemperatureCheck 中判断条件为 ErrCnt >= 5。
	Uint 	ErrCnt;
    Uint    ChkLevel;       // 掉载检测水平
    Uint    ChkTime;        // 掉载检出时间
}LOAD_LOSE_STRUCT;	//输出掉载检测数据结构
typedef struct FAN_CTRL_STRUCT_DEF{
   Uint		EnableCnt;	//判断上电后至少1秒才能够开始启动
   Uint		RunCnt;		//判断运行时间至少10秒
}FAN_CTRL_STRUCT; 	//风扇控制程序使用结构变量
struct CBC_FLAG_STRUCT{
    // CBC_U  CBCLimitCurProtect 中判断条件为 CBC_U == 1。
    Uint16  CBC_U:1;
    // CBC_V  CBCLimitCurProtect 中判断条件为 CBC_V == 1。
    Uint16  CBC_V:1;
    // CBC_W  CBCLimitCurProtect 中判断条件为 CBC_W == 1。
    Uint16  CBC_W:1;
    // RESV  保留位置，维持字段偏移。
    Uint16  RESV:13;
};
typedef union CBC_FLAG_UNION_DEF {
   // all  整体访问联合体的存储区，可与具名字段对照。
   Uint16                  all;
   // bit  按位访问同一存储区内的各个标志。
   struct CBC_FLAG_STRUCT  bit;
}CBC_FLAG_UNION;
typedef struct CBC_PROTECT_STRUCT_DEF{
   CBC_FLAG_UNION	Flag;	//BIT0/1/2为1分别表示UVW三相处于逐波限流状态
   // TotalU  CBCLimitCurProtect 中判断条件为 TotalU > gCBCProtect.TotalV。
   int		TotalU;
   // TotalV  OutputPhaseLoseDetect、OutputLoseAdd、OutputLoseReset 访问的成员。
   int		TotalV;
   // TotalW  OutputPhaseLoseDetect、OutputLoseAdd、OutputLoseReset 访问的成员。
   int     	TotalW;
   // Total  RunCaseDcBrake 中写入值来自 ((long)gOutVolt.Volt<<16)。
   int     	Total;
   // EnableFlag  CBCLimitCurProtect 中判断条件为 EnableFlag == 0。
   int		EnableFlag;
   int		CntU;		//电流大于1.6倍峰值电流后的累加
   // CntV  V、W 分相检测中对应相的计数。
   int		CntV;
   // CntW  V、W 分相检测中对应相的计数。
   int     	CntW;
// 采用脉冲方式的逐波限流变量定义
   int      CbcFlag;      // 逐波限流脉冲标志
   int      CbcTimes;     // 有逐波限流脉冲次数
   int      NoCbcTimes;   // 无逐波限流脉冲次数

   Uint     maxCBCTime;     // 60deg温度对应的CBC时间(单管)
   Uint     minCBCTime;     // 40deg温度对应的CBC时间(单管)
   Uint     CBCIntFlag;     //CBC中断标志，1已产生中断
}CBC_PROTECT_STRUCT; 	//逐波限流保护数据结构

/************************************************************/
/*******************供外部引用变量声明***********************/
// gOverLoad  电机及变频器的过载累计状态。
extern OVER_LOAD_PROTECT		gOverLoad;
// gPhaseLose  输出缺相检测的各相统计。
extern PHASE_LOSE_STRUCT		gPhaseLose;
// gInLose  输入缺相判据的采样和计时。
extern INPUT_LOSE_STRUCT		gInLose;
// gLoadLose  掉载检测状态和持续时间。
extern LOAD_LOSE_STRUCT		    gLoadLose;
// gFanCtrl  风扇启停请求与延时。
extern FAN_CTRL_STRUCT			gFanCtrl;
extern Ulong					gBuffResCnt;	//缓冲电阻保护变量
// gCBCProtect  逐周期限流事件标志及分相统计。
extern CBC_PROTECT_STRUCT		gCBCProtect;
/************************************************************/
/*******************供外部引用函数声明***********************/
// 执行各项保护检查与辅助设备控制。
void InvDeviceControl(void);
// 累积输出缺相检测数据。
void OutputLoseAdd(void);
// gError  电机保护位图与故障现场。
extern struct FAULT_CODE_INFOR_STRUCT_DEF  gError;
#ifdef __cplusplus
}
#endif /* extern "C" */


#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================



