// 定点数学、调节器和滤波接口。
// Filter 系列宏使用历史输出，PID 结构还保存积分状态，调用时应区分新样本和历史值。
/************************************************************
------------该文件是通用子程序模块程序的头文件---------------
************************************************************/
#ifndef SUBPRG_INCLUDE_H
#define SUBPRG_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "SystemDefine.h"
#include "MotorDefine.h"

//#define FilterN(x,y) (y + (x-y)/N)   一阶滤波函数， 有静差
#define	Filter1(x,total)    (x)
#define	Filter2(x,total)   (( (((Ulong)total)<<16) + (((Ulong)x)<<15) - (((Ulong)total)<<15) )>>16)
#define	Filter4(x,total)   (( (((Ulong)total)<<16) + (((Ulong)x)<<14) - (((Ulong)total)<<14) )>>16)
#define	Filter8(x,total)   (( (((Ulong)total)<<16) + (((Ulong)x)<<13) - (((Ulong)total)<<13) )>>16)
#define	Filter16(x,total)  (( (((Ulong)total)<<16) + (((Ulong)x)<<12) - (((Ulong)total)<<12) )>>16)
#define	Filter32(x,total)  (( (((Ulong)total)<<16) + (((Ulong)x)<<11) - (((Ulong)total)<<11) )>>16)
#define	Filter64(x,total)  (( (((Ulong)total)<<16) + (((Ulong)x)<<10) - (((Ulong)total)<<10) )>>16)
#define Filter128(x,total) (( (((Ulong)total)<<16) + (((Ulong)x)<<9 ) - (((Ulong)total)<<9 ) )>>16)
#define Filter256(x,total) (( (((Ulong)total)<<16) + (((Ulong)x)<<8 ) - (((Ulong)total)<<8 ) )>>16)

#define Max(x,y)	(((x)>(y))?(x):(y))             //取大值函数(适用所有数据类型)
#define Min(x,y)	(((x)<(y))?(x):(y))             //取小值函数(适用所有数据类型)
#define abs(x)  	(((x)>0)?(x):-(x))              //取绝对值的函数(适用所有数据类型)
/************************************************************
	结构定义
************************************************************/
typedef struct PID_STRUCT_DEF {
	long 	Total;			//积分累加值
	long 	Out;			//输出值
	int  	Max;			//最大值限制
	int  	Min;			//最小值限制
	int  	Deta;			//偏差值
	int  	KP;				//KP增益
	int  	KI;				//KI增益
	int  	KD;				//KD增益
	u16     Flag;           //标志位
	s16     OutFlag;        //饱和标志位

    Uint    QP;             // KP的放大倍数 KP = KP << QP
    Uint    QI;             // KI的放大倍数
    Uint    QD;             // KD的放大倍数
}PID_STRUCT;//PID计算用的数据结构(无量纲数据结构)
typedef struct PID_STRUCT_LONG_DEF {
	llong 	Total;			//积分累加值
	llong 	Out;			//输出值
	long  	Max;			//最大值限制
	long  	Min;			//最小值限制
	long  	Deta;			//偏差值
	Uint  	KP;				//KP增益
	Uint  	KI;				//KI增益
	Uint  	KD;				//KD增益

    // sVoltGain  电压增益系数。
    int     sVoltGain;
}PID_STRUCT_LONG;//PID计算用的数据结构(无量纲数据结构)

typedef struct PID32_STRUCT_DEF{
	long  	Deta;			//偏差值(Q24.7,最大为2.0)
	long 	Out;			//输出值(Q24.7)
	long 	Total;			//积分累加值(Q24.7)
	long  	Max;			//最大值限制(Q24.7,不要超过64)
	long  	Min;			//最小值限制(Q24.7,不要超过-64)
	long  	KP;				//KP增益(Q12.19) 相当于是Q12格式
	long  	KI;				//KI增益(Q16.15) 相当于是Q16格式
}PID32_STRUCT;

typedef struct BURR_FILTER_STRUCT_DEF{					
	long 	Input;			//本次采样数据
	long	Output;			//当前使用数据
	long 	Err;			//偏差限值
	long  	Max;			//最大偏差值
	long  	Min;			//最小偏差值
}BURR_FILTER_STRUCT;//去除毛刺滤波处理的数据结构

typedef struct CUR_LINE_STRUCT_DEF{					
	int		FilterTime;		//滤波级别
	int 	Input;			//本次输入数据
	int		Output;			//本次预测数据
	int		Data[16];		//保留历史数据（最多8ms数据）
}CUR_LINE_STRUCT_DEF;//曲线拟合相关的数据结构

typedef struct FILTER_1ST_ORDER_DEF{    
    // x0  Filter_1st 访问的成员。
    int x0;

    int taoVsTs ;       // (tao / Ts)  //越大滤波越强
    int resFilt ;       // 静差
}FILTER_1ST;
/************************************************************
	基本函数定义和引用
************************************************************/
// 反转低 16 位的位序。
extern Uint swap(Uint);				//
//extern int 	abs(int);				//
extern int 	absl(long int);			//r 这个函数存在问题
extern int 	qsin(int);				//正弦函数
extern int 	qatan(long int);		//反正切函数
extern int  atan(int x, int y);		//四象限反正切函数
extern Uint qsqrt(Ulong);			//开方函数

extern Uint GetInvCurrent(Uint);	//根据机型查询变频器额定电流函数
// 按定点增益更新比例项和积分状态。
extern void PID(PID_STRUCT * pid);
// 根据偏差历史抑制突变样本。
extern void BurrFilter(BURR_FILTER_STRUCT * );
// 按 Q15 系数更新一阶滤波并避免停在零步长。
extern int Filter(int , int , int );

#ifdef __cplusplus
}
#endif /* extern "C" */


#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================
