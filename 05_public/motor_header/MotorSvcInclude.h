// 无速度传感器控制的磁链与滤波状态。
// 与 MotorFluxR.H 共用头文件保护宏，两者的磁链结构定义有区别。
/***************************************************************
文件功能：开环矢量控制
文件版本：VERSION 1.0
最新更新：2009.09.27
************************************************************/
#ifndef MOTOR_SVC_INCLUDE_H
#define MOTOR_SVC_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "MotorInclude.h"
/************************************************************/
/***********************结构体定义***************************/
typedef struct SVC_FLUX_CAL_STRUCT_DEF {
	// FilterTime  滤波时间参数。
	long 	FilterTime;
	// SampleTime  ReadRTPos 中写入值来自 GetTime()。
	Uint 	SampleTime;
}SVC_FLUX_CAL_STRUCT;	//计算磁通用的变量集合

typedef struct FLUX_STRUCT_DEF {
	// Amp  矢量幅值。
	Uint	Amp;
	// Theta  相角。
	Uint	Theta;
}FLUX_STRUCT;	//磁通观测结果用的变量集合

/************************************************************/
//	同频波动滤波
typedef struct  {
	// PutIn_Q24  滤波器本轮 Q24 输入。
	long  PutIn_Q24;
	// Delta_Q24  Q24 格式的变化量。
	long  Delta_Q24;
	// PutOut_Q24  滤波器本轮 Q24 输出。
	long  PutOut_Q24;
	// PutOut_II_Q24  第二级 Q24 输出。
	long  PutOut_II_Q24;
	// PutOutLast_Q24  滤波器上轮 Q24 输出。
	long  PutOutLast_Q24;
	// PutOut_I_Q24  第一级 Q24 输出。
	long  PutOut_I_Q24;
	// Ts_Q24  以 Q24 表示的采样周期。
	long  Ts_Q24;
	// K1_Q0  Q0 格式第一系数。
	long  K1_Q0;
	// K2_Q4  Q4 格式第二系数。
	long  K2_Q4;
	// FreqSyn_Mpy100  同步频率放大一百倍后的数值。
	long  FreqSyn_Mpy100;
	// calc  处理当前对象的计算回调。
	void  (*calc)(void *);   
}P_FILTER;

#define P_FILTER_DEF {0,0,0,0,0,0,0,0,0,0,\
	(void (*)(void *))PFilter}
// gPfilter_ObsIT  观测转矩电流的滤波状态。
extern P_FILTER gPfilter_ObsIT;
// 执行参数化滤波。
void PFilter(P_FILTER *p);

/************************************************************/


#ifdef __cplusplus
}
#endif /* extern "C" */
#endif  // end of definition

