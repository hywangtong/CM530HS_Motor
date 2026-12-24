// 对地检测、低压、直流制动等运行分支的状态。
// 相关状态处理见 MotorPublicCal.c，参数换算见 MotorParChange.c。
/***************************************************************
文件功能：包含一些独立功能计算:对地短路检测,上电过程判断,逐波限流,硬件过流过压处理,
          直流制动,制动电阻控制
文件版本：VERSION 1.0
最新更新：2009.09.27
************************************************************/
#ifndef MOTOR_PUBLIC_CAL_INCLUDE_H
#define  MOTOR_PUBLIC_CAL_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "SystemDefine.h"
#include "MotorInclude.h"
#include "MotorDefine.h"
#include "MotorSpeedCheceInclude.h"

/************************************************************/
/************************宏定义******************************/

/************************************************************/
/***********************结构体定义***************************/
typedef struct SHORT_GND_STRUCT_DEF {
	// Comper  RunCaseShortGnd 中写入值来自 SHORT_GND_PERIOD。
	Uint 	Comper;
	// BaseUDC  RunCaseShortGnd 中写入值来自 gUDC.uDC。
	Uint 	BaseUDC;
	// ocFlag  RunCaseShortGnd 中判断条件为 ocFlag != 0。
	Uint	ocFlag;
	// ShortCur  GetCurrentInfo、RunCaseShortGnd 访问的成员。
	int		ShortCur;
}SHORT_GND_STRUCT;	//上电对地短路检测数据结构
typedef struct BRAKE_CONTROL_STRUCT_DEF{
	Uint	Flag;				//当前开通/关断状态: 
	                            // bit0 = 0 : 表示还未进行控制，第一拍后置1
	                            // bit1 = 1 : 处于开通阶段，bit1 = 0: 处于关断阶段
	Uint	Cnt;				//当前开通次数
	Uint	OnCnt;				//能够持续开通次数
	Uint	OffCnt;				//能够持续关断次数
	Uint    VoltageLim;         //制动电阻开始动作的电压值
	Uint    VoltageSet;          //制动电阻电压设置值,L2-04(690.0,330.0~1200.0)
	Uint    BreResShotDetFlag;    //制动电阻短路检测标志 0不需检测制动电阻短路检测，1为需要
	Uint    WaitTime;           //制动故障判断时用于时间等待
    Uint    ErrCode;           //用于制动电阻短路状态检测时的过流故障记录
    Uint    DelayClose;         //同步机制动电阻延迟关断时间
    // Ontimetotal  RunStateParChg2Ms、BrakeResControl 访问的成员。
    Uint    Ontimetotal;
    // Ontimeset  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[102] 。
    Uint    Ontimeset;
	// Im  RunCaseRun2Ms、PmVcOverMagneticControl 访问的成员。
	int     Im;
}BRAKE_CONTROL_STRUCT;//制动电阻控制模块使用的数据结构
typedef struct DC_BRAKE_STRUCT_DEF{
	int			Time;			//计数用
	PID_STRUCT	PID;			//制动电压
}DC_BRAKE_STRUCT;//直流制动模块使用的数据结构
typedef struct JUDGE_POWER_LOW_DEF {
	// PowerUpFlag  上电完成标志。
	Uint 	PowerUpFlag;
	// WaiteTime  RunCaseLowPower 中判断条件为 WaiteTime >= AftConRelay_Delay。
	Uint 	WaiteTime;
	// UDCOld  RunCaseLowPower 中写入值来自 gUDC.uDCFilter。
	Uint 	UDCOld;
}JUDGE_POWER_LOW;	//上电缓冲判断使用数据结构
/************************************************************/
/*******************供外部引用变量声明***********************/
extern DC_BRAKE_STRUCT			gDCBrake;	//直流制动用变量
extern BRAKE_CONTROL_STRUCT	    gBrake;		//制动电阻控制用变量
// gShortGnd  对地检测的步骤和采样结果。
extern SHORT_GND_STRUCT		    gShortGnd;
extern JUDGE_POWER_LOW			gLowPower;	//上电缓冲判断使用数据结构

/************************************************************/
/*******************供外部引用函数声明***********************/
// 准备逐周期限流所需的控制量。
extern void CBCLimitCurPrepare(void);
// 处理硬件母线过压事件。
extern void HardWareOverUDCDeal(void);	
// 根据母线电压控制制动电阻。
extern void BrakeResControl(void);
// 推进直流制动状态。
extern void RunCaseDcBrake(void);
// 处理低电压供电状态。
extern void RunCaseLowPower(void);
//extern void ParameterChange2Ms(void);	
// 推进对地检测并切换采样回调。
extern void RunCaseShortGnd(void);
// 更新坐标变换结果及低精度滤波副本。
extern void ChangeCurrent(void);
// 把电机铭牌及模型参数换算到控制尺度。
extern void ChangeMotorPar(void);
// 根据机型和频率基准更新系统参数。
extern void SystemParChg2Ms();
// 换算运行状态相关参数。
extern void RunStateParChg2Ms();
// 刷新快速控制使用的系统参数。
extern void SystemParChg05Ms();
// 快速更新运行参数。
extern void RunStateParChg05Ms();
// 计算变频器功率相关量。
extern void InvCalcPower();
// 在线修正定子电阻参数。
extern void RsOnLineAdjust();



#ifdef __cplusplus
}
#endif /* extern "C" */


#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================


