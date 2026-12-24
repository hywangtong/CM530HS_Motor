// 辨识类型决定执行哪一组步骤，当前步骤决定本次调用的动作。
// 序列配置和推进见 MotorParEst.c。
/***************************************************************
文件功能：电机参数辨识相关的变量和函数声明。包括同步机和异步机
文件版本：VERSION 1.0
最新更新：2008.04.23

************************************************************/
#ifndef MOTOR_PARA_ID_INCLUDE_H
#define MOTOR_PARA_ID_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "SystemDefine.h"
#include "MotorInclude.h"
#include "MotorDefine.h"

#define TUNE_STEP_NOW (gGetParVarable.ParEstContent[gGetParVarable.ParEstMstep])

// // 结构体定义 
typedef enum TUNE_FLOW_ENUM_DEF{
    TUNE_NULL = 0,		        //没有调谐
    TUNE_IM_STATIC,             //异步机电机参数静态调谐
    TUNE_IM_ROTOR,		        //异步机电机参数旋转调谐
    TUNE_PM_COMP_LOAD = 11,		//同步机空载零点位置识别
    TUNE_PM_COMP_NO_LOAD,  	    //同步机带载零点位置识别
    TUNE_PM_PARA_temp,          // 13 debug
    TUNE_INERTIA = 20           //电机和负载惯量调谐
}TUNE_FLOW_ENUM;				//用户设定的辨识方式，是不同辨识单元的组合

typedef struct UV_AMP_COFF_STRUCT_DEF {
	// TotalU  CBCLimitCurProtect 中判断条件为 TotalU > gCBCProtect.TotalV。
	Ulong	TotalU;
	// TotalV  OutputPhaseLoseDetect、OutputLoseAdd、OutputLoseReset 访问的成员。
	Ulong	TotalV;
	// TotalVoltL  RsIdentify 访问的成员。
	Ulong	TotalVoltL;
	// TotalIL  RsIdentify 访问的成员。
	Ulong	TotalIL;
	// TotalVolt  电压采样累计值。
	Ulong	TotalVolt;
	// TotalI  电流采样累计值。
	Ulong	TotalI;
	// Number  RsIdentify 中判断条件为 Number >= 512。
	Uint	Number;
	// Comper  RunCaseShortGnd 中写入值来自 SHORT_GND_PERIOD。
	Uint	Comper;
	// ComperL  RsIdentify 中写入值来自 gUVCoff.Comper。
	Uint	ComperL;
	// UDivVGet  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[53] 。
	Uint 	UDivVGet;
	// UDivV  U、V 两路电流的相对校准系数。
	Uint 	UDivV;
	// UDivVSave  PrepareParForTune 中写入值来自 gUVCoff.UDivVGet。
	Uint 	UDivVSave;
    Uint    IdRsCnt;            //定子电阻辨识次数
    Uint    IdRsDelay;          //定子电阻重复辨识等待时间
    Uint    IdRsBak;            //上次定子电阻辨识值
    Uint    Rs_PRD;             //定子调谐载频
}UV_BIAS_COFF_STRUCT;        //检测两相电流检测增益偏差的数据结构

typedef enum PAR_EST_MAIN_STEP_ENUM{
    IDENTIFY_RS,            // im and pm 定子电阻辨识
    IDENTIFY_RR_LO,         // im 异步机转子电阻和漏感辨识
    IDENTIFY_LM_IO,         // im 异步机互感和空载电流辨识

    PM_EST_POLSE_POS,       // pm 磁极位置辨识
    PM_EST_NO_LOAD,         // pm 空载编码器零点位置辨识
    PM_EST_WITH_LOAD,       // pm 带载编码器零点位置辨识
    PM_EST_BEMF,            // pm 反电动势辨识
    
    IDENTIFY_END            //结束辨识，恢复到正常运行状态
}PAR_EST_MAIN_STEP;     //将用户设定的辨识过程，分解为多个独立模块，顺序执行

typedef enum TUNE_TO_FUNCTION_WORLD_ENUM_DEF{
    TUNE_INITIAL,                           //初始状态
    TUNE_ACC = 50,  			            //开始加速
    TUNE_DEC = 51,				            // 开始减速
    TUNE_SUCCESS = 100,                     //参数计算完成，可以保存
    TUNE_FINISH = 1000                      //参数辨识因故障或用户输入而停止
}TUNE_TO_FUNCTION_WORLD_ENUM;        //参数辨识过程中反馈给功能模块的状态字

typedef struct MOTOR_PARAMETER_IDENTIFY_STRUCT{
    PAR_EST_MAIN_STEP    ParEstContent[IDENTIFY_PROGRESS_LENGTH];       //实际参数辨识的主循环过程
    Uint16                              ParEstMstep;                    //参数辨识当前顺序号
    Uint16                              IdSubStep;                      //控制各个参数辨识的内部循环
    // StatusWord  PrepareParForRun 中写入值来自 TUNE_INITIAL。
    TUNE_TO_FUNCTION_WORLD_ENUM         StatusWord;
    TUNE_FLOW_ENUM                      TuneType;                       // 功能传递的调谐类型选择

    // QtEstDelay  EndOfParIdentify 中判断条件为 QtEstDelay == 0。
    int  QtEstDelay;       // quit par-est delay counter
}MOTOR_PARA_EST;

typedef struct IDENTIFY_RRLO_VARIABLE_STRUCT{
// WaitCnt  辨识步骤等待计数。
int     WaitCnt;
// IsSampleValue  定子电流采样值。
int     IsSampleValue[20];
// CurrentMax  辨识电流上限。
int     CurrentMax;
// CurrentRatio  电流换算比例。
int     CurrentRatio;
// RrL07PulseOverSig  辨识脉冲结束标志。
int     RrL07PulseOverSig;
// RrL0CycleCnt  转子电阻和漏感辨识周期计数。
int     RrL0CycleCnt;
// SampleTimes  采样次数。
int     SampleTimes;
// PwmCompareValue  辨识激励使用的 PWM 比较值。
Uint    PwmCompareValue;
// UdcVoltage  母线电压。
int     UdcVoltage;
// RrAndRsMax  定转子电阻和的上限。
long    RrAndRsMax;
// RrAndRsMin  定转子电阻和的下限。
long    RrAndRsMin;
// LoMax  漏感上限。
long    LoMax;
// LoMin  漏感下限。
long    LoMin;
// RrAndRsAccValue  定转子电阻合成测量的累计值。
long    RrAndRsAccValue;
// LoAccValue  漏感测量的累计值。
long    LoAccValue;
} IDENTIFY_RRLO_VARIABLE;

typedef struct IDENTIFY_LMIO_VARIABLE_STRUCT{
// WaitCnt  辨识步骤等待计数。
int     WaitCnt;
// DestinationFreq  辨识目标频率。
int     DestinationFreq;
// DataSavedNum  已保存的采样点数。
int     DataSavedNum;
// VFOvShock  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[37] 。
Uint    VFOvShock;
// lIsValue  定子电流测量值。
long    lIsValue;
// LmAccValue  励磁电感测量的累计值。
long    LmAccValue;
// IoAccValue  空载电流测量的累计值。
long    IoAccValue;
// lImAccValue  励磁电流累计值。
long    lImAccValue;
// lIsAccValue  定子电流累计值。
long    lIsAccValue;
}IDENTIFY_LMIO_VARIABLE;


// // 供外部引用变量声明 
// gUVCoff  U、V 相电流通道的增益比例。
extern UV_BIAS_COFF_STRUCT		 gUVCoff;
// gGetParVarable  辨识类型、当前步骤及进度状态字。
extern MOTOR_PARA_EST            gGetParVarable;
// gMotorExtReg  辨识过程中暂存的电机扩展参数。
extern MOTOR_EXTERN_STRUCT		 gMotorExtReg;
// gRrLoIdentify  转子电阻与漏感辨识状态。
extern IDENTIFY_RRLO_VARIABLE    gRrLoIdentify;
// gLmIoIdentify  励磁电感与空载电流辨识状态。
extern IDENTIFY_LMIO_VARIABLE    gLmIoIdentify;

// // 供外部引用函数声明 
// 按当前辨识步骤执行并回传结果。
extern void RunCaseGetPar(void);
// 根据辨识类型配置步骤序列。
extern void PrepareParForTune(void);


#ifdef __cplusplus
}
#endif /* extern "C" */
#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================
