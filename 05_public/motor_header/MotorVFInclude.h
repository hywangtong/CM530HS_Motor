// V/F 控制的转矩提升、转差补偿和抑振状态。过流及母线过压调整量与正常频率给定分开保存。
/***************************************************************
文件功能：和VF控制相关的数据结构定义，变量申明
文件版本：VERSION 1.0
最新更新：2007.09.27
************************************************************/
#ifndef MOTOR_VF_INCLUDE_H
#define MOTOR_VF_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "SystemDefine.h"
#include "MotorDefine.h"
#include "SubPrgInclude.h"
#include "MotorCurrentTransform.h"

/************************************************************/
/***********************结构体定义***************************/
typedef struct VF_INFO_STRUCT_DEF {
	Uint 	VFLineType;				//VF曲线选择
	Uint 	VFTorqueUp;				//VF转矩提升增益
	Uint 	VFTorqueUpLim;			//VF转矩提升截至频率
	Uint 	VFOverExc;				//VF过励磁增益
	Uint 	VFWsComp;				//VF转差补偿增益
	Uint 	VFOvShock;				//VF抑制振荡增益
	Uint 	VFLineFreq1;			//多点VF频率1
	Uint 	VFLineVolt1;			//多点VF电压1
	Uint 	VFLineFreq2;			//多点VF频率2
	Uint 	VFLineVolt2;			//多点VF电压2
	Uint 	VFLineFreq3;			//多点VF频率3
	Uint 	VFLineVolt3;			//多点VF电压3
	Uint 	SVCTorqueUp;			//svc转矩提升增益
	Uint 	SVCTorqueUpLim;			//svc转矩提升截至频率

    Uint    vfResComp;      // 低频电阻压降是否重新分解电流
    Uint    ovGain;     	// 过压失速增益,F9-03(30,0~100)
    Uint    VFOverVdcLimitPoint;    // 过压失速抑制点0.1v,F9-04(760.0,200.0~1200.0)
    // ovPointCoff  SystemParChg2Ms 中写入值来自 *(pInvVolt + 8)。
    Uint    ovPointCoff;
    Uint    ocGain;     // 过流失速增益
    Uint    ocPoint;    // 过流失速点
    int     FreqApply;  // vf 失速控制产生的频率

    int     vfMode;     // Vf失速控制模式，0:280模式，1:新模式
    // tpLst  RunCaseRun2Ms 中写入值来自 gMainCmd.FreqSet。
    int     tpLst;
}VF_INFO_STRUCT;	//VF参数设置数据结构

typedef struct  VF_AUTO_TORQUEBOOST_VAR_DEF{
    // VfAutoTorqueEnable  自动转矩提升使能。
    Uint        VfAutoTorqueEnable;     //  1- Execute auto torque boost
    int         DestinationVolt;        //  自动转矩提升闭环的目标电压
    // VfCurrentIs  VfVarInitiate、VFWsTorqueBoostComm 访问的成员。
    int         VfCurrentIs;
    // VfReverseAngle  VfVarInitiate、VFWsTorqueBoostComm 访问的成员。
    int         VfReverseAngle;
    // VfRIsSinFai  VFWsTorqueBoostComm、VFAutoTorqueBoost 访问的成员。
    int         VfRIsSinFai;
    // VfRVCosFai  VFWsTorqueBoostComm 中写入值来自 gOutVolt.VoltApply - 20 - m_RVcos。
    int         VfRVCosFai;
    // VfAngleSin  VFWsTorqueBoostComm 中写入值来自 qsqrt(m_lTempVar)。
    int         VfAngleSin;
    // VfReverseVolt  VfVarInitiate、VFAutoTorqueBoost 访问的成员。
    int         VfReverseVolt;
    // VfTorqueEnableTime  转矩提升投入计时。
    int         VfTorqueEnableTime;
    // AutoTorquePID  VfVarInitiate、CalTorqueUp、VFAutoTorqueBoost 访问的成员。
    PID_STRUCT  AutoTorquePID;
}VF_AUTO_TORQUEBOOST_VAR;	//自动转矩提升用变量结构

typedef struct OVER_SHOCK_STRUCT_DEF{
	// IMFilter  励磁电流滤波状态。
	int				IMFilter;
    int             IO;             //抑制振荡的励磁电流给定值应缓慢增加，否则大功率会在启动时引起一个电流尖峰
	// pid  调节器参数、偏差、积分历史和输出。
	PID_STRUCT		pid;
    Uint            TimesNub;       //启动后4s钟内，抑制振荡目标电流使用空载电流设定值
    Uint            oscMode;        //抑制振荡模式
    int             ShockDecrease;  //对抑制振荡增益的削减，用于DPWM调制时逐步取消抑制振荡

    // OscVolt  抑振电压。
    int             OscVolt;
    //int             OscPhase;
}OVER_SHOCK_STRUCT;

typedef struct VF_WS_COMP_STRUCT_DEF {
	// Coff  定点滤波系数。
	Uint 	   Coff;
	// CompFreq  频率补偿量。
	long       CompFreq;
    // DelayTime  VFWSCompControl 中判断条件为 DelayTime > 100。
    int        DelayTime;
    int        FilterCoff; //滤波系数
    // WsCompMT  MT 坐标系下的转差补偿量。
    MT_STRUCT  WsCompMT;
    // WsCompMTApply  当前实际采用的转差补偿量。
    MT_STRUCT  WsCompMTApply;
}VF_WS_COMP_STRUCT;	

typedef struct VAR_AVR_STRUCT_DEF{
	// UDCFilter  PrepareParForRun 中写入值来自 gInvInfo.BaseUdc。
	int		UDCFilter;
	// CoffApply  RunStateParChg2Ms 中写入值来自 gVFPar.VFOverExc。
	int		CoffApply;
	// Cnt  CalCarrierWaveFreq、ParSend2Ms、OutputPhaseLoseDetect 访问的成员。
	int		Cnt;
}VAR_AVR_STRUCT;//过励磁模块(可调AVR功能)使用的数据结构

#if 0
typedef struct VF_CURRENT_CONTROL_DEF{
    // disVfCsr  V/F 电流调节禁用标志。
    Uint      disVfCsr;

    // ocPoint  ParGet05Ms 中写入值来自 gSendToMotor05MsDataBuff[13] 。
    Uint      ocPoint;
    // currentLimit  电流限制值。
    Uint      currentLimit;
    Uint      active;      // 电流环起作用标志
    // vfCsrKP  电流调节比例增益。
    Uint      vfCsrKP;
    // vfCsrKI  电流调节积分增益。
    Uint      vfCsrKI;
    // vfCsrKD  电流调节微分增益。
    Uint      vfCsrKD;
    
    // detaVolt  电压修正量。
    int16       detaVolt;
    // pid  调节器参数、偏差、积分历史和输出。
    PID_STRUCT	pid;	
}VF_CURRENT_CONTROL;
#endif

typedef struct THREE_ORDER_FILTER_DEF{ 
    // OutK1  滤波输出侧系数 1。
    long    OutK1;
    // OutK2  滤波输出侧系数 2。
    long    OutK2;
    // OutK3  滤波输出侧系数 3。
    long    OutK3;
    
    // InK1  滤波输入侧系数 1。
    long    InK1;
    // InK2  滤波输入侧系数 2。
    long    InK2;
    // InK3  滤波输入侧系数 3。
    long    InK3;
    
    // OutData1  滤波历史输出 1。
    long    OutData1;
    // OutData2  滤波历史输出 2。
    long    OutData2;
    // OutData3  滤波历史输出 3。
    long    OutData3;
    
    // InData1  滤波历史输入 1。
    long    InData1;
    // Indata2  滤波历史输入 2。
    long    Indata2;
    // Indata3  滤波历史输入 3。
    long    Indata3;    
}THREE_ORDER_FILTER; //三阶滤波函数使用的系数

typedef struct VF_VAR_CALC_DEF{
    // vfTq  V/F 转矩量。
    int     vfTq;       // Q12
    // vfPt  V/F 特征点。
    int     vfPt;       // Q12
}VF_VAR_CALC;

typedef struct VF_OVER_UDC_DAMP_DEF
{
    //int16 mStepUdc;   // 运行频率变化增量(电压)
    // uDcBrakePt  直流制动阈值。
    int16 uDcBrakePt;
    // vfOvUdcPt  母线过压阈值。
    int16 vfOvUdcPt;
    
    // pidUdc  母线电压调节器。
    PID_STRUCT pidUdc;
    // pidPower  功率调节器。
    PID_STRUCT pidPower;

    // powerFdb  反馈功率。
    int16       powerFdb;
    // powerSet  目标功率。
    int16       powerSet;
    // maxPower  功率上限。
    Uint    maxPower;
} VF_OVER_UDC_DAMP;

typedef struct VF_FREQ_DEAL_DEF
{
    // stepCur  电流调节步长。
    int    stepCur;
    // stepUdc  母线调节步长。
    int    stepUdc;
    // stepSet  给定步长。
    int    stepSet;
    // stepEnd  最终调节步长。
    int    stepEnd;
    // freqDir  频率方向。
    Uint    freqDir;
    // freqSet  频率设定值。
    Uint    freqSet;
    // freqAim  目标频率。
    Uint    freqAim;
    // freqApply  实际采用频率。
    Uint    freqApply;
    // preSpdFlag  VfVarInitiate 中写入值来自 gMainCmd.Command.bit.SpeedFlag。
    Uint    preSpdFlag; 
    // spedChg  VfOverCurDeal、VfOverUdcDeal 访问的成员。
    Uint    spedChg;
}VF_FREQ_DEAL;

typedef struct OVER_CURRENT_DAMP_DEF2{
	int		LowFreq;			//低频转折点 (SI)

	int		stepApply;			//实际使用的步长
	int		stepLAmp;			//电流小于0.88限流点的步长
	int		stepLAmpLim;			//电流小于0.88限流点的步长上限
	int		stepHAmp;			//电流大于0.88限流点的步长
	int		CurBak;				//上一拍电流值

	int		maxStepLF;			//低于低频转折点的最大步长
	int		maxStepHF;		//高于低频转折点的最大步长
	// ocPointQ12  Q12 过流阈值。
	int		ocPointQ12;
	int		subStep;			//电流大于0.88限流点时步长减小速度
	// addStep  附加调节步长。
	int     addStep;
	int		Flag;				//标志
								//BIT0	=1 表示速度已经追上设定速度
								//BIT15 =1 表示电流已经超过限流点的0.88倍
} OVER_CURRENT_DAMP2;//过流抑制模块使用的数据结构

typedef struct OVER_CURRENT_DAMP_DEF{
	int		StepApply;			//实际使用的步长
	int		StepLow;			//电流小于0.88限流点的步长
	int		StepLowLim;			//电流小于0.88限流点的步长上限
	int		StepHigh;			//电流大于0.88限流点的步长
	int		CurBak;				//上一拍电流值
	int		LowFreq;			//低频转折点
	int		MaxStepLow;			//低于低频转折点的最大步长
	int		MaxStepHigh;		//高于低频转折点的最大步长
	// CurLim  VfOverCurDeal 中写入值来自 ((long)170L <<12) / 100 。
	int		CurLim;
	int		SubStep;			//电流大于0.88限流点时步长减小速度
	int		Flag;				//标志
								//BIT0	=1 表示速度已经追上设定速度
								//BIT15 =1 表示电流已经超过限流点的0.88倍
}OVER_CURRENT_DAMP;//过流抑制模块使用的数据结构

typedef struct OVER_UDC_CTL_STRUCT_DEF{
	// CoffApply  RunStateParChg2Ms 中写入值来自 gVFPar.VFOverExc。
	int		CoffApply;
	// CoffAdd  VfOverUdcDeal 访问的成员。
	int		CoffAdd;
	int		Limit;              // 过压抑制点
	// StepApply  VFOVUdcLimit 中判断条件为 StepApply <= 0。
	int		StepApply;
    // LastStepApply  VfFreqDeal 中写入值来自 gOvUdc.StepApply。
    int     LastStepApply;
	// StepBak  VfOverUdcDeal 中判断条件为 StepBak > 20000。
	int		StepBak;
	// ExeCnt  VfOverUdcDeal 中写入值来自 m_Coff。
	int		ExeCnt;
	// UdcBak  VfOverUdcDeal 中写入值来自 m_Udc。
	int		UdcBak;
	// Flag  CalCarrierWaveFreq、SynPWMAngleCal、CBCLimitCurProtect 访问的成员。
	int		Flag;
	int		FreqMax;			//减速第一拍的频率
	int     AccTimes;           //过压抑制导致的频率增加次数
	// OvUdcLimitTime  VFOVUdcLimit 中判断条件为 OvUdcLimitTime > 10000。
	int		OvUdcLimitTime;

    //int     PreStepApply;
}OVER_UDC_CTL_STRUCT;//过流抑制模块使用的数据结构

typedef struct HVF_OSC_DAMP_STRUCT_DEF
{
#if 0
    int FreqSet;                // 功能设定同步频率
    int FreqSynApply;           // 实际同步频率
    int FreqSpliEst;            // 估计转差
    // VoltOsc  电压振荡量。
    int VoltOsc;
    int CompLeakageLs;          // 是否补偿漏感电压
#endif

    int OscDampGain;            // 振荡抑制增益
    int VoltSmSet;              // m轴电压
    int VoltEmf;                // vvvf反电势，vers freq
    
    int VoltAmp;                // 输出电压幅值
    int VoltPhase;              // 电压相位

    int	VoltPhaseFilt;		//滤波后的角度
    // VoltPhaseFilter  电压相角的滤波结果。
    FILTER_1ST  VoltPhaseFilter ;
#if 0
//debug
    // detVoltT  转矩轴电压差。
    int detVoltT;
    // detVoltM  励磁轴电压差。
    int detVoltM;
    // gama 模型
    // Rs  定子电阻参数。
    int Rs;
    // Lt  电感参数。
    int Lt;             //Q format
    int Lg;             // 漏感
    int LgPerSet;       // 漏感系数设定
    // CurM  励磁轴电流。
    int CurM;
    int CurMDealy;      // 延迟滤波
    // taoCurMDealy  励磁电流延时常数。
    int taoCurMDealy;
    // CurTDealy  转矩轴电流延迟量。
    int CurTDealy;
#endif

    // Rs  定子电阻参数。
    int Rs;
    int CurMagSet;          // 励磁电流设定
    int VoltAmpAdjActive;    // 电压幅值是否调整， 小功率调整有利于转矩提升
    
}HVF_OSC_DAMP_STRUCT ;

typedef struct HVF_OSC_JUDGE_INDEX_DEF
{
    int AnglePowerFactor;      // 功率因素角
    
    // wCntUse  VfOscIndexCalc 中判断条件为 wCntUse < gHVfOscIndex.wCntRltm。
    int wCntUse;
    // wCntRltm  VfOscIndexCalc 中写入值来自 1000L*100L*2L / gMainCmd.FreqReal。
    int wCntRltm;
    // maxAngle  VfOscIndexCalc 中写入值来自 curPhase。
    int maxAngle;
    // minAngle  VfOscIndexCalc 中写入值来自 curPhase。
    int minAngle;
    // oscIndex  振荡判定指标。
    int oscIndex;
    
}HVF_OSC_JUDGE_INDEX;

typedef struct HVF_DB_COMP_OPT_DEF
{
    int     HVfDbCompOptActive;     // :=1 开启优化
    int     PhasPredictGain;        // 相位预测增益
    
    // CurPhaseFeed  电流相位反馈。
    int     CurPhaseFeed;
    int     CurPhaseFeed_pre;  // 上一拍
    int     CurPhasePredict;   // 预测相位
    int     StepPhaseSet;       // 每个中断的相位step(Q15)
    int     CurPhaseStepFed;    // 检测得到的电流相位变化
    int     CurPhaseStepPredict;// 预测相位变化量
    int     PhaseFwdFedCoeff;   // 前馈系数

    int     DbOptActHFreq;      // 优化生效上限频率点
    int     DbOptActLFreq;      // 优化生效下限频率点

    // DbCompCpwmWidth  连续调制的死区补偿宽度。
    int     DbCompCpwmWidth;    // 
}HVF_DB_COMP_OPT;

/************************************************************/
/*******************供外部引用变量声明***********************/
extern VF_INFO_STRUCT			gVFPar;		//VF参数
// gVFAutoVar  V/F 自动转矩提升的中间状态。
extern VF_AUTO_TORQUEBOOST_VAR  gVFAutoVar;
extern OVER_SHOCK_STRUCT		gVfOsc;	//抑制振荡用结构变量
// gWsComp  转差补偿量和滤波状态。
extern VF_WS_COMP_STRUCT		gWsComp;
// gVarAvr  V/F 平均值计算的累计状态。
extern VAR_AVR_STRUCT			gVarAvr;

//extern VF_CURRENT_CONTROL       gVfCsr;
// gHVfCur  V/F 抑振控制的电流分量。
extern MT_STRUCT				gHVfCur;

// gOscAmp  振荡幅值统计。
extern THREE_ORDER_FILTER      gOscAmp;
// gOvUdc  母线过压阈值及当前频率调节步长。
extern OVER_UDC_CTL_STRUCT		gOvUdc;

// gHVfOscDamp  振荡阻尼调节的历史值和输出。
extern HVF_OSC_DAMP_STRUCT      gHVfOscDamp;
// gHVfOscIndex  频率相关的振荡判断窗口和统计值。
extern HVF_OSC_JUDGE_INDEX      gHVfOscIndex;
// gHVfDeadBandCompOpt  高频 V/F 死区补偿参数。
extern HVF_DB_COMP_OPT          gHVfDeadBandCompOpt;

/*******************供外部引用函数声明***********************/

// 从 V/F 曲线求输出电压。
int  CalOutVotInVFStatus(int);
// 抑制运行振荡。
void OverShockControl(void);
// 控制 V/F 运行的过励磁。
void VFOverMagneticControl(void);
// 初始化 V/F 补偿和限制状态。
void VfVarInitiate(void);
// 组合转差与转矩提升补偿。
void VFWsTorqueBoostComm( void );
// 计算转差频率补偿。
void VFWSCompControl(void);		
// 处理 V/F 频率调节。
void VfFreqDeal2(void);
// 更新 V/F 速度控制量。
void VFSpeedControl(void);
// 按运行反馈计算自动转矩提升。
void VFAutoTorqueBoost(void);

// 协调过流、过压限制和正常频率目标。
void VfFreqDeal(void);
// 根据过流程度限制频率变化。
void VfOverCurDeal();
// 根据母线过压调整频率步长。
void VfOverUdcDeal();

#ifdef __cplusplus
}
#endif /* extern "C" */


#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================

