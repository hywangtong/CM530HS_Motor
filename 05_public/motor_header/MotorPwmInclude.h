// 载波、输出相位和 PWM 比较值的共享状态。
// MotorCarrier.c 计算相位及补偿量，MotorPWM.c 负责写入外设。
/***************************************************************
文件功能：PWM发波和载波计算相关
文件版本：VERSION 1.0
最新更新：2009.09.27
************************************************************/
#ifndef MOTOR_PWM_INCLUDE_H
#define MOTOR_PWM_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "SystemDefine.h"
#include "MotorInclude.h"
#include "MotorDefine.h"

/************************************************************/
/************************宏定义******************************/
#define MODLE_CPWM		    0		//连续调制
#define MODLE_DPWM		    1		//离散调制
#define OVER_MODULE_CANCEL	1		//过调制不生效
#define OVER_MODULE			0		//过调制生效

#define NARROW_PWM_CANCEL	0		//取消窄脉冲控制
#define NARROW_PWM			1		//窄脉冲控制

//#define	ZERO_VECTOR_U		0		//DPWM调制时，U相发全脉宽或零脉宽
//#define	ZERO_VECTOR_V		1		//DPWM调制时，V相发全脉宽或零脉宽
//#define	ZERO_VECTOR_W		2		//DPWM调制时，W相发全脉宽或零脉宽
//#define	ZERO_VECTOR_NONE	100		//没有发全脉宽或零脉宽的相
/************************************************************/
/***********************结构体定义***************************/
typedef struct FC_CAL_STRUCT_DEF{
	// Cnt  CalCarrierWaveFreq、ParSend2Ms、OutputPhaseLoseDetect 访问的成员。
	Uint	Cnt;
	// Time  ResetSpeedGetReg、GetFeedSpeedQEP、CalCarrierWaveFreq 访问的成员。
	Uint	Time;
	// FcBak  CalCarrierWaveFreq、InitForMotorApp、PmsmSvcCalFc 访问的成员。
	Uint	FcBak;
    // FcLimitOvLoad  CalCarrierWaveFreq 中写入值来自 gBasePar.FcSet*10。
    Uint    FcLimitOvLoad;
}FC_CAL_STRUCT;//计算载波频率程序使用的数据结构
typedef struct ANGLE_STRUCT_DEF {
	long 	StepPhase;			//步长角度（计算出来）
	long 	StepPhaseApply;		//步长角度（实际使用）
	int 	IMPhase; 			//磁场相位
	// IMPhaseApply  CalOutputPhase 中写入值来自 ((s32)gPhase.IMPhase << 16)。
	long    IMPhaseApply;
	int 	OutPhase; 			//PWM角度
	int  	CompPhase;			//相位延迟补偿角度
	s16     OutVoltPhaseCom;    //发波补偿相位
	int  	RotorPhase;			//转子角度
	s16     IMPhaseBak;         //上一拍磁场相位
}ANGLE_STRUCT;
typedef struct OUT_VOLT_STRUCT_DEF {
	int  	Volt;				//Q12中间计算过程的输出电压和相位
	int     MaxOutVolt;         //Q12以电机电压的标么值
	int     vfSplit;            //si, 1V, VF分离时的输出电压
	// VoltPhase  HVfOscDampDeal 中写入值来自 atan(gHVfOscDamp.VoltSmSet, gHVfOscDamp.VoltAmp)。
	int   	VoltPhase;
    int     LimitOutVoltPer;    //Q12,励磁电流调整电压
	// LimitOutVolt  输出电压允许上限。
	int     LimitOutVolt;
	u16     MaxOutVoltPer;		///电流环输出上限
	int  	VoltApply;			//Q12计算调制系数使用的输出电压和相位
	int     VoltDisplay;        //显示输出电压，基值为变频器额定电压
	// VoltApplyFilt  SendDataPrepare 访问的成员。
	int     VoltApplyFilt;
	// VoltPhaseApply  RunCaseRun2Ms 中写入值来自 gHVfOscDamp.VoltPhase。
	int   	VoltPhaseApply;
	// VoltSVCCalSignal  无传感器电压计算标志。
	Uint	VoltSVCCalSignal;
	// VoltSVCCalSignalB  第二路无传感器电压计算标志。
	Uint	VoltSVCCalSignalB;
    Uint    OverModleCoff;		///过调制电压提升值,F0-25(3,0~10)
    // antiVolt  HVfCurReDecomp 中写入值来自 qsqrt(m_AntiVolt)。
    Uint    antiVolt;
    // detVfVoltUp  VfVarInitiate、CalTorqueUp 访问的成员。
    int16   detVfVoltUp;
}OUT_VOLT_STRUCT;
typedef enum ZERO_LENGTH_PHASE_SELECT_ENUM_DEF{
    ZERO_VECTOR_U,        //DPWM调制时，U相发全脉宽
    ZERO_VECTOR_V,        //DPWM调制时，V相发全脉宽  
    ZERO_VECTOR_W,        //DPWM调制时，W相发全脉宽
    ZERO_VECTOR_NONE=100  //没有发全脉宽的相
}ZERO_LENGTH_PHASE_SELECT_ENUM;//PWM输出，指明哪一相发的是全脉宽
typedef struct PWM_OUT_STRUCT_DEF {
	// U  对应相的分量。
	long	U;
	// V  对应相的分量。
	long	V;
	long	W;				//该结构前面的参数不要改变
    // gZeroLengthPhase  InitForMotorApp 中写入值来自 ZERO_VECTOR_NONE。
    ZERO_LENGTH_PHASE_SELECT_ENUM  gZeroLengthPhase; 
	
	// Ratio  OutPutPWMVF 中判断条件为 Ratio > 4096。
	int    Ratio;
	// OverModule  OutPutPWMVF 中写入值来自 OVER_MODULE。
	int    OverModule;
	Uint	gPWMPrd;		//计算得到载波周期
	Uint	gPWMPrdApply;	//中断中实际使用载波周期

	Uint	AsynModle;		//异步调制模式/同步调制模式选择
	Uint	PWMModle;		//连续调制模式/离散调制模式选择
	// SoftPWMTune  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[43] 。
	Uint    SoftPWMTune;
	// SoftPWMCoff  软 PWM 调整系数。
	int    	SoftPWMCoff;
    
    // PwmModeSwitchHF  高频区调制模式切换标志。
    int     PwmModeSwitchHF;
    // PwmModeSwitchEn  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[67] 。
    int     PwmModeSwitchEn;
}PWM_OUT_STRUCT;	//作为PWM输出的结构

typedef struct DEAD_BAND_STRUCT_DEF{
   int		DeadBand;			//死区时间
   Uint     DeadTimeSet;       //1140V死区时间调整系数
   int		Comp;				//补偿时间
   Uint     CompCoff;           //死区补偿量校正系数
   // CompU  CalDeadBandComp 中写入值来自 CompOnePhase(phase,m_Com)。
   int     	CompU;
   // CompV  CalDeadBandComp 中写入值来自 CompOnePhase(phase,m_Com)。
   int     	CompV;
   // CompW  CalDeadBandComp 中写入值来自 CompOnePhase(phase,m_Com)。
   int     	CompW;
   // MTPhase  旋转坐标系相角。
   int		MTPhase;
   // InvCurFilter  CalDeadBandComp 中判断条件为 InvCurFilter < 512。
   Uint     InvCurFilter;
}DEAD_BAND_STRUCT; 	//死区/死区补偿相关变量
typedef struct SYN_PWM_STRUCT_DEF {
	// FcApply  实际采用的载波频率。
	Ulong   FcApply;
	Uint	ModuleApply;	//实际使用的调制方式
	Uint 	Index;			//同步调制的载波比
	// AbsFreq  CalCarrierWaveFreq 中写入值来自 gMainCmd.FreqReal/100。
	Uint	AbsFreq;
	// Flag  CalCarrierWaveFreq、SynPWMAngleCal、CBCLimitCurProtect 访问的成员。
	Uint	Flag;
}SYN_PWM_STRUCT;	//


/************************************************************/
/*******************供外部引用变量声明***********************/
// gFcCal  载波频率选择的计算状态。
extern FC_CAL_STRUCT			gFcCal;
extern ANGLE_STRUCT			    gPhase;		//角度结构
// gOutVolt  输出电压指令、相位和分离模式电压。
extern OUT_VOLT_STRUCT			gOutVolt;
extern Uint					    gRatio;			//调制系数
// gPWM  三相比较值和本次应用的载波周期。
extern PWM_OUT_STRUCT			gPWM;
// gSynPWM  同步调制档位和切换状态。
extern SYN_PWM_STRUCT			gSynPWM;
// gDeadBand  死区补偿幅度及三相修正结果。
extern DEAD_BAND_STRUCT		    gDeadBand;

/************************************************************/
/*******************供外部引用函数声明***********************/
// 补偿死区并约束比较值范围。
void DeadBandComp(void);
// 处理端点切换后写入各相周期及比较寄存器。
void SendPWM(void);
// 根据载波约束选择实际使用的频率。
void CalCarrierWaveFreq(void);
// 处理软 PWM 的载波变化。
void SoftPWMProcess(void);
// 累计角度并生成输出相位。
void CalOutputPhase(void);
// 由三相相位求各自死区补偿。
void CalDeadBandComp(void);
// 设置三相 PWM 时基、比较及保护动作。
void InitSetPWM(void);
// 将矢量控制指令转换为三相比较值。
void OutPutPWMVC(void);
// 根据 V/F 电压和角度生成比较值。
void OutPutPWMVF(void);

// 异步机无速度传感器控制的死区补偿。
void ImSvcDeadBandComp(void);
// 计算高频 V/F 的死区补偿。
void HVfDeadBandComp(void);
// 异步机闭环矢量控制的死区补偿。
void ImFvcDeadBandComp(void);
// 永磁机闭环矢量控制死区补偿。
void PmFvcDeadBandComp(void);


#ifdef __cplusplus
}
#endif /* extern "C" */


#endif  // end of definition
