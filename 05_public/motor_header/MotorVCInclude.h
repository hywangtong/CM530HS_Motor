// 矢量控制的速度环、电流环与转矩限幅参数。速度调节器输出还需经过限幅才能用作电流给定。
/***************************************************************
文件功能：和矢量控制相关的数据结构定义，变量申明
文件版本：VERSION 1.0
最新更新：2007.09.27

************************************************************/
#ifndef MOTOR_VC_INCLUDE_H
#define MOTOR_VC_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "SystemDefine.h"
#include "MotorDefine.h"
#include "SubPrgInclude.h"
#include "MotorInclude.h"
/************************************************************/
/************************数据结构定义************************/
typedef struct VC_INFO_STRUCT_DEF {
	Uint 	ASRKpLow;				//低频速度环KP
	Uint 	ASRTILow;				//低频速度环TI
	Uint 	ASRKpHigh;				//高频速度环KP
	Uint 	ASRTIHigh;				//高频速度环TI
	Uint 	ASRKpZero;				//零频速度环KP
	Uint 	ASRTIZero;				//零频速度环TI
	Uint 	ASRSwitchLow;			//低频切换频率
	Uint 	ASRSwitchHigh;			//高频切换频率
	Uint    ASRSwitchZero;			//零频切换频率
	Uint    ZeroServer;             //零伺服使能
	Uint    AntiDirEnable;          //停机防反转功能使能

	//Uint 	ACRKpLow;				//电流环KP
	//Uint 	ACRKiLow;				//电流环KI

    Uint    AcrImKp;        // 同步机和异步机电流环参数
    Uint    AcrImKi;        // M 轴电流环积分
    Uint    AcrItKp;        // T轴电流环增益
    Uint    AcrItKi;        // T轴电流环积分
    // SvcMode  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[54] 。
    Uint    SvcMode;
    
    Uint    VcOverExc;              //矢量过励磁增益,F3-15(0,0~200)
	Uint 	PosVCTorqueLim;			//VC转矩限定,F3-21(150.0,0~200.0)
	Uint    NegVCTorqueLim;         //发电转矩限定,F3-23(150.0,0~200.0)
	Uint 	VCWsCoff;				//VC转差补偿
	Uint    VCSpeedFilter;			//VC速度环滤波时间
	Uint 	VCTorqFilter;			//SVC转矩滤波系数
	Uint    FreqWsCalMode;          //转差修正量计算模式
	Uint    FreqWsVolSub;           //按T轴电压计算转差修正量时，电压修正量
	Uint    FreqWsVolModify;        //按T轴电压计算转差修正量时，修正量设定值	
	// TorMasToFol  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[107] 。
	s16     TorMasToFol;
	s32     AsrOut;                 //速度环输出 
}VC_INFO_STRUCT;	//和矢量控制相关的参数设置数据结构
typedef struct UDC_LIMIT_IT_STRUCT_DEF {
    int    UDCLimit;           //由于母线电压上升，限制的转矩上限
    // UDCBak  上次保存的母线电压。
    int    UDCBak;
    // UDCBakCnt  母线电压历史计数。
    int    UDCBakCnt;
    // UDCDeta  母线电压变化量。
    int    UDCDeta;
    int    FirstOvUdcFlag;     //第一次母线电压上升到限制值
    // UdcPid  母线电压限制调节器。
    PID_STRUCT  UdcPid;
}UDC_LIMIT_IT_STRUCT;	//速度环调节数据结构
typedef struct ASR_STRUCT_DEF {
	// Asr  速度环调节器及历史状态。
	PID_STRUCT	Asr;
    Uint        AsrQpi;             // 按位，个位:Qp；十位:Qi；
    PID_STRUCT  TorqueLimitPid;     // 非转矩控制，最大电流限制pid
	// KPHigh  PrepareAsrPar 中写入值来自 gVCPar.ASRKpHigh<<8。
	int  	KPHigh;
	// KPLow  PrepareAsrPar 中写入值来自 gVCPar.ASRKpLow<<8。
	int  	KPLow;
	u16     KPLowCoff;              // 不同编码器下低速Kp系数不同
	// KPZero  PrepareAsrPar1 中写入值来自 Min(m_Long,32767)。
	int     KPZero;
	// KIHigh  PrepareAsrPar1 中写入值来自 Min(m_Long,32767)。
	int  	KIHigh;
	// KILow  PrepareAsrPar1 中写入值来自 Min(m_Long,32767)。
	int  	KILow;
	// KIZero  PrepareAsrPar1 中写入值来自 Min(m_Long,32767)。
	int     KIZero;
	// SwitchHigh  PrepareAsrPar 访问的成员。
	int  	SwitchHigh;
	// SwitchLow  PrepareAsrPar 访问的成员。
	int  	SwitchLow;
	// TorqueLimit  CalTorqueLimitPar 中写入值来自 m_TorLimit。
	int  	TorqueLimit;
	// NegTorqueLimit  负向转矩限制幅值。
	s16     NegTorqueLimit;
	// PosTorqueLimit  CalTorqueLimitPar 中写入值来自 m_TorLimit。
	s16     PosTorqueLimit;
	// DetaPos  两次采样的位置差。
	long    DetaPos;
	s32     FreqFeed;               /*反馈频率*/
    s32     FreqFeedFilter;         /*反馈频率*/
    s32     FreqSet;                /*设定频率*/
    s32     DetaFreq;               /*频率偏差*/

    s32     Total;                  /*积分累加量*/
    s32     Out;                    /*输出*/

	s32 	FreqSetStep;            /*设定频率每载波周期变化步长*/
	s32 	PosSet;                 /*设定频率的积分(设定电角度)*/
	s32     PosSetAdd;              /*增加防反转功能运行角度*/

    s16     Kp;                     /*当前使用的KP*/
    s16     Ki;                     /*当前使用的KI*/
    s16     KiPos;                  /*速度环变形后的KI*/
    // KiPosBak  PrepareAsrPar1 中写入值来自 gAsr.Ki。
    s16     KiPosBak;
    s16     OutFlag;                /*输出标志:0不饱和，1正饱和，2负饱和*/
    
	// KpZero  零速区比例增益。
	s16  	KpZero;
	// KiZero  零速区积分增益。
	s16  	KiZero;
	u16     Mode;                   // 速度环模式
	// FreqSetMaxLimitByUdc  母线电压约束下的给定频率上限。
	s16     FreqSetMaxLimitByUdc;
}ASR_STRUCT;	//速度环调节数据结构
typedef struct VC_CSR_PARA_DEF{
    long   ImModify;            //开环矢量电压计算运行时间  
    Uint   ExecSetMode;         // 0 励磁电流反比速度设定；1 根据最大电压调整
    Uint   ImAcrKp;             //励磁电流给定值调节器KP
    Uint   ImAcrKi;             //励磁电流给定值调节器KI
    Uint   ImModefyAdd;         //励磁电流给定值正向修正量
    Uint   ImModefySub;         //励磁电流给定值反向修正量
    Uint   LmGain;              //弱磁区互感变化增益
}VC_CSR_PARA;

typedef struct MODIFYWS_STRUCT_DEF{
	// Faiq  交轴磁链。
	int    Faiq;
    Uint   WsMax;   //调节器上限设定值
    // Kp  比例增益。
    Uint   Kp;      
    // Amp  矢量幅值。
    int    Amp;
	// Wsout  角速度输出。
	int    Wsout; 
    // Tmp  调节器暂存量。
    int    Tmp;
	// Delta  编辑步长及方向。
	int    Delta;
	// tc  调节时间常量。
	int    tc;
    // tmp1  调节器中间值。
 	int    tmp1;
 	int 	tmp2;               // SVC 优化开启功能码
    // Theta  相角。
 	Uint    Theta;  
    // Ea  第一轴反电势。
 	int    Ea;
    // Eb  第二轴反电势。
 	int    Eb; 
    // Utheta  输出电压角度。
 	int    Utheta;  
	// Xztotal  调节累计值。
	int    Xztotal;
}MODIFYWS_STRUCT;

typedef struct PMSM_FLUX_WEAK_DEF  //同步机弱磁
{
    // VoltCoef  电压换算系数。
    long  VoltCoef;           
    // CurrCoef  电流定标系数。
    long  CurrCoef;
    // IqLpf  ResetParForPmsmFwc、PmsmMaxTorqCtrl、PmsmFwcCalMethod 访问的成员。
    int   IqLpf;
    // VoltLpf  PmsmFwcAdjMethod、PmsmFreqAdjMethod、PmsmFwcMixMethod 访问的成员。
    int   VoltLpf;
    // VoltMax  可用电压上限。
    long  VoltMax;
    long  Omg;                	// 实际角速度，Q10格式  
    // Ld  直轴电感。
    Ulong Ld;
    // Lq  交轴电感。
    Ulong Lq;
    // Flux  磁链幅值。
    Ulong Flux;
	int   FreqMax;				///1/2标幺值电机频率
	int   IdMax;				///最大弱磁电流,Q12
    long  AdId;					///弱磁电流
	// AdFreq  ResetParForPmsmFwc、PmsmFreqAdjMethod 访问的成员。
	s16   AdFreq;
	long  IdForTorq;			///最大转矩比电流,Q12
    // AdIdIntg  PmsmFwcAdjMethod 中写入值来自 __IQsat(m_s32, 0, -((long)gPmFluxWeak.IdMax)<<15)。
    long  AdIdIntg;
	// AdFreqIntg  PmsmFreqAdjMethod 中写入值来自 __IQsat(m_s32, 0, -((long)gPmFluxWeak.FreqMax)<<15)。
	long  AdFreqIntg;
	// DecFluxCoff  弱磁换算系数。
	int   DecFluxCoff;
	Uint  FluxWeakDepth;		///同步电机输出电压饱和裕量,F3-33(0~50),越大弱磁越早
    // AdIq  交轴电流调整量。
    long  AdIq;
    // AdIqIntg  交轴电流调节的积分量。
    long  AdIqIntg;
    // IdMixAdjFlag  PmsmFwcMixMethod 中判断条件为 IdMixAdjFlag == 1。
    long  IdMixAdjFlag;
    // SalientRate  ResetParForPmsmFwc 中写入值来自 ((u32)gMotorExtInfo.LQ * 10UL)/gMotorExtInfo.LD。
    Uint  SalientRate;
    s16   SalientRateCoff;           // 同步机凸极调整,F3-34(100,50~500)   
    s16   CalImAdjGain;                  // 同步机磁通减小增益 
	u16   PmsmMaxTorqCtrlEnable;        // 最大转矩电流比使能控制
}PMSM_FLUX_WEAK_STRUCT;
/************************************************************/
/************************变量引用申明************************/
extern VC_INFO_STRUCT			gVCPar;			//VC参数
extern MT_STRUCT_Q24            gIMTSet;		//MT轴系下的设定电流
extern MT_STRUCT_Q24            gIMTSetApply;	//MT轴系下的电流指令值
extern MT_STRUCT				gUMTSet;		//MT轴系下的设定电压
extern AMPTHETA_STRUCT			gUAmpTheta;		//极坐标下设定电压

// gImAcrQ24  励磁轴 Q24 电流调节器。
extern PID32_STRUCT     gImAcrQ24;
// gItAcrQ24  转矩轴 Q24 电流调节器。
extern PID32_STRUCT     gItAcrQ24;
// gIMAcr  励磁轴电流调节器状态。
extern PID32_STRUCT        gIMAcr;
// gITAcr  转矩轴电流调节器状态。
extern PID32_STRUCT        gITAcr;

extern ASR_STRUCT				gAsr;			//速度环
// gVcCsrPara  矢量控制电流环的参数组。
extern VC_CSR_PARA              gVcCsrPara;
// gModifyws  角速度修正量。
extern MODIFYWS_STRUCT          gModifyws;
// gPWMVAlphBeta  静止坐标系的两轴调制电压。
extern MT_STRUCT               gPWMVAlphBeta;
// gUdcLimitIt  母线电压对转矩电流的限制状态。
extern UDC_LIMIT_IT_STRUCT      gUdcLimitIt;
/************************************************************/
/*******************供外部引用函数声明***********************/
// 重建矢量控制器的初始状态。
extern void ResetParForVC(void);
// 计算励磁电流给定。
extern void CalIMSet(void);
// 执行矢量控制的速度调节。
extern void VCSpeedControl(void);
// 计算静止坐标系的电压分量。
extern void VcCalABVolt(void);
// 准备异步机电流环参数。
extern void PrepImCsrPara(void);
// 准备同步机电流环参数。
extern void PrepPmsmCsrPrar(void);
extern volatile Uint gPmIqSatEnable;
extern volatile Uint gPmIqSatRatioQ14[9];
// 准备电流调节器参数。
extern void PrepareCsrPara(void);
// 对 M、T 轴电流偏差分别执行定点调节。
extern void VCCsrControl(void);


#ifdef __cplusplus
}
#endif /* extern "C" */


#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================

