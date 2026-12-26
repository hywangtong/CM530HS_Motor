// 永磁同步电机无速度传感器控制的估算状态。
// 上次电流、电压和滤波结果跨周期保留，复位入口见 MotorIPMSVC.c。
/***********************************Inovance***********************************
功能描述（Function Description）:
最后修改日期（Date）：
修改日志（History）:（以下记录为第一次转测试后，开始记录）
	作者 		时间 		更改说明
1 	xx 		xxxxx 		xxxxxxx
2 	yy 		yyyyy 		yyyyyyy
************************************Inovance***********************************/
#ifndef MOTOR_IPM_SVC_INCLUDE_H
#define MOTOR_IPM_SVC_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "DataTypeDef.h"

/* Private typedef -----------------------------------------------------------*/
typedef struct PMSM_ROTOR_POS_EST_STRUCT_DEF{
	// Ka  ParGet2Ms、PrepareParForPmsmSvc 访问的成员。
	u16		Ka;                 //Q7   
	// Kb  ParGet2Ms、PrepareParForPmsmSvc 访问的成员。
	u16     Kb;		            //Q4 ///Q5   	
	u16		Kc;                 //Q10  固定值768	 
    // TDivLdCoef  PrepareParForPmsmSvc 中写入值来自 ((m_s32<<8)/gMotorExtPer.LD)。
    s32     TDivLdCoef;         //Q10
    // TDivLqCoef  PrepareParForPmsmSvc 中写入值来自 ((m_s32<<8)/gMotorExtPer.LD)。
    s32     TDivLqCoef;
    // KiForEmf  PrepareParForPmsmSvc 中写入值来自 (((s32)gPmsmRotorPosEst.Ka * m_s32)>>5)。
    s32   	KiForEmf;			//Q17
	// KiForSpeed  速度调节积分系数。
	s32		KiForSpeed;			//Q15
	// InvOfKf  PrepareParForPmsmSvc 中写入值来自 1048576L/m_s32。
	s32		InvOfKf;            //Q10    
    s32     FcSetPer;           //载波频率标么值 Q10格式
    s32 	TsPer;              //时间标么值 Q20    
	s32  	IdLast;             //D轴电流上次采样值，Q12
	// IqLast  PmsmSvcCtrl 中写入值来自 m_Iq。
	s32 	IqLast; 
	s32  	UdLast;             //D轴电压上次计算值，Q12
	// UqLast  PmsmSvcCtrl 中写入值来自 m_Uq。
	s32 	UqLast;
    s32 	IdEstValue;         //Id估计值 Q12		
	// IqEstValue  PmsmSvcCtrl 中写入值来自 m_Long + gPmsmRotorPosEst.IqLast。
	s32 	IqEstValue;		
    s32 	DetaId;             //估算值与真实值的偏差，Q12	
	// DetaIq  交轴电流偏差。
	s32 	DetaIq;	    
	s32   	BmfEstValue;        //反电动势估算值，Q12
	// BmfEstValueLast  GetEMFUamp 中写入值来自 gPmsmRotorPosEst.BmfEstValue。
	s32   	BmfEstValueLast;    
	s32 	SpeedEstValue;	    //速度估算值，Q15
    // SpeedEstValueLast  PmsmSvcCtrl 中写入值来自 gPmsmRotorPosEst.SpeedEstValue。
    s32 	SpeedEstValueLast;    
	// SpeedEstValueLpf  估算转速低通滤波后的值。
	s32 	SpeedEstValueLpf;      
	s32 	SvcRotorSpeed;      //用于速度环的运行频率估计值，Q15       
	s32 	SvcRotorPos;        // 转子位置估计值，Q32
    // FcLow  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[89]。
    u16     FcLow;
	u16 	SvcSpeedLpfTs;	     //速度滤波时间常数
	u16 	SvcSpeedLpfCoef;	 //速度滤波系数	
	u16     FcSetlpf;            //滤波后的载波频率
    s16     SvcIdMaxForLowSpeed; //低速增磁电流,F3-24(15.0,0~80.0)
    s16     SvcIdSetForLowSpeed; //低速增磁电流标幺值,电机额定电流为基值,Q12
    s16     SvcIdMaxForHighSpeed; //同步电机运行空载电流F4-21(5.0,0~50.0) 
    // TimeBak  ReadRTPos 中写入值来自 gRotorTrans.SampleTime。
    u32     TimeBak;
    // SampleTime  ReadRTPos 中写入值来自 GetTime()。
    u32     SampleTime;
    u16     FcCoff;              //一个载波周期调整两次和调整一次的系数(单次发波时为40,两次发波时为20)

    // PosError  位置指令与反馈的偏差。
    s16     PosError;
    // SpeedError  速度指令与反馈之差。
    s16     SpeedError;

    s16     SvcLowSpeedMode;     //低频运行方式;0-正常的SVC;1-只在减速时有效,2-低于某一频率值即为有效,也就是对加速,恒速均如此,P0-04(0,0~1) 
    s16     ImBrake;			 ///同步机低频模式1低频励磁,P0-07(50,0~80)
    // BrakeFreq  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 5 ] 。
    s16     BrakeFreq;
    s16     BrakeFlagD;         // 1-低频运行处理方式有效
    // CurFreqSetReal  Main05msMotor 中写入值来自 gMainCmd.FreqSetReal * 100。
    s32     CurFreqSetReal;         // 0.0001Hz
    s16     Step;               // // 0.0001Hz  每0.5ms变化步长
	u16     SpeedCheckEnable;  // 开启SVC速度跟踪模式,F1-00(0,0~2)
	// gSoftSpeedCheck_CheckTimeCount  Main2msMotorB 中判断条件为 gSoftSpeedCheck_CheckTimeCount >=50。
	u16     gSoftSpeedCheck_CheckTimeCount;
	u16     AddFluxSwiFre;//低频增磁截止频率,F3-25(10,0~100)
}PMSM_ROTOR_POS_EST_STRUCT;

// 计算估算器使用的载波参数。
extern void PmsmSvcCalFc(void);
//extern void ResetParForPmsmSvc(void);
// 用电压和反馈电流更新转速及位置估计。
extern void PmsmSvcCtrl(void);
extern volatile Uint gSvcIqCapture;
extern void CaptureSvcIq(s32 tsPer);
// 生成低速运行所需的励磁电流。
extern void PmsmSvcCalImForLowSpeed();

// gPmsmRotorPosEst  无传感器位置估算的电压电流历史与速度估计。
extern PMSM_ROTOR_POS_EST_STRUCT	gPmsmRotorPosEst;
#define SvcSetRotorPos(x)			gPmsmRotorPosEst.SvcRotorPos = (((s32)(x))<<16)    //重置gPmsmRotorPosEst.SvcRotorPos
#define VfSetRotorPos(x)            gPhase.IMPhaseApply  =  (((s32)(x))<<16)
#ifdef __cplusplus
}
#endif /* extern "C" */

#endif  // end of definition

/******************************* END OF FILE***********************************/

