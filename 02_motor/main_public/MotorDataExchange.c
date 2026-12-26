// 数组下标是两层之间的接口约定。
// ParGet 接收给定，ParSend 发布反馈，功能层的对应操作见 FunInterface.c。
/****************************************************************
文件功能：和功能模块的数据交互程序，单CPU下使用数组拷贝，双CPU下通讯
文件版本： 
最新更新： 
	
****************************************************************/
#include "MotorInclude.h"
#include "MotorIPMSVC.h"

//------------------性能版本号显示--------//
// 定义通用软件版本信息


//Uint gCoreSoftWareVesion = (CORE_SOFTWARE_VERSION << 8) + CORE_SOFTWARE_VERSION_TEMP;             // 高8位:通用软件，低8位:升级过程
//Uint gCoreNonStandardVesion = (CORE_NON_STANDARD_VERSION << 6) + CORE_NON_STANDARD_VERSION_TEMP;  // 高10位:非标号，低6位:非标升级过程
//Uint gCoreTmpsoftNoAndVersion = (CORE_TEMP_SOFTWARE_NO << 6) + CORE_TEMP_SOFTWARE_VERSION;        // 高10位:临时软件号，低6位:临时升级过程
//Uint gCoreSoftType = (CORE_SOFT_TYPE << 8) + CORE_IS_TEMP_SOFTWARE;                               // 高8位:通用或非标，低8位:是否临时版本

Uint gCoreSoftWareVesion = (CORE_SOFTWARE_VERSION << 8) + CORE_SOFTWARE_VERSION_TEMP;             // 高8位:通用软件，低8位:升级过程
Uint gCoreNonStandardVesion = (CORE_NON_STANDARD_VERSION << 6) + CORE_NON_STANDARD_VERSION_TEMP;  // 高10位:非标号，低6位:非标升级过程
Uint gCoreTmpsoftNoAndVersion = (CORE_TEMP_SOFTWARE_NO << 6) + CORE_TEMP_SOFTWARE_VERSION;        // 高10位:临时软件号，低6位:临时升级过程
Uint gCoreSoftType = (CORE_SOFT_TYPE << 8) + CORE_IS_TEMP_SOFTWARE;                               // 高8位:通用或非标，低8位:是否临时版本

// // 全局变量定义
//#define     NUM_2MS_F2M     151     // 功能2ms传递给驱动
#define     NUM_2ms_FUNC_TO_MOTOR           120   //
#define     NUM_2ms_FUNC_TO_MOTOR_debug     30   
//#define     NUM_2MS_M2F     60      // 驱动2ms传递给功能
#define     NUM_2ms_MOTOR_TO_FUNC           34
#define     NUM_2ms_MOTOR_TO_FUNC_debug     30
#define     NUM_05MS_F2M    14      // 功能05ms传递给驱动
#define     NUM_05MS_M2F    5       // 驱动05ms传递给功能
#define     NUM_TUNE_M2F    20      // 驱动调谐时传递给功能(2ms)

// gSendToMotor05MsDataBuff  功能层写入的快速命令及频率给定。
int  gSendToMotor05MsDataBuff[NUM_05MS_F2M];
// gSendToMotor2MsDataBuff  功能层发送的慢速参数和电机配置。
int  gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + NUM_2ms_FUNC_TO_MOTOR_debug+3];
// gSendToFunctionDataBuff  电机层回传的状态、故障及监视数据。
int  gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC + NUM_2ms_MOTOR_TO_FUNC_debug];
// gRealTimeToFunctionDataBuff  电机层实时反馈通道。
int  gRealTimeToFunctionDataBuff[NUM_05MS_M2F];
// gParaIdToFunctionDataBuff  电机辨识结果回传区。
int  gParaIdToFunctionDataBuff[NUM_TUNE_M2F];

Uint uReservedData;              // 保留参数


// gPmFluxWeak  永磁电机弱磁调节量、积分历史和限幅参数。
extern PMSM_FLUX_WEAK_STRUCT   gPmFluxWeak;
// gTestView  main 中写入值来自 m_DetaTime。
// gTestView1  第二个调试观察量。
extern u16 gTestView,gTestView1;
/**************************************************************
	0.5Ms循环中，从功能模块获取需要的所有参数(暂时不传该组参数)
*************************************************************/
// 当前实现为空，保留接口供调用方使用。
void ParSend05Ms(void)
{
    //gRealTimeToFunctionDataBuff[0]	=	gUDC.uDC	;
    //gRealTimeToFunctionDataBuff[1]	=	gLineCur.CurBaseInv	;
    //gRealTimeToFunctionDataBuff[2]	=	gIAmpTheta.anglePF	;
    //gRealTimeToFunctionDataBuff[3]	=	gVfCsr.active	;
    //gRealTimeToFunctionDataBuff[4]	=	gOutVolt.VoltApply	;
}

// 解包运行命令、辨识编号和快速给定。
void ParGet05Ms(void)
{
	// m_Data  用于更新 gGetParVarable.TuneType。
	int m_Data;
	
    gMainCmd.Command.all            =	gSendToMotor05MsDataBuff[0]	;
    gExtendCmd.all                  =	gSendToMotor05MsDataBuff[1]	;
    gMotorInfo.MotorType            =	gSendToMotor05MsDataBuff[3]	;

	// 先读取槽位 3 的电机类型，非 IM 电机的非零辨识命令还需加 10 才对应内部枚举。
	m_Data                          =   gSendToMotor05MsDataBuff[2];
	if((gMotorInfo.MotorType != MOTOR_TYPE_IM)&&(m_Data))
	{
		m_Data += 10;
	}
    gGetParVarable.TuneType         =	(TUNE_FLOW_ENUM)m_Data;
    
    // 这里是快速通道的频率给定，慢速通道的目标频率另存到 FreqDesired。
    gMainCmd.FreqSet                =	gSendToMotor05MsDataBuff[4]	;
    gOutVolt.vfSplit                =	gSendToMotor05MsDataBuff[5]	;
    gMotorInfo.Votage               =	gSendToMotor05MsDataBuff[6]	;

    gMotorInfo.CurrentGet           =	gSendToMotor05MsDataBuff[7]	;
    gMotorInfo.Frequency            =	gSendToMotor05MsDataBuff[8]	;
    gVFPar.VFLineType               =	gSendToMotor05MsDataBuff[9]	;

    gVFPar.ovGain                   =    gSendToMotor05MsDataBuff[10]	;
    gVFPar.VFOverVdcLimitPoint      =    gSendToMotor05MsDataBuff[11]	;
    gVFPar.ocGain                   =    gSendToMotor05MsDataBuff[12]	;
    gVFPar.ocPoint                  =    gSendToMotor05MsDataBuff[13]	;
	
}

// 写回状态字、故障位和监视数据。
void ParSend2Ms(void)
{	
    gSendToFunctionDataBuff[0]	=	gMainStatus.StatusWord.all	;
    gSendToFunctionDataBuff[1]	=	gGetParVarable.StatusWord	;
    // 两个故障字分别写入槽位 2、3，功能层按相同顺序还原到 errorsCodeFromMotor。
    gSendToFunctionDataBuff[2]	=	gError.ErrorCode.ErrorCodeStruct.ErrorCode1	;
    gSendToFunctionDataBuff[3]	=	gError.ErrorCode.ErrorCodeStruct.ErrorCode2	;
    gSendToFunctionDataBuff[4]	=	gError.ErrorInfo[0].all	;
    gSendToFunctionDataBuff[5]	=	gError.ErrorInfo[1].all	;
    gSendToFunctionDataBuff[6]	=	gError.ErrorInfo[2].all	;
    gSendToFunctionDataBuff[7]	=	gError.ErrorInfo[3].all	;
    gSendToFunctionDataBuff[8]	=	gError.ErrorInfo[4].all	;
	gSendToFunctionDataBuff[9]	=	gLineCur.ErrorShow	;
    gSendToFunctionDataBuff[10]	=	gMainCmd.FreqToFunc	;
    gSendToFunctionDataBuff[11]	=	gOutVolt.VoltDisplay;
    gSendToFunctionDataBuff[12]	=	gTemperature.Temp	;
    gSendToFunctionDataBuff[13]	=	gMotorInfo.Current	;
    gSendToFunctionDataBuff[14]	=	gPowerTrq.TrqOutInvPu;
    gSendToFunctionDataBuff[15]	=	gAI.gAI1	;
    gSendToFunctionDataBuff[16]	=	gAI.gAI2	;
    gSendToFunctionDataBuff[17]	=	gAI.gAI3	;
    gSendToFunctionDataBuff[18]	=	gUDC.uDCBigFilter	;
    gSendToFunctionDataBuff[19]	=	gLineCur.CurPerShow	;//下垂控制用电流gLineCur.CurTorque
    gSendToFunctionDataBuff[20]	=	gLineCur.CurPerShow	;
    gSendToFunctionDataBuff[21]	=	gIPMPos.RealPos	;//旋变位置u0-36
    gSendToFunctionDataBuff[22]	=	gPowerTrq.TrqOutHoAndFo_pu	;	//主从控制中使用的转矩电流
    gSendToFunctionDataBuff[23]	=	gRotorSpeed.SpeedEncoder;
    gSendToFunctionDataBuff[24] =   gPowerTrq.InvPower_si;
    gSendToFunctionDataBuff[25] =   gPowerTrq.TrqOutMotorPu;
    gSendToFunctionDataBuff[26] =   gRotorTrans.AbsRotPos;              // ABZ编码器时用来显示参考位置和实际转子位置偏差
    gSendToFunctionDataBuff[27] =   gPowerTrq.anglePF;
    gSendToFunctionDataBuff[28] =   gIPMPos.ZSigNumSet;
    //gSendToFunctionDataBuff[29] =   gHVfOscIndex.oscIndex;      // u0- 59
   // gSendToFunctionDataBuff[29] =   gVFPar.VFLoseVdcRunOver;      // VF频率交互标志


// 版本号信息交互
    gSendToFunctionDataBuff[30] =   gCoreSoftWareVesion;
    gSendToFunctionDataBuff[31] =   gCoreNonStandardVesion;
    gSendToFunctionDataBuff[32] =   gCoreTmpsoftNoAndVersion;
    gSendToFunctionDataBuff[33] =   gCoreSoftType;
   // gSendToFunctionDataBuff[34] =   gIPMPos.DetaPosShow;   //过载累计量

// UF 参数组
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC + 0 ] =   gPmFluxWeak.AdId;///gUDC.uDCBigFilter;//gBasePar.FcSetApply;                       // uf-00
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC + 1 ] =   gPmFluxWeak.IdForTorq;///gCtrMotorType;                         // uf-01
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	2 ] =   gMainCmd.FreqSetApply;                      // uf-02
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	3 ] =   gRotorSpeed.SpeedApply;///(long)gRotorSpeed.SpeedEncoder*gBasePar.FullFreq01>>15;                         // uf-03
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	4 ] =   gRotorSpeed.SpeedFeed>>9;//gPmsmRotorPosEst.SvcRotorSpeed                 // uf-04
    
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	5 ] =   gIMTSetApply.M >> 12;                 // uf-05  
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	6 ] =   gIMTSetApply.T >> 12;//gRotorSpeed.MTTime;     // uf-06
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	7 ]	=	gIMTQ24.M >> 12;//gRotorSpeed.MTPulseNum        ;   // uf-07
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	8 ]	=	gIMTQ24.T >> 12;//gIAmpTheta.Amp 	;   // uf-08
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	9 ]	=	gPmsmRotorPosEst.DetaId;//gPmsmRotorPosEst.IdEstValue;//gAsr.TorqueLimit;//gAsr.PosTorqueLimit;//gRotorSpeed.SpeedApply;//gLineCur.CurBaseInv	;   // uf-09
    
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	10]	=	gPmsmRotorPosEst.DetaIq;//gPmsmRotorPosEst.IqEstValue;//gRotorTrans.DetaPos;//gOutVolt.LimitOutVolt;//gOutVolt.LimitOutVoltPer;//gIPMPos.ZBakUVW	;               // uf-10
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	11] =   gPmsmRotorPosEst.BmfEstValue;//(long)gLineCur.CurPer*gMotorInfo.Current>>12;//gPmFluxWeak.VoltLpf;           // uf-11
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	12]	=	gMotorInfo.Current;//gOutVolt.LimitOutVoltPer;//gUVWPG.UVWAngle;//gHVfCur.M 	;           // uf-12    
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	13]	=	gPmsmRotorPosEst.PosError;//gPmsmRotorPosEst.DetaIq;//gHVfCur.T 	;           // uf-13
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	14]	=	gPmsmRotorPosEst.SpeedError;//gPmsmRotorPosEst.BmfEstValue;//gRatio	;   // uf-14
    
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	15]	=	gUMTSet.M	;   // uf-15
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	16]	=	gUMTSet.T 	;   // uf-16
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	17]	=	gAsr.PosSet>>16;   // uf-17
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	18]	=	gUDC.uDC;   // uf-18
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	19]	=	gMainStatus.RunStep;//gIPMPos.ZDetaPos	;   // uf-19

	#if 0
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	20]	=   gLineCur.CurPerShow;//gIPMPos.ZBakDetaPos;              // uf-20
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	21]	=   gPmsmRotorPosEst.SvcRotorSpeed;              // uf-21
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	22]	=   gPmsmRotorPosEst.SvcRotorPos>>16;        // uf-22
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	23]	=   gPWM.gPWMPrd ;                  // uf-23 进入z中断的个数，
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	24]	=	gPWM.gPWMPrdApply;                   // uf-24
    
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	25]	=	gAsr.TorqueLimit;///gMainCmd.FreqSet	;           // uf-25
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	26]	=	gAsr.NegTorqueLimit;///gOverLoad.InvShow;//gTestView;//gMainCmd.DetaFreq;   // uf-26
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	27]	=	gRotorTrans.RTPos;//gTestView1	;   // uf-27
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	28]	=	gRotorTrans.ReadPos;               // uf-28gIPMPos.RotorPos
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	29]	=	gRotorTrans.PosRTBak;           // uf-29gPhase.IMPhase
	#else
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	20]	=   gPhaseLose.errMaxCur;//gIPMPos.ZBakDetaPos;              // uf-20
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	21]	=   gPhaseLose.errMinCur;              // uf-21
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	22]	=   gPhaseLose.Cnt;        // uf-22
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	23]	=   gMainCmd.FreqReal;//gUDC.uDC;                  // uf-23
    gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC +	24]	=	gLineCur.CurPerShow;                   // uf-24
 	
	gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC + 25] =	gIUVWQ24.U >> 12;///gMainCmd.FreqSet	;			// uf-25
	gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC + 26] =	gIUVWQ24.V >> 12;///gOverLoad.InvShow;//gTestView;//gMainCmd.DetaFreq;	 // uf-26
	gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC + 27] =	gIUVWQ24.W >> 12;///gRotorTrans.RTPos;//gTestView1	;	// uf-27
	gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC + 28] =	gPmsmRotorPosEst.SvcRotorSpeed;			   // uf-28gIPMPos.RotorPos
	gSendToFunctionDataBuff[NUM_2ms_MOTOR_TO_FUNC + 29] =	gPmsmRotorPosEst.SvcRotorPos>>16;			// uf-29gPhase.IMPhase
	#endif
}

// 停机时接收FD-12~20，首点固定100%。整条曲线有效后才允许补偿。
static void GetPmIqSatCurve(void)
{
    Uint i, value, previous = 1000;

    gPmIqSatEnable = 0;
    if (gSendToMotor2MsDataBuff[118] != 1) return;

    gPmIqSatRatioQ14[0] = 16384;
    for (i = 0; i < 8; i++)
    {
        // 前3点在90~92，后5点在109~113。
        value = (Uint)gSendToMotor2MsDataBuff[(i < 3) ? (90 + i) : (109 + i - 3)];
        if ((value == 0) || (value > previous)) return;
        previous = value;
        gPmIqSatRatioQ14[i + 1] = (Uint)(((u32)value * 16384UL + 500UL) / 1000UL);
    }
    gPmIqSatEnable = 1;
}

// 读取机型、额定值及控制参数。
void ParGet2Ms(void)
{    
    gSubCommand.all              =	gSendToMotor2MsDataBuff[0]	;  
    gMainCmd.FreqDesired         =	gSendToMotor2MsDataBuff[1]	;  
    gBasePar.MaxFreq             =	gSendToMotor2MsDataBuff[2]	;//F0-14,会根据小数点自行变化
    gBasePar.FcSet               =	gSendToMotor2MsDataBuff[3]	;//F0-26  
    gMotorInfo.Power             =	gSendToMotor2MsDataBuff[4]	;//F4-01电机额定功率 
    
    // 与功能层从 ratingSpeed 起连续打包的字段对齐，不能只在一端调整顺序。
    gMotorExtInfo.Rpm            =	gSendToMotor2MsDataBuff[5]	; //F4-06 
    gMotorExtInfo.I0             =	gSendToMotor2MsDataBuff[6]	; //F4-07 
    gMotorExtInfo.R1             =	gSendToMotor2MsDataBuff[7]	; //F4-08 
    gMotorExtInfo.R2             =	gSendToMotor2MsDataBuff[8]	; //F4-09 
    gMotorExtInfo.LM             =	gSendToMotor2MsDataBuff[9]	; //F4-10 
    gMotorExtInfo.L0             =	gSendToMotor2MsDataBuff[10]	; //F4-11 
	if(gMainStatus.RunStep != STATUS_GET_PAR)
	{
	  	gMotorExtInfo.RsPm           =	gSendToMotor2MsDataBuff[11]	;  //F4-17同步电机定子电阻
  		gMotorExtInfo.LD             =	gSendToMotor2MsDataBuff[12]	;  //F4-18同步电机D轴电感 
  		gMotorExtInfo.LQ             =	gSendToMotor2MsDataBuff[13]	;  //F4-19同步电机Q轴电感
	}
    gVCPar.ASRKpLow              =	gSendToMotor2MsDataBuff[14]	;  
    gVCPar.ASRTILow              =	gSendToMotor2MsDataBuff[15]	;  
    gVCPar.ASRKpHigh             =	gSendToMotor2MsDataBuff[16]	;  
    gVCPar.ASRTIHigh             =	gSendToMotor2MsDataBuff[17]	;  
    gVCPar.ASRSwitchLow          =	gSendToMotor2MsDataBuff[18]	;  
    gVCPar.ASRSwitchHigh         =	gSendToMotor2MsDataBuff[19]	;  
    gVCPar.VCWsCoff              =	gSendToMotor2MsDataBuff[20]	;  //无调用之处
    gVCPar.VCSpeedFilter          =	gSendToMotor2MsDataBuff[21]	;  //FVC测速滤波系数
    gPGData.PulseNum             =	gSendToMotor2MsDataBuff[22]	;  
    gVCPar.VcOverExc             =	gSendToMotor2MsDataBuff[23]	;  
    gLoadLose.ChkLevel           =  gSendToMotor2MsDataBuff[24]	; 
    gLoadLose.ChkTime            =  gSendToMotor2MsDataBuff[25]	; 
    gVCPar.PosVCTorqueLim        =	gSendToMotor2MsDataBuff[26]	;  //电动转矩,F3-21(150.0,0~200.0)
    gVFPar.VFTorqueUp            =	gSendToMotor2MsDataBuff[27]	;  
    gVFPar.VFTorqueUpLim         =	gSendToMotor2MsDataBuff[28]	;  
    gVFPar.VFLineFreq1           =	gSendToMotor2MsDataBuff[29]	;  
    gVFPar.VFLineVolt1           =	gSendToMotor2MsDataBuff[30]	;  
    gVFPar.VFLineFreq2           =	gSendToMotor2MsDataBuff[31]	;  
    gVFPar.VFLineVolt2           =	gSendToMotor2MsDataBuff[32]	;  
    gVFPar.VFLineFreq3           =	gSendToMotor2MsDataBuff[33]	;  
    gVFPar.VFLineVolt3           =	gSendToMotor2MsDataBuff[34]	;  
    gVFPar.VFWsComp              =	gSendToMotor2MsDataBuff[35]	;  
    gVFPar.VFOverExc             =	gSendToMotor2MsDataBuff[36]	;  
    gVFPar.VFOvShock             =	gSendToMotor2MsDataBuff[37]	;  
    gComPar.StartDCBrakeCur      =	gSendToMotor2MsDataBuff[38]	;  
    gComPar.StopDCBrakeCur       =	gSendToMotor2MsDataBuff[39]	;  
    gComPar.BrakeCoff            =	gSendToMotor2MsDataBuff[40]	;  
    gComPar.MotorOvLoad          =	gSendToMotor2MsDataBuff[41]	;  
    gComPar.PerMotorOvLoad       =	gSendToMotor2MsDataBuff[42]	;  
    gPWM.SoftPWMTune             =	gSendToMotor2MsDataBuff[43]	;  
   // gADC.DelaySet                =	gSendToMotor2MsDataBuff[44]	; 低频载波频率限制方式选择 
    gInvInfo.LowUdcPointSet          =	gSendToMotor2MsDataBuff[45]	;  
    gPGData.PGTypeGetFromFun     =	gSendToMotor2MsDataBuff[46]	;  
    gRotorSpeed.TransRatio       =	gSendToMotor2MsDataBuff[47]	;  
    gInvInfo.InvTypeSet          =	gSendToMotor2MsDataBuff[48]	;  
    gInvInfo.GpTypeSet           =	gSendToMotor2MsDataBuff[49]	;  
    gInvInfo.TempType            =	gSendToMotor2MsDataBuff[50]	;   
    gInvInfo.UDCCoff             =	gSendToMotor2MsDataBuff[51]	;  
    gInvInfo.CurrentCoff         =	gSendToMotor2MsDataBuff[52]	;  
    gUVCoff.UDivVGet             =	gSendToMotor2MsDataBuff[53]	;  //u/V电流采样系数
    gVCPar.SvcMode               =	gSendToMotor2MsDataBuff[54]	;  
    gDeadBand.DeadTimeSet        =	gSendToMotor2MsDataBuff[55]	; 
    gPmsmRotorPosEst.SpeedCheckEnable     =	gSendToMotor2MsDataBuff[56]	;  // 转速跟踪使能模式,F1-00(0,0~2)
    gComPar.SpdSearchTimeSet     =	gSendToMotor2MsDataBuff[57]	;  
    gIPMPos.PowerOffPos          =	gSendToMotor2MsDataBuff[58]	;       // 上次掉电同步机角度
    gRotorTrans.Poles            =	gSendToMotor2MsDataBuff[59]	;   
    gMotorExtInfo.BemfVolt       =	gSendToMotor2MsDataBuff[60]	;  
    gVCPar.AcrImKp               =	gSendToMotor2MsDataBuff[61]	;  
    gVCPar.AcrImKi               =	gSendToMotor2MsDataBuff[62]	;  
    gVCPar.AcrItKp               =	gSendToMotor2MsDataBuff[63]	;  
    gVCPar.AcrItKi               =	gSendToMotor2MsDataBuff[64]	;   
    gPGData.SpeedDir             =	gSendToMotor2MsDataBuff[65]	;  
    gPGData.PGErrDetTime         =	gSendToMotor2MsDataBuff[66]	;   // F4-37PG 断线检测时间
    gPWM.PwmModeSwitchEn         = gSendToMotor2MsDataBuff[67] ;  //CpWM、DPWM切换使能选择
    gUVWPG.UvwDir                           =	gSendToMotor2MsDataBuff[68]	;  
    gUVWPG.UvwZeroPos_deg                   =	gSendToMotor2MsDataBuff[69]	;  

  //=====================Pmsm使用参数========================================

    gFluxWeak.Mode                          =	gSendToMotor2MsDataBuff[70]	; //同步电机弱磁模式弱磁模式,F3-30(1,0~2)
    gFluxWeak.CoefFlux                      =	gSendToMotor2MsDataBuff[71]	;  //同步电机弱磁增益，0-50[5]
    gOutVolt.OverModleCoff					=	gSendToMotor2MsDataBuff[72];    //增加过调制系数  ，F0-25
    gPmsmRotorPosEst.SvcIdMaxForHighSpeed	=	gSendToMotor2MsDataBuff[73];    //增加同步电机运行空载电流F4-21(5.0,0~50.0)
   // gFluxWeak.IdMax                         =	gSendToMotor2MsDataBuff[72]	;  //同步电机弱磁最大电流，1-300【50】
    //gFluxWeak.CoefAdj                       =	gSendToMotor2MsDataBuff[73]	;  //调整系数，30-500【100】
    gFluxWeak.CoefKI                        =	gSendToMotor2MsDataBuff[74]	; //弱磁电流环积分系数，2-10【2】,F3-32
   
    gPmFluxWeak.FluxWeakDepth               =	gSendToMotor2MsDataBuff[75]	;//同步电机输出电压上限裕量，0-50%[5],F3-33
    gIPMInitPos.CurLimitAdj                 =	gSendToMotor2MsDataBuff[76]	;//同步电机初始位置检测电流，50%-180%[80%]
    gIPMInitPos.InitTestFlag                =	gSendToMotor2MsDataBuff[77]	;//初始位置检测方式0-2[0]
    uReservedData                           =	gSendToMotor2MsDataBuff[78]	;
    gPmFluxWeak.SalientRateCoff             =   gSendToMotor2MsDataBuff[79]	;//同步电机凸极率增益，50-500[100],F3-34
    gPmFluxWeak.PmsmMaxTorqCtrlEnable       =   gSendToMotor2MsDataBuff[80]	;//同步电机最大转矩比电流控制,0-1[0],F3-36
	gPmDecoup.EnableDcp                     =	gSendToMotor2MsDataBuff[81]	;//同步电机闭环电压解耦方式，0-2【0】,F3-37
	uReservedData                           =	gSendToMotor2MsDataBuff[82];
	uReservedData                           =	gSendToMotor2MsDataBuff[83];
    gIPMPos.ZSigEnable                      = 	gSendToMotor2MsDataBuff[84];//Z信号校正，0-1【1】
    gPmsmRotorPosEst.SvcSpeedLpfTs          =	gSendToMotor2MsDataBuff[85];//同步电机速度估算滤波系数10-1000【100，机型>20时为130】
    uReservedData                           =	gSendToMotor2MsDataBuff[86];
    gPmsmRotorPosEst.AddFluxSwiFre          =	gSendToMotor2MsDataBuff[87];//同步电机低频增磁截止频率0%-100%[10%],F3-25
    gPmsmRotorPosEst.SvcIdMaxForLowSpeed    =	gSendToMotor2MsDataBuff[88];//同步机SVC低频增磁电流，0-80.0【15.0】,F3-24
    gPmsmRotorPosEst.FcLow                  =   gSendToMotor2MsDataBuff[89];//同步电机低速载频,F3-29
    if (gMainStatus.RunStep == STATUS_STOP)
    {
        GetPmIqSatCurve();
    }
	uReservedData                			=	gSendToMotor2MsDataBuff[93];
    //gPmsmRotorPosEst.SpeedCheckEnable       =	gSendToMotor2MsDataBuff[94]	;//同步电机转速跟踪使能0-1【0】
    //============闭环矢量使用
	gVCPar.ZeroServer                       =	gSendToMotor2MsDataBuff[95]	;//0伺服使能，0-1【0】
	gVCPar.ASRSwitchZero                    =	gSendToMotor2MsDataBuff[96]	;//0伺服切换频率，0.00-F3-00【0.30】
	gVCPar.ASRKpZero                        =	gSendToMotor2MsDataBuff[97]	;//0伺服速度比例增益，1-100【10】
	gVCPar.ASRTIZero                        =	gSendToMotor2MsDataBuff[98]	;//0伺服速度积分，0.01-10.00【0.50】
	gVCPar.AntiDirEnable                    =	gSendToMotor2MsDataBuff[99]	;//停机禁止反转，0-1【0】
	gAsr.PosSetAdd                          =	gSendToMotor2MsDataBuff[100];//停机角度，0.0-10.0【0.8】
    gIPMPos.RotorZeroGet                    =   gSendToMotor2MsDataBuff[101];  //编码器零点位置，
    gBrake.Ontimeset                        =	gSendToMotor2MsDataBuff[102]	;
    gUVWPG.ErrorEnable                      =	gSendToMotor2MsDataBuff[103]	;
    gIPMInitPos.ErrorIintPosEnable          =	gSendToMotor2MsDataBuff[104]	;
    gIPMPos.LoadTuneErrorEnable             =	gSendToMotor2MsDataBuff[105]	;
	gRotorSpeed.FreWindow                   =	gSendToMotor2MsDataBuff[106]	;
	gVCPar.TorMasToFol                      =	gSendToMotor2MsDataBuff[107]	;
	gVCPar.NegVCTorqueLim                   =   gSendToMotor2MsDataBuff[108]; // F3-23(150.0,0~200.0),发电转矩上限
// 
	//====================p0组参数==============（打开方式:FF-00=61181，FF-12=30）
    //gPowerTrq.ShowMode               =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 1 ]	; 
    gPmParEst.IsKpK                		=	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 0 ]	;//调谐时电流环Kp，1-100【6】p0-00
	gPmParEst.IsKiK               		=	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 1 ]	;//调谐时电流环Ki，1-100【6】p0-01
    gPmsmRotorPosEst.Kb          	    =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 2 ]	; //同步电机速度估计Kp,p0-02 (40)
    gPmsmRotorPosEst.Ka           		=	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 3 ]	;//同步电机速度估计Ki,p0-03  (30) 
    gPmsmRotorPosEst.SvcLowSpeedMode  =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 4 ]	; //同步电机低频运行模式,P0-04(0,0~1) 
    gPmsmRotorPosEst.BrakeFreq        =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 5 ]	; //SVC切换频率,只有低频运行模式p0-04为非0时生效,P0-05
    gPmsmRotorPosEst.Step             =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 6 ]	; //SVC频率变化步长,P0-06
    gPmsmRotorPosEst.ImBrake         =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 7 ]	; //SVC低频励磁电流,P0-07(50,0~80)
    gRotorSpeed.SvcSpeed             =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 8 ]	; //SVC运行开启编码器测速选择
    gIPMPos.TuneDetaPosDisable       =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 9 ]	; //SVC转矩限幅方式选择
    gTestDataReceive.TestData10      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 10]	; //输出缺相判断时间,单位ms
    gTestDataReceive.TestData11      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 11]	;
    gTestDataReceive.TestData12      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 12]	; 
    gTestDataReceive.TestData13      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 13]	; 
    gTestDataReceive.TestData14      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 14]	; 
    gTestDataReceive.TestData15      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 15]	; 
    gTestDataReceive.TestData16      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 16]	; 
    gTestDataReceive.TestData17      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 17]	; 
    gTestDataReceive.TestData18      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 18]	; 
    gTestDataReceive.TestData19      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 19]	; 
    gTestDataReceive.TestData20      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 20]	; 
    gTestDataReceive.TestData21      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 21]	; 
    gTestDataReceive.TestData22      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 22]	; 
    gTestDataReceive.TestData23      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 23]	; 
    gTestDataReceive.TestData24      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 24]	; 
    gTestDataReceive.TestData25      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 25]	; 
    gTestDataReceive.TestData26      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 26]	; 
    gTestDataReceive.TestData27      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 27]	; 
    gTestDataReceive.TestData28      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 28]	; 
    gTestDataReceive.TestData29      =	gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 29]	;// 防反转时使用此参数 

	//====================p0组参数结束==============
	gBrake.VoltageSet                =  gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 32];///L2-04(690.0,330.0~1200.0)
       
}

// 把辨识结果放入专用回传区。
void ParSendTune(void)
{
    gParaIdToFunctionDataBuff[0]	=	gMotorExtReg.R1	;
    gParaIdToFunctionDataBuff[1]	=	gMotorExtReg.R2	;
    gParaIdToFunctionDataBuff[2]	=	gMotorExtReg.L0	;
    gParaIdToFunctionDataBuff[3]	=	gMotorExtReg.LM	;
    gParaIdToFunctionDataBuff[4]	=	gMotorExtReg.I0	;
    
    gParaIdToFunctionDataBuff[5]	=	gMotorExtReg.RsPm ;
    gParaIdToFunctionDataBuff[6]	=	gMotorExtReg.LD	;
    gParaIdToFunctionDataBuff[7]	=	gMotorExtReg.LQ	;
    gParaIdToFunctionDataBuff[8]	=	uReservedData	;
    gParaIdToFunctionDataBuff[9]	=	gEstBemf.BemfVolt	;
    
    gParaIdToFunctionDataBuff[10]	=	gPmParEst.IdKp	;
    gParaIdToFunctionDataBuff[11]	=	gPmParEst.IdKi	;
    gParaIdToFunctionDataBuff[12]	=	gPmParEst.IqKp	;
    gParaIdToFunctionDataBuff[13]	=	gPmParEst.IqKi	;
    gParaIdToFunctionDataBuff[14]	=	uReservedData ;
    
    gParaIdToFunctionDataBuff[15]	=	gPGData.PGDir	;
    gParaIdToFunctionDataBuff[16]	=	gPmParEst.CoderPos_deg	;
    gParaIdToFunctionDataBuff[17]	=	gUVCoff.UDivVSave	;
    gParaIdToFunctionDataBuff[18]	=	gPmParEst.UvwDir	;
    gParaIdToFunctionDataBuff[19]	=	gPmParEst.UvwZeroAng_deg	;
}
