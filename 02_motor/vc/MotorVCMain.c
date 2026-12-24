// 速度环根据速度偏差生成受限给定，电流环分别处理 M、T 轴。两环使用各自的调节器状态和定标。
/****************************************************************
文件功能：矢量控制的主要程序部分
文件版本： 
最新更新： 
	
****************************************************************/
#include "MotorVCInclude.h"
#include "MotorEncoder.h"
#include "MotorPmsmParEst.h"
#include "MotorPmsmMain.h"

// // 全局变量定义
VC_INFO_STRUCT			gVCPar;			//VC参数
MT_STRUCT_Q24           gIMTSet;        //MT轴系下的设定电流，Q24表示
MT_STRUCT_Q24           gIMTSetApply;	//MT轴系下的电流指令值
MT_STRUCT				gUMTSet;		//MT轴系下的设定电压
AMPTHETA_STRUCT			gUAmpTheta;		//极坐标下设定电压

// gImAcrQ24  励磁轴 Q24 电流调节器。
PID32_STRUCT        gImAcrQ24;
// gItAcrQ24  转矩轴 Q24 电流调节器。
PID32_STRUCT        gItAcrQ24;
// gIMAcr  励磁轴电流调节器状态。
PID32_STRUCT        gIMAcr;
// gITAcr  转矩轴电流调节器状态。
PID32_STRUCT        gITAcr;

ASR_STRUCT				gAsr;			//速度环
VC_CSR_PARA             gVcCsrPara;  //闭环矢量电流环计算用到的参数
PID_STRUCT              gIMSetAcr;   //计算励磁电流给定值
PID_STRUCT              gWspid;      //异步机闭环矢量速度环转差计算修正调节
MODIFYWS_STRUCT         gModifyws;   //异步机闭环矢量转差修正调节
MT_STRUCT               gPWMVAlphBeta;//根据输出PWM波计算alfa－beta轴电压
// gUdcLimitIt  母线电压对转矩电流的限制状态。
UDC_LIMIT_IT_STRUCT     gUdcLimitIt;
// gPmFluxWeak  永磁电机弱磁调节量、积分历史和限幅参数。
extern PMSM_FLUX_WEAK_STRUCT   gPmFluxWeak;
// gTorLimit_SVC  无速度传感器控制的转矩限制。
int gTorLimit_SVC = 0;

// // 文件内部函数声明 
void PrepareAsrPar(void);
void PrepareAsrPar1(void);
void ResetAsrPar(void);
void ResetCsrPar(void);
void VcAsrControl(void);
void VcAsrControl1(void);
void CalTorqueLimitPar(void);
s16 CalUdcLimitIT(s16 Torque);

/*************************************************************
	矢量控制的数据复位，－－停机阶段执行
*************************************************************/
// 重建矢量控制器的初始状态。
void ResetParForVC(void)
{
	ResetAsrPar();
	ResetCsrPar();
	ResetParForPmsmFwc();
}

/*************************************************************
	矢量控制的速度环参数复位
*************************************************************/
// 清除速度环历史和输出。
void ResetAsrPar(void)
{
	gAsr.Asr.Total = 0;
    gAsr.TorqueLimitPid.Total = 0;   
	gTorLimit_SVC = 0; 
    gWspid.Total = 0;
	gIMTSet.T = 0;
	gIMTSet.M = 0;
	gAsr.FreqSet = ((s32)gMainCmd.FreqSet<<9);
	gAsr.PosSet = gPGData.RefPos;
}

/*************************************************************
	矢量控制的电流环复位
*************************************************************/
// 复位电流调节器的轴向状态。
void ResetCsrPar(void)
{
	gIMTSetApply.M = 0;
	gIMTSetApply.T = 0;
	
	gUMTSet.M = 0;
	gUMTSet.T = 0;

    gIMSetAcr.Total = 0;
	gPmFluxWeak.AdIdIntg = 0;

    gImAcrQ24.Total = (long)gPmDecoup.RotVd << 12;
    gItAcrQ24.Total = (long)gPmDecoup.RotVq << 12;	    		

	gUAmpTheta.Amp   = 0;
	gUAmpTheta.Theta = 0;
    gOutVolt.VoltApply = 0;
	gOutVolt.VoltPhaseApply = 0;
    //故障后启动
    gMainCmd.FreqSyn = gRotorSpeed.SpeedApply;
}
/*************************************************************
	矢量控制的转矩计算（要求转矩电流和励磁电流矢量和不超过变频器电流2倍）
同步电机和异步电机共用转矩控制程序
*************************************************************/
// 准备正反向转矩边界。
void CalTorqueLimitPar(void)
{
	// m_TorLimit  用于更新 gAsr.PosTorqueLimit。
	// m_MaxLimit  计算中间值，按 qsqrt(m_Long) 求得。
	// m_NegTorqueLimit  计算中间值，按 CalUdcLimitIT(gAsr.TorqueLimit) 求得。
	int m_TorLimit,m_MaxLimit,m_NegTorqueLimit;
	// m_InvIM  写入值来自 ((long)m_InvIM * 1000)>>12。
	int m_InvIM;
	// m_Long  计算中间值，按 (1700L * 1700L) - ((long)m_InvIM * (long)m_InvIM) 求得。
	Ulong m_Long;

	//m_InvIM = ((long)(gIMTSet.M>>12) * (long)gMotorInfo.Current)/gInvInfo.InvCurrForP; //使用用户设定机型对应的电流
	m_InvIM = ((long)(gIMTSet.M>>12) * (long)gMotorInfo.Current)/gInvInfo.InvCurrent; //使用用户设定机型对应的电流
	m_InvIM = ((long)m_InvIM * 1000)>>12;///放大1000倍
    if(15 == gInvInfo.InvTypeApply)
    {
		m_Long  = (1700L * 1700L) - ((long)m_InvIM * (long)m_InvIM); /*15KW机型特别处理，2011.5.7 L1082*/
    }
	else
	{
		m_Long  = (1800L * 1800L) - ((long)m_InvIM * (long)m_InvIM);    //两电流分量矢量和小于变频器额定电流1.8倍	
	}
	
    m_MaxLimit = qsqrt(m_Long);					
    m_TorLimit = (gVCPar.PosVCTorqueLim > m_MaxLimit) ? m_MaxLimit : gVCPar.PosVCTorqueLim;  ///F3-21   											  
	m_TorLimit = ((long)m_TorLimit * (long)gInvInfo.InvCurrForP)/gMotorInfo.Current;
	m_TorLimit = ((long)m_TorLimit<<12)/1000;  //转化为标幺值,Q12
	//gAsr.TorqueLimit = m_TorLimit;          // PM 和 IM共用转矩控制T轴电流设定
    gAsr.PosTorqueLimit = m_TorLimit; 

    if(((SYNC_SVC == gCtrMotorType)&&(gMainCmd.FreqReal < 500))||(1 == gMainCmd.Command.bit.TorqueCtl))     // 1Hz以下不区分电动和发电转矩
	{
	    m_TorLimit = (gVCPar.PosVCTorqueLim > m_MaxLimit)?m_MaxLimit : gVCPar.PosVCTorqueLim;  
	}
	else
	{
        m_TorLimit = (gVCPar.NegVCTorqueLim > m_MaxLimit)?m_MaxLimit : gVCPar.NegVCTorqueLim;   
    }											  
  											  
	m_TorLimit = ((long)m_TorLimit * (long)gInvInfo.InvCurrForP)/gMotorInfo.Current;
	m_TorLimit = ((long)m_TorLimit<<12)/1000;	//转化为标幺值
	gAsr.TorqueLimit = m_TorLimit;           //Q12, PM 和 IM共用转矩控制T轴电流设定
	m_NegTorqueLimit = CalUdcLimitIT(gAsr.TorqueLimit);///Q12,制动时的过压抑制
    gAsr.NegTorqueLimit = (s16)(((s32)m_TorLimit * (s32)m_NegTorqueLimit) >> 12);///>0
}

/*************************************************************
	矢量控制的速度环调节器参数转换（预先转换好参数）
准备过程:(包括选择参数)
 Kp = (Kp_func << 8)* (f_base/10 >>12) << 3 := Kp_func * 100 |(f_base == 80.00Hz)
 Ki = (Kp_func/Ki_func << 10) * (f_base/10 >>12) << 3 := Kp_func/Ki_func * 1600 |(f_base == 80.00Hz)
 Kp:Q7, Ki:Q10
*************************************************************/
// 根据运行参数更新速度调节增益。
void PrepareAsrPar(void)
{
    // m_AbsFreq  计算中间值，按 abs(gMainCmd.FreqSyn) 求得。
    // m_FreqUp  计算中间值，按 m_AbsFreq - gAsr.SwitchLow 求得。
    int	  m_AbsFreq, m_FreqUp;
    // m_DetaKP  计算中间值，按 gAsr.KPHigh - gAsr.KPLow 求得。
    // m_DetaKI  计算中间值，按 gAsr.KIHigh - gAsr.KILow 求得。
    // m_DetaFreq  计算中间值，按 gAsr.SwitchHigh - gAsr.SwitchLow 求得。
    int   m_DetaKP, m_DetaKI, m_DetaFreq;
    //int   m_KpLimit;
    // tempKp  计算中间值，按 ( (long)gAsr.Asr.KP * (long)gBasePar.FullFreq01 / 10L)>>12 求得。
    long  tempKp;
    // tempKi  计算中间值，按 ( (long)gAsr.Asr.KI * (long)gBasePar.FullFreq01 / 10L)>>12 求得。
    long  tempKi;

    // 准备切换参数  
    gAsr.KPHigh = gVCPar.ASRKpHigh<<8;  ///Q8 
    gAsr.KPLow  = gVCPar.ASRKpLow<<8;  ///Q8  
	gAsr.KPLow  = (s16)((s32)gAsr.KPLow * gAsr.KPLowCoff / 10L);    // 不同编码器Kp值不一样
	if((gVCPar.ASRKpHigh>>5) >= gVCPar.ASRTIHigh)
	{
		gAsr.KIHigh = 32767;
	}
	else
	{
       gAsr.KIHigh = ((Ulong)gVCPar.ASRKpHigh<<10)/gVCPar.ASRTIHigh;  ///Q10  
	}

	if((gVCPar.ASRKpLow>>5) >= gVCPar.ASRTILow)
	{
		gAsr.KILow = 32767;
	}
	else
	{ 
		gAsr.KILow = ((Ulong)gVCPar.ASRKpLow<<10)/gVCPar.ASRTILow;  ///Q10
	}

	/*m_It = Filter64(gIMTSetQ12.T,m_It);    // 回归测试后删掉
	if((SYNC_SVC == gCtrMotorType)&&((s32)gRotorSpeed.SpeedApply * m_It < 0)&&(abs(m_It)>500))   // SVC发电状态减弱速度环
     {
	     gAsr.KPLow  = gVCPar.ASRKpLow<<7;
		 gAsr.KILow  = gAsr.KILow >> 2;
     }*/

	gAsr.SwitchHigh = ((Ulong)gVCPar.ASRSwitchHigh<<15)/gBasePar.FullFreq;  ///Q15
	gAsr.SwitchLow  = ((Ulong)gVCPar.ASRSwitchLow<<15)/gBasePar.FullFreq;  ///Q15

	
    // 选择参数
	m_DetaKP   = gAsr.KPHigh - gAsr.KPLow;
	m_DetaKI   = gAsr.KIHigh - gAsr.KILow;
    m_AbsFreq  = abs(gMainCmd.FreqSyn);
    if(m_AbsFreq <= gAsr.SwitchLow)
	{
		gAsr.Asr.KP = gAsr.KPLow;
		gAsr.Asr.KI = gAsr.KILow;
	}
	else if(m_AbsFreq >= gAsr.SwitchHigh)
	{
		gAsr.Asr.KP = gAsr.KPHigh;
		gAsr.Asr.KI = gAsr.KIHigh;
	}
	else
	{
		m_FreqUp    = m_AbsFreq - gAsr.SwitchLow;
		m_DetaFreq  = gAsr.SwitchHigh - gAsr.SwitchLow;
		gAsr.Asr.KP = ((long)m_DetaKP * (long)m_FreqUp)/m_DetaFreq + gAsr.KPLow;
		gAsr.Asr.KI = ((long)m_DetaKI * (long)m_FreqUp)/m_DetaFreq + gAsr.KILow;
	}
    
	
	tempKp = ( (long)gAsr.Asr.KP * (long)gBasePar.FullFreq01 / 10L)>>12;  
    tempKi = ( (long)gAsr.Asr.KI * (long)gBasePar.FullFreq01 / 10L)>>12;  

    gAsr.Asr.KP = __IQsat(tempKp, 32767, 1);  ///Q7      // 考虑会溢出
    gAsr.Asr.KI = __IQsat(tempKi, 32767, 1);  ///Q10
    
// 积分分离的处理
   /* m_KpLimit = ((long)abs(gMainCmd.FreqDesired - gRotorSpeed.SpeedApply) *(long)gAsr.Asr.KP) >>16;
    if(( 128 < m_KpLimit ) &&                            // 比例增益过小不做积分分离
        (0 == gMainCmd.Command.bit.TorqueCtl) &&        // 转矩控制的时候不做积分分离
        (1 == gMainCmd.Command.bit.IntegralDiscrete))
    {
        //gAsr.Asr.KI = 0;		
    }*/
    gAsr.Asr.KD = 0;    
    gAsr.Asr.QP = 2;     // 十位
    gAsr.Asr.QI = 3;    // 380速度环采样周期为0.5，比320快4倍     
}
/***************************************************************
                   为新速度环准备参数
****************************************************************/
// 更新另一速度调节分支的系数。
void PrepareAsrPar1(void)
{
	// m_Long  计算中间值，按 ((s32)gVCPar.ASRKpZero * (s32)gBasePar.FullFreq01 / 10)>>3 求得。
	s32 m_Long;
	// m_DetaKP  计算中间值，按 gAsr.KPHigh - gAsr.KPLow 求得。
	// m_DetaKI  计算中间值，按 gAsr.KIHigh - gAsr.KILow 求得。
	// m_DetaFreq  计算中间值，按 gVCPar.ASRSwitchHigh - gVCPar.ASRSwitchLow 求得。
	s16 m_DetaKP,m_DetaKI,m_DetaFreq;
	// m_AbsFreq  计算中间值，按 abs(gMainCmd.FreqFeedReal) 求得。
	// m_FreqUp  计算中间值，按 m_AbsFreq - gVCPar.ASRSwitchLow 求得。
	s16	m_AbsFreq,m_FreqUp;
	// m_KP  用于更新 gAsr.Kp。
	// m_KI  用于更新 gAsr.Ki。
	s32 m_KP,m_KI;
	// m_UData  计算中间值，按 abs(gMainCmd.FreqFeed) 求得。
	u16 m_UData;

    m_Long = ((s32)gVCPar.ASRKpZero * (s32)gBasePar.FullFreq01 / 10)>>3;                /*0.5ms速度环周期情况下的KP*/
    m_Long = Max(m_Long,10);
    gAsr.KPZero = Min(m_Long,32767);                                   
	m_Long = ((s32)gAsr.KPZero<<4)/(gVCPar.ASRTIZero*10);                              /*KP和KI的Q格式相?位*/
    m_Long = Max(m_Long,1);
    gAsr.KIZero = Min(m_Long,32767);

    m_Long = ((s32)gVCPar.ASRKpLow * (s32)gBasePar.FullFreq01 / 10)>>3;                /*0.5ms速度环周期情况下的KP*/
    m_Long = Max(m_Long,10);
    gAsr.KPLow = Min(m_Long,32767);                                   
	m_Long = ((s32)gAsr.KPLow<<4)/(gVCPar.ASRTILow*10);                              /*KP和KI的Q格式相差4位*/
    m_Long = Max(m_Long,1);
    gAsr.KILow = Min(m_Long,32767);

    m_Long = ((s32)gVCPar.ASRKpHigh * (s32)gBasePar.FullFreq01 / 10)>>3;               /*0.5ms速度环周期情况下的KP*/
    m_Long = Max(m_Long,10);
    gAsr.KPHigh = Min(m_Long,32767);                                   
	m_Long = ((s32)gAsr.KPHigh<<4)/(gVCPar.ASRTIHigh*10);                            /*KP和KI的Q格式相差4位*/
    m_Long = Max(m_Long,1);
    gAsr.KIHigh = Min(m_Long,32767);

	m_UData = abs(gMainCmd.FreqFeed);
	gMainCmd.FreqFeedReal = (s16)(((u32)m_UData * (u32)gBasePar.FullFreq + (1<<14))>>15);
	
	m_AbsFreq  = abs(gMainCmd.FreqFeedReal);
	m_DetaKP   = gAsr.KPHigh - gAsr.KPLow;
	m_DetaKI   = gAsr.KIHigh - gAsr.KILow;

    if((m_AbsFreq <= gVCPar.ASRSwitchZero) && (gVCPar.ZeroServer == 1))
	{
	    m_KP = gAsr.KPZero;
		m_KI = gAsr.KIZero;
	}
	else if(m_AbsFreq <= gVCPar.ASRSwitchLow)
	{
		m_KP = gAsr.KPLow;
		m_KI = gAsr.KILow;
	}
	else if(m_AbsFreq >= gVCPar.ASRSwitchHigh)
	{
		m_KP = gAsr.KPHigh;
		m_KI = gAsr.KIHigh;
	}
	else
	{
		m_FreqUp    = m_AbsFreq - gVCPar.ASRSwitchLow;
		m_DetaFreq  = gVCPar.ASRSwitchHigh - gVCPar.ASRSwitchLow;
		m_KP = ((s32)m_DetaKP * (s32)m_FreqUp)/m_DetaFreq + gAsr.KPLow;
		m_KI = ((s32)m_DetaKI * (s32)m_FreqUp)/m_DetaFreq + gAsr.KILow;
	}
    m_KP = Min(m_KP,32767);
    m_KI = Min(m_KI,32767);
    
    //速度环调节器的缓变处理，避免输出力矩突变
    m_DetaKP = m_KP - gAsr.Kp;
    if(abs(m_DetaKP) <= 1000)
    {
        gAsr.Kp = m_KP;
    }
    else if(m_DetaKP > 1000)
    {
        gAsr.Kp += 1000;
    }
    else
    {
        gAsr.Kp -= 1000;
    }
    m_DetaKI = m_KI - gAsr.Ki;
    if(abs(m_DetaKI) <= 500)
    {
        gAsr.Ki = m_KI;
    }
    else if(m_DetaKI > 500)
    {
        gAsr.Ki += 500;
    }
    else
    {
        gAsr.Ki -= 500;
    }
    // 位置方式的速度环积分调节器幅值
    gAsr.KiPosBak = gAsr.Ki;  
}
/*************************************************************
	矢量控制的过压抑制功能，通过母线电压限制输出转矩(发电转矩)的最大值
	过压抑制生效时,通过PI调节产生一个(缩小)比例因子,实时调节发电转矩上限
*************************************************************/
// 按母线电压约束转矩电流。
// @param Torque 转矩指令。
// @return ((s16)(m_Out>>12))、(4096)。
s16 CalUdcLimitIT(s16 Torque)
{
    // m_Deta  计算中间值，按 gOvUdc.Limit - (s16)gUDC.uDCFilter 求得。
    s16 m_Deta;    
    // m_OutKP  计算中间值，按 ((s32)gUdcLimitIt.UdcPid.KP * m_Deta)<<4 求得。
    // m_OutKi  计算中间值，按 ((s32)gUdcLimitIt.UdcPid.KI * m_Deta) 求得。
    // m_Out  计算中间值，按 gUdcLimitIt.UdcPid.Total + m_OutKP 求得。
    s32 m_OutKP,m_OutKi,m_Out;
    if(gVFPar.ovGain != 0)//矢量的过压抑制功能, F9-03(30,0~100)
    {     
        gUdcLimitIt.UdcPid.KP = 10*gVFPar.ovGain;
        gUdcLimitIt.UdcPid.KI = 3*gVFPar.ovGain;
 
	    m_Deta = gOvUdc.Limit - (s16)gUDC.uDCFilter;  ///0.1V
	    if(m_Deta >= 0)  ///不过压
	    {
	        gUdcLimitIt.UdcPid.Flag = 0;
	    }
	    else if(gUdcLimitIt.UdcPid.Flag == 0)  ///过压
	    {
	        gUdcLimitIt.UdcPid.Flag = 1;
	        gUdcLimitIt.UdcPid.Total = ((s32)abs(gIMTSet.T)/Torque)<<12;///Q24-Q12+Q12=Q24
	    }    
	    
	    m_OutKP = ((s32)gUdcLimitIt.UdcPid.KP * m_Deta)<<4;
	    if(gUdcLimitIt.UdcPid.OutFlag * m_Deta <= 0)
	    {
	        m_OutKi = ((s32)gUdcLimitIt.UdcPid.KI * m_Deta);
	        gUdcLimitIt.UdcPid.Total += m_OutKi;
	    }
	    m_Out = gUdcLimitIt.UdcPid.Total + m_OutKP;

	    gUdcLimitIt.UdcPid.OutFlag = 0;
	    if(m_Out >= (4096L<<12))
	    {
	        m_Out = (4096L<<12);             //上限Q12格式的1
	        gUdcLimitIt.UdcPid.OutFlag = 1;
	    }
	    else if(m_Out <= (-400L<<12))
	    {
	        m_Out = (-400L<<12);             //下限Q12格式的-0.098(约10%)
	        gUdcLimitIt.UdcPid.OutFlag = -1;
	    }
	    return ((s16)(m_Out>>12)); 
    }
    else
    {        
        return(4096);                                     //过压抑制不生效
    }
}

/*************************************************************
	矢量控制的速度环－－速度环周期执行
set: gMainCmd.FreqSet；
fbk: gRotorSpeed.SpeedApply；

*************************************************************/
// 根据速度误差和方向限制生成转矩给定。
void VcAsrControl(void)
{
	// m_Long  计算中间值，按 (s32)gMainCmd.FreqSetApply - (s32)gRotorSpeed.SpeedApply 求得。
	// m_Deta  计算中间值，按 ((long)gRotorSpeed.FreWindow<<15)/gBasePar.FullFreq01 求得。
	s32 m_Long,m_Deta;
       
	// 按反馈转速的符号分配正负转矩限值，反转时上下限使用的幅值互换。
	if(gRotorSpeed.SpeedApply >= 0)
    {
        gAsr.Asr.Max = gAsr.PosTorqueLimit;
        gAsr.Asr.Min = -gAsr.NegTorqueLimit;
    }/*设置正方向运行时候的转矩上限*/
    else
    {
        gAsr.Asr.Max = gAsr.NegTorqueLimit;
        gAsr.Asr.Min = -gAsr.PosTorqueLimit;
	}
	m_Long = (s32)gMainCmd.FreqSetApply - (s32)gRotorSpeed.SpeedApply;  ///Q15
    // 先限制速度偏差，后面还会根据本轮转矩约束限制调节结果。
    gAsr.Asr.Deta = __IQsat(m_Long, 16383, -16383);

	if((gSubCommand.bit.VCFolFlag == 1)&&(1 == gMainCmd.Command.bit.TorqueCtl))
    {                                                   //从机转矩控制
		m_Deta = ((long)gRotorSpeed.FreWindow<<15)/gBasePar.FullFreq01;
		gAsr.Asr.KI = 0; 
		if(gRotorSpeed.FreWindow < 1000) //阀值为10HZ时，速度环调节失效zbz20200414
		{
			if(gAsr.Asr.Deta > m_Deta)       //速度环输入在视窗控制内为0，其余线性变化
			{
			    gAsr.Asr.Deta -=  m_Deta;
			}
			else if(gAsr.Asr.Deta < (-m_Deta))
			{
			    gAsr.Asr.Deta += m_Deta;
			}
			else
			{
			    gAsr.Asr.Deta = 0;          
			}       
		}
		else
		{
			gAsr.Asr.Deta = 0;   
		}
    }
	
	PID((PID_STRUCT *)&gAsr.Asr);
    gVCPar.AsrOut = gAsr.Asr.Out>>(16-12);  ///Q28-Q4=Q24
	
	//========================速度环转矩输出处理==========================
    // 1、 主从控制且为从机时需要叠加主机向从机传送转矩
    if((gSubCommand.bit.VCFolFlag == 1)&&(1 == gMainCmd.Command.bit.TorqueCtl))
    {
        m_Deta = ((long)gVCPar.TorMasToFol<<12)/1000;// 1位小数点，以电机额定电流为基值的百分比
        m_Deta = (gVCPar.AsrOut>>12) + m_Deta;
        m_Deta = __IQsat(m_Deta,gAsr.Asr.Max,gAsr.Asr.Min);
        // 左移 12 位将限幅后的转矩分量对齐到电流环的 Q24 给定。
        gIMTSet.T = m_Deta<<12;      
    }
    else
    {
        if(gMainStatus.RunStep == STATUS_SPEED_CHECK)
		{
			gIMTSet.T     = 0;//gVCPar.AsrOut;//0;//gIMTQ24.T;
			gVCPar.AsrOut = gIMTSet.T ;
			//gAsr.Total  	= 0;//((llong)gIMTQ24.T<<4);
		}
		else
		{
		    gIMTSet.T = gVCPar.AsrOut;			
		}
    }	
}

/*************************************************************
	新的速度环
*************************************************************/
// 在另一速度环路径中更新转矩电流。
void VcAsrControl1(void)
{
    // m_Max  用于更新 m_Out。
    // m_Min  用于更新 m_Out。
    s32 m_Max,m_Min;
    // m_DetaFreq  计算中间值，按 ((s32)gMainCmd.FreqSet<<9) - gAsr.FreqSet 求得。
    s32 m_DetaFreq;
    // m_KpOut  计算中间值，按 (gAsr.Kp * (s64)m_DetaFreq)>>5 求得。
    // m_KiOut  计算中间值，按 ((s64)gAsr.DetaPos * (s64)gAsr.KiPos)>>3 求得。
    // m_Out  用于更新 gAsr.Out。
    s64 m_KpOut,m_KiOut,m_Out;
    // m_DetaPos  用于更新 gAsr.DetaPos。
    s32 m_DetaPos;
	// m_SpeedLimit  计算中间值，按 (u16)((u32)gVCPar.ASRSwitchZero <<15 / (u32)gBasePar.FullFreq) 求得。
	u16 m_SpeedLimit;
	// m_Flag  计算中间值，按 0,m_SpeedDir = 0 求得。
	// m_SpeedDir  判断条件为 m_SpeedDir == 0。
	static u16 m_Flag = 0,m_SpeedDir = 0;

	if(gRotorSpeed.SpeedApply >= 0)
    {
        m_Max = (s32)gAsr.PosTorqueLimit << 16;
        m_Min = -(s32)gAsr.NegTorqueLimit << 16;
    }/*设置正方向运行时候的转矩上限*/
    else
    {
        m_Max = (s32)gAsr.NegTorqueLimit << 16;
        m_Min = -(s32)gAsr.PosTorqueLimit << 16;
	}
        
    m_DetaFreq = ((s32)gMainCmd.FreqSet<<9) - gAsr.FreqSet;
    if(abs(m_DetaFreq) < (1L<<9))
    {
        gAsr.FreqSet = ((s32)gMainCmd.FreqSet<<9);
    }
    else
    {
        gAsr.FreqSet += (m_DetaFreq>>1);                    /*平滑滤波处理,使得速度偏差平滑*/
    }
    m_DetaFreq          = gAsr.FreqSet - gAsr.FreqFeedFilter;
    gMainCmd.DetaFreq   = m_DetaFreq>>9;
    m_DetaFreq          = Min(m_DetaFreq,(16383L<<9));      /*限定频率偏差的最大值为最大频率的一半*/
    m_DetaFreq          = Max(m_DetaFreq,(-16383L<<9));     /*限定频率偏差的最大值为最大频率的一半*/
    m_KpOut = (gAsr.Kp * (s64)m_DetaFreq)>>5;               /*使Kp相当于Q12格式*/
    
    if(gVCPar.AntiDirEnable == 1)        // 开启防反转功能
	{
		if(gMainCmd.FreqSetApply > 0)   // 正向
		{
		    m_SpeedDir = 0;
		}
		else if(gMainCmd.FreqSetApply < 0)  // 反向
		{
		    m_SpeedDir = 1;
		}
		m_SpeedLimit = (u16)((u32)gVCPar.ASRSwitchZero <<15 / (u32)gBasePar.FullFreq);
	    if((abs(gMainCmd.FreqSetApply) <= m_SpeedLimit)&&
	       (abs(gMainCmd.FreqFeedReal) <= (gVCPar.ASRSwitchZero * 3) )&&
	       (m_Flag == 0)&&(gMainStatus.RunStep == STATUS_RUN))  // 防反转处理
		{
		     if(m_SpeedDir == 0)
             {    
			     if(gAsr.DetaPos < 0)
				 {
			         gAsr.PosSet = gPGData.RefPos + (((s64)gAsr.PosSetAdd << 23) * gMotorExtInfo.Poles/ 1800L); 
				 }
				 else
				 {
				     gAsr.PosSet = gAsr.DetaPos + gPGData.RefPos + (((s64)gTestDataReceive.TestData29 << 23) * gMotorExtInfo.Poles/ 1800L);  //低速停车一般不会反转，所以默认不开启
				 }
			 }
			 else if(m_SpeedDir == 1)
             {
				 if(gAsr.DetaPos > 0)
				 {
				     gAsr.PosSet = gPGData.RefPos - (((s64)gAsr.PosSetAdd << 23) * gMotorExtInfo.Poles/ 1800L);
				 }
				 else
	             {
	                 gAsr.PosSet = gAsr.DetaPos + gPGData.RefPos - (((s64)gTestDataReceive.TestData29 << 23) * gMotorExtInfo.Poles/ 1800L);
	             }
			 }
			 m_Flag = 1;
		}
		else if(abs(gMainCmd.FreqSetApply) > m_SpeedLimit)
		{
		    m_Flag = 0;
		}
	}

    DINT;
    m_DetaPos = gAsr.PosSet - gPGData.RefPos;
	EINT;

	if(gAsr.OutFlag * m_DetaPos > 0)                    /*积分分离处理:表示偏差和限幅同牛⑶也晃?*/
	{
	    gAsr.PosSet = gPGData.RefPos + gAsr.DetaPos;
		m_DetaPos = gAsr.DetaPos;
	}
    gAsr.DetaPos = m_DetaPos;
    m_KiOut = ((s64)gAsr.DetaPos * (s64)gAsr.KiPos)>>3; /*使Ki相当于Q7格式*/

    if(gAsr.KiPos != gAsr.KiPosBak)
    {
        gAsr.PosSet = ((s64)gAsr.KiPos * (s64)m_DetaPos)/gAsr.KiPosBak + gPGData.RefPos;
        gAsr.KiPos = gAsr.KiPosBak;
    }//积分切换的处理，使得输出力矩平滑不突变
    m_Out = m_KpOut + m_KiOut;
    /*输出饱和判断，并且设置饱和标志*/
    gAsr.OutFlag = 0;
    if(m_Out < m_Min)
    {
        m_Out = m_Min;              
        gAsr.OutFlag = -1;                                  /*负饱和*/
    }
    else if(m_Out > m_Max)
    {
        m_Out = m_Max;
        gAsr.OutFlag = 1;                                   /*正饱和*/
    }
    gAsr.Out = m_Out;    	
	gIMTSet.T = gAsr.Out>>4; 		 // Q24格式 
}

/*************************************************************
	FVC矢量控制的电流环, 包括同步机和异步机,约10us
*************************************************************/
// 对 M、T 轴电流偏差分别执行定点调节。
void VCCsrControl(void)
{
	// m_Long  写入值来自 Max(m_Long,100)。
	Ulong 		m_Long;
	// m_UMT  通过 M 等成员访问的状态。
	MT_STRUCT	m_UMT;
	// m_UmLimit  用于更新 m_UMT.M。
	// m_AbsUTSet  用于更新 m_UMT.T。
	s16         m_UmLimit,m_AbsUTSet;    
	// m_MaxVolt  用于更新 gOutVolt.VoltApply。
	s16         m_MaxVolt;
	//m_MaxVolt = 5079L * (long)gInvInfo.InvVolt / gMotorInfo.Votage; //矢量输出电压上限为变频器额定电压的1.24倍
	//MT轴给定电流的渐变处理
	DINT;
	gIMTSetApply.T = gIMTSet.T;
	gIMTSetApply.M = gIMTSet.M;
    EINT;

	m_MaxVolt = gOutVolt.MaxOutVoltPer + 200;//Q12
// Csr axis-M
    gImAcrQ24.Max = ((s32)m_MaxVolt << 12);
    gImAcrQ24.Min = - gImAcrQ24.Max;
    // 两轴均用本轮应用的给定减去 Q24 反馈，各自的 PID32 独立保留积分量。
    gImAcrQ24.Deta = gIMTSetApply.M - gIMTQ24.M;   
    
    PID32(&gImAcrQ24);
    gUMTSet.M = (int)(gImAcrQ24.Out >> 12);//Q12
// Csr axis-T
    gItAcrQ24.Max = ((s32)m_MaxVolt << 12);
    gItAcrQ24.Min = - gItAcrQ24.Max;
    gItAcrQ24.Deta = gIMTSetApply.T - gIMTQ24.T;
    
    PID32(&gItAcrQ24);
    gUMTSet.T = (int)(gItAcrQ24.Out >> 12);//Q12   

    // 同步机解耦控制
	if(SYNC_FVC == gCtrMotorType)
	{
	    if(gPmDecoup.EnableDcp == 1)				//反电动势前馈
	    {
	        gUMTSet.T += gPmDecoup.EMF; 
	    }
		else if(gPmDecoup.EnableDcp == 2)			//电压前馈(包含反电动势)
		{		   
		    gUMTSet.T += gPmDecoup.RotVq;
	        gUMTSet.M += gPmDecoup.RotVd;
		}
	}

	gUMTSet.M = __IQsat(gUMTSet.M, m_MaxVolt, -m_MaxVolt);
    gUMTSet.T = __IQsat(gUMTSet.T, m_MaxVolt, -m_MaxVolt);
   
	//计算输出电压幅值
	m_Long = (((long)gUMTSet.M * (long)gUMTSet.M) + 
	          ((long)gUMTSet.T * (long)gUMTSet.T));
	gUAmpTheta.Amp = (Uint)qsqrt(m_Long);
    
	gOutVolt.VoltApply = gUAmpTheta.Amp;//Q12
	m_UMT.M = gUMTSet.M;
	m_UMT.T = gUMTSet.T;

	//计算MT轴电压夹角（防饱和方式）        .... 
	if(gUAmpTheta.Amp > (u16)m_MaxVolt)   // + 500))	//rt	
	{
	    gOutVolt.VoltApply	= m_MaxVolt;
        
        m_UmLimit = m_MaxVolt - 100;
        m_UmLimit = ((m_UmLimit > 0) ? m_UmLimit:0);        
        if(m_UMT.M > m_UmLimit)  
        {
            m_UMT.M = m_UmLimit;
        }
        else if(m_UMT.M < -m_UmLimit)        
        {
            m_UMT.M = -m_UmLimit;
        }
       	m_Long = (((s32)m_MaxVolt * (s32)m_MaxVolt) - ((s32)m_UMT.M * (s32)m_UMT.M));
       	m_Long = Max(m_Long,100);
       	m_UMT.T = (u16)qsqrt(m_Long); 
        m_UMT.T = Max(m_UMT.T,100); 
		m_AbsUTSet = abs(gUMTSet.T);
        if(m_UMT.T > m_AbsUTSet)
        {
            m_UMT.T = m_AbsUTSet;
        }
       	m_UMT.T = ((gUMTSet.T > 0) ? (m_UMT.T) : (-m_UMT.T)); 
		gItAcrQ24.Total = ((s32)m_UMT.T << 12);
	}
	gUAmpTheta.Theta = atan(m_UMT.M, m_UMT.T);
	gOutVolt.VoltPhaseApply = gUAmpTheta.Theta;
}

