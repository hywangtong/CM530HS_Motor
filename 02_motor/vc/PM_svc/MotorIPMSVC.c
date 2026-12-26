// 永磁同步电机无速度传感器估算。模型使用上次电压、电流和本轮反馈，估算速度还需经过低通滤波。
/***********************************Inovance***********************************
功能描述（Function Description）:同步机无速度传感器控制
最后修改日期（Date）：
修改日志（History）:（以下记录为第一次转测试后，开始记录）
	作者 		时间 		更改说明
1 	xx 		xxxxx 		xxxxxxx
2 	yy 		yyyyy 		yyyyyyy
************************************Inovance***********************************/

/* Includes ------------------------------------------------------------------*/
#include "MotorInclude.h"
#include "MotorIPMSVC.h"

/* Private variables ---------------------------------------------------------*/
// gPmsmRotorPosEst  无传感器位置估算的电压电流历史与速度估计。
PMSM_ROTOR_POS_EST_STRUCT   gPmsmRotorPosEst;
/* Private function prototypes -----------------------------------------------*/
void PrepareParForPmsmSvc(void);
void PmVcOverMagneticControl(void);
/* Private functions ---------------------------------------------------------*/
/*******************************************************************************
* Function Name  : PmsmSvc参数初始化函数
* Description    : 初始化同步机SVC需要用到的变量，同时计算参数初始值
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
// 清除估算器历史并设置低速初值。
void ResetParForPmsmSvc(void)
{    
    /*复位同步机SVC用到的变量*/
    gPmsmRotorPosEst.Kc = 768;	        //768=2^10*0.75

	gPmsmRotorPosEst.IdLast = 0;
	gPmsmRotorPosEst.IqLast = 0;

	gPmsmRotorPosEst.DetaId = 0;
	gPmsmRotorPosEst.DetaIq = 0;

    gPmsmRotorPosEst.FcSetlpf = gPmsmRotorPosEst.FcLow * 100;
    gPmsmRotorPosEst.SvcIdSetForLowSpeed = (((s32)gPmsmRotorPosEst.SvcIdMaxForLowSpeed)<<12)/1000;//F3-24(15.0,0~80.0)///Q12
    gPmsmRotorPosEst.SvcSpeedLpfCoef = 30;


    gPmsmRotorPosEst.BrakeFlagD = 0;
    gPmsmRotorPosEst.CurFreqSetReal = 0;

	//if(gPmsmRotorPosEst.SpeedCheckEnable == 0)
	{
		gPmsmRotorPosEst.UdLast = 0;
		gPmsmRotorPosEst.UqLast = 0;
		gPmsmRotorPosEst.SpeedEstValueLpf =0;
		gPmsmRotorPosEst.SpeedEstValue =0;
		gPmsmRotorPosEst.SvcRotorSpeed = 0;
	    gPmsmRotorPosEst.SpeedEstValueLast = 0;

		gPmsmRotorPosEst.BmfEstValueLast = 0;
		gPmsmRotorPosEst.BmfEstValue = 0;	
	}

    /*初始化转速估计用到的系数*/
    PrepareParForPmsmSvc();
}

/*************************************************************
    初始化转速和位置估算中需要用到的系数，默认载频2.0K
    使用的外部参数:
    ggBasePar.FullFreq01:频率基值，单位0.01HZ
    gBasePar.FullFreq与gMotorInfo.Frequency小数点位数相同
    gBasePar.FcSetApply:载波频率，单位100HZ
    gMotorExtPer.LQ:Q13
    gMotorExtInfo.EMF:线反电动势有效值，单位0.1V

    T/L的推算过程:
    T/L =(1/Fc)/L =1/[Fc/(2*pi*Full)]/L =2*pi*Full/Fc/L
        =2*pi*Full/Fc/L * FcCoff/(20*2)
        =FcCoff/(20*2) * 2*pi*Full/100 * 1/(Fc*100) * 1/L 
        =2*pi/(40*100*100) * FcCoff*Full/L/Fc
        
    载波频率的基值可以理解为:2*pi*最大频率 (频率单位0.01Hz)
*************************************************************/
// 由电机模型准备位置估算系数。
void PrepareParForPmsmSvc(void)
{
    // m_s32  计算中间值，按 33554432L/gPmsmRotorPosEst.FcSetPer 求得。
    s32 m_s32;
	
#if 1
	//载波频率 
	gPmsmRotorPosEst.FcSetPer  = 65189865L/gBasePar.FullFreq01;	 //FcSetPer=20*2*100*100*2^10/(2*pi*gBasePar.FullFreq01) ///Q10

	//计算系数T/L 
	m_s32 = 33554432L/gPmsmRotorPosEst.FcSetPer;			   //33554432=2^25	  Tper=2^25/2^10=2^15
	//gPmsmRotorPosEst.TDivLqCoef = ((m_s32<<8)/gMotorExtPer.LQ);
	gPmsmRotorPosEst.TDivLqCoef = ((m_s32<<8)/gMotorExtPer.LD);   //  TDivLqCoef =Q23/Q13=Q10
	m_s32 = 33554432L/gPmsmRotorPosEst.FcSetPer;
	gPmsmRotorPosEst.TDivLdCoef = ((m_s32<<8)/gMotorExtPer.LD);

	//计算系数KiForEmf=Ka*Emf=Ka*Lmd*If*w (Emf=phi*w, phi=Lmd*If)
	//m_s32 = (((s32)gMotorExtPer.LQ * (s32)gPmsmRotorPosEst.FcSetPer)>>8);
	m_s32 = (((s32)gMotorExtPer.LD * (s32)gPmsmRotorPosEst.FcSetPer)>>8);	//Q13+Q10-Q8=Q15
	gPmsmRotorPosEst.KiForEmf = (((s32)gPmsmRotorPosEst.Ka * m_s32)>>5);	//Q17  gPmsmRotorPosEst.Ka 为Q7
	  
	//计算磁通标么值1/Kf (phi=Emf/w) 
	m_s32 = ((s32)gMotorExtInfo.BemfVolt<<10)/gMotorInfo.Votage;
	m_s32 = (m_s32 * (s32)gBasePar.FullFreq)/((s32)gMotorInfo.Frequency);
	gPmsmRotorPosEst.InvOfKf = 1048576L/m_s32;	   //Q20  //Q20-Q10=Q10

	//计算系数KiForSpeed=Kb*L/(T*Kf)
	m_s32 = ((s32)gMotorExtPer.LD * (s32)gPmsmRotorPosEst.FcSetPer)>>10;  //Q13+Q10-Q10=Q13
	gPmsmRotorPosEst.KiForSpeed = ((m_s32 * (s32)gPmsmRotorPosEst.Kb)>>13)* gPmsmRotorPosEst.InvOfKf;  // kb减小一半//Q10

	//计算角度变换系数, d@=f*dt
	///gBasePar.FullFreq01:频率基值,单位0.01HZ
	///gBasePar.FcSetApply:载波频率, 单位100HZ
	///gPmsmRotorPosEst.FcCoff:单次发波40,两次发波20
	///f'*Full*FcCoff*2^20/(100*Fc*100*20*2) => 2^20/(100*100*2*20)=524/200=2.62
	gPmsmRotorPosEst.TsPer = ((s32)gBasePar.FullFreq01 * 524L)/200; 
	
#else
	//载波频率标幺值: Fc/(2*pi*Full) 
	///gPmsmRotorPosEst.FcSetPer  = 65189865L/gBasePar.FullFreq01;	//FcSetPer=20*2*100*100*2^10/(2*pi*gBasePar.FullFreq01) ///Q10
	///gPmsmRotorPosEst.FcSetPer  = 3259493L/gBasePar.FullFreq01;  //FcSetPer=2*100*100*2^10/(2*pi*gBasePar.FullFreq01) ///Q10
	gPmsmRotorPosEst.FcSetPer  = 52151892L/gBasePar.FullFreq01;  ///52151892=2*100*100*2^14/(2*pi) ///Q10+Q4=Q14

	//计算系数T/L  
	m_s32 = 33554432L/gPmsmRotorPosEst.FcSetPer;			   //33554432=2^25 ///Q25-Q14=Q11
	gPmsmRotorPosEst.TDivLdCoef = ((m_s32<<12)/gMotorExtPer.LD);  ///Q11+Q12-Q13=Q10	   
	gPmsmRotorPosEst.TDivLqCoef = gPmsmRotorPosEst.TDivLdCoef;	///Q10	
	///此模型为表贴式模型,单独计算Q轴电感系数效果反而更差
	///m_s32 = 33554432L/gPmsmRotorPosEst.FcSetPer;   
	///gPmsmRotorPosEst.TDivLqCoef = ((m_s32<<8)/gMotorExtPer.LQ);	//TDivLqCoef =Q23/Q13=Q10 ///Q10		

	//计算系数KiForEmf=Ka*Emf=Ka*Lmd*If*w (Emf=phi*w, phi=Lmd*If)
	//m_s32 = (((s32)gMotorExtPer.LQ * (s32)gPmsmRotorPosEst.FcSetPer)>>8);
	m_s32 = (((s32)gMotorExtPer.LD * (s32)gPmsmRotorPosEst.FcSetPer)>>8);	//Q13+Q14-Q8=Q19
	gPmsmRotorPosEst.KiForEmf = (((s32)gPmsmRotorPosEst.Ka * m_s32)>>9);	//Q7+Q19-Q9=Q17 ///gPmsmRotorPosEst.Ka为Q7
	  
	//计算磁通标么值1/Kf (phi=Emf/w)
	m_s32 = ((s32)gMotorExtInfo.BemfVolt<<10)/gMotorInfo.Votage;///Q10
	m_s32 = (m_s32 * (s32)gBasePar.FullFreq)/((s32)gMotorInfo.Frequency);
	gPmsmRotorPosEst.InvOfKf = 1048576L/m_s32;	   //1048576L=2^20 //Q20-Q10=Q10

	//计算系数KiForSpeed=Kb*L/(T*Kf)
	m_s32 = ((s32)gMotorExtPer.LD * (s32)gPmsmRotorPosEst.FcSetPer)>>10;  //Q13+Q14-Q10=Q17
	gPmsmRotorPosEst.KiForSpeed = ((m_s32 * (s32)gPmsmRotorPosEst.Kb)>>17)* gPmsmRotorPosEst.InvOfKf;  // kb减小一半//Q15

	//计算角度变换系数, d@=f*dt
	///gBasePar.FullFreq01:频率基值,单位0.01HZ
	///gBasePar.FcSetApply:载波频率, 单位100HZ
	///gPmsmRotorPosEst.FcCoff:单次发波40,两次发波20
	///f'*Full*FcCoff*2^20/(100*Fc*100*20*2) => 2^20/(100*100*2*20)=524/200=2.62
	///f'*Full*FcCoff'*2^20/(100*Fc*100*2)   => 2^20/(100*100*2)   =52.4288	 
	
	///gPmsmRotorPosEst.TsPer = ((s32)gBasePar.FullFreq01 * 524L)/200;	///Q20 ///524/200=2.62	
	gPmsmRotorPosEst.TsPer = ((s64)gBasePar.FullFreq01 * 53687L) >> 10;  ///Q20 ///53687/1024~=52.4288 
	
#endif	
}



/*******************************************************************************
* Function Name  : 同步机SVC转速和位置估算，在中断程序中执行
* Description    : 
* Input          : id,iq,Uout,Theta(U),Rs,Ld
* Output         : gPmsmRotorPosEst.SvcRotorSpeed(Q15)
				   gPmsmRotorPosEst.SvcRotorPos(Q32) 
* Return         : None
*******************************************************************************/
// 用电压和反馈电流更新转速及位置估计。
void PmsmSvcCtrl(void)
{
    // m_Id  用于更新 gPmsmRotorPosEst.IdLast。
    // m_Iq  用于更新 gPmsmRotorPosEst.IqLast。
    // m_Ud  用于更新 gPmsmRotorPosEst.UdLast。
    // m_Uq  用于更新 gPmsmRotorPosEst.UqLast。
    s16 m_Id,m_Iq,m_Ud,m_Uq;
    // m_Long  计算中间值，按 ((s32)gMotorExtPer.LD * (s32)gPmsmRotorPosEst.IqLast)>>10 求得。
    // m_Long1  计算中间值，按 ((s32)gPmsmRotorPosEst.UdLast)<<3 求得。
    s32 m_Long,m_Long1;
    // m_TDivLqCoef  写入值来自 m_TDivLdCoef。
    // m_TDivLdCoef  用于更新 m_TDivLqCoef。
    // m_TsPer  写入值来自 gPmsmRotorPosEst.TsPer/gBasePar.FcSetApply。
    // m_KiForSpeed  用于更新 m_Long1。
    // m_KiForEmf  写入值来自 gPmsmRotorPosEst.KiForEmf * (s32)gBasePar.FcSetApply。
    s32 m_TDivLqCoef,m_TDivLdCoef,m_TsPer,m_KiForSpeed,m_KiForEmf;

#if 1
    m_TDivLdCoef = (gPmsmRotorPosEst.TDivLdCoef * (s32)gPmsmRotorPosEst.FcCoff)/gBasePar.FcSetApply;///Q10
    m_TDivLqCoef = (gPmsmRotorPosEst.TDivLqCoef * (s32)gPmsmRotorPosEst.FcCoff)/gBasePar.FcSetApply;///Q10 
    m_TsPer      = (gPmsmRotorPosEst.TsPer * (s32)gPmsmRotorPosEst.FcCoff)/gBasePar.FcSetApply;///Q20
    m_KiForEmf   = (gPmsmRotorPosEst.KiForEmf * (s32)gBasePar.FcSetApply)/(s32)gPmsmRotorPosEst.FcCoff;///Q17
    m_KiForSpeed = (gPmsmRotorPosEst.KiForSpeed * (s32)gBasePar.FcSetApply)/(s32)gPmsmRotorPosEst.FcCoff;///Q15
    
#else
	if(1 == gBasePar.FcCoff)  //Double PWM
	{
	    m_TDivLdCoef = gPmsmRotorPosEst.TDivLdCoef/gBasePar.FcSetApply;///Q10
	    ///m_TDivLqCoef = (gPmsmRotorPosEst.TDivLqCoef * (s32)gPmsmRotorPosEst.FcCoff)/gBasePar.FcSetApply;///Q10 
	    m_TDivLqCoef = m_TDivLdCoef;///Q10 
	    m_TsPer      = gPmsmRotorPosEst.TsPer/gBasePar.FcSetApply;///Q20
	    m_KiForEmf   = gPmsmRotorPosEst.KiForEmf * (s32)gBasePar.FcSetApply;///Q17
	    m_KiForSpeed = gPmsmRotorPosEst.KiForSpeed * (s32)gBasePar.FcSetApply;///Q15			
	}
	else  //Single PWM
	{
	    m_TDivLdCoef = (gPmsmRotorPosEst.TDivLdCoef << 1)/gBasePar.FcSetApply;///Q10
	    ///m_TDivLqCoef = (gPmsmRotorPosEst.TDivLqCoef * (s32)gPmsmRotorPosEst.FcCoff)/gBasePar.FcSetApply;///Q10 
	    m_TDivLqCoef = m_TDivLdCoef;///Q10 
	    m_TsPer      = (gPmsmRotorPosEst.TsPer << 1)/gBasePar.FcSetApply;///Q20
	    m_KiForEmf   = (gPmsmRotorPosEst.KiForEmf * (s32)gBasePar.FcSetApply) >> 1;///Q17
	    m_KiForSpeed = (gPmsmRotorPosEst.KiForSpeed * (s32)gBasePar.FcSetApply) >> 1;///Q15				
	}

#endif
    //得到当前电流、电压的有效值	
    m_Id = (s16)gIMTQ12.M;
    m_Iq = (s16)gIMTQ12.T;
    m_Ud = (s32)gOutVolt.VoltApply * (s32)qsin(16384-gOutVolt.VoltPhaseApply)>>15;///U*cos
    m_Uq = (s32)gOutVolt.VoltApply * (s32)qsin(gOutVolt.VoltPhaseApply)>>15;///U*sin

    //计算D、Q轴电流估计值
    //Ud=-w*Lq*Iq+R1*Id; Uq=w*Ld*Id+w*phi+R1*Iq;    
    //m_Long  = ((s32)gMotorExtPer.LQ * (s32)gPmsmRotorPosEst.IqLast)>>10;  
    m_Long  = ((s32)gMotorExtPer.LD * (s32)gPmsmRotorPosEst.IqLast)>>10;///Q13+Q12-Q10=Q15              
    m_Long  = (m_Long * (s32)gPmsmRotorPosEst.SpeedEstValueLast)>>15;///Q15              
    m_Long1 = ((s32)gPmsmRotorPosEst.UdLast)<<3;///Q15  
    m_Long  = m_Long + m_Long1;                                                    
    m_Long1 = ((s32)gMotorExtPer.RsPm * (s32)gPmsmRotorPosEst.IdLast)>>13;///Q16+Q12-Q13=Q15            
    m_Long  = m_Long - m_Long1;             
    m_Long  = (m_Long * (s32)m_TDivLdCoef)>>13;///Q15+Q10-Q13=Q12                                      
    gPmsmRotorPosEst.IdEstValue = m_Long + gPmsmRotorPosEst.IdLast;///Q12               
    
    m_Long  = ((s32)gMotorExtPer.LD * (s32)gPmsmRotorPosEst.IdLast)>>10;///Q15                    
    m_Long  = (m_Long * (s32)gPmsmRotorPosEst.SpeedEstValueLast)>>15;///Q15                               
    m_Long1 = ((s32)gPmsmRotorPosEst.UqLast - gPmsmRotorPosEst.BmfEstValueLast)<<3;///Q12+Q3=Q15     
    m_Long  = m_Long1 - m_Long;                                                           
    m_Long1 = ((s32)gMotorExtPer.RsPm * (s32)gPmsmRotorPosEst.IqLast)>>13;///Q15             
    m_Long  = m_Long - m_Long1;      
    m_Long  = (m_Long * (s32)m_TDivLqCoef)>>13;///Q12       
    gPmsmRotorPosEst.IqEstValue = m_Long + gPmsmRotorPosEst.IqLast;///Q12

    //计算电流偏差和反电动势估计值
    gPmsmRotorPosEst.DetaId = gPmsmRotorPosEst.DetaId + ((gPmsmRotorPosEst.IdEstValue - m_Id)>>3) - (gPmsmRotorPosEst.DetaId>>3);///Q12
    gPmsmRotorPosEst.DetaIq = gPmsmRotorPosEst.DetaIq + ((gPmsmRotorPosEst.IqEstValue - m_Iq)>>1) - (gPmsmRotorPosEst.DetaIq>>1);///Q12
    gPmsmRotorPosEst.BmfEstValue = gPmsmRotorPosEst.BmfEstValue + ((s32)gPmsmRotorPosEst.DetaIq * (s32)m_KiForEmf>>17);///Q12

    m_Long = gPmsmRotorPosEst.Kc;  //768=1024*0.75  ///Q10
    if(gPmsmRotorPosEst.DetaId > 0)
    {
        m_Long = -m_Long;
    }
    m_Long  = 1024 + m_Long;///Q10

    m_Long1 = m_KiForSpeed;///Q15
	if(gPmsmRotorPosEst.BmfEstValueLast > 0)
    {
        m_Long1 = -m_Long1;
    }
    m_Long = (m_Long * m_Long1)>>10;///Q15                      

    m_Long = (m_Long * gPmsmRotorPosEst.DetaId)>>12;///Q15   

    //估计转速和位置
    gPmsmRotorPosEst.SpeedEstValue    = m_Long + (((s32)gPmsmRotorPosEst.InvOfKf * (s32)gPmsmRotorPosEst.BmfEstValue)>>7);///Q15
    // 估算瞬时值与滤波值分别保留，调试动态响应时需区分两者。
    gPmsmRotorPosEst.SpeedEstValueLpf = gPmsmRotorPosEst.SpeedEstValueLpf + (gPmsmRotorPosEst.SpeedEstValue/gPmsmRotorPosEst.SvcSpeedLpfCoef) 
                                        -(gPmsmRotorPosEst.SpeedEstValueLpf /gPmsmRotorPosEst.SvcSpeedLpfCoef);///Q15
    
    gPmsmRotorPosEst.SvcRotorSpeed = __IQsat(gPmsmRotorPosEst.SpeedEstValueLpf, 32767, -32767);///Q15
    //gPmsmRotorPosEst.SvcRotorSpeed  = gPmsmRotorPosEst.SpeedEstValueLpf;
    
    gPmsmRotorPosEst.SvcRotorPos   = gPmsmRotorPosEst.SvcRotorPos + (((s64)gPmsmRotorPosEst.SpeedEstValue * (s64)m_TsPer)>>3);///Q32

    gPmsmRotorPosEst.BmfEstValueLast   = gPmsmRotorPosEst.BmfEstValue;
    gPmsmRotorPosEst.SpeedEstValueLast = gPmsmRotorPosEst.SpeedEstValue;
    
    // 在本轮估算完成后更新历史电流，供下一次模型计算使用。
    gPmsmRotorPosEst.IdLast = m_Id;
    gPmsmRotorPosEst.IqLast = m_Iq;
    gPmsmRotorPosEst.UdLast = m_Ud;
    if (gSvcIqCapture) CaptureSvcIq(m_TsPer);
    gPmsmRotorPosEst.UqLast = m_Uq;   
}


/*******************************************************************************
* Function Name  : 低速时对载频的处理
* Description    : 主要用于减小死区的影响
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
// 计算估算器使用的载波参数。
void PmsmSvcCalFc(void)
{
	// m_Freq  计算中间值，按 abs(gMainCmd.FreqSet) 求得。
	// m_FreqLow  取自 gMotorInfo.Motor_LFreq。
	// m_FreqHigh  取自 gMotorInfo.Motor_HFreq。
	s16 m_Freq,m_FreqLow,m_FreqHigh;
    // m_FcLow  用于更新 m_FcSet。
    // m_FcHigh  用于更新 m_FcSet。
    // m_FcSet  取自 m_FcHigh。
    // m_FcSetlpf  计算中间值，按 gPmsmRotorPosEst.FcSetlpf/100 求得。
    u16 m_FcLow,m_FcHigh,m_FcSet,m_FcSetlpf;
    // m_Long  用于更新 gPmsmRotorPosEst.SvcSpeedLpfCoef。
    s32 m_Long;
	m_FcLow = gPmsmRotorPosEst.FcLow * 100;  ///低速载频(F3-29)
	//m_FcHigh = gBasePar.FcSet * 100;
	if(gBasePar.FcSet < 20)  ///F0-26
	{
	    m_FcHigh = 2000;  ///不低于2k载频
	}
	else
	{
	    m_FcHigh = gBasePar.FcSet * 100;
	}

	m_Freq	   = abs(gMainCmd.FreqSet);
	m_FreqLow  = gMotorInfo.Motor_LFreq;
	m_FreqHigh = gMotorInfo.Motor_HFreq;

	if(m_FcHigh <= m_FcLow)  ///设定载频不大于低速载频,功能限制低速载频无法大于设定载频
	{
		m_FcSet = m_FcHigh;
	}
	else
	{
	#if 0
		m_Freq     = abs(gMainCmd.FreqSet);
		m_FreqLow  = gMotorInfo.FreqPer/5;  ///20%
		m_FreqHigh = gMotorInfo.FreqPer/2;  ///50%
	
		if(gBasePar.FcSet > 60)   // 当设定载频大于6K，减小中频段的载频
		{
		    m_FreqHigh = (s16)((s32)gMotorInfo.FreqPer*8L/10L);  ///80%
		}
	#endif

		if(m_Freq <= m_FreqLow)
		{
		    m_FcSet = m_FcLow;
		}
		else if(m_Freq > m_FreqHigh)
		{
			m_FcSet = m_FcHigh;
		}
		else
		{
			m_Long  = (s32)(m_Freq - m_FreqLow) * (m_FcHigh - m_FcLow);
			m_FcSet = m_FcLow + m_Long/(m_FreqHigh - m_FreqLow);	
		}
	}
    gPmsmRotorPosEst.FcSetlpf = gPmsmRotorPosEst.FcSetlpf + (m_FcSet>>3) - (gPmsmRotorPosEst.FcSetlpf>>3);
    m_FcSetlpf = gPmsmRotorPosEst.FcSetlpf/100;
    gFcCal.FcBak = Min(gFcCal.FcBak,m_FcSetlpf);

    m_Long = ((s32)(gBasePar.FcSetApply * 100) * (s32)gPmsmRotorPosEst.SvcSpeedLpfTs)>>13;
    m_Long = m_Long * 20 / (s32)gPmsmRotorPosEst.FcCoff;  //考虑一个载波周期调整一次和两次，对滤波时间常数的影响
    ///m_Long = m_Long / (s32)gBasePar.FcCoff;
	if(m_Freq <= m_FreqLow)   // 低速下增加滤波系数，wyk
	{
	    m_Long = 2L*m_Long;
	}
    m_Long = Min(m_Long,512);///最大值
    m_Long = Max(m_Long,8);///最小值
	gPmsmRotorPosEst.SvcSpeedLpfCoef = m_Long;         
}

/*******************************************************************************
* Function Name  : 低速时对励磁电流的处理
* Description    : 当输出电压较低时，通过注入励磁，增大输出电压，减小死区的影响
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
// 生成低速运行所需的励磁电流。
void PmsmSvcCalImForLowSpeed()
{
    // m_Freq  计算中间值，按 abs(gRotorSpeed.SpeedBigFilter) 求得。
    // m_FreqLow  计算中间值，按 m_FreqZero + m_Data 求得。
    // m_FreqHigh  计算中间值，按 m_FreqZero + m_Data<<1 求得。
    // m_IdSet  计算中间值，按 abs(gPmsmRotorPosEst.SvcIdSetForLowSpeed) 求得。
    // m_IdMax  用于更新 m_IdMaxBrake。
    // m_FreqZero  计算中间值，按 (u32)gMotorInfo.FreqPer * gPmsmRotorPosEst.AddFluxSwiFre/100 求得。
    // m_IdMaxBrake  用于更新 m_IdSet。
    // m_IdMin  用于更新 m_IdSet。
    s16 m_Freq,m_FreqLow,m_FreqHigh,m_IdSet,m_IdMax,m_FreqZero,m_IdMaxBrake,m_IdMin;
    // m_Long  计算中间值，按 (s32)(m_FreqHigh - m_Freq) * ((s32)m_IdMax-(s32)m_IdMin) 求得。
    s32 m_Long;
	// m_Data  取自 gMotorInfo.FreqPer>>4。
	u16 m_Data;
    // m_Waite  判断条件为 m_Waite > 256。
    static u16 m_Waite = 0;

	m_Freq     = abs(gRotorSpeed.SpeedBigFilter);///Q15, 2^6滤波是否有些偏大???
	m_Data     = gMotorInfo.FreqPer>>4;///1/16电机额定频率
	m_FreqZero = (u32)gMotorInfo.FreqPer * gPmsmRotorPosEst.AddFluxSwiFre/100;///低频增磁截止频率, Q15,F3-25(10,0~100),%
	m_FreqLow  = m_FreqZero + m_Data;
	m_FreqHigh = m_FreqZero + m_Data<<1;///m_FreqLow + m_Data;
    m_IdMax    = (((s32)gPmsmRotorPosEst.SvcIdMaxForLowSpeed)<<12)/1000;///低速增磁电流,F3-24(15.0,0~80.0)
	m_IdMin    = (((s32)gPmsmRotorPosEst.SvcIdMaxForHighSpeed)<<12)/1000;///同步机空载电流,F4-21(5.0,0~50.0)

    switch(gPmsmRotorPosEst.SvcLowSpeedMode)///P0-04(0,0~1)
    {
        case 1:
            if(gMainCmd.FreqDesiredReal < 20)
            {
                m_IdMaxBrake = (((s32)gPmsmRotorPosEst.ImBrake)<<12)/100;///低速增磁电流,P0-07(50,0~80)    
            }
            else
            {
                m_IdMaxBrake = m_IdMax;///低速增磁电流,F3-24(15.0,0~80.0)
            }
            break;

        case 2:
            m_IdMaxBrake = (((s32)gPmsmRotorPosEst.ImBrake)<<12)/100;   
            break;

        default:
            m_IdMaxBrake = m_IdMax;
            break;
    }

    m_IdSet = abs(gPmsmRotorPosEst.SvcIdSetForLowSpeed);

    if(m_Freq <= m_FreqZero)
    {
        m_IdSet = m_IdMaxBrake;///低速增磁电流
    }
    else if(m_Freq >= m_FreqLow)
    {
        if(m_Freq >= m_FreqHigh)
    	{
    		m_IdSet = m_IdMin;///电机空载电流作为励磁电流
    	}
    	else
    	{
    		m_Long  = (s32)(m_FreqHigh - m_Freq) * ((s32)m_IdMax-(s32)m_IdMin);
            m_IdSet = m_IdMin+m_Long/(m_FreqHigh - m_FreqLow);///空载电流~低速励磁电流
    	}
    }
    else  //避免额定频率很小时，m_FreqZero和m_FreqLow相等
    {
		m_Long  = (s32)(m_FreqLow - m_Freq) * (s32)(m_IdMaxBrake - m_IdMax);
        m_IdSet = m_Long/(m_FreqLow - m_FreqZero) + m_IdMax;
    }

    if((gPmsmRotorPosEst.BrakeFlagD == 1) && (gMainCmd.FreqSyn == 0))
    {
        m_Waite++;
        if(m_Waite > 256)
        {
            m_Waite = 256;
            if(gPmsmRotorPosEst.SvcIdSetForLowSpeed > m_IdMax)
            {
                m_IdSet = gPmsmRotorPosEst.SvcIdSetForLowSpeed - 10;  // 零速时，恢复正常的励磁电流给定
            }
            else
            {
                m_IdSet = m_IdMax;
            }
        }
    }
    else
    {
        m_Waite = 0;
    }

	gPmsmRotorPosEst.SvcIdSetForLowSpeed = __IQsat(m_IdSet,4000,-4000);

    if(gMotorInfo.Current > gInvInfo.InvCurrent)  ///小机子带大电机
    {
        gPmsmRotorPosEst.SvcIdSetForLowSpeed = (long)gPmsmRotorPosEst.SvcIdSetForLowSpeed * gInvInfo.InvCurrent / gMotorInfo.Current;
    }
    
}

/*******************************************************************************
* Function Name  : 同步电机矢量过励磁控制
* Description    : 当母线电压较高时,通过增加励磁电流来降低母线电压
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
// 限制永磁电机过励磁量。
void PmVcOverMagneticControl(void)
{
	// m_Data  计算中间值，按 (int)gUDC.uDC - (int)gBrake.VoltageLim 求得。
	int m_Data;

	if(gVCPar.VcOverExc)  ///F3-15(0,0~200)
	{
		m_Data = (int)gUDC.uDC - (int)gBrake.VoltageLim;
		if(m_Data > 0)
		{
			m_Data    = (long)m_Data*gVCPar.VcOverExc>>5;// 65V 对应最大50%电机额定电流
			gBrake.Im = (m_Data>2048)?2048:m_Data;
		}
		else if(m_Data < -200)
		{
			gBrake.Im += m_Data>>4;
			gBrake.Im = (gBrake.Im<0)?0:gBrake.Im;
		}
	}
	else
	{
		gBrake.Im = 0;
	}

}

/******************************* END OF FILE***********************************/

