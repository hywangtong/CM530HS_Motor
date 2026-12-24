// 永磁同步电机的位置校正与弱磁控制。
// 零位中断提供位置事件，弱磁分支结合计算值与调节量形成电流指令。
/****************************************************************
文件功能：处理同步机闭环矢量控制部分，弱磁等
文件版本：同步机运行主程序相关
最新更新：

****************************************************************/
//文件内容: 
//    1. 同步机停机状态位置检查；
//    2. 同步机运行前的初始位置确定；
//    3. 同步机ABZ编码器磁极位置的累加检测?
//    4. 同步机电感计算，电流环参数整定；
//    5. 同步机的弱磁处理；
//    6. ABZ/UVW编码器z中断的处理；

#include "MotorVCInclude.h"
#include "MotorInclude.h"
#include "MotorIPMSVC.h"
//************************************************************
IPM_POSITION_STRUCT		gIPMPos;          //永磁同步电机和转子角度相关的结构
PM_FLUX_WEAK            gFluxWeak;
PM_INIT_POSITION        gPMInitPos;
IPM_POS_CHECK_STRUCT	gIPMPosCheck;   //永磁同步电机上电检测当前绝对位置角的数据结构
PM_DECOUPLE             gPmDecoup;
PM_FW_IN	            gPMFwIn;
PM_FW		            gPMFwCtrl;
PM_FW_OUT	            gPMFwOut;
PMSM_FLUX_WEAK_STRUCT   gPmFluxWeak;

s16  PmsmMaxTorqCtrl(void);
s16  PmsmFwcCalMethod(void);
extern void ADCEndIsrTune_POLSE_POS(void);
/*************************************************************
	同步机下编码器的基准中断到达的处理程序(调用程序)
*************************************************************/
interrupt void PG_Zero_isr(void)
{
	if((*EQepRegs).QFLG.bit.IEL == 1)
    {
        EALLOW;
        (*EQepRegs).QCLR.bit.IEL = 1;
		(*EQepRegs).QCLR.bit.INT = 1;
      	PieCtrlRegs.PIEACK.all = PIEACK_GROUP5;	// Acknowledge this interrupt
        EDIS;
	    // 间隔不足或已有待处理的零位事件时直接返回，保留上次锁存的位置。
	    if((gIPMZero.zFilterCnt < 4)||(gIPMPos.ZIntFlag == 1))            // Z 信号的滤波处理，要求两个Z间隔超过8ms(7500rpm),或者如果主中断正在计算位置，不进入Z中断
		{
			return;
		} 
	    gIPMZero.zFilterCnt = 0;
	       
	    gIPMPos.ZSigNumSet++;    
	    gIPMPos.ZBakRotorPos    = gIPMPos.RotorPos;
	    gIPMPos.QepCntBak       = GetQepCnt();
	    gIPMPos.QepCntPosCalBak = gIPMPos.QepCntPosCal;
	    gIPMPos.ZBakUVW         = Get_UVW_PG_U() + Get_UVW_PG_V() + Get_UVW_PG_W();                         /*QEP的Z信号中断，程序简短，不打开中断*/
    }
}
/*************************************************************
计算Z信号发生时，与最近一次中断函数之间的位置偏差
计算方式
在Z信号中断中，记录最近一次计算转子位置使用的QEPCNT值，和Z信号发生时的QEPCNT值，计算二者之间的偏差
*************************************************************/
void IPMPosCalZWindage(void)
{
    s32   m_DetaCnt;
    s32   m_Data;
    m_DetaCnt           = (s32)(gIPMPos.QepCntBak - gIPMPos.QepCntPosCalBak);
    m_Data              = ((m_DetaCnt<<14) * (s32)gMotorExtInfo.Poles);
    gIPMPos.ZPosWindage = (u16)(m_Data / (s32)gPGData.PulseNum);
}

/*************************************************************
	基准位置到达时候，同步机编码器位置角校正函数(假定编码器的
	Z信号接入了DSP，而不是用U信号的上升沿作为Z信号)
	(2ms程序中执行，能够满足30000RPM需求，再高速会丢失Z信号)
*************************************************************/
void IPMPosAdjustZIndex(void)
{
	s16 m_DetaPos;
	s32 m_DetaPosShow;
    static u16 m_ZErrCnt = 0;	

    if(gIPMPos.ZSigNum == gIPMPos.ZSigNumSet)
    {        
        return;                                                 // 没有Z信号到达，直接返回
    }

	if(gPGData.PGType == PG_TYPE_UVW)
	{
	    if((gIPMPos.ZBakUVW & 0x03) != 1)
	    {
	        return;                                             // UVW编码器要求Z信号到达的时候，V信号是0，W信号是1，否则认为是错误信号.
	    }   
	}
    gIPMPos.ZSigNum = gIPMPos.ZSigNumSet;
	
    // 开始判断Z信号到达的时候，记录的转子位置和希望复位的转子位置是否吻合(偏差不大)

    IPMPosCalZWindage();
    
    m_DetaPos = (s16)(gIPMPos.RotorZero - (gIPMPos.ZBakRotorPos + gIPMPos.ZPosWindage));
    gIPMPos.ZBakDetaPos = m_DetaPos;                            // Z信号到的时候，希望复位的角度和当前角度的差值

    m_DetaPosShow = ((s16)gIPMPos.RotorPos - (s16)(gPGData.RefPos >> 8));
	gIPMPos.DetaPosShow = (s16)(m_DetaPosShow * 1800L >>15);    // 在ABZ编码器时借用旋变位置角来显示位置偏差，wyk

    if((gIPMPos.ZResetFlag == C_Z_DONT_RESET_POS)||(gIPMPos.ZSigEnable == 0))   //不使用Z信号校正
    {
        return;                                                 // Z信号到的时候，不需要复位角度。
    }
  
    if((abs(m_DetaPos) > C_MAX_DETA_POS_Z) && (gIPMPos.ZResetFlag == C_Z_RESET_POS_LIMIT)&&(gMainStatus.RunStep != STATUS_GET_PAR))
    {
        m_ZErrCnt++;
        if(m_ZErrCnt > 5)
        {
   			m_ZErrCnt = 0;
   			gError.ErrorCode.all |= ERROR_ENCODER;
            gError.ErrorInfo[4].bit.Fault3 = 6;                      // Z信号到达时刻持续出错，认为角度已经偏离，报故障。
        }
        return;                                               
    }
	else
	{
	    m_ZErrCnt = 0;
	}
    gIPMPos.ZDetaPos    = m_DetaPos;
}
    

/***********************************************************************
    记录上次掉电时作为初始位置
************************************************************************/
void IPMCheckInitPos(void)
{    
	//接收上次掉电角度，并且识别保存角度是否合理
    if(gMainStatus.ParaCalTimes == 0)  //上电只计算一次的参数转换
	{
        gMainStatus.ParaCalTimes = 1;        
        
	    gIPMPos.PowerOffPosDeg = ((Ulong)gIPMPos.PowerOffPos << 16)/3600;	//识别初始角度,获取上次下电角度
	    SetIPMPos((Uint)gIPMPos.PowerOffPosDeg);
		SetIPMRefPos((Uint)gIPMPos.PowerOffPosDeg);
    }        
}
/************************************************************
	永磁同步机磁极初始位置角检测阶段
************************************************************/
void RunCaseIpmInitPos(void)
{
	if((gError.ErrorCode.all != 0) || 
	   (gMainCmd.Command.bit.Start == 0))
	{
		DisableDrive();
        //if(gIPMPos.InitPosMethod == INIT_POS_VOLT_PULSE)
        //{
	    SynInitPosDetSetPwm(6);		    //同步机参数辨识恢复寄存器设置
        //}
		gIPMInitPos.Step = 0;
		ResetADCEndIsr();
		TurnToStopStatus();
		return;
	}

    switch(gMainStatus.SubStep)
    {
        case 1:
		    SetADCEndIsr(ADCEndIsrTune_POLSE_POS);
            if(gIPMInitPos.Step == 0)
            {
                gIPMInitPos.Step = 1;
                gMainStatus.SubStep ++;
            }
            else
            {
               // gError.ErrorCode.all |= ERROR_PROGRAM_LOGIC;zzb160719
                gError.ErrorInfo[4].bit.Fault1 = 1;
            }
            break;

        case 2:
            if(gIPMInitPos.Step == 0)           // 中断辨识完成      
        	{ 
    			SetIPMPos((Uint)gIPMPos.InitPos);
				SetIPMRefPos((Uint)gIPMPos.InitPos);
                SvcSetRotorPos(gIPMPos.InitPos);
				VfSetRotorPos(gIPMPos.InitPos);
        		if(abs((int)(gIPMPos.PowerOffPosDeg - gIPMPos.RotorPos)) < 3641)
        		{
        			//SetIPMPos((Uint)gIPMPos.PowerOffPosDeg);	    //rt
        		}

                gIPMInitPos.Flag = 1;
        		DisableDrive();
        		gMainStatus.SubStep ++;             //可以多等一拍，让PWM恢复完成
        	}   //else waiting interrupt deal
            break;
            
        case 3:
            	InitSetPWM();
   	            InitSetAdc();
                SetInterruptEnable();	            // 如果辨识项目中途退出，中断有可能是关闭的，须在此打开
                gMainStatus.SubStep ++; 
                break;
                
        case 4:
		    ResetADCEndIsr(); 
            PrepareParForRun();
            gMainStatus.RunStep = STATUS_STOP;
            gMainStatus.SubStep = 0;
            gMainStatus.PrgStatus.all = 0;		//所有控制有效

            break;
            
        default:
            //gError.ErrorCode.all |= ERROR_PROGRAM_LOGIC;zzb160719
            gError.ErrorInfo[4].bit.Fault1 = 2;
            
            break;   
    }
}

/************************************************************
	LD、LQ轴电感计算函数
	LAB = A-B*Cos(2*Theta-4*pi/3)	:= gIPMInitPos.LPhase[0]
	LBC = A-B*Cos(2*Theta)		    := gIPMInitPos.LPhase[1]
	LCA = A-B*Cos(2*Theta+4*pi/3)	:= gIPMInitPos.LPhase[2]
************************************************************/
void SynCalLdAndLq(Uint m_Pos)
{
	int m_Cos1,m_Cos2,m_Cos3;
	s32 m_CoffA,m_CoffB;
	Uint m_Angle;
	s32 m_Deta1,m_Deta2,m_DetaCos;
	u16 m_L1,m_L2;

	m_Angle = ((m_Pos + 32768)<<1);					
	m_Cos1  = qsin(16384 - (int)m_Angle);		 // cos(2*theta)
	m_Angle += 43691;								///43691 -> 4*pi/3
	m_Cos2  = qsin(16384 - (int)m_Angle);		 // cos(2*theta + 4*pi/3)
	m_Angle = (m_Pos<<1) - 43691;					
    m_Cos3  = qsin(16384 - (int)m_Angle);		 // cos(2*theta - 4*pi/3)

    m_Deta1 = labs((s32)m_Cos3 - (s32)m_Cos1);	 //
	m_Deta2 = labs((s32)m_Cos2 - (s32)m_Cos1);

	if(m_Deta1 <= m_Deta2)
	{
	    m_L2 = gIPMInitPos.LPhase[0];
        m_L1 = gIPMInitPos.LPhase[1];
	    m_DetaCos = ((s32)m_Cos1 - (s32)m_Cos2);
	}
	else
	{
	    m_L2 = gIPMInitPos.LPhase[2];
        m_L1 = gIPMInitPos.LPhase[1];
	    m_DetaCos = ((s32)m_Cos1 - (s32)m_Cos3);
	}

	m_CoffB = (s32)m_L2 - (s32)m_L1;
	m_CoffB = (m_CoffB << 15) / m_DetaCos;
	m_CoffA = (s32)gIPMInitPos.LPhase[1] + ((m_CoffB * (long)m_Cos1)>>15);  ///A-B*cos1=L[1]

	m_CoffA = m_CoffA>>1;
	m_CoffB = m_CoffB>>1;
	
	m_L1 = (u16)(m_CoffA + m_CoffB);
	m_L2 = (u16)(m_CoffA - m_CoffB);

	gIPMInitPos.Ld = Min(m_L1,m_L2);
	gIPMInitPos.Lq = Max(m_L1,m_L2);	 
    
    gMotorExtReg.LD = gIPMInitPos.Ld;
    gMotorExtReg.LQ = gIPMInitPos.Lq;
}

/************************************************************
	矢量控制的电流环调节器参数转换（预先转换好参数）
	时间的基值为:100/(2*pi*gBasePar.FullFreq), gBasePar.FullFreq01为0.01Hz单位，时间基值单位:秒
    先按照5KHz载波频率计算电流环参数，电流环整个滞后时间为TDelay = 0.75Tc = 150us
    150us对应标幺值为: (150 * 2 * pi * gBasePar.FullFreq)/(1000000*100) = gBasePar.FullFreq/106100
    (频率的基值为gBasePar.FullFreq，不考虑小数点)
    Kp = Ls / 2 * TDelay
       = 53050 * Ls/gBasePar.FullFreq        Q12格式
       
    ki = (Rs/2*TDelay)*Tc/2(离散化，每载波周期调整2次)
       = Rs/3; 
************************************************************/
void IPMCalAcrPIDCoff(void)
{
    u32 m_Long; 
    Uint m_UData,m_BaseL;
	Ulong m_Ulong;
    
	///电感基值为：阻抗基值/2*pi*最大频率
	///阻抗基值:相电压/相电流,电流:0.01A,电压:1V,电阻:0.001欧姆
    ///(100*10000/sqrt(3)/2*pi*50)*2=3676
    ///100*100*1000*10/(sqrt(3)*2*pi) <<1 = 3676*5000 (放大10倍)
	m_BaseL = ((Ulong)gMotorInfo.Votage * 3678)/gMotorInfo.Current;
	m_BaseL = ((Ulong)m_BaseL * 5000)/gBasePar.FullFreq01; 

	m_UData = ((Ulong)gMotorExtReg.RsPm * (Ulong)gMotorInfo.Current)/gMotorInfo.Votage;	
    gMotorExtPer.RsPm = ((Ulong)m_UData * 18597)>>14;     //定子电阻Q16  ///(sqrt(3)/1000/100)<<16 = 18597>>14
	m_Ulong = (((Ulong)gMotorExtReg.LD <<15) + m_BaseL) >>1;
    gMotorExtPer.LD = m_Ulong / m_BaseL / 10;                   // 同步机d轴电感Q13
    m_Ulong = (((Ulong)gMotorExtReg.LQ <<15) + m_BaseL) >>1;
    gMotorExtPer.LQ = m_Ulong / m_BaseL / 10;   

	m_Long = (53050UL * (u32)(gMotorExtPer.LD>>1))/gBasePar.FullFreq01;/*>>表示Q格式从Q13转换为Q12格式*/
    gPmParEst.IdKp  = (u16)Min(m_Long,8000);  // 最大值限制为8000,wyk
    gPmParEst.IqKp  =  gPmParEst.IdKp;      // IqKp使用D轴电感
    //m_Long = (53050UL * (u32)(gMotorExtPer.LQ>>1))/gBasePar.FullFreq01;
    //gPmParEst.IqKp  = (u16)Min(m_Long,16383);  // 32768   

    gPmParEst.IdKi  = (gMotorExtPer.RsPm/3);					/*Q16格式*/
    gPmParEst.IqKi  = gPmParEst.IdKi; 
}

/***********************************************
    同步机电流环参数
	Kp:Q12, Ki:Q16
************************************************/
void PrepPmsmCsrPrar()
{     
    long    ImKp, ImKi, ItKp, ItKi, temp;
    int     sGain;  // 积分调整倍数
    
// 同步机根据载波调整电流环参数
	///if(2 == gBasePar.FcCoff)
    if(gBasePar.FcSetApply > C_DOUBLE_ACR_MAX_FC)    // 一次发波需要减弱PI
	{
		ImKp = (long)gVCPar.AcrImKp * gBasePar.FcSetApply  / 100L;   		      	    
	    ItKp = (long)gVCPar.AcrItKp * gBasePar.FcSetApply  / 100L;
		ImKi = gVCPar.AcrImKi / 2;
	    ItKi = gVCPar.AcrItKi / 2;
	}
	else
	{
	    ImKp = (long)gVCPar.AcrImKp * gBasePar.FcSetApply  / 50;         	    
	    ItKp = (long)gVCPar.AcrItKp * gBasePar.FcSetApply  / 50;
	    ImKi = gVCPar.AcrImKi;
	    ItKi = gVCPar.AcrItKi;	    
	}
	
    if(gFluxWeak.AbsFrqLpf <= gMotorInfo.FreqPer)
    {
        gImAcrQ24.KI = ImKi;
        gItAcrQ24.KI = ItKi;
    }
    else    // gFluxWeak.FreqLpf < 32767
    {
        sGain = gFluxWeak.CoefKI;  ///F3-32
        temp = 32767L - gMotorInfo.FreqPer;
        temp = (((long)gFluxWeak.AbsFrqLpf -gMotorInfo.FreqPer)<<5) / temp;       // Q5
        gImAcrQ24.KI = ((1L<<5) + temp * sGain) * ImKi >>5;            // d轴最大修正增加1倍
        gItAcrQ24.KI = ((1L<<5) + (temp * sGain<<2)) * ItKi >>5;       // q轴最大修正增加4倍
    }

	gImAcrQ24.KP = Min(ImKp,16383);
    gItAcrQ24.KP = Min(ItKp,16383);
}
// 同步机解耦计算，计算两相旋转电动势
void PmDecoupleDeal()
{
    long temp;
    
    gPmDecoup.Omeg = Filter2(gRotorSpeed.SpeedApply, gPmDecoup.Omeg);  ///Q15, 实际转子速度
    gPmDecoup.Isd  = Filter2((gIMTQ24.M>>12), gPmDecoup.Isd);  ///Q12
    gPmDecoup.Isq  = Filter2((gIMTQ24.T>>12), gPmDecoup.Isq);  ///Q12

	///Uq=w*Ld*Id+w*phfi+R1*Iq
    temp = (long)gPmDecoup.Isd * gMotorExtPer.LD >> 13;					// Q12
    gPmDecoup.PhiSd = temp + gMotorExtPer.FluxRotor;                    // Q12
    gPmDecoup.RotVq = (long)gPmDecoup.Omeg * gPmDecoup.PhiSd >> 15;     // Q12

	///Ud=-w*Lq*Iq+R1*Id
    gPmDecoup.PhiSq = (long)gPmDecoup.Isq * gMotorExtPer.LQ >> 13;      // Q12
    gPmDecoup.RotVd = -(long)gPmDecoup.Omeg * gPmDecoup.PhiSq >> 15;    // Q12


    gPmDecoup.IsdSet  = gIMTSetApply.M>>12;  //Filter2((gIMTQ24.M>>12), gPmDecoup.Isd);
    gPmDecoup.IsqSet  = gIMTSetApply.T>>12;  //Filter2((gIMTQ24.T>>12), gPmDecoup.Isq);

    temp = (long)gPmDecoup.IsdSet * gMotorExtPer.LD >> 13;                      // Q12
    gPmDecoup.PhiSdSet = temp + gMotorExtPer.FluxRotor;                         // Q12
    gPmDecoup.RotVqSet = (long)gPmDecoup.Omeg * gPmDecoup.PhiSdSet >> 15;		// Q12
    gPmDecoup.EMF      = (s32)gMotorExtPer.FluxRotor * gPmDecoup.Omeg >> 15; 

    gPmDecoup.PhiSqSet = (long)gPmDecoup.IsqSet * gMotorExtPer.LQ >> 13;        // Q12
    gPmDecoup.RotVdSet = -(long)gPmDecoup.Omeg * gPmDecoup.PhiSqSet >> 15;      // Q12
}
/*************************************************************
    对同步机弱磁中用的常数、变量进行初始化，在运行开始时执行一次
*************************************************************/
void ResetParForPmsmFwc(void)
{
    u32 m_Current;

    gPmFluxWeak.IqLpf    = 0;

    //调整法弱磁变量初始化
    gPmFluxWeak.AdId     = 0;			
	gPmFluxWeak.AdIdIntg = 0;
    gPmFluxWeak.IdMixAdjFlag = 0;
	gPmFluxWeak.AdFreq   = 0;
	gPmFluxWeak.AdFreqIntg = 0;

	///等效励磁电流=转子磁链/d轴互感,Ld=Lmd+L1,忽略定子漏感,Ld~=Lmd
    m_Current = (((u32)gMotorExtPer.FluxRotor << 13) / gMotorExtPer.LD) - 1000;  //留一定的余量 ///Q12+Q13-Q13=Q12		
    m_Current = ((m_Current > 4500UL)?4500UL : m_Current);	
	if( gMotorInfo.Current > gInvInfo.InvCurrent)  ///小机子带大电机                 
    {
        m_Current = (((u32)gInvInfo.InvCurrent) * m_Current) / gMotorInfo.Current;
    }
	gPmFluxWeak.IdMax = (s16)m_Current;  ///Q12 

	gPmFluxWeak.FreqMax = (s16)(gMotorInfo.FreqPer / 2);

    gPmFluxWeak.SalientRate = ((u32)gMotorExtInfo.LQ * 10UL)/gMotorExtInfo.LD; //计算电机凸极率,放大10倍
}
/*************************************************************
    同步机直接计算方式弱磁控制,F3-30=1
*************************************************************/
s32 PmsmFwcAdjMethod(void)
{
	s32 m_s32;
    s16 m_Deta;
    u16 m_DetaAbs,m_Ki;

	gPmFluxWeak.VoltLpf = Filter16(gUAmpTheta.Amp,gPmFluxWeak.VoltLpf);  //输出电压滤波值 Q12
    
    if(gFluxWeak.CoefFlux != 0)///弱磁系数,F3-31(5,0~50)
    {
    	///只有积分环节的弱磁环,输出负的id
    	m_Deta = gOutVolt.LimitOutVoltPer - gPmFluxWeak.VoltLpf;  ///Q12
        m_Deta = __IQsat(m_Deta,200,-1000);
        m_DetaAbs = abs(m_Deta);
        m_Ki = gFluxWeak.CoefFlux * m_DetaAbs;  ///F3-31	//提高调整快速性
        m_Ki = (m_Ki > 20000)?20000:m_Ki;
        m_s32 = gPmFluxWeak.AdIdIntg + ((s32)m_Ki * (s32)m_Deta);
		gPmFluxWeak.AdIdIntg = __IQsat(m_s32, 0, -((long)gPmFluxWeak.IdMax)<<15);
        /*m_s32 = (m_s32 > 0)?0:m_s32;
        gPmFluxWeak.AdIdIntg = (m_s32 > -((long)gPmFluxWeak.IdMax)<<15)?m_s32:(-((long)gPmFluxWeak.IdMax)<<15);///Q27 */
        gPmFluxWeak.AdId = gPmFluxWeak.AdIdIntg>>15;///Q12
    }
    else
    {
        gPmFluxWeak.AdId = 0;
    }
    
    if(gPmFluxWeak.AdId > -20)///无弱磁,最大转矩电流比控制
    {
    	gPmFluxWeak.IdForTorq = PmsmMaxTorqCtrl();///Q12
    }

	m_s32 = gPmFluxWeak.AdId + gPmFluxWeak.IdForTorq;///Q12///弱磁电流+最大转矩电流比电流,两者不能同时生效
    m_s32 = Max(m_s32,-gPmFluxWeak.IdMax);
    return(m_s32<<12);
}
/************************************************************
    同步机自动调整运行频率 (降压降频控制)
*************************************************************/
s16 PmsmFreqAdjMethod(void)
{
	s32 m_s32;
    s16 m_Deta;
    u16 m_DetaAbs,m_Ki;

	gPmFluxWeak.VoltLpf = Filter16(gUAmpTheta.Amp,gPmFluxWeak.VoltLpf);  //输出电压滤波值 Q12
    
    if(gFluxWeak.CoefFlux != 0)  ///F3-31(5,0~50)
    {
    	m_Deta = gOutVolt.LimitOutVoltPer - gPmFluxWeak.VoltLpf;  ///Q12
        m_Deta = __IQsat(m_Deta,200,-1000);
        m_DetaAbs = abs(m_Deta);
        m_Ki = gFluxWeak.CoefFlux * m_DetaAbs;                       //提高调整快速性
        m_Ki = (m_Ki > 20000)?20000:m_Ki;
        m_s32 = gPmFluxWeak.AdFreqIntg + (((s32)m_Ki * (s32)m_Deta));
		gPmFluxWeak.AdFreqIntg = __IQsat(m_s32, 0, -((long)gPmFluxWeak.FreqMax)<<15);
        /*m_s32 = (m_s32 > 0)?0:m_s32;
        gPmFluxWeak.AdFreqIntg = (m_s32 > -((long)gPmFluxWeak.FreqMax)<<15)?m_s32:(-((long)gPmFluxWeak.FreqMax)<<15);*/
        gPmFluxWeak.AdFreq = (s16)(gPmFluxWeak.AdFreqIntg>>15);
    }
    else
    {
        gPmFluxWeak.AdFreq = 0;
    }

    gPmFluxWeak.AdFreq = Max(gPmFluxWeak.AdFreq,-gPmFluxWeak.FreqMax);
    return(gPmFluxWeak.AdFreq);
}
/*************************************************************
	最大转矩电流比控制
	前提:1、凸极率(Lq/Ld)大于1.5;
	     2、最大转矩电流比控制生效;
    令:i=Flux/[2*(Lq-Ld)], id=i-sqrt(i^2+iq^2), Flux=e/w
*************************************************************/
s16 PmsmMaxTorqCtrl(void)
{
    s16 m_Id;
    s32 m_Current,m_s32;   
    
    m_s32 = gIMTSetApply.T >> 12;  //T轴电流给定值，Q12
	gPmFluxWeak.IqLpf = Filter16(m_s32,gPmFluxWeak.IqLpf); 
    if((gPmFluxWeak.SalientRate > 15)  ///凸极率1.5倍进行最大转矩电流控制
		&&(gPmFluxWeak.PmsmMaxTorqCtrlEnable == 1))//&&(gCtrMotorType == SYNC_FVC)  ///F3-36(0,0~1) 
    { 
        m_Current = ((s32)gMotorExtPer.FluxRotor << 12)/((s32)(gMotorExtPer.LQ - gMotorExtPer.LD));  //Q12                                 
        m_Current = (m_Current * gPmFluxWeak.SalientRateCoff)/100;///同步机凸极率增益,F3-34(100,50~500)
        m_s32 = m_Current * m_Current + (s32)gPmFluxWeak.IqLpf * gPmFluxWeak.IqLpf;
        m_Id  = (s16)(m_Current - (s32)qsqrt(m_s32));///Q12
    }
    else
    {
        m_Id = 0;
    }
    return(m_Id);  	
}

/*************************************************************
    同步机弱磁控制--计算方法给定励磁电流给定
*************************************************************/
s16 PmsmFwcCalMethod(void)
{    
	s32 m_s32,m_Ud,m_Uq;
    s32 m_Id,m_Id1;
    u16 m_Freq; 

    //m_s32 = gIMTSetApply.T>>12;	
	//gPmFluxWeak.IqLpf = Filter16(m_s32,gPmFluxWeak.IqLpf);

    //恒转矩区励磁电流 
    m_Id = PmsmMaxTorqCtrl();                                                   // 最大转矩电流比控制

    //恒功率区励磁电流 
    m_Freq = abs(gRotorSpeed.SpeedApply);
	m_Freq = Max(m_Freq,1000);
    m_s32 = ((s32)gMotorExtPer.LQ * gPmFluxWeak.IqLpf)>>13;
	m_Ud  = (m_s32*(s32)m_Freq) >> 15;
	m_s32 = (s32)gOutVolt.LimitOutVoltPer*(s32)gOutVolt.LimitOutVoltPer - m_Ud * m_Ud;
	
    m_s32 = Max(m_s32,1);                                      
	m_Uq  = (s32)qsqrt(m_s32);
	m_s32 = (m_Uq << 15)/(s32)m_Freq - (s32)gMotorExtPer.FluxRotor;
    m_s32 = (m_s32<<13)/gMotorExtPer.LD;
    //m_Id1 = (m_s32 * gPmFluxWeak.CalImAdjGain)/100;     
    m_Id1 = m_s32;             // 取消调整，wyk

    if(m_Id1 < m_Id)
    {
        gPmFluxWeak.IdMixAdjFlag = 1;
    }
    else
    {
        gPmFluxWeak.IdMixAdjFlag = 0;        
    }
    m_Id1  = Min(m_Id1,m_Id);
    m_Id1  = Min(m_Id1,0);
    m_Id1  = Max(m_Id1,-gPmFluxWeak.IdMax);
    return(m_Id1);    
}
/*************************************************************
    前馈+反馈的控制方式:当弱磁增益调为零时,为计算方式,,F3-30=2
*************************************************************/
s32 PmsmFwcMixMethod(void)
{
    s16 m_IdCal,m_Deta;
    s32 m_s32;

    m_IdCal = PmsmFwcCalMethod();
    	
	gPmFluxWeak.VoltLpf = Filter16(gUAmpTheta.Amp,gPmFluxWeak.VoltLpf);  //输出电压滤波值 Q12
    if((gFluxWeak.CoefFlux != 0) && (gPmFluxWeak.IdMixAdjFlag == 1))
    {
    	m_Deta = gOutVolt.LimitOutVoltPer - gPmFluxWeak.VoltLpf;

        m_Deta = Max(m_Deta,-1000);
        m_Deta = Min(m_Deta,200);
        m_s32 = gPmFluxWeak.AdIdIntg + (((s32)gFluxWeak.CoefFlux * (s32)m_Deta)<<5);
        m_s32 = Min(m_s32,((s32)gPmFluxWeak.IdMax)<<13);
        gPmFluxWeak.AdIdIntg = Max(m_s32,-((s32)gPmFluxWeak.IdMax)<<13);
        gPmFluxWeak.AdId = gPmFluxWeak.AdIdIntg>>15;
    }
    else
    {
        gPmFluxWeak.AdId = 0;
    }
    // 将计算得到的 d 轴给定与弱磁调节量叠加，检查限幅时应看合成结果。
    m_s32 = m_IdCal + gPmFluxWeak.AdId;	
    m_s32 = Min(m_s32,0);
    m_s32 = Max(m_s32,(s32)(-gPmFluxWeak.IdMax));	 
    m_s32 = m_s32 << 12;
    return(m_s32);
}
/*************************************************************
	(上电缓冲完成后执行)停机情况下，同步机编码器位置角校正函数
	对绝对位置取16次平均值，再做判断，保证可靠。
*************************************************************/
s16 IPMPosAdjustStop(void)
{
    u16  m_AbsPosTemp,m_AbsPos;
    s16  m_Return = 0;
    static u16 m_FirstPos = 0;
    static u16 m_Cnt = 0;
    static s32 m_TotalPosErr = 0;

    if(m_Cnt > 100)
    {
        m_Cnt = 101;
        return 1;
    }// 确保这个处理上电后只执行一次，不再多次执行
    
    m_AbsPosTemp = IPMCalAbsPos();
    if(m_Cnt == 0)
    {
        m_FirstPos = m_AbsPosTemp;
        m_TotalPosErr = 0;
    }
    else
    {
        m_TotalPosErr += (m_AbsPosTemp - m_FirstPos);
    }
    if(m_Cnt == 100)
    {
        m_AbsPos = m_FirstPos + (u16)(m_TotalPosErr/100);
        if(abs(m_AbsPos - gIPMPos.RotorPos) > C_MAX_DETA_POS_ABS)
        {
            SetIPMPos(m_AbsPos);
        }// 通过UVW或者CD信号检测的位置角和当前位置角偏差过大，校正角度
        if(abs(m_AbsPos - (u16)(gPGData.RefPos>>8)) > C_MAX_DETA_POS_ABS)
        {
            SetIPMRefPos(m_AbsPos);
        }// 通过UVW或者CD信号检测的位置角和当前位置角偏差过大，校正角度  
        m_Return = 1;
    }
    m_Cnt++;
    return m_Return;
}
