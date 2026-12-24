// 载波计算决定相位步长，输出相位再参与各相死区补偿。同步模式的各张表使用同一档位索引。
/****************************************************************
文件功能：载频和载波周期相关计算,包括调制方式的确定
文件版本:
更新日期： 

****************************************************************/
#include "MotorInclude.h"
#include "MotorEncoder.h"
#include "MotorPwmInclude.h"
#include "MotorIPMSVC.h"

// 全局变量定义
// gFcCal  载波频率选择的计算状态。
FC_CAL_STRUCT			gFcCal;
// gSynPWM  同步调制档位和切换状态。
SYN_PWM_STRUCT			gSynPWM;
ANGLE_STRUCT			gPhase;		//角度结构
// gDeadBand  死区补偿幅度及三相修正结果。
DEAD_BAND_STRUCT		gDeadBand;

// 同步调制频率分段表、载波比表、每载波周期步长表
// gSynFreqTable  选择同步调制档位的频率分界。
Uint const gSynFreqTable[10] =
{
		75,		113, 	169, 	250, 	355, 
//NC=	80		60		42		30		20
		535, 	854, 	1281, 	1922, 	65535
//NC=	12		9		6		3
};

// gSynNcTable  同步档位对应的载波比。
Uint const gSynNcTable[10] = 
{
		80,		60,		42,		30,		20,
		12,		9,		6,		3,		1
};

// gSynStepAngleTable  各同步档位每次更新的角度步长。
Ulong const gSynStepAngleTable[10] = 	//65536*65536/N
{
	53687091,	71582788,	102261126,	143165576,	214748365,	
	357913941,	477218588,	715827883,	1431655765, 4294967295 
};


// 文件内部函数声明
void AsynPWMAngleCal(Ulong);
void SynPWMAngleCal(void);
int CompOnePhase(int phase, Uint Comp);

/************************************************************
计算载波频率(2ms)：
输入:   gBasePar.FcSet， gTemperature.Temp；
输出:   gBasePar.FcSetApply；

1. 载频随温度降低的下限是1K，设定频率低于1K不调整；
2. 机型小于12，载频不大于12K，小于15，载频不大于10K，机型15以上，最大载频8K；
   最小载频0.8K，运行频率小于8Hz，载频最高5KHz；
3. VC运行的载频范围是2K到8K；
4. 载频调整时每40ms调整0.1KHz；

注:10表示1k载波,100表示10k;
************************************************************/
// 根据载波约束选择实际使用的频率。
void CalCarrierWaveFreq(void)
{
	// m_TempLim  取自 60。
	Uint	m_TempLim;
    // m_MaxFc  取自 110。
    Uint    m_MaxFc;
    // m_MinFc  取自 8。
    Uint    m_MinFc;
    // m_FreqRealFlag  判断条件为 m_FreqRealFlag == 1。
    static u16 m_FreqRealFlag = 0;

// 确定载波频率
	gFcCal.Time++;

	gFcCal.Cnt += gBasePar.FcSetApply;              //载频低的时候，调整的慢一些
	if(gFcCal.Cnt < 100)				
	{
		return;
	}
	gFcCal.Cnt = 0;
	
    //...此处作FC和温度关系的计算
	m_TempLim = 60;
    if(gInvInfo.InvTypeApply >= 19)
    {
        m_TempLim = 60;
    }

	if((gSubCommand.bit.VarFcByTem != 0) &&         //载频随温度调整功能选择
	   (gMainStatus.RunStep != STATUS_GET_PAR) &&   // 调谐时，载波不调整
	   (gTemperature.Temp > (m_TempLim-5)) &&       //温度大于（限制值-5）度
	   (10 < gBasePar.FcSet))                       //载频随温度降低的下限是1K，设定频率低于1K不调整
	{
		if(gFcCal.Time >= 10000)				    //每20秒调整一次
		{
			gFcCal.Time = 0;
			if(gTemperature.Temp <= m_TempLim)	    //载波频率逐渐回升
			{
				gFcCal.FcBak += 5;
			}
			else if(gTemperature.Temp >= (m_TempLim+5))
			{
				gFcCal.FcBak -= 5;				    //载波频率逐渐降低
				gFcCal.FcBak = (gFcCal.FcBak<10) ? 10 : gFcCal.FcBak;
			}
		}
	}
	else										    //载波频率不需调整情况
	{
		gFcCal.Time = 0;
		gFcCal.FcBak = gBasePar.FcSet;		
	}

    gFcCal.FcBak = (gFcCal.FcBak > gBasePar.FcSet) ? gBasePar.FcSet : gFcCal.FcBak;
    //根据当前的过载情况减小载波频率，超过过载的50％后开始降低载波频率，到4KHz
	if(gOverLoad.InvTotal.half.MSW < 16000)
	{ 
		gFcCal.FcLimitOvLoad = gBasePar.FcSet*10;
	}
	else if(gOverLoad.InvTotal.half.MSW > 18000)
	{
		gFcCal.FcLimitOvLoad--;
		if(gFcCal.FcLimitOvLoad < 400)	gFcCal.FcLimitOvLoad = 400;
	}
	if(gFcCal.FcBak > (gFcCal.FcLimitOvLoad/10))
	{
		gFcCal.FcBak = (gFcCal.FcLimitOvLoad/10);
	}
//...开始作FC的最大和最小限制
	m_MinFc = 8;								    //最小0.8KHz载波频率
	m_MaxFc = 110;								    //最大11KHz载波频率
/*	if(gInvInfo.InvTypeApply > 32)//>280KW
	{
		m_MaxFc = 25;								//大于32机型最大4KHz载波频率
	}
	else*/ if(gInvInfo.InvTypeApply > 26)//>132KW
	{
		m_MaxFc = 40;								//大于26机型最大4KHz载波频率
	}
 /*   else if(gInvInfo.InvTypeApply > 22)//>55KW
    {
 	    m_MaxFc = 50;							   	//大于22机型最大4KHz载波频率
    }*/
    else if(gInvInfo.InvTypeApply > 15)		
	{
		m_MaxFc = 60;							    //大于15机型最大6KHz载波频率
	}
	else if(gInvInfo.InvTypeApply > 12)	
	{
		m_MaxFc = 100;							    //大于12机型最大10KHz载波频率
	}

	///VC最大10k,最小2k载频
    if(gMainCmd.Command.bit.ControlMode != IDC_VF_CTL)  
	{
	    m_MaxFc = (m_MaxFc>100)?100:m_MaxFc;	
		/*if(gMainCmd.Command.bit.ControlMode == IDC_SVC_CTL)
		{
            m_MaxFc = (m_MaxFc>100)?100:m_MaxFc;      
		}*/		
		m_MinFc = 20;							   
	}
       
    if(INV_VOLTAGE_690V == gInvInfo.InvVoltageType)
    {
    
		if(gMainCmd.Command.bit.ControlMode != IDC_VF_CTL)
		{
		    m_MaxFc = (m_MaxFc>60)?60:m_MaxFc;		//690V VC运行最大载频6K，最小2K
			m_MinFc = 20; 
		}
		else
        {
           m_MaxFc = (m_MaxFc>60)?60:m_MaxFc;		//690V VF运行最大载频6K，最小0.8K
    	   m_MinFc = 8; 
        }
    }

#if 0	
    if((gMainCmd.FreqReal < 800) && (m_FreqRealFlag == 1))					
	{
	    m_MaxFc = m_MaxFc >> 1;		    //8Hz以下最大载波频率限制为设定载频的一半       
    }
	else if(gMainCmd.FreqReal < 700)    //增加回差，防止在8Hz运行时载频来回变化
	{
	    m_FreqRealFlag = 1;
	}
	else
	{
	    m_FreqRealFlag = 0;
	}

    if(INV_VOLTAGE_1140V == gInvInfo.InvVoltageType)
    {
		m_MaxFc = (m_MaxFc>10)?10:m_MaxFc;		    //1140V最大载频1K，最小0.8K
		m_MinFc = 8;							    //2011.5.7 L1082
    }
#endif

	gFcCal.FcBak = __IQsat(gFcCal.FcBak,m_MaxFc,m_MinFc);

	//同步机SVC控制低速下的载波频率会自动调整（减小）
    if((SYNC_SVC == gCtrMotorType) && (INV_VOLTAGE_1140V != gInvInfo.InvVoltageType))
    {
        PmsmSvcCalFc();                     
        m_MinFc = Min(gPmsmRotorPosEst.FcLow,m_MinFc);   // 增加了零速载频处理
        m_MinFc = Max(m_MinFc,10);///最低1k
		gFcCal.FcBak = __IQsat(gFcCal.FcBak,m_MaxFc,m_MinFc);
    }
    
//...开始调整载波频率，每40ms调整0.1KHz
	if(gFcCal.FcBak > gBasePar.FcSetApply)
	{
		gBasePar.FcSetApply ++;		
	}
	else if(gFcCal.FcBak < gBasePar.FcSetApply)
	{
		gBasePar.FcSetApply --;
	}

	///m_TempLim = (0 == gTestDataReceive.TestData20) ? 60 : gTestDataReceive.TestData20; 
	///m_TempLim = __IQsat(m_TempLim,70,50);
	if(gBasePar.FcSetApply > C_DOUBLE_ACR_MAX_FC)  ///Single PWM
	{
		gBasePar.FcCoffBak = 2;
	}
	else  ///Double PWM
	{   
		gBasePar.FcCoffBak = 1;				   
	}

   /* if(gMainStatus.RunStep == STATUS_GET_PAR)    // 调谐时载频不超过4K
	{
	    if(gBasePar.FcSetApply >= 40)
		{
		   // gBasePar.FcSetApply = 40;
		}
	}*/

// 同步调制与异步调制的选择(同步调制:载波比固定)
	gSynPWM.AbsFreq = gMainCmd.FreqReal/100;
    // 自动切换
	if((IDC_VF_CTL != gMainCmd.Command.bit.ControlMode)||
	   (gExtendCmd.bit.ModulateType == 0)	|| 
	   (gSynPWM.AbsFreq < gSynFreqTable[0]-10))     // <65Hz
	{
		gSynPWM.ModuleApply = 0;
	}
	else
	{
		if((gSynPWM.ModuleApply == 0) && (gSynPWM.AbsFreq > gSynFreqTable[0]+10))
		{
			gSynPWM.ModuleApply = 1;
			gSynPWM.Index       = 0;
			gSynPWM.Flag        = 0;
		}
		else if((gSynPWM.ModuleApply >= 1) && (gSynPWM.AbsFreq < gSynFreqTable[0]-10))
		{
			gSynPWM.ModuleApply = 0;
		}
	}
	
    if(gSynPWM.ModuleApply == 0)
    {
        gSynPWM.FcApply = ((Ulong)gBasePar.FcSetApply)<<9;
    }
	
// 根据运行频率计算输出电压相位角度变化步长: gPhase.StepPhase
	if(gSynPWM.ModuleApply == 1)		
	{
		SynPWMAngleCal();
	}
	else								
	{		
		AsynPWMAngleCal(gSynPWM.FcApply);
	}
	
// DPWM 和 CPWM 的选择:CPWM或者DPWM调制方式自动切换
	if((gBasePar.FcSetApply <= 15) 
	   ||( 1 == gExtendCmd.bit.ModulateType)
	   ||(0 == gPWM.PwmModeSwitchEn))	//||(gCtrMotorType != ASYNC_VF)
	{
		gPWM.PWMModle = MODLE_CPWM;			//中频电机希望全程CPWM调制
	}
    else  
    {
        if( gMainCmd.FreqReal > 1300)//>13HZ为5段发波，<10HZ为7段发波，中间存在3HZ滞环
    	{
            gPWM.PWMModle = MODLE_DPWM;
    	}
    	else if( gMainCmd.FreqReal < 1000)
    	{
            gPWM.PWMModle = MODLE_CPWM;
    	}
    }
}

/************************************************************
0.5ms调用:
	根据当前载波频率和运行频率计算载波周期内相位变化步长，
	区分同步调制和异步调制

1. 在VC，SVC控制时使用异步调制；
2. 运行频率小于75Hz使用异步调制；
3. 手动选择异步调制有效；
4. 只有在Vf控制，并且运行频率大于75Hz时，并且手动选择同步调制才切换到同步调制；
5. 75Hz切换时，存在10Hz的滞环；
************************************************************/

/************************************************************
	异步调制情况下根据当前载波频率和运行频率计算载波周期内相位变化步长
Input:    gFCApply  gSpeed.SpeedGivePer
OutPut:   gPhase.StepPhase  gPhase.CompPhase gPWMTc
StepPhase = (2^32)*f/fc = (2^32)*FreqSyn*FullFreq01/(32768*100)/fc
	      = (2^32)*FreqSyn*FullFreq01/(32768*100)/(Fc*100/512)
  		  = (2^32)*512/32768/100/100*FreqSyn*FullFreq01/Fc
************************************************************/
// 计算异步调制的相位步长。
// @param FcApply 实际采用的载波频率。
void AsynPWMAngleCal(Ulong FcApply)
{
	// m_HalfTc  用于更新 gPWM.gPWMPrd。
	// m_AbsFreq  计算中间值，按 abs(gMainCmd.FreqSyn) 求得。
	// m_Fc  取自 FcApply>>1。
	Uint  m_HalfTc,m_AbsFreq,m_Fc;

	// m_LData  用于更新 gPhase.StepPhase。
	Ulong m_LData = (Ulong)PWM_CLOCK_HALF * 10000L * 512L;///512=2^9
	if(FcApply > 61440)  ///12k
	{
		m_Fc = FcApply>>1;
		m_LData = m_LData>>1;
	}
	else
	{
		m_Fc = FcApply;
	}
	m_HalfTc = (Uint)(m_LData/m_Fc);

	m_AbsFreq  = abs(gMainCmd.FreqSyn);
    m_LData = ((Ullong)m_AbsFreq * (Ullong)gBasePar.FullFreq01 * 439804651L / m_Fc)>>16;

	m_LData = m_LData/2;  ///单双次发波预留倍数
	
	DINT;
	if(gMainCmd.FreqSyn >= 0)
	{
		gPhase.StepPhase = m_LData;  ///Q32	
		gPhase.CompPhase = (m_LData>>15);// + COM_PHASE_DEADTIME;  ///该角度是否需要乘以载波系数,chzq
	}
	else
	{
		gPhase.StepPhase = -m_LData;
		gPhase.CompPhase = -(m_LData>>15);// - COM_PHASE_DEADTIME;
	}
    
	gPWM.gPWMPrd = m_HalfTc;
	EINT;
}

/************************************************************
	同步调制下计算载波周期和每载波周期的角度变化步长
************************************************************/
// 按同步档位及旋转方向选取角度步长。
void SynPWMAngleCal(void)
{
	// m_AbsFreq  计算中间值，按 abs(gMainCmd.FreqSyn) 求得。
	// m_HalfTc  用于更新 gPWM.gPWMPrd。
	// m_Index  用于更新 gSynPWM.Index。
	Uint  m_AbsFreq,m_HalfTc,m_Index;
	// m_Fc  用于更新 gSynPWM.FcApply。
	// m_Long  载波或相位换算的宽中间量。
	// m_LData  计算中间值，按 (Ulong)PWM_CLOCK_HALF * 1000000L 求得。
	Ulong m_Fc,m_Long,m_LData;

	m_Index = 0;
	while(gSynPWM.AbsFreq >= gSynFreqTable[m_Index]) 	
	{
		m_Index++;
		if(m_Index >= 10)	break;
	}

	m_Index--;
	if((m_Index < gSynPWM.Index) && 
	   (gSynPWM.AbsFreq <= gSynFreqTable[gSynPWM.Index]-10))
	{
		gSynPWM.Flag  = 1;					//表示频率减小、载波频率突然增加的过渡过程
		gSynPWM.Index = m_Index;
	}
	else if((m_Index > gSynPWM.Index) && 
	        (gSynPWM.AbsFreq > gSynFreqTable[gSynPWM.Index+1]+10))
	{
		gSynPWM.Flag  = 2;					//表示频率增加、载波频率突然减小的过渡过程
		gSynPWM.Index = m_Index;
	}

	m_AbsFreq  = abs(gMainCmd.FreqSyn);
	m_Long = ((Ullong)gBasePar.FullFreq01 * (Ullong)m_AbsFreq)>>7;
	// 先扩展到长整数再乘当前档位系数，除法和右移共同恢复目标尺度。
	m_Long = ((Ullong)m_Long * (Ullong)gSynNcTable[gSynPWM.Index] / 100)>>8;
    
	m_Fc = (((Ullong)m_Long<<9))/100;			//当前载波频率

	if(gSynPWM.Flag == 1)
	{
		gSynPWM.FcApply += 100;				//每载波周期变化约0.02KHz载波频率
		if(gSynPWM.FcApply > m_Fc)
		{
			gSynPWM.Flag = 0;
		}
	}
	else if(gSynPWM.Flag == 2)
	{
		gSynPWM.FcApply -= 100;
		if(gSynPWM.FcApply < m_Fc)
		{
			gSynPWM.Flag = 0;
		}
	}
	else
	{
		gSynPWM.FcApply = m_Fc;
	}

	if(gSynPWM.Flag != 0)
	{
		AsynPWMAngleCal(gSynPWM.FcApply);
		return;
	}
    m_LData = (Ulong)PWM_CLOCK_HALF * 1000000L;
	m_HalfTc = m_LData/m_Long;

	DINT;
	if(gMainCmd.FreqSyn >= 0)
	{
		// 步进量和补偿量来自同一角度表，补偿量使用右移后的精度。
		gPhase.StepPhase = gSynStepAngleTable[gSynPWM.Index];
		gPhase.CompPhase = (gSynStepAngleTable[gSynPWM.Index]>>15);// + COM_PHASE_DEADTIME;
	}
	else
	{
		gPhase.StepPhase = -gSynStepAngleTable[gSynPWM.Index];
		gPhase.CompPhase = -(gSynStepAngleTable[gSynPWM.Index]>>15);// - COM_PHASE_DEADTIME;
	}

	gPWM.gPWMPrd = m_HalfTc;
	EINT;
}

/*************************************************************
	随机PWM处理，使载波周期和输出相位生效

随机PWN启用的条件是：
   异步调制 + 载频1k-6k之间 + Vf控制 + 手动选择启用；
*************************************************************/
// 处理软 PWM 的载波变化。
void SoftPWMProcess(void)
{
	if(0 == EPwm1Regs.TBSTS.bit.CTRDIR)
	{
		gPWM.gPWMPrdApply = gPWM.gPWMPrd;  ///只允许过零点更新(两次发波时有点问题)
	}	        		
   	gPhase.StepPhaseApply = gPhase.StepPhase;	
}


/************************************************************
	计算输出电压的相位角：VF情况下直接累加
	gMainCmd.FreqSet: 为功能传递的设定频率(标幺值表示);
************************************************************/
// 累计角度并生成输出相位。
void CalOutputPhase(void)
{ 
    // m_Long  载波或相位换算的宽中间量。
    s32    m_Long;
    
	//if(DC_CONTROL == gCtrMotorType) 	//直流制动
	//{
	    // 电压幅度在2ms计算,异步机无需考虑电压相位;
	    // 同步机暂时按M轴方向发电压,电压角度增量为0;
	    // gPhase.OutPhase 不更新
		//return;
	//}    
    if(gCtrMotorType == SYNC_SVC)  // SVC执行时间最长，减小判断过程，缩小中断周期
    {                              //相位计算在速度和转子位置观测之后
		return;
    }
	else if(gCtrMotorType == SYNC_FVC)
	{
	    //计算设定频率每载波周期的变化步长	开闭环矢量都需要计算
		m_Long = ((long)gMainCmd.FreqSet * (long)gBasePar.FullFreq01)/gBasePar.FcSetApply;
		//gMainCmd.FreqSetStep = m_Long/10000;		//Q16	//(2^32*Fset*Full)/(Fc*100*100*2^15*2)
		///gMainCmd.FreqSetStep = (((llong)m_Long<<8)*gBasePar.FcCoff)/10000;
		gMainCmd.FreqSetStep = (((llong)m_Long<<8)*gMainCmd.StepCoeff)/10000;
		gAsr.PosSet += gMainCmd.FreqSetStep;
	}	
	
    // 同步机获取转子位置，进行转子磁场定向
	if(0 == gPGData.PGMode)                         // 增量式 uvw, Abz
	{
	    gIPMPos.ZIntFlag = 1;                // 进入ABZ编码器位置采样置位
	    QEPGetRealPos();
	    gIPMPos.ZIntFlag = 0;                      
	}
	else if(gPGData.PGType == PG_TYPE_RESOLVER)             // 非增量式, 旋变
	{
        ReadRTPos();
        gPGData.RefPos   = gRotorTrans.AddPos + ((s32)gRotorTrans.PosComp<<8);  /*Q24格式 考虑了补偿角*/                           
	    gIPMPos.RotorPos = gRotorTrans.RTPos + gIPMPos.RotorZero + gRotorTrans.PosComp;
	}

    if(STATUS_GET_PAR == gMainStatus.RunStep) 
    {
        if(TUNE_STEP_NOW == PM_EST_BEMF)          
        {
            ///gPhase.IMPhaseApply += (long)(gPhase.StepPhaseApply * gBasePar.FcCoff);
			gPhase.IMPhaseApply += (long)(gPhase.StepPhaseApply * gMainCmd.StepCoeff);
			gPhase.IMPhase = (s16)(gPhase.IMPhaseApply >> 16);
        }
        else if(TUNE_STEP_NOW == PM_EST_WITH_LOAD) 
        {
            gPhase.IMPhase  = (int)gIPMPos.RotorPos;
			gPhase.IMPhaseApply = ((s32)gPhase.IMPhase << 16);
        }
		gPhase.OutVoltPhaseCom = 0;
		gPhase.IMPhaseBak = gPhase.IMPhase;
		return;
    }
    
    if(gCtrMotorType == SYNC_FVC)			//同步机FVC输出相位计算
	{
        gPhase.IMPhase  = (int)gIPMPos.RotorPos;	// 正常运行
		gPhase.IMPhaseApply = ((s32)gPhase.IMPhase << 16);
    }     
    else
    {
        ///gPhase.IMPhaseApply += (gPhase.StepPhaseApply * gBasePar.FcCoff);  ///Q32
		gPhase.IMPhaseApply += (gPhase.StepPhaseApply * gMainCmd.StepCoeff);  ///Q32
		gPhase.IMPhase = (s16)(gPhase.IMPhaseApply >> 16);  ///Q16 ///磁场角度(M轴与Alfa轴之间的夹角)由步长角累加获得
    }
	gPhase.OutVoltPhaseCom = gPhase.IMPhase - gPhase.IMPhaseBak;
	gPhase.IMPhaseBak = gPhase.IMPhase;
}

/*************************************************************
	电流死区补偿极性判断
*************************************************************/
// 由三相相位求各自死区补偿。
void CalDeadBandComp(void)
{
	// phase  单相补偿使用的相角。
	// m_Com  取自 gDeadBand.Comp。
	int   phase,m_Com;
	//int	  DetaPhase;

	if(gMainCmd.FreqReal <= 40000)	    // 400.00Hz
	{
		m_Com = gDeadBand.Comp;
	}
	else 
	{
		m_Com = 0;//高频率时，死区补偿取消，否则会出现错误
	}
   
	if((gMotorInfo.MotorType == MOTOR_TYPE_PM) && (gDeadBand.InvCurFilter < 512))
	{
	    m_Com = ((long)m_Com * gDeadBand.InvCurFilter)>>9;
	}
    
	if((gMainCmd.Command.bit.StartDC == 1) || (gMainCmd.Command.bit.StopDC == 1))
	{
        m_Com = 0;
	}
    
    gIAmpTheta.ThetaFilter = gIAmpTheta.Theta;/*死区补偿为AD中补偿，MD320 0.5MS补偿取消，角度滤波取消 2011.5.7 L1082 */

    /****************************************************
	gPhase.IMPhase: M轴与Alafa轴之间的角度;
	gIAmpTheta.ThetaFilter: 合成电流相对M轴的夹角;
	gPhase.CompPhase: 步长角
	****************************************************/
	phase = gPhase.IMPhase + gIAmpTheta.ThetaFilter + gPhase.CompPhase + 16384;

    // 三相共用补偿幅值，各自按移相后的角度确定补偿方向和大小。
    gDeadBand.CompU = CompOnePhase(phase,m_Com);

    phase -= 21845;  //120度    
    gDeadBand.CompV = CompOnePhase(phase,m_Com);

    phase -= 21845;
    gDeadBand.CompW = CompOnePhase(phase,m_Com);

}
/*************************************************************
	判断某一相的死区补偿大小,+-3度范围内减小死区补偿的大小，
	这样的线性补偿可以有效避免高载波频率的震荡。	
*************************************************************/
#define C_LINE_DEAD_TIME_COMP         //是否使用电流过零点线性死区补偿
// 按单相角度决定补偿方向和幅度。
// @param phase 单相补偿使用的相角。
// @param Comp 补偿幅值。
// @return 带方向的单相死区补偿量。
int CompOnePhase(int phase, Uint Comp)
{
	// m_Comp  计算中间值，按 (int)Comp 求得。
	// m_Phase  取自 phase。
	int  m_Comp,m_Phase;
#ifdef 	C_LINE_DEAD_TIME_COMP
	// m_AbsPhase  计算中间值，按 abs(m_Phase) 求得。
	// m_LimitPhase  计算中间值，按 512*4 求得。
	// m_Shift  计算中间值，按 (9+2) 求得。
	Uint m_AbsPhase,m_LimitPhase,m_Shift;
#endif

	m_Comp = (int)Comp;
	m_Phase = phase;

#ifdef 	C_LINE_DEAD_TIME_COMP
    if(gMainCmd.Command.bit.ControlMode == IDC_FVC_CTL)
    {
        m_LimitPhase = 512*4;
        m_Shift = (9+2);
    }//闭环矢量，相位过零点，死区补偿线性变化的范围变宽，避免电压突变
    else
    {
        m_LimitPhase = 512;  ///2.8度
        m_Shift = 9;
    }
	m_AbsPhase = abs(m_Phase);
	if(m_AbsPhase < m_LimitPhase)  ///0度附近的线性补偿
	{
		m_Comp = ((Ulong)Comp * (Ulong)m_AbsPhase)>>m_Shift;
	}
	else  ///180度附近的线性补偿
	{
		m_AbsPhase = abs((int)(32767 - (Uint)m_Phase));
		if(m_AbsPhase < m_LimitPhase)
		{
			m_Comp = ((Ulong)Comp * (Ulong)m_AbsPhase)>>m_Shift;
		}
	}
#endif

	if(m_Phase > 0)			
    {
        m_Comp = -m_Comp;               /*电流为负的时候死区补偿为负电压*/
	}

	return (m_Comp);
}


