// 公共运行分支包括对地检测、制动和硬件故障处理。
// 对地检测临时借用辨识采样回调，退出时需恢复常规入口。
/****************************************************************
文件功能：包含驱动部分与控制方式无关的独立模块
文件版本：
更新日期：

****************************************************************/
#include "MotorPublicCalInclude.h"
/************************************************************/
/********************全局变量定义****************************/
DC_BRAKE_STRUCT			gDCBrake;	//直流制动用变量
BRAKE_CONTROL_STRUCT	gBrake;		//制动电阻控制用变量
// gShortGnd  对地检测的步骤和采样结果。
SHORT_GND_STRUCT		gShortGnd;
JUDGE_POWER_LOW			gLowPower;	    //上电缓冲判断使用数据结构
// gPMPosEst  永磁电机转子位置估计状态。
PM_POS_EST_STRUCT       gPMPosEst;
void GetPMPosEst(void);
void GetEMFUamp(void);
void GetPMPosSpeedObst(void);
// gPowerOnFlag  上电状态标志。
int gPowerOnFlag;
extern void ADCEndIsrTuneR1(void);
/************************************************************
	上电对地短路判断
************************************************************/
// 推进对地检测并切换采样回调。
void RunCaseShortGnd(void)
{
	switch(gMainStatus.SubStep)
	{
		case 1:
		    // 检测阶段借用电阻辨识的 ADC 处理函数，后续 ResetADCEndIsr 与此处配对。
		    SetADCEndIsr(ADCEndIsrTuneR1);                      // 借用定子电阻辨识的中断程序，只采样电压和电流，不发波
            //gMainStatus.PrgStatus.bit.PWMDisable = 1;
			gShortGnd.Comper = SHORT_GND_PERIOD;
			gShortGnd.ocFlag = 0;
			gShortGnd.BaseUDC = gUDC.uDC;
			gShortGnd.ShortCur = 0;

			EALLOW;
			EPwm1Regs.TBPRD = SHORT_GND_PERIOD;
			EPwm1Regs.CMPA.half.CMPA = SHORT_GND_PERIOD;
			//EPwm1Regs.CMPB  = EPwm1Regs.TBPRD - gADC.DelayApply;
			EPwm2Regs.TBPRD = SHORT_GND_PERIOD;
			EPwm3Regs.TBPRD = SHORT_GND_PERIOD;


			EPwm1Regs.AQCSFRC.all = 0x08;
			//EPwm1Regs.AQCSFRC.bit.CSFB = 1;	//强制关闭某些桥臂
			EPwm2Regs.AQCSFRC.all = 0x0A;
			//EPwm2Regs.AQCSFRC.bit.CSFA = 2;
			//EPwm2Regs.AQCSFRC.bit.CSFB = 2;
			EPwm3Regs.AQCSFRC.all = 0x0A;
			//EPwm3Regs.AQCSFRC.bit.CSFA = 2;
			//EPwm3Regs.AQCSFRC.bit.CSFB = 2;
			EPwm1Regs.DBCTL.all = 0;
			EPwm2Regs.DBCTL.all = 0;
			EPwm3Regs.DBCTL.all = 0;
			//EPwm1Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;
			//EPwm2Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;
			//EPwm3Regs.DBCTL.bit.OUT_MODE = DB_DISABLE;
			EDIS;

			gMainStatus.SubStep = 2;
			break;

		case 2:
			gMainStatus.SubStep = 3;
			EnableDrive();
			break;

		case 3:
			if((gShortGnd.ocFlag != 0) || 
			  (abs(gShortGnd.ShortCur) > (30 * 32)) ||	//410*2 为峰值电流，与变频器额定电流10%比较
			  (gUDC.uDC > gShortGnd.BaseUDC + 650))	//母线电压上升65V
			{							
				//上电对地短路处理
				DisableDrive();
				ResetADCEndIsr(); 
				gError.ErrorCode.all |= ERROR_SHORT_EARTH;
                if(abs(gShortGnd.ShortCur) > (30 * 32)) gError.ErrorInfo[2].bit.Fault4 =3; //软件过流 
                if(gUDC.uDC > gShortGnd.BaseUDC + 650) gError.ErrorInfo[2].bit.Fault4 = 4; //软件过压   
                if(1 == gShortGnd.ocFlag) gError.ErrorInfo[2].bit.Fault4 = 1; //硬件过流,硬件优先级高
                if(2 == gShortGnd.ocFlag) gError.ErrorInfo[2].bit.Fault4 = 2; //硬件过压
                gLineCur.ErrorShow = (Uint)(gIUVWQ24.U>>12);
				gMainStatus.SubStep = 4;
				break;
			}
			
			if(gShortGnd.Comper <= SHORT_GND_CMPR_INC * 5)  // 1us对应计数器值
			{
				DisableDrive();
				gMainStatus.SubStep = 4;
			}
			else
			{
				gShortGnd.Comper -= SHORT_GND_CMPR_INC;
				EALLOW;
				EPwm1Regs.CMPA.half.CMPA = gShortGnd.Comper;
				EDIS;
			}
			break;

		case 4:
			DisableDrive();
			ResetADCEndIsr(); 
			EALLOW;
			EPwm1Regs.DBCTL.all = 0x0007;
			EPwm2Regs.DBCTL.all = 0x0007;
			EPwm3Regs.DBCTL.all = 0x0007;
			//EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
			//EPwm2Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
			//EPwm3Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
			EPwm1Regs.AQCSFRC.all = 0x0;
			EPwm2Regs.AQCSFRC.all = 0x0;
			EPwm3Regs.AQCSFRC.all = 0x0;
			//EPwm1Regs.AQCSFRC.bit.CSFB = 0;
			//EPwm2Regs.AQCSFRC.bit.CSFA = 0;
			//EPwm2Regs.AQCSFRC.bit.CSFB = 0;
			//EPwm3Regs.AQCSFRC.bit.CSFA = 0;
			//EPwm3Regs.AQCSFRC.bit.CSFB = 0;
			EDIS;
			gMainStatus.StatusWord.bit.ShortGndOver = 1;
			gMainStatus.RunStep = STATUS_STOP;
            //gMainStatus.PrgStatus.bit.PWMDisable = 0;
			gMainStatus.SubStep = 0;
			if(gMainStatus.ErrFlag.bit.OvCurFlag == 1)
			{
				gMainStatus.ErrFlag.bit.OvCurFlag = 0;
				EALLOW;
				EPwm1Regs.TZCLR.bit.INT = 1;
				EDIS;
			}
			break;

		default:
			break;
	}	
}

/************************************************************
	变频器的上电处理过程：判断母线电压稳定，屏蔽上电缓冲电阻
判断依据：1）母线电压大于欠压点 
       && 2）母线电压没有再增加 
       && 3）持续200ms
		  4）判断母线电压稳定后再延时200ms，进入停机状态。
************************************************************/
// 处理低电压供电状态。
void RunCaseLowPower(void)
{
	// uDCLowLimt  计算中间值，按 gInvInfo.InvLowUDC + 200 求得。
	Uint uDCLowLimt;
    // AftConRelay_Delay  取自 130。
    Uint AftConRelay_Delay;
	// m_Return  计算中间值，按 IPMPosAdjustStop() 求得。
	s16 m_Return;
    // m_DataBak  判断条件为 m_DataBak == 0。
    static u16 m_DataBak = 0;
    
    ResetADCEndIsr();

	if((m_DataBak == 0)&&(gPGData.PGType == PG_TYPE_SPECIAL_UVW))    // 在继电器没有吸合之前记录省线式编码器位置
	{
	    gUVWPG.UVWExtData = (EXT_UVW_PG_U()<<2) + (EXT_UVW_PG_V()<<1) + EXT_UVW_PG_W();
		m_DataBak = 1;
    }	
	uDCLowLimt = gInvInfo.InvLowUDC + 200;
	if(INV_VOLTAGE_220V == gInvInfo.InvVoltageType)
	{
		uDCLowLimt = gInvInfo.InvLowUDC + 160;
	}

    if(gInvInfo.InvTypeApply > 18)
    {
        AftConRelay_Delay = 130;    //机型大于等于37kW,延时60ms作为吸合的机械缓冲时间
    }
    else
    {
        AftConRelay_Delay = 115;    //机型小于37kW,延时30ms作为吸合的机械缓冲时间            
    }
	switch(gMainStatus.SubStep)
	{
		case 2://判断母线电压大于欠压点&&电压没再增加&&持续200ms
			if((gUDC.uDCFilter > uDCLowLimt) && 
			   (gUDC.uDCFilter <= gLowPower.UDCOld))
			{
				if((gLowPower.WaiteTime++) >= 100)
				{
					gExcursionInfo.EnableCount = 199;
					gMainStatus.SubStep ++;	
					gLowPower.WaiteTime = 0;			
					gPowerOnFlag = 2;//SPI595使能发送标志
				}
			}
			else
			{
				gLowPower.WaiteTime = 0;
				gLowPower.UDCOld = gUDC.uDCFilter;
			}

			break;

		case 3:	//200ms延时
            IPMCheckInitPos();                             // 记录上次掉电时的初始位置
            m_Return = IPMPosAdjustStop();                   // 通过UVW或者CD信号校正角度
           
			if((m_Return == 1)&&((gLowPower.WaiteTime++) >= 100) && 
			   (gExcursionInfo.EnableCount >= 200))
			{
			    if(gLowPower.WaiteTime >= AftConRelay_Delay) 
				{			    
    				gMainStatus.RunStep = STATUS_STOP;
	    			gMainStatus.SubStep = 1;
                    gMainStatus.StatusWord.bit.LowUDC = 1;
			    	gMainStatus.StatusWord.bit.RunEnable = 1;
        		    if((gError.ErrorCode.all & ERROR_UNDER_UDC) == ERROR_UNDER_UDC)
                    {
                        gError.ErrorCode.all = 0;                   //欠压后需要清除故障?
		                if(gMainStatus.ErrFlag.bit.OvCurFlag == 1)  //修改欠压后无法进入过流中断的错误
		                {
			                gMainStatus.ErrFlag.bit.OvCurFlag = 0;
			                EALLOW;
			                EPwm2Regs.TZCLR.bit.OST = 1;
    			            EPwm3Regs.TZCLR.bit.OST = 1;
	    		            EPwm1Regs.TZCLR.bit.OST = 1;
		    	            EPwm1Regs.TZCLR.bit.INT = 1;
			                EDIS;
		                }     
        		    }
				    gBuffResCnt += 30000;
				    gPhase.IMPhase = GetTime() << 12;	//上电后随机选择初始相位
			    }
				ConnectRelay();				
//				gBuffResCnt += 30000;
//				gPhase.IMPhase = GetTime() << 12;	//上电后随机选择初始相位
			}
			break;

		default:
			DisConnectRelay();	
			ResetADCEndIsr();
            gError.ErrorCode.all |= ERROR_UNDER_UDC;				//出错标志
        	gMainStatus.StatusWord.bit.LowUDC = 0;
			gMainStatus.StatusWord.bit.StartStop = 0;
			gLowPower.WaiteTime = 0;
			gLowPower.UDCOld = gUDC.uDCFilter;
			gMainStatus.SubStep = 2;
			break;
	}
}

/************************************************************
	判断UVW三相是否处于逐波限流状态，并且设置标志
************************************************************/
// 准备逐周期限流所需的控制量。
void CBCLimitCurPrepare(void)
{
	EALLOW;
    if((INV_VOLTAGE_690V == gInvInfo.InvVoltageType)||(INV_VOLTAGE_1140V == gInvInfo.InvVoltageType)) 
    {
        if((EPwm1Regs.TZFLG.bit.CBC == 1) || (EPwm2Regs.TZFLG.bit.CBC == 1) || (EPwm3Regs.TZFLG.bit.CBC == 1))
        {
            EPwm1Regs.TZCLR.bit.CBC = 1;
            EPwm2Regs.TZCLR.bit.CBC = 1;
            EPwm3Regs.TZCLR.bit.CBC = 1;

            gCBCProtect.CbcTimes++;
            gCBCProtect.CbcFlag = 1;
        }    
    }
    else
    {
    	if(EPwm1Regs.TZFLG.bit.CBC == 1) 		//表示U相处于逐波限流状态
    	{
    		EPwm1Regs.TZCLR.bit.CBC = 1;
    		gCBCProtect.Flag.bit.CBC_U = 1;
    	}
    	
    	if(EPwm2Regs.TZFLG.bit.CBC == 1) 		//表示V相处于逐波限流状态
    	{
    		EPwm2Regs.TZCLR.bit.CBC = 1;
    		gCBCProtect.Flag.bit.CBC_V = 1;
    	}

    	if(EPwm3Regs.TZFLG.bit.CBC == 1) 		//表示W相处于逐波限流状态
    	{
    		EPwm3Regs.TZCLR.bit.CBC = 1;
    		gCBCProtect.Flag.bit.CBC_W = 1;
    	} 
    }
	EDIS;
}

/*************************************************************
    过流点的电流计算
*************************************************************/
// 获取过流时的电流信息。
// @return ((u16)Int_Iu)。
Uint OcCurrentInfo(void)
{
    // Int_Iu  计算中间值，按 (int)(gIUVWQ24.U >> 12) 求得。
    // Int_Iv  计算中间值，按 (int)(gIUVWQ24.V >> 12) 求得。
    // Int_Iw  计算中间值，按 (int)(gIUVWQ24.W >> 12) 求得。
    int   Int_Iu,Int_Iv,Int_Iw;

    GetCurrentInfo();   

    Int_Iu = (int)(gIUVWQ24.U >> 12);
    Int_Iv = (int)(gIUVWQ24.V >> 12);
    Int_Iw = (int)(gIUVWQ24.W >> 12);

    Int_Iu = (Int_Iu>0)?Int_Iu:(-Int_Iu);
    Int_Iv = (Int_Iv>0)?Int_Iv:(-Int_Iv);
    Int_Iw = (Int_Iw>0)?Int_Iw:(-Int_Iw);

    Int_Iu = (Int_Iu>Int_Iv)?Int_Iu:Int_Iv;
    Int_Iu = (Int_Iu>Int_Iw)?Int_Iu:Int_Iw;   

	Int_Iu = (int)((long)Int_Iu*2896L >> 12);  ///1/sqrt(2),20200326	
		
	return ((u16)Int_Iu);
}
/*************************************************************
	选择三相电流中的最大值
*************************************************************/
// 比较各相电流幅值。
// @return 参与比较的最大电流值。
Uint MaxUVWCurrent(void)
{
    // m_Max  计算中间值，按 OcCurrentInfo() 求得。
    Uint m_Max;

#if 1
	m_Max = OcCurrentInfo();
#else
	// m_IU_Immed  计算中间值，按 OcCurrentInfo() 求得。
	// m_IU_Prd  计算中间值，按 OcCurrentInfo() 求得。
	// m_IU_Zero  计算中间值，按 OcCurrentInfo() 求得。
	Uint m_IU_Immed,m_IU_Prd,m_IU_Zero;

	m_IU_Immed = OcCurrentInfo();
	m_IU_Prd = OcCurrentInfo();   
	m_IU_Zero = OcCurrentInfo();

	m_Max = (m_IU_Immed >= m_IU_Prd)?m_IU_Immed:m_IU_Prd;	 
	m_Max = (m_Max >= m_IU_Zero)?m_Max:m_IU_Zero;
#endif

	return m_Max;
}
/*************************************************************
                       硬件中断处理程序
原理:
	该硬件中断由TZ1信号触发
包含信息:
	TZ1中断里面包含硬件过流HOC和模块损坏FO1两故障
故障判断原理:
	1)硬件过流后HOC电平会被拉低，否则为高
	在TZ1中断里面检测GPIO41电平判断当前是否为硬件过流Err02，否则为模块故障Err01
*************************************************************/
// 由 EPWM1 跳闸中断直接调用，排查时还需查看保护任务记录的故障位。
// 响应硬件跳闸并记录故障。
void HardWareErrorDeal()
{
    // counter  计算中间值，按 0, sum = 0, i 求得。
    // sum  计算中间值，按 0, i 求得。
    // i  循环索引。
    int counter = 0, sum = 0, i;


	for(i = 1; i < 11; i++) // HOC电平信号需要中断后立刻读取,连续读取10次
	{
		sum += GpioDataRegs.GPBDAT.bit.GPIO41;
	}

		
    TurnOffBrake();    
	
    gMainStatus.ErrFlag.bit.OvCurFlag = 1;		//发生了过流中断的标志   
    gMainCmd.FreqToFunc = gMainCmd.FreqSyn;
 
    //软件立即触发AD采样，争取获得最准确的数据
    EALLOW;
    PieCtrlRegs.PIEIER1.bit.INTx1 = 0;           //  ADC1INT
	ADC_RESET_SEQUENCE;		    //复位AD的计数器
	ADC_CLEAR_INT_FLAG;			//首先清除中断标志位
	ADC_START_CONVERSION;		//软件启动AD
	EDIS;  
    
    while(ADC_END_CONVERSIN == 0)   // 等待AD转换完成
    {
        counter ++;
        if(counter > 50)
        {
            break;
        }
	}

    EALLOW;
    ADC_CLEAR_INT_FLAG;         // 清除AD中断
    ADC_RESET_SEQUENCE;
    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;           //  ADC1INT    
    EDIS;  
    

	gLineCur.ErrorShow = MaxUVWCurrent();	//将故障时电流传给功能
	
    //判断为过流故障       
    if(gMainStatus.RunStep == STATUS_SHORT_GND)
	{
		gShortGnd.ocFlag = 1;						//上电对地短路
	}
	else 
	{
	    if(gMainStatus.RunStep == STATUS_LOW_POWER)
	    {
            ;//所有功率等级欠压状态下不报故障
        }
	    else 
	    {     
    		if(sum < 10)  //只要GPIO检测到电流信号Hoc为低时认为是硬件过流，否则为模块故障
		    {          
		        gError.ErrorCode.all |= ERROR_OVER_CUR ;       
		        gError.ErrorInfo[0].bit.Fault1 = 1;          
		        return;                
		    } 
			else
			{
				gError.ErrorCode.all |= ERROR_INVERTER_UNIT ;		
				gError.ErrorInfo[0].bit.Fault1 = 1;
			}
        }
	}
}

/*************************************************************
	过压中断处理程序（不可屏蔽中断，上升沿触发）
*************************************************************/
// 处理硬件母线过压事件。
void HardWareOverUDCDeal(void)					
{
	DisableDrive();								//封锁输出
	if(gMainStatus.RunStep == STATUS_SHORT_GND)
	{
		gShortGnd.ocFlag = 2;					//上电对地短路检测阶段的标志
	}
	else if(gUDC.uDC > 1000)//防止上电不同步导致误报过压
	{
		gError.ErrorCode.all |= ERROR_OVER_UDC;		//过压处理

        gError.ErrorInfo[0].bit.Fault2 = 1;
	}
    
    EALLOW;
	EPwm1Regs.TZCLR.bit.OST = 1;
	EPwm2Regs.TZCLR.bit.OST = 1;
	EPwm3Regs.TZCLR.bit.OST = 1;
	EDIS;

}

/************************************************************
直流制动程序：在载波周期中，通过PI调节器计算直流制动下的输出电?
直流制动的时候，只有一相开关管动作
************************************************************/
// 推进直流制动状态。
void RunCaseDcBrake(void)		
{
	// m_BrakeCur  计算中间值，按 gComPar.StartDCBrakeCur * m_Udata 求得。
	int m_BrakeCur;
	// m_Udata  计算中间值，按 (41UL * (Ulong)gMotorInfo.CurrentGet)/gMotorInfo.Current  求得。
	// m_MaxCur  计算中间值，按 ((Ulong)gInvInfo.InvCurrent * 3277)>>12 求得。
	Uint m_Udata,m_MaxCur;

    m_MaxCur = ((Ulong)gInvInfo.InvCurrent * 3277)>>12;     //80%变频器额定电流

    m_Udata = (41UL * (Ulong)gMotorInfo.CurrentGet)/gMotorInfo.Current ;
    if( gMotorInfo.Current > m_MaxCur )  //电机额定电流大于变频器额定电流时，以变频器额定电流为准
    {
        m_Udata = (((long)m_MaxCur) * (long)m_Udata) / gMotorInfo.Current;
    }
	if(gMainCmd.Command.bit.StartDC == 1)
	{		
		m_BrakeCur = gComPar.StartDCBrakeCur * m_Udata;			//4096/100 ~= 41
	}
	else if(gMainCmd.Command.bit.StopDC == 1)
	{
		m_BrakeCur = gComPar.StopDCBrakeCur * m_Udata;			//4096/100 ~= 41
	}
	
	gDCBrake.Time++;
	if(gDCBrake.Time < 2)		//直流制动的前几拍，按照定子电阻和电流计算电压
	{
		gOutVolt.Volt = ((Ulong)m_BrakeCur * (Ulong)gMotorExtPer.R1)>>16;
		gDCBrake.PID.Total = ((long)gOutVolt.Volt<<16);
	}
	else						//通过PI调节器控制直流制动电流
	{
		gDCBrake.Time = 10;
		gDCBrake.PID.Deta = m_BrakeCur - (int)gLineCur.CurPer;
        gDCBrake.PID.KP   = 1600/16;
		//gDCBrake.PID.KP   = 1600;
		gDCBrake.PID.KI   = 300;
        if(16 < gInvInfo.InvTypeApply)  //大功率直流制动时KI减小一半，防止电流振荡。
        {
            gDCBrake.PID.KI = 150;
        }
        gDCBrake.PID.QP = 0;
        gDCBrake.PID.QI = 0;
		gDCBrake.PID.KD   = 0;
		gDCBrake.PID.Max  = 4096;
		gDCBrake.PID.Min  = 0;
		PID((PID_STRUCT *)&gDCBrake.PID);
		gOutVolt.Volt = gDCBrake.PID.Out>>16;		
	}
	gOutVolt.VoltApply = gOutVolt.Volt;  	
                                        //直流制动情况下，不修改输出电压相位角, 电压相位不更新
}

/************************************************************
	制动电阻控制
************************************************************/
// 根据母线电压控制制动电阻。
void BrakeResControl(void)
{
    if(( gBrake.ErrCode != 0)||( gError.ErrorCode.all != 0))//故障状态不再开启制动管
    { 
        TurnOffBrake();				//制动电阻短路试探完成但没有识别故障时不开启 60	
        gBrake.Ontimetotal = 0;
		//gBrake.DelayClose  = 0;
    }   
    else
    {
        if (gMainCmd.Command.bit.Start == 0)
        {
            if (MOTOR_TYPE_PM != gMotorInfo.MotorType)
            {
                TurnOffBrake();	
                gBrake.Ontimetotal = 0;
                return;
            }
            else     //同步机延迟10S关断
            {
                if (gBrake.DelayClose > 5000)   
                {
                    TurnOffBrake();	
                    gBrake.DelayClose = 6000;
                    gBrake.Ontimetotal = 0;
                    return;
                }
            }
        }
        if(gComPar.BrakeCoff == 100)
        {
            gBrake.OnCnt = 65535;
            gBrake.OffCnt = 0;
        }
        else if(gComPar.BrakeCoff == 0)
        {
            gBrake.OnCnt = 0;
            gBrake.OffCnt = 65535;
        }
        else if(gComPar.BrakeCoff <= 50)
        {
            gBrake.OnCnt = 1;
            gBrake.OffCnt = (100 - gComPar.BrakeCoff) / gComPar.BrakeCoff;  // 这样虽然不精确，但是简单
        }
        else    // 50-100
        {
            gBrake.OnCnt = (gComPar.BrakeCoff) / (100 - gComPar.BrakeCoff);
            gBrake.OffCnt = 1;
        }
        
    // 
    	if(gBrake.OnCnt == 0)
    	{
    		TurnOffBrake();
            gBrake.Ontimetotal = 0;
    		return;
    	}

        
    // 判断本次是应该开通还是关断
    	if(gUDC.uDC < (gBrake.VoltageLim + 90))	
    	{
    		gBrake.Flag &= 0x0FFFC;		//清除0、1bit
    		gBrake.Cnt = 0;
    	}
    	else if((gBrake.Flag & 0x01) == 0)      //开通第一拍，置0、1bit
    	{
    		if(gUDC.uDC > (gBrake.VoltageLim + 110))	
    		{
    			gBrake.Flag |= 0x03;		
    			gBrake.Cnt = 0;
    		}
    	}
    	else        // on or off
    	{
    		gBrake.Cnt++;
    		if((gBrake.Flag & 0x02) == 0)       // off
    		{
    			if(gBrake.Cnt > gBrake.OffCnt)
    			{
    				gBrake.Flag |= 0x02;
    				gBrake.Cnt = 0;
    			}
    		}
    		else        // bit1 != 0, switch on
    		{
    			if(gBrake.Cnt > gBrake.OnCnt)
    			{
    				gBrake.Flag &= 0x0FFFD;
    				gBrake.Cnt = 0;
    			}
    		}
    	}

    // 开始执行制动电阻的导通和关断
    	if((gBrake.Flag & 0x02) == 0x02)        // bit1
    	{
    		TurnOnBrake();				//...开通                		
    	}
    	else
    	{
    		TurnOffBrake();				//...关断		
    		gBrake.Ontimetotal = 0;
    	}
    }
}

// 当前实现为空，保留接口供调用方使用。
void RunCaseSpeedCheck()
{
	//GetPMPosEst();
	//GetEMFUamp();
}

// 估算永磁转子位置。
void GetPMPosEst(void)
{
    // m_temp  用于更新 gPMPosEst.Ubeta。
    long m_temp;
    // m_flag  计算中间值，按 1,m_Cnt = 0 求得。
    // m_Cnt  判断条件为 m_Cnt < 2000。
    static int m_flag = 1,m_Cnt = 0;
	// m_UsrCmpTotal  计算中间值，按 0,m_UstCmpTotal = 0 求得。
	// m_UstCmpTotal  比较量累计值。
	static s32 m_UsrCmpTotal = 0,m_UstCmpTotal = 0;

    //gPMPosEst.Usr = -(int)(ADC_AI1 - 31230L - m_UsrCmp);  //单板测试的数值,30970
    //gPMPosEst.Ust = (int)(ADC_AI2 - 31230L - m_UstCmp);  //30950

	if(m_Cnt < 2000)
	{
	    gPMPosEst.Usr = -(int)(ADC_AI1 - 32768L);  //单板测试的数值,31230
        gPMPosEst.Ust = (int)(ADC_AI2 - 32768L);  //30950
	    m_UsrCmpTotal += gPMPosEst.Usr;
        m_UstCmpTotal += gPMPosEst.Ust;
		m_Cnt ++;
	}
	else
	{
	    gPMPosEst.Usr = -(int)(ADC_AI1 - 32768L + (s16)(m_UsrCmpTotal / 2000L));  //单板测试的数值,30970
        gPMPosEst.Ust = (int)(ADC_AI2 - 32768L - (s16)(m_UstCmpTotal / 2000L));  //30950
        m_Cnt = 2000;
	}
 
    m_temp = ((long)gPMPosEst.Usr * 5461L)>>14;    //缩小3倍
    gPMPosEst.Usr = __IQsat(m_temp,32767,-32767);

    m_temp = ((long)gPMPosEst.Ust * 5461L)>>14;    //缩小3倍
    gPMPosEst.Ust = __IQsat(m_temp,32767,-32767);
 
    gPMPosEst.Urt = gPMPosEst.Ust - gPMPosEst.Usr;
 
    gPMPosEst.Ur = gPMPosEst.Urt - gPMPosEst.Usr;   //Ur、Us、Ut放大3倍
    gPMPosEst.Us = gPMPosEst.Ust + gPMPosEst.Usr;
    gPMPosEst.Ut = -(gPMPosEst.Ur + gPMPosEst.Us);

    gPMPosEst.Ualfa = gPMPosEst.Ur;                 //三相到两相坐标变换
    m_temp = (((long)gPMPosEst.Us - (long)gPMPosEst.Ut) * 18918L)>>15;  ///1/sqqrt(3)
    gPMPosEst.Ubeta = m_temp;

    if(1 == gPMPosEst.JudgeDirFlag)            //转子顺着RST相序方向旋转时,转子磁极位置(theta)
    {                                          //Ualfa=ksin(theta) , Ubeta=-kcos(theta)
        m_temp = atan((-gPMPosEst.Ubeta),gPMPosEst.Ualfa);
    }
    else                                       //转子逆着RST相序方向旋转
    {                                          //Ualfa=-ksin(theta) , Ubeta=kcos(theta)
        m_temp = atan(gPMPosEst.Ubeta,(-gPMPosEst.Ualfa));
    }

    /*************计算位置角两次进行一次判断start************/
    if(1 == m_flag)
    {
        gPMPosEst.RotorPosEstLast = gPMPosEst.RotorPosEst;
        m_flag = 0;
    }
    else
    {
        m_flag = 1;
    }
    /*************计算位置角两次进行一次判断end************/ 

    gPMPosEst.RotorPosEst = m_temp;	

    /*************判断转子旋转方向与RST相序是否一致start************/
    if(1 == m_flag)
    {
        m_temp = (long)gPMPosEst.RotorPosEst - gPMPosEst.RotorPosEstLast;
        
        if(m_temp > 182)        //182对应1度，即每两个载波周期结束后电机要旋转1度电角度才能判断成功
        {
            gPMPosEst.JudgeDirCnt ++;
        }
        else if(m_temp < -182)
        {
            gPMPosEst.JudgeDirCnt --;
        }

        if(gPMPosEst.JudgeDirCnt > 2)
        {
            gPMPosEst.JudgeDirFlag = 1;
            gPMPosEst.JudgeDirCnt = 3;
        }
        else if(gPMPosEst.JudgeDirCnt < -2)
        {
            gPMPosEst.JudgeDirFlag = 2;
            gPMPosEst.JudgeDirCnt = -3;
        }
    }
   /*************判断转子旋转方向与RST相序是否一致end************/
}

/***********************************************************************
    同步机被拖转时，计算反电动势幅值
************************************************************************/
// 计算反电势幅值。
void GetEMFUamp(void)
{
    // m_temp  参与 qsqrt 的参数计算。
    Ulong m_temp;
    // m_temp1  用于更新 gPmsmRotorPosEst.BmfEstValue。
    long m_temp1;

    m_temp = (long)gPMPosEst.Ualfa * (long)gPMPosEst.Ualfa
             + (long)gPMPosEst.Ubeta * (long)gPMPosEst.Ubeta;
    gPMPosEst.Uamp = qsqrt(m_temp);                        //反电动势幅值计算
    m_temp1 = ((long)gPMPosEst.Uamp * 1461L)>>15;    // 1461,是经过实验优化的值
    m_temp1 = (m_temp1<<12) / gMotorInfo.Votage;
    gPmsmRotorPosEst.BmfEstValue = m_temp1;
	gPmsmRotorPosEst.BmfEstValueLast = gPmsmRotorPosEst.BmfEstValue; 
    
	if((abs(gPmsmRotorPosEst.BmfEstValue) <= 100L)&&(gIPMInitPos.OkFlag==0))   // 反电动势小于阀值，所有初始化量为0
	{
	    gPMPosEst.RotorPosEst = 0;
	    gPmsmRotorPosEst.SpeedEstValueLast = 0;  
        gPmsmRotorPosEst.SpeedEstValueLpf = 0;
		gPmsmRotorPosEst.BmfEstValueLast = 0;
		gPmsmRotorPosEst.BmfEstValue = 0;
		gPmsmRotorPosEst.UdLast = 0;
		gPmsmRotorPosEst.UqLast = 0;
		gPmsmRotorPosEst.SvcRotorSpeed = 0;
		gIPMInitPos.Flag = 0;
	}
	else if(abs(gPmsmRotorPosEst.BmfEstValue) >100L)
	{
	    gPmsmRotorPosEst.SpeedEstValueLast = gRotorSpeed.SpeedFeedFilter >> 9;  ///Q15
	    gPmsmRotorPosEst.SpeedEstValueLpf = gRotorSpeed.SpeedFeedFilter >> 9;
	    gPmsmRotorPosEst.SvcRotorPos = (s32)gPMPosEst.RotorPosEst << 16;  ///Q32
		gPmsmRotorPosEst.SvcRotorSpeed = gRotorSpeed.SpeedFeedFilter >> 9;						
	    gPmsmRotorPosEst.UdLast = 0; 
	    if(0 > gRotorSpeed.SpeedApply)                         //反向旋转时电压前馈值应为负
	    {
			gPmsmRotorPosEst.UqLast = -gPmsmRotorPosEst.BmfEstValue; 
	    }
		else
		{
		    gPmsmRotorPosEst.UqLast = gPmsmRotorPosEst.BmfEstValue;
		}
		gIPMInitPos.Flag = 1;
		gIPMInitPos.OkFlag = 0;
	}
} 
