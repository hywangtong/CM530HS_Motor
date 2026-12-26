// 后台 A 读取参数，B 按运行状态分派，C、D 继续处理并回传结果。
// ADC 中断使用独立回调执行实时控制。
/****************************************************************
文件功能：和电机控制相关的程序文件，电机控制模块的主体部分
文件版本：
更新日期：

****************************************************************/
#include "MotorInclude.h"
#include "MotorDataExchange.h"
#include "SystemDefine.h"
#include "MotorDefine.h"
#include "MotorIPMSVC.h"

// // 内部函数声明
void RunCaseDeal05Ms(void);
void RunCaseDeal2Ms(void);
void RunCaseRun05Ms(void);
void RunCaseRun2Ms(void);
void RunCaseStop(void);
void SendDataPrepare(void);	
void PWMPeriodIsr(void);
void PWMZeroIsr(void);
extern s32 PmsmFwcAdjMethod(void);
extern s32 PmsmFwcMixMethod(void);
/************************************************************
    性能模块初始化程序：主循环前初始化性能部分的变量
(所有等于0的变量无需初始化)
************************************************************/
// 初始化电机对象、回调和首次反馈。
void InitForMotorApp(void)
{
	DisableDrive();
	TurnOffFan();
	ResetADCEndIsr();                                   //设置ADC结束中断的默认处理程序
	//ResetPGType();
    
// 公共变量初始化
	gMainStatus.RunStep = STATUS_LOW_POWER;	//主步骤
	gMainStatus.SubStep = 1;				//辅步骤
	gMainStatus.ParaCalTimes = 0;
    gPmIqSatEnable = 0;
	gError.LastErrorCode = gError.ErrorCode.all;
	//gMainStatus.StatusWord.all = 0;
	gCBCProtect.EnableFlag = 1;				//默认启动逐波限流功能
	gADC.ZeroCnt = 0;
	gADC.DelaySet = 100;
	gADC.DelayApply = 600;
	gFcCal.FcBak = 50;
	gBasePar.FcSetApply = 50;
	gBasePar.FcCoff = 1;	
	gBasePar.FcCoffBak = 2;	
	gUVCoff.UDivV = 4096;
    gPWM.gPWMPrd = C_INIT_PRD;
	gDeadBand.DeadBand = C_MAX_DB;	//初始化死区时间，3.2us

    gMainStatus.StatusWord.all = 0;
    
// 矢量相关变量初始化
    gRotorSpeed.TransRatio = 1000;                  // 测速传动比固定值
    gPGData.QEPIndex = QEP_SELECT_NONE; 
    gPGData.PGType = PG_TYPE_NULL;                  // 初始化为 null，
    gPWM.gZeroLengthPhase = ZERO_VECTOR_NONE; 
	gAsr.KPLowCoff = 10;                            // 初始化Kp系数

// 电机类型相关的初始化，默认是异步机电机
    gMotorInfo.MotorType = MOTOR_TYPE_IM;
    //gMotorInfo.LastMotorType = gMotorInfo.MotorType;
    gMotorInfo.LastMotorType = MOTOR_NONE;                // 保证进入主程序后能进行相关初始化
    
    //(*EQepRegs).QEINT.all = 0x0;  //取消QEP的I信号中断
    
    gPGData.PGMode = 0;
    gIPMInitPos.Flag = 0;

    gIPMInitPos.InitPWMTs = (50 * DSP_CLOCK);	  //50us
    gPWM.PWMModle = MODLE_CPWM;

    ParSend2Ms();
    ParSend05Ms();		
}

/************************************************************
主程序不等待循环：用于执行需要快速刷新的程序，要求程序非常简短
************************************************************/
// 当前实现为空，保留接口供调用方使用。
void Main0msMotor(void)
{

}

/************************************************************
任务:
1. 编码器测速、SVC速度计算；
2. 速度闭环控制；
3. 向下计算gMainCmd.FreqSetApply， 向上传递gMainCmd.FreqToFunc；

4. SVC 不进行编码器测速， FVC和VF会计算编码器速度；

************************************************************/
// 推进每个基础时隙的电机任务。
void Main05msMotor(void)
{
	// m_s32  计算中间值，按 gPmsmRotorPosEst.CurFreqSetReal / 100 求得。
	s32 m_s32;
	// m_NegTorqueLimit  反向转矩限值。
	s16 m_NegTorqueLimit;

	//GetFeedRotorSpeed();               //编码器测速，确保间隔均匀
    
    if(gFluxWeak.Mode == 0)  ///F3-30(1,0~2)
	{
	    if(gMainCmd.FreqSet > 0)
		{
		    gMainCmd.FreqSetApply = gMainCmd.FreqSet + PmsmFreqAdjMethod();
		}
		else if(gMainCmd.FreqSet < 0)
		{
		    gMainCmd.FreqSetApply = gMainCmd.FreqSet - PmsmFreqAdjMethod();
		}
	}
	else
	{
	    gMainCmd.FreqSetApply = gMainCmd.FreqSet;
	}
	
    if(SYNC_SVC == gCtrMotorType)
    {   
		/*if(gPmsmRotorPosEst.SpeedCheckEnable == 1)
		{
			if(STATUS_STOP == gMainStatus.RunStep)
			{
				CalPMSpeedEst();          // 反电动势测速
			}
			//else
			//{
#ifndef SYNC_SVC_TEST_CODE
			  //  gRotorSpeed.SpeedFeedFilter = (s32)gRotorSpeed.SpeedApply << 9;    // 用于反电动势测速初始化
#endif
			//}
#ifndef SYNC_SVC_TEST_CODE
		//gRotorSpeed.SpeedEncoder = gRotorSpeed.SpeedApply;    //  用于面板显示和转速跟踪
#endif
		}*/
		//else if(gRotorSpeed.SvcSpeed == 1)
		//{
		//    GetFeedRotorSpeed();               //编码器测速，确保间隔均匀
		//}
		//else
		//{
		//    gRotorSpeed.SpeedEncoder = 0;     // 避免编码器反馈值异常时，svc启动速度不为0
		//}
		gAsr.KPLowCoff = 10;

		gRotorSpeed.SpeedApply = (s16)gPmsmRotorPosEst.SvcRotorSpeed;

        if(1 == gPmsmRotorPosEst.BrakeFlagD)  ///P0-04抉择,默认不生效
        {
            m_s32 = gPmsmRotorPosEst.CurFreqSetReal / 100;///0.01Hz
            if(abs(m_s32 - gMainCmd.FreqSetReal) <= 1)  // 0.01Hz
            {
                gPmsmRotorPosEst.CurFreqSetReal = gMainCmd.FreqSetReal * 100;
            }
            else
            {
                if(m_s32 < gMainCmd.FreqSetReal)
                {
                    gPmsmRotorPosEst.CurFreqSetReal += gPmsmRotorPosEst.Step;
                }
                else
                {
                    gPmsmRotorPosEst.CurFreqSetReal -= gPmsmRotorPosEst.Step;
                }
            }

            if(abs(m_s32) < 45)
            {
                gMainCmd.FreqSyn = 0;
            }
            else
            {
                gMainCmd.FreqSyn = (m_s32<<15) / gBasePar.FullFreq01;
            }            
            gMainCmd.FreqToFunc = gMainCmd.FreqSyn;
        }
        else
        {
            if(STATUS_STOP != gMainStatus.RunStep)
			{
	            CalTorqueLimitPar();
	            VcAsrControl();
			}
    		gMainCmd.FreqSyn = gRotorSpeed.SpeedApply;
            gMainCmd.FreqToFunc = gRotorSpeed.SpeedApply;
            
            gPmsmRotorPosEst.CurFreqSetReal = (((s32)gMainCmd.FreqSyn * (s32)gBasePar.FullFreq01)>>15) * 100;  //记录进入低频运行之前的频率
        }
    }  
    else if(SYNC_FVC == gCtrMotorType)
    {
        GetFeedRotorSpeed();               //编码器测速，确保间隔均匀
        gAsr.FreqFeedFilter   = gRotorSpeed.SpeedFeedFilter; 					
		gRotorSpeed.SpeedApply = gRotorSpeed.SpeedEncoder;
        gMainCmd.FreqFeed = gRotorSpeed.SpeedEncoder;
		if(1 == gVCPar.ZeroServer)
		{
            VcAsrControl1();
		}
		else
		{
			VcAsrControl();
		}
		gMainCmd.FreqSyn = gRotorSpeed.SpeedApply;
        gMainCmd.FreqToFunc = gRotorSpeed.SpeedApply;	
    }
	else
	{
	    GetFeedRotorSpeed();               //编码器测速，确保间隔均匀
	}

	OutputLoseAdd();
}
/************************************************************
主程序的单2ms循环：用于执行电机控制程序
思路：数据输入->数据转换->控制算法->公共变量计算->自我保护->控制输出
执行时间：不被中断打断的情况下约120us
************************************************************/
// 依次接收慢速参数和快速给定。
void Main2msMotorA(void)
{

//从控制板获取参数
	// 先读慢速参数，再读快速命令。两组数据由功能层在不同的时隙准备。
	ParGet2Ms();
    ParGet05Ms();
//ParameterChange2Ms();
    if(gMainCmd.Command.bit.Start == 0)
    {
        SystemParChg2Ms();
        SystemParChg05Ms();		// 运行时不转换的参数
        ChangeMotorPar();       //电机参数转换,运行不转换
    }       
    //}
    
	//RsOnLineAdjust();
    RunStateParChg2Ms();
    //RunStateParChg05Ms();

}

// 按运行步骤选择控制或辨识分支。
void Main2msMotorB(void)
{     
    gIPMZero.zFilterCnt++;  
	if(gIPMZero.zFilterCnt >= 4)      
	{
	    gIPMZero.zFilterCnt = 4;
		EALLOW;
	} 
    switch(gCtrMotorType)
    {
        case ASYNC_SVC:            
            break;
            
        case ASYNC_FVC:
            break;

        case SYNC_SVC:
            break;
			
        case SYNC_VF:
        case ASYNC_VF:
            break;

        case SYNC_FVC:
            IPMPosAdjustZIndex();
            break;           

        case DC_CONTROL:
            gMainCmd.FreqSyn = 0;
            RunCaseDcBrake();
            if(MOTOR_TYPE_PM == gMotorInfo.MotorType)
            {
            	gOutVolt.VoltPhaseApply = 0;        // 考虑到同步机，输出电压对准转子磁极，直流电流就会在该方向
	    	}                                        // 定子磁链就会在该方向上�?
            gMainCmd.FreqToFunc = 0;		    
            break;

        case RUN_SYNC_TUNE:  //同步机参数辨识
		    IPMPosAdjustZIndex();
            // 参数辨识后，电流环参数需要调用辨识得到的pi参数, 得到pi参数前的辨识过程不会使用电流环
            ///if(2 == gBasePar.FcCoff)
            if(gBasePar.FcSetApply > C_DOUBLE_ACR_MAX_FC)
			{
	            gImAcrQ24.KP = (long)gPmParEst.IdKp * gBasePar.FcSetApply * gPmParEst.IsKpK / 1000;        // 参数辨识时减小Kp,一次发波减小Kp和Ki
	            gItAcrQ24.KP = (long)gPmParEst.IqKp * gBasePar.FcSetApply * gPmParEst.IsKpK / 1000;
	            gImAcrQ24.KI = (s32)gPmParEst.IdKi * gPmParEst.IsKiK / 20;
	            gItAcrQ24.KI = (s32)gPmParEst.IqKi * gPmParEst.IsKiK / 20;
			}
			else
			{
				gImAcrQ24.KP = (long)gPmParEst.IdKp * gBasePar.FcSetApply * gPmParEst.IsKpK / 500;         // 参数辨识时减小Kp和Ki
	            gItAcrQ24.KP = (long)gPmParEst.IqKp * gBasePar.FcSetApply * gPmParEst.IsKpK / 500;
	            gImAcrQ24.KI = (s32)gPmParEst.IdKi * gPmParEst.IsKiK / 10;
	            gItAcrQ24.KI = (s32)gPmParEst.IqKi * gPmParEst.IsKiK / 10;
			}
			gImAcrQ24.KP = Min(gImAcrQ24.KP,8000);  //最大值限制为8000，wyk
            gItAcrQ24.KP = Min(gItAcrQ24.KP,8000);
            break;

        default:
            gMainCmd.FreqSyn = 0;
            gMainCmd.FreqToFunc = 0;
            break;
    }

    //计算载波频率
	CalCarrierWaveFreq();

	switch(gMainStatus.RunStep)
	{
		case STATUS_RUN:		                    //运行状态，区分VF/FVC/SVC运行
			RunCaseRun2Ms();
			break;

        case STATUS_STOP:
            RunCaseStop();
            break;

        case STATUS_IPM_INIT_POS:                   //同步机初始位置角检测阶段
			RunCaseIpmInitPos();            
            break;
            
		case STATUS_SPEED_CHECK:                    //转速跟踪状态
		
	     	gMainCmd.FreqSyn=gPmsmRotorPosEst.SvcRotorSpeed;
			gMainCmd.FreqToFunc =gPmsmRotorPosEst.SvcRotorSpeed;
			gPmsmRotorPosEst.gSoftSpeedCheck_CheckTimeCount++;
			if(gPmsmRotorPosEst.gSoftSpeedCheck_CheckTimeCount>=50)  ///50
			{
			    gPmsmRotorPosEst.gSoftSpeedCheck_CheckTimeCount=50;
			    gMainStatus.StatusWord.bit.SpeedSearchOver = 1;
				gMainStatus.RunStep = STATUS_RUN;
				gMainStatus.PrgStatus.all = 0;            
				gMainStatus.SubStep = 1;       
				gBrake.DelayClose = 0;    //LJH1917
				//EnableDrive();
				RunCaseRun2Ms();        // 优化启动时间，在该拍就能发波
			}
			break;

		case STATUS_GET_PAR:	                    //参数辨识状态，移到0.5ms时要同时修改参数传递
			// 辨识流程按步骤跨周期推进，采样期间还可能切换 ADC 回调。
			RunCaseGetPar();            
			break;

		case STATUS_LOW_POWER:	                    //上电缓冲状态/欠压状态
			RunCaseLowPower();
			break;
            
		case STATUS_SHORT_GND:	                    //上电对地短路判断状态
			RunCaseShortGnd();
			break;
                       
		default:
            gMainStatus.RunStep = STATUS_STOP;      // 上电第一拍会出现
			break;
	}	
}

// 更新运行监测和设备保护。
void Main2msMotorC(void)
{
    InvCalcPower();     // 功率、转矩计算
    VfOscIndexCalc();
    
//变频器身检测和保护
	InvDeviceControl();			
}

// 准备并发布两组电机反馈。
void Main2msMotorD(void)
{
//电流零漂检测，AD零漂和线性度检测
	GetCurExcursion();				    

//准备需要传送给控制板的数据
    SendDataPrepare(); 
    
//把实时数据传送给控制板
	// 本轮反馈先写状态和监视量，再更新快速数据，功能层 A 在后续时隙读取。
	ParSend2Ms();
    ParSend05Ms();
// End
}

/*************************************************************
	为功能模块准备需要的所有参数
*************************************************************/
// 把内部控制量转换为上报数据。
void SendDataPrepare(void)		
{
    // tempU  计算中间值，按 (Uint)((int)gRotorTrans.RTPos + gRotorTrans.PosComp) 求得。
    Uint tempU;
    // mAiCounter  取自 gAI.aiCounter。
    int   mAiCounter;
    // mTotal1  取自 gAI.ai1Total。
    Ulong mTotal1;
    // mTotal2  取自 gAI.ai2Total。
    Ulong mTotal2;
    // mTotal3  取自 gAI.ai3Total。
    Ulong mTotal3;
    // mRatio  电压调制比中间值。
    Uint   mRatio;
    // m_AIVol  计算中间值，按 mTotal1 / mAiCounter 求得。
    long  m_AIVol;
	///////////////////////////////////////////////停机时候显示电流为0处理
	if((gMainStatus.RunStep == STATUS_LOW_POWER) ||
	   (gMainStatus.RunStep == STATUS_STOP) ||
	   (gLineCur.CurBaseInv < (4096/50)&& 
	   (gMotorInfo.MotorType != MOTOR_TYPE_PM))  ||          //检测电流小于变频器额定电流2%，显示0
          //检测电流小于变频器额定电流2%，显示0
	   (1 == gMainStatus.StatusWord.bit.OutOff ))	
	{
		gLineCur.CurPerShow = 0;
        gLineCur.CurTorque  = 0;
        gLineCur.Temp       = 0;
	}
	else
	{
		gLineCur.CurPerShow = gLineCur.CurPerFilter >> 7;
		if(gCtrMotorType == ASYNC_VF)
		{
        	gLineCur.Temp = Filter32(gIMTQ12.T, gLineCur.Temp);				
		}
		else
		{
        	gLineCur.Temp = Filter32(gIMTSetQ12.T, gLineCur.Temp);
		}
        //if(((long)gRotorSpeed.SpeedApply * gIMTSetQ12.T) < 0)
		if(((long)gRotorSpeed.SpeedApply * gLineCur.Temp) < 0)       // 之前的做法在过零时会存在突变，wyk
        {
        	gLineCur.CurTorque = -(int)abs(gLineCur.Temp);
        }
        else
        {
        	gLineCur.CurTorque = (int)abs(gLineCur.Temp);
        }
	}
    
	//同步机角度转换
	tempU = (Uint)((int)gRotorTrans.RTPos + gRotorTrans.PosComp);
    gRotorTrans.RtRealPos = ((Ulong)tempU * 3600L + 10) >> 16;
	if(gMotorInfo.MotorType == MOTOR_TYPE_PM)
    {   
	    gIPMPos.RealPos = ((Ulong)gIPMPos.RotorPos * 3600L + 10) >> 16;
    }
    
    // ai 采样处理
    DINT;
    mTotal1 = gAI.ai1Total;
    mTotal2 = gAI.ai2Total;
    mTotal3 = gAI.ai3Total;
    mAiCounter = gAI.aiCounter;
    
    gAI.ai1Total = 0;
    gAI.ai2Total = 0;
    gAI.ai3Total = 0;
    gAI.aiCounter = 0;
    EINT;
    
    m_AIVol = mTotal1 / mAiCounter;
	gAI.gAI1 = ((m_AIVol - 650)>0)?(m_AIVol - 650):0;//0.1V零漂
	
    m_AIVol = mTotal2 / mAiCounter;
	gAI.gAI2 = ((m_AIVol - 650)>0)?(m_AIVol - 650):0;
	
    gAI.gAI3 = mTotal3 / mAiCounter;

    // 计算实际输出电压
    //mRatio = __IQsat(gRatio, gOutVolt.MaxOutVolt, 0);                              // 没有过调制
   // mRatio= (Ulong)mRatio * gUDC.uDC / gInvInfo.BaseUdc;            // 以变频器额定电压为基值
	gOutVolt.VoltApplyFilt = Filter4(gOutVolt.VoltApply, gOutVolt.VoltApplyFilt);  //电压显示滤波
    gOutVolt.VoltDisplay = __IQsat(gOutVolt.VoltApplyFilt, gOutVolt.MaxOutVolt,0);  
}

/************************************************************
    区分驱动方式，主要完成为05ms速度环控制准备好参数；
    
************************************************************/
// 推进运行状态下的控制计算。
void RunCaseRun2Ms(void)
{
    // Imtset_M  用于更新 gIMTSet.M。
    long  Imtset_M;
	// m_long  计算中间值，按 ((long)gVCPar.PosVCTorqueLim<<12)/1000 求得。
	long  m_long;

    //EnableDrive();
    if((gMainCmd.Command.bit.Start == 0)||( gBrake.ErrCode != 0))            // 结束运行
    {
        gMainStatus.RunStep = STATUS_STOP;
		ResetADCEndIsr();
        RunCaseStop();
        return;
    }

    gMainStatus.StatusWord.bit.StartStop = 1;        
    
    switch(gCtrMotorType)
    {
        case ASYNC_SVC:  //异步机矢量控制
        case ASYNC_FVC:
            break;
            
        case ASYNC_VF:  //异步机和同步机VF控制,暂时不区分
        case SYNC_VF:  
            //gIPMInitPos.Flag = 0;               // VF运行后下次再运行矢量需要辨识初始位置
            VFWsTorqueBoostComm();				//转差补偿和转矩提升公共变量计算。
            VFWSCompControl();					//转差补偿处理(调整F)
            VFAutoTorqueBoost();        
            #if 1                           // 减速限制功能频率增加给定，这样导致错误
            if(speed_DEC &&(abs(gMainCmd.FreqSet) > abs(gVFPar.tpLst)))
            {
            	gMainCmd.FreqSet = gVFPar.tpLst;
            }
            gVFPar.tpLst = gMainCmd.FreqSet;
            #endif
    		VfOverCurDeal();				        //过流抑制处理(调整F)
    		VfOverUdcDeal();					    //过压抑制处理(调整F)
    		VfFreqDeal();                           // gVFPar.FreqApply

            gMainCmd.FreqToFunc = gVFPar.FreqApply;
            gMainCmd.FreqSetApply = gVFPar.FreqApply;

            VFSpeedControl();

  			CalTorqueUp();  
             
            HVfOscDampDeal();             // HVf 振荡抑制， 产生电压相位
            gOutVolt.VoltPhaseApply = gHVfOscDamp.VoltPhase;            
            gOutVolt.Volt = gHVfOscDamp.VoltAmp;
            
            VFOverMagneticControl();               
            break;
            
        case SYNC_SVC:	
            //CalTorqueLimitPar();
            //CalUdcLimitIT();                   //矢量控制的过压抑制功能// 计算转矩上限和转矩控制
            PrepareAsrPar();
            PrepPmsmCsrPrar();
            if(gFluxWeak.Mode == 1)  ///F3-30(1,0~2)
        	{
        		Imtset_M = PmsmFwcAdjMethod();  ///Q24				
        	}
        	else if(gFluxWeak.Mode == 2)
        	{
        		Imtset_M = PmsmFwcMixMethod();
        	}
            else
            {
                Imtset_M = PmsmMaxTorqCtrl();
            }

            PmsmSvcCalImForLowSpeed();  ///低速励磁电流处理
            PmVcOverMagneticControl();  ///过励磁控制
            
            Imtset_M += ((long)gPmsmRotorPosEst.SvcIdSetForLowSpeed + gBrake.Im)<<12;///Q24
			if(gMainStatus.RunStep == STATUS_SPEED_CHECK)
			{
				gIMTSet.M = 0;
			}
			else
			{
				gIMTSet.M = Imtset_M;
			}

			#if 0
			if(1 == gTestDataReceive.TestData29)
			{
				m_long = ((long)gVCPar.PosVCTorqueLim<<12)/1000;
				m_long = m_long*m_long - (gIMTSet.T>>12)*(gIMTSet.T>>12);
				m_long = qsqrt(m_long);
				gIMTSet.M = __IQsat(gIMTSet.M, 0, -m_long);	
			}
			#endif
            break;    
            
        case SYNC_FVC:        			   
            CalTorqueLimitPar();
            //CalUdcLimitIT();                   //矢量控制的过压抑制功能// 计算转矩上限和转矩控制
            if(1 == gVCPar.ZeroServer)           
            {
	            PrepareAsrPar1();
			}
			else
			{
				PrepareAsrPar();
			}
	        PrepPmsmCsrPrar();		
            if(gFluxWeak.Mode == 1)
        	{
        		gIMTSet.M = PmsmFwcAdjMethod();				
        	}
        	else if(gFluxWeak.Mode == 2)
        	{
        		gIMTSet.M = PmsmFwcMixMethod();
        	}
			else
			{
			    gIMTSet.M = PmsmMaxTorqCtrl();
			}
			
            break;

        case DC_CONTROL:
            break;
                        
        default:            
            break;         
    }
}

/************************************************************
    启动机运行前的数据初始化处理，为电机运行准备初始参数

************************************************************/
// 进入运行前准备控制参数。
void PrepareParForRun(void)
{
    // 设置控制模式和电机类型的组合，用于控逻辑分类。运行中不运行修改，尤其是不能与参数辨识状态冲突
	if(MOTOR_TYPE_PM != gMotorInfo.MotorType)  
    {   
        if(gMainStatus.RunStep != STATUS_GET_PAR)
        {
            gCtrMotorType = (CONTROL_MOTOR_TYPE_ENUM)gMainCmd.Command.bit.ControlMode;
        }
        else        // im tune
        {
            gCtrMotorType = ASYNC_VF;
        }        
    }
    else if(MOTOR_TYPE_PM ==gMotorInfo.MotorType)
    {
        gCtrMotorType = (CONTROL_MOTOR_TYPE_ENUM)(gMainCmd.Command.bit.ControlMode + 10);
    }

// 公共变量初始化
    gMainStatus.StatusWord.bit.StartStop = 0;
    gMainStatus.StatusWord.bit.SpeedSearchOver = 0;

	gMainStatus.PrgStatus.all = 0;
	gMainStatus.PrgStatus.bit.ACRDisable = 1;    
    gGetParVarable.StatusWord = TUNE_INITIAL;
    gVarAvr.UDCFilter = gInvInfo.BaseUdc;
	gMainCmd.FreqSyn = 0;
	gMainCmd.FreqReal = 0;
	gOutVolt.Volt = 0;
	gOutVolt.VoltApply = 0;
	gRatio = 0;
	gCurSamp.U = 0;
	gCurSamp.V = 0;
	gCurSamp.W = 0;
	gCurSamp.UErr = 600L<<12;
	gCurSamp.VErr = 600L<<12;
    gIUVWQ24.U = 0;
    gIUVWQ24.V = 0;
    gIUVWQ24.W = 0;
	gIUVWQ12.U = 0;
	gIUVWQ12.V = 0;
	gIUVWQ12.W = 0;
	gLineCur.CurPerShow = 0;
    gLineCur.CurTorque  = 0;
	gLineCur.CurBaseInv = 0;
	gLineCur.CurPer = 0;
	gLineCur.CurPerFilter = 0;
	gIMTQ12.M = 0;
	gIMTQ12.T = 0;
    gIMTQ24.M = 0;
    gIMTQ24.T = 0;
	gDCBrake.Time = 0;
    gPWM.gZeroLengthPhase = ZERO_VECTOR_NONE;
    gIAmpTheta.ThetaFilter = gIAmpTheta.Theta;

// Vf 相关都初始化
	if(gMainCmd.Command.bit.ControlMode == IDC_VF_CTL)
	{
	    VfVarInitiate();
	}
    
    if(gMainCmd.Command.bit.ControlMode != IDC_VF_CTL)
    {
  	    ResetParForVC();  //VF调用该函数有问题，因为它改变了输出电压和频率
  	    ResetParForPmsmSvc();
    }
	gPmsmRotorPosEst.gSoftSpeedCheck_CheckTimeCount=0;
}

/************************************************************
	切换到停机状态(公用子函数)
************************************************************/
// 把运行状态切回停止。
void TurnToStopStatus(void)
{
	DisableDrive();
	gMainStatus.RunStep = STATUS_STOP;
	gMainStatus.SubStep = 1;
}

/*******************************************************************
    停机状态的处理
********************************************************************/
// 处理停机状态及再次启动条件。
void RunCaseStop(void)
{
//停机封锁输出
    ResetADCEndIsr();
	DisableDrive();	    
	PrepareParForRun();	

	  
    if( gBrake.ErrCode == 0) 
	{
	    gMainCmd.FreqToFunc = 0; 
	}

//等待零漂检测完成
	if((gMainStatus.StatusWord.bit.RunEnable != 1)||( gBrake.ErrCode != 0))
    {
        return;
    }

//判断是否需要对地短路检测
	if((1 == gExtendCmd.bit.ShortGnd) && (gMainStatus.StatusWord.bit.ShortGndOver == 0))
	{
		gMainStatus.RunStep = STATUS_SHORT_GND;
		gMainStatus.SubStep = 1;        // 重新进行对地短路检测
		return;
	}
	else
	{
		gMainStatus.StatusWord.bit.ShortGndOver = 1;
	}

//判断是否需要起动电机
	if(gMainCmd.Command.bit.Start == 1)	
	{
    #ifdef MOTOR_SYSTEM_DEBUG
        if(gTestDataReceive.TestData16)         // Cf-15
        {
            ResetDebugBuffer();
        }
    #endif
	    // 参数辨识
	    if(TUNE_NULL != gGetParVarable.TuneType)
	    {
		    gMainStatus.RunStep = STATUS_GET_PAR;
            PrepareParForTune();
		    return;			
	    }
        //转速跟踪起动
		if(gPmsmRotorPosEst.SpeedCheckEnable == 1)//0 != gExtendCmd.bit.SpeedSearch)	
		{
			gMainStatus.RunStep = STATUS_SPEED_CHECK;
			gMainStatus.SubStep = 1;
			EnableDrive();
            return;
		}
        //同步机识别磁极初始位置角阶段
#define FVC_INIT_TEST_CONDITION  ((0 == gRotorSpeed.SpeedEncoder) && (gPGData.PGType == PG_TYPE_ABZ))

    	if((MOTOR_TYPE_PM == gMotorInfo.MotorType)&&
			(gIPMInitPos.Flag == 0) &&
            (gIPMInitPos.InitTestFlag) &&
            (FVC_INIT_TEST_CONDITION || (SYNC_SVC == gCtrMotorType)||(SYNC_VF == gCtrMotorType)))
		{
			gMainStatus.RunStep = STATUS_IPM_INIT_POS;
			gMainStatus.SubStep = 1;
            gIPMInitPos.Step = 0;
            gIPMInitPos.OkFlag = 1;
            return;
		}

					
        if(((SYNC_SVC == gCtrMotorType)||(SYNC_VF == gCtrMotorType))
            &&gIPMInitPos.InitTestFlag)  //(1==gIPMInitPos.InitTestFlag)   kuang 20170907
        {
            gIPMInitPos.Flag = 0;   
        }
        // else ...STATUS_RUN
		gMainStatus.RunStep = STATUS_RUN;
		gMainStatus.PrgStatus.all = 0;            
		gMainStatus.SubStep = 1;      
        
        gBrake.DelayClose = 0;    //LJH1917
		EnableDrive();

        RunCaseRun2Ms();        // 优化启动时间，在该拍就能发波
	}
}

/*************************************************************
	计算调制系数：从输出电压计算调制系数
	m = 调制电压幅值/载波三角波幅值;
	输出电压是以电机额定电压为基值的标么值,所以:
	m = 输出电压标么值/(母线电压/母线电压基准)
*************************************************************/
// 把电压指令换算为调制比。
void CalRatioFromVot(void)
{
    // m_Ratio  判断条件为 m_Ratio > 8192。
    u16 m_Ratio;

    // 计算调制系数
    if( 1 == gMainStatus.StatusWord.bit.OutOff )   //输出掉载
    {
        gOutVolt.VoltApply = 287;
    } 

    m_Ratio = ((Ulong)gOutVolt.VoltApply * (Ulong)gMotorInfo.Votage)/gInvInfo.InvVolt;
    //gOutVolt.VoltDisplay = (m_Ratio > 4096) ? 4096 : m_Ratio;
    //m_Ratio = ((Ulong)m_Ratio<<2) * gInvInfo.BaseUdc / gUDC.uDC >> 2;  // 电压低时最多小1
    if( UDC_BIGFILTER_FLAG == gUDC.uDCBigFilterFlag )  //母线大滤波标志位
    {
        m_Ratio = ((Ulong)m_Ratio<<2) * gInvInfo.BaseUdc / gUDC.uDCFilter3 >> 2;
         //满足判断条件时，使用母线采样电压有静差滤波值计算调制系数，减少调制系数抖动
    }
    else //不满足判断断条件时，使用原母线采样电压计算调制系数
    {
        m_Ratio = ((Ulong)m_Ratio<<2) * gInvInfo.BaseUdc / gUDC.uDC >> 2;
    }

    gRatio = (m_Ratio > 8192) ? 8192 : m_Ratio;
    gPWM.Ratio  = gRatio;
}

/*************************************************************
    周期中断：完成模拟量采样、电流计算、VC电流环控制等操作

注意:该函数在参数辨识中也有使用，对它的修改，需要检查是否影响空载辨识
*************************************************************/
// 依据载波和计数方向调度实时控制。
void ADCEndIsr()
{ 
#if 1

	// 只有仍在启动、无故障且计数方向符合条件时，才处理 EPWM2 留下的限流标志。
	if((gCBCProtect.CBCIntFlag == 1)&&(gMainCmd.Command.bit.Start == 1)
		&&(0 == EPwm1Regs.TBSTS.bit.CTRDIR)&&(gError.ErrorCode.all == 0))		 //周期中断
	{
		EnableDrive();								//运行状态且逐波限流后才能再次开启
		gCBCProtect.CBCIntFlag = 0;
		//clear the Flag of CBC and Int
		EALLOW; 	 
		EPwm2Regs.TZCLR.bit.CBC = 1;  //放在此处清0，确保CBC中断在清之前只进一次
		EPwm2Regs.TZCLR.bit.INT = 1; 
		EDIS;
	}
	
	// 高载波时按计数方向分开执行零点和周期任务，低载波常规分支在同次中断内执行两者。
	if(gBasePar.FcSetApply > C_DOUBLE_ACR_MAX_FC)
	{
		/*重新赋值与载频相关的系数*/
		gPmsmRotorPosEst.FcCoff = 40;
		gMainCmd.StepCoeff		= 2;
		
		if(EPwm1Regs.TBSTS.bit.CTRDIR == 1)
		{
			PWMZeroIsr();			
			OutPutVolt();
			
			BrakeResControl();						//制动电阻控制
		}
		else
		{
			PWMPeriodIsr();
		}		
	}
	else if((gMainCmd.StepCoeff == 2)&&(EPwm1Regs.TBSTS.bit.CTRDIR == 0)  //从单次发波变为两次发波的过度阶段
		 &&(gBasePar.FcSetApply <= C_DOUBLE_ACR_MAX_FC))
	{
		PWMPeriodIsr();
	}
	else
	{
		gPmsmRotorPosEst.FcCoff = 20;
		gMainCmd.StepCoeff		= 1;
		PWMZeroIsr();
		PWMPeriodIsr();
		if(EPwm1Regs.TBSTS.bit.CTRDIR == 1)
		{
			BrakeResControl();						//制动电阻控制
		}
	}
	
#elif 0

	if(1 == EPwm1Regs.TBSTS.bit.CTRDIR)  ///Counting Up
	{
		if(gBasePar.FcSetApply > C_DOUBLE_ACR_MAX_FC)  ///Single
		{
			gMainCmd.StepCoeff		= 2;
			gPmsmRotorPosEst.FcCoff = 40;
		}
		else  ///Double
		{
			gMainCmd.StepCoeff		= 1;	
			gPmsmRotorPosEst.FcCoff = 20;				
		}
	}

	if(2 == gMainCmd.StepCoeff)  ///Single
	{
		if(1 == EPwm1Regs.TBSTS.bit.CTRDIR)  ///Counting Up
		{
			PWMZeroIsr();			
			OutPutVolt();
		}
		else  ///Counting Down
		{
			PWMPeriodIsr();
		}		
	}
	else  ///Double
	{
		PWMZeroIsr();
		PWMPeriodIsr(); 		
	}

	if(1 == EPwm1Regs.TBSTS.bit.CTRDIR)  ///Counting Up
	{
		BrakeResControl();						//制动电阻控制
	}

#else

	if((gBasePar.FcCoff != gBasePar.FcCoffBak)  ///载频有变化
		&& (1 == EPwm1Regs.TBSTS.bit.CTRDIR))   ///上升沿统一切换
	{
		gBasePar.FcCoff = gBasePar.FcCoffBak;	

		if(2 == gBasePar.FcCoff)  ///Single
		{
			LOADAMODE_ZERO;
		}
		else  ///Double
		{
			LOADAMODE_ZERO_PRD;	
		}
	}

	if(2 == gBasePar.FcCoff)  ///Single
	{
		if(1 == EPwm1Regs.TBSTS.bit.CTRDIR)  ///Counting Up
		{
			PWMZeroIsr();
			///OutPutVolt();  ///增加补偿后效果反而更差
		}
		else  ///Counting Down
		{
			PWMPeriodIsr();	
		}
	}
	else  ///Double
	{
		PWMZeroIsr();
		PWMPeriodIsr();			
	}

	if(1 == EPwm1Regs.TBSTS.bit.CTRDIR)  ///Counting Up
	{
		BrakeResControl();		///制动电阻控制
	}
	
#endif

	#ifdef MOTOR_SYSTEM_DEBUG
	DebugSaveDeal(1);
	#endif
}
/******************************************************************************
* Function Name  : 周期中断函数为PWMPeriodIsr, 约47us
* Input          : None
* Output         : None
* Return         : None
******************************************************************************/
// 执行载波周期点的控制计算。
void PWMPeriodIsr(void)
{
	///gCpuTime.PeriodIntBase=GetTime();
    switch(gCtrMotorType)
    {
        case ASYNC_SVC:                                     //异步机开环矢量控制
            break;
            
        case ASYNC_FVC:                                     //异步机闭环矢量控制
            break;
            
        case ASYNC_VF:                                      //异步机和同步机VF控制,暂时不区分?
        case SYNC_VF:
            gPhase.OutVoltPhaseCom = 0;
            break;
            
        case SYNC_SVC:
            /*if((STATUS_STOP == gMainStatus.RunStep)&&(gPmsmRotorPosEst.SpeedCheckEnable == 1))
			{
				PmDecoupleDeal();
				RunCaseSpeedCheck();				
			}*/
           
            // 停机后不能执行磁极位置辨识过程，会导致下次启动时的磁极位置改变
           	if((STATUS_STOP == gMainStatus.RunStep)||(STATUS_IPM_INIT_POS== gMainStatus.RunStep))
           	{
				break;	
			}

            PmsmSvcCtrl();		/*同步机开环矢量控制速度和位置估算*/

            if(1 == gPmsmRotorPosEst.BrakeFlagD)
            {
                ///gPmsmRotorPosEst.SvcRotorPos = gPhase.IMPhaseApply + (gPhase.StepPhaseApply * gBasePar.FcCoff); //重新计算输出相位，不受SVC观测相位影响
                gPmsmRotorPosEst.SvcRotorPos = gPhase.IMPhaseApply + (gPhase.StepPhaseApply * gMainCmd.StepCoeff); //重新计算输出相位，不受SVC观测相位影响
			}
            gPhase.IMPhaseApply = gPmsmRotorPosEst.SvcRotorPos;
            gPhase.IMPhase = gPmsmRotorPosEst.SvcRotorPos>>16;  ///Q16
            gPhase.OutVoltPhaseCom = 0;
            VCCsrControl();			            
            break;
            
        case SYNC_FVC:
            PmDecoupleDeal();          
        	VCCsrControl();
            break;
            
        case RUN_SYNC_TUNE:                          
            PmDecoupleDeal();
            VCCsrControl();
            break;
            
        default:            
            break;         
    }  

    gPhase.OutPhase = gPhase.IMPhase + gOutVolt.VoltPhaseApply + gPhase.OutVoltPhaseCom; //增加发波补偿，主要在深度弱磁时有意义，wyk

  
    CalRatioFromVot(); // 计算调制系数
    
    SoftPWMProcess();//随机PWM处理，获取载波周期和角度步长
    OutPutPWMVF();      // SVPWM
	OutPutVolt();
//	SoftPWMProcess();//随机PWM处理，获取载波周期和角度步长

	if(gPGData.PGType == PG_TYPE_RESOLVER)  // 旋变信号采样完成，等待下次中断读取
	{
		RT_SAMPLE_END;        
	  /*  #ifdef TMS320F28035
	    ROTOR_TRANS_RD = 1;
	    ROTOR_TRANS_SCLK   = 1;
	    #endif
		*/
	} 
	///gCpuTime.PeriodInt=gCpuTime.PeriodIntBase-GetTime();
}

/******************************************************************************
* Function Name  : 下溢中断函数为PWMZeroIsr, 约13.5us
* Input          : None
* Output         : None
* Return         : None
******************************************************************************/
// 执行载波零点的采样和变换。
void PWMZeroIsr(void)
{
	///gCpuTime.ZeroIntBase=GetTime();
#if 0
    if(GetOverUdcFlag())                    //过压处理
	{
	   HardWareOverUDCDeal();				
	}
#endif	
	/*if((gCtrMotorType==SYNC_SVC)&&((STATUS_RUN== gMainStatus.RunStep)||(STATUS_SPEED_CHECK==gMainStatus.RunStep)))
		{
			VCCsrControl();
		}*/

    GetUDCInfo();							//获取母线电压采样数据
	GetCurrentInfo();						//获取采样电流, 以及温度、模拟量输入的采样
	CalOutputPhase();                       //计算输出相位
	ChangeCurrent();						//计算各种场合下的电流量
	
    ///gCpuTime.ZeroInt=gCpuTime.ZeroIntBase-GetTime();
}
/*******************************************************************************
* Function Name  : 复位ADC采样结束中断的执行程序为ADCEndIsr
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
// 恢复常规 ADC 处理入口。
void ResetADCEndIsr(void)
{
    // 恢复常规控制入口，下一次 ADC 中断仍经 main.c 中的同一向量分发。
    gMainCmd.pADCIsr = ADCEndIsr;                    //设置ADC结束中断的默认处理程序
}

/*******************************************************************************
* Function Name  : 设置ADC结束中断执行程序
* Input           : None
* Output         : None
* Return         : None
*******************************************************************************/
// 切换共享 ADC 向量使用的回调函数。
// @param p_mADCIsr 下一次 ADC 中断调用的处理函数。
void SetADCEndIsr(void (*p_mADCIsr)())
{
    gMainCmd.pADCIsr = p_mADCIsr;                    //设置ADC结束中断的默认处理程序
}




