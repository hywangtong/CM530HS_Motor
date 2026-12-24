// 调试缓冲区按通道分开存储。
// 分析波形时先核对所选记录模式以及 gDebugPoint 的推进条件。
#include "MotorDefine.h"
#include "SubPrgInclude.h"
#include "MotorInclude.h"


#ifdef MOTOR_SYSTEM_DEBUG
	#define C_DEBUG_BUFF_SIZE       100///200   //300
#else   
	#define C_DEBUG_BUFF_SIZE   1
#endif


#ifdef MOTOR_SYSTEM_DEBUG

long gDebugBuffer0[C_DEBUG_BUFF_SIZE];
long gDebugBuffer1[C_DEBUG_BUFF_SIZE];
int gDebugBuffer2[C_DEBUG_BUFF_SIZE];
int gDebugBuffer3[C_DEBUG_BUFF_SIZE];


#pragma DATA_SECTION(gDebugBuffer0, "debug_buffer");
#pragma DATA_SECTION(gDebugBuffer1, "debug_buffer");
#pragma DATA_SECTION(gDebugBuffer2, "debug_buffer");
#pragma DATA_SECTION(gDebugBuffer3, "debug_buffer");





Uint gDebugPoint = 0;



Uint    saveRstMem;         // 缓存复位用的变量
Uint    SaveTmCnt;
extern int gAsrTorLimGen,gAsrTorLimDrive,delta_im_pmsm,temp3_se;
extern int emf_d_svc,emf_q_svc,Hf_imag_fwd,Hf_imag,EST_THETA;
extern int Hf_wf_iq_flt,Hf_wf_iq,Hf_wf_id_flt,Hf_wf_id,EST_TIME_CNT,VOLT_PHASE_CNT;
extern int Hf_wf_iq_fwd_flt,Hf_wf_iq_fwd,Hf_wf_id_fwd_flt,Hf_wf_id_fwd,Hf_imag,Hf_imag_fwd;

extern int32 sCurveA;      // 加速度
extern int32 sCurveFreq;   // s曲线计算输出频率

extern int16 brakeTorqueAim,delta_we,Tem,gMTPAC_IdRef,gMTPAC_IqRef;  
extern int32 frq;
extern int16 gSendToMotor2MsDataBuff[];


// 上溢调用 DebugSaveDeal(0)
// 下溢调用 DebugSaveDeal(1)
// 2ms调用 DebugSaveDeal(2)
void DebugSaveDeal(Uint savePrgPos)
{
    Uint  m_SaveMode;
    static Uint s_SaveMode=0;

#if 1
	gDebugPoint++;
	if(gDebugPoint > gTestDataReceive.TestData25)
	{
		s_SaveMode++;	
		gDebugPoint = 0;

		if(s_SaveMode >= C_DEBUG_BUFF_SIZE)
		{
			s_SaveMode = 0;
		}
		
		#if 0
		gDebugBuffer0[s_SaveMode] = gIUVWQ12.U;
		gDebugBuffer1[s_SaveMode] = gIUVWQ12.V;
		gDebugBuffer2[s_SaveMode] = gIUVWQ12.W;
		#else
		gDebugBuffer0[s_SaveMode] = gPWM.U ;
		gDebugBuffer1[s_SaveMode] = gPWM.V ;
		#endif
	}

#else   
//1、设定数据保存周期

	if((!EPwm1Regs.TBSTS.bit.CTRDIR)||(!gTestDataReceive.TestData26))
	{
		return;	
	}


    SaveTmCnt++;

    if(SaveTmCnt >= gTestDataReceive.TestData25)// 设定采样间隔周期
    {
        SaveTmCnt = 0;  // 时间到，需要保存数据
    }
    else
    {
        return;         
    }

// 2、设定数据保存模式
    switch (gTestDataReceive.TestData26)          
    {
        case 0:
            m_SaveMode = 0;   // don't save any data
            break;
        case 1:
            m_SaveMode = 1;   // always save data

            break;
        case 2:         // save data when motor run
            m_SaveMode = (gMainCmd.Command.bit.Start) ? 2 : 0;
            break;
        case 3:         // only save 1000 datas after run 
            m_SaveMode = (gMainCmd.Command.bit.Start) ? 3 : 0;
			
            break;
    }

	// 3、根据数据保存模式进行保存数据个数处理
	if(gDebugPoint >= C_DEBUG_BUFF_SIZE)
	{
		if(m_SaveMode == 3)
		{
			return;
		}
		else
		{
			gDebugPoint = 0;

		}
	}

	// 5、开始数据保存

    if(m_SaveMode)            // begin to save
    {	
    	int m_CH1,m_CH2,m_CH3,m_CH4;
		
    	if(gTestDataReceive.TestData27 == 0)//VF
    	{
			m_CH1 = gSendToMotor2MsDataBuff[114];//功能CCS观测曲线CH0
			m_CH2 = gSendToMotor2MsDataBuff[115];//功能CCS观测曲线CH1		
			m_CH3 = gSendToMotor2MsDataBuff[116];//功能CCS观测曲线CH2
			m_CH4 = gSendToMotor2MsDataBuff[117];//功能CCS观测曲线CH3
		}
		else if(gTestDataReceive.TestData27 == 1)//VF
		{
			m_CH1 = gIMTSetQ12.T;//Hf_imag;//gMainCmd.FreqSet;//EPwm1Regs.TBSTS.bit.CTRDIR;//gMainCmd.FreqSyn
			m_CH2 = gIMTQ12.T;//gMainCmd.FreqToFunc;//Hf_imag_fwd;//gMainCmd.RotorFreqReal;//gAsrTorLimDrive//gUdcLimitIt.UdcPid.Total>>16;//uq_cal>>2;//gUDC.uDC;//gRotorSpeed.SpeedApply
			m_CH3 = gIMTSetQ12.M;//gRotorSpeed.SvcRotorSpeed;//gUMTSet.T;//gOverExcitation.OutVolt
			m_CH4 = gIMTQ12.M;//gIUVWQ12.U;//gIMTSetQ12.M;//gOverVoltLoseSpeedRegVolPID.Out>>16;//gOutVolt.VoltApply;//gOutVolt.VoltApply;//gMainCmd.FreqWsgLineCur.CurPer
		}
		else if(gTestDataReceive.TestData27 == 2)//VF
		{
			m_CH1 = gMainCmd.FreqReal;//gIMTSetQ12.T;//Hf_wf_id_flt;//Tem;//gACI_FE.theta_r_fe;//Hf_imag_fwd;//Hf_wf_iq;//EPwm1Regs.CMPA.half.CMPA;//gIMTSetQ12.T;//gIUVWQ12.U;//gMainCmd.FreqSetApply;//
			m_CH2 = gOutVolt.Volt;//gAsrTorLimDrive;//Hf_wf_iq_flt;//gMTPAC_IdRef;//emf_d_svc;//Hf_imag;//Hf_wf_iq_flt;//EPwm2Regs.CMPA.half.CMPA;//gIMTQ12.T;//gLineCur.CurPer;//gRotorSpeed.SpeedApply;//
			if((gCtrMotorType == ASYNC_VF)||(gCtrMotorType == SYNC_VF))
			{			
				m_CH3 = gMainCmd.FreqSet;//Hf_wf_iq_fwd;////gVFAutoTorqueUp.VoltAdd;
				m_CH4 = gMainCmd.FreqSyn;//Hf_wf_iq_fwd_flt;// gWsComp.CompFreq;

			}
			else
			{
				m_CH3 = gUMTSet.M;//Hf_wf_iq_fwd_flt;//emf_q_svc;//EPwm1Regs.CMPA.half.CMPA;//gIMTSetQ12.M;//gUMTSet.M;
				m_CH4 = gIMTQ12.M;//Hf_wf_id_fwd_flt;//gMTPAC_IqRef;//EST_THETA;//ePWM2;//gUMTSet.T;

			}
	

		}
		else 
		{
			m_CH1 = gIMTSetQ12.T;//gIPMZero.FeedABZPos;//gRotorTrans.RtorBuffer;//gACI_FE.theta_r_fe;//delta_im_pmsm;//emf_d_svc;//gCpuTime.SE;//gACI_FE.flx_dr_e;//gMainCmd.RotorFreqReal;//gUAmpTheta.Amp;//gMainCmd.FreqSetApply;//gACI_SE.w_psi_r;//gIMTSetQ12.T;//gVFPar.VFImdoFunc.f2.bit.brackout
			m_CH2 = gIMTSetQ12.T;//gRotorTrans.RTPos;//gUMTSet.T;//delta_we;//emf_q_svc;//gMainCmd.FreqSetApply;//gRotorSpeed.SvcRotorSpeed;//gMainCmd.FreqSetApply;//gMainCmd.RotorFreqReal;//gUAmpTheta.Theta;//gRotorSpeed.SvcSynSpeed;//gFluxR.Theta;//gUdcLimitIt.UdcPid.Deta;//
			m_CH3 = gRotorSpeed.SpeedEncoder;//;gIPMZero.FirstPos;//temp3_se;//gACI_FE.psi_dr_fe;//gACI_FE.theta_r_fe;//;/delta_we;//gRotorSpeed.SvcRotorSpeed;//gACI_SE.wr_hat_se;//gUdcLimitIt.OvUdcStateFlag ;//gUDC.uDC运行状态gIMTQ12_obs.T
			m_CH4 = gPhase.IMPhase>>16;//gMainCmd.FreqRealset;//gACI_SE.w_psi_r;//gACI_FE.psi_qr_fe;//temp3_se;//gFluxR.Theta;//gRotorSpeed.SvcRotorSpeed;//gRotorSpeed.SvcSynSpeed;//gUDC.uDC;//gOutVolt.Volt

		}
		
	
		// 四个通道写入相同下标后才推进采样点，按列读取可还原同一时刻的数据。
		gDebugBuffer0[gDebugPoint] = m_CH1;//CH1
		gDebugBuffer1[gDebugPoint] = m_CH2;//CH2
		gDebugBuffer2[gDebugPoint] = m_CH3;//CH3
		gDebugBuffer3[gDebugPoint] = m_CH4;//CH4

		gDebugPoint++;
    }
#endif
}



void ResetDebugBuffer(void)
{
    int m_index;
    
    for(m_index=0;m_index<(C_DEBUG_BUFF_SIZE-1);m_index++)
    {
        gDebugBuffer0[m_index] = 0;
		gDebugBuffer1[m_index] = 0;
    }
	gDebugPoint = 0;
}
#endif

