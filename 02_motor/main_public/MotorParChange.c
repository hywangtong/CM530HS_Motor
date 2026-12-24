// 将机型表和功能层参数换算为控制使用的基准量。区分额定参数、标幺给定与换算后的实际频率。
/****************************************************************
文件功能：处理从功能部分获得的运行参数
文件版本： 
更新日期： 

****************************************************************/
#include "MotorInclude.h"


// gInvCurG  DispDataDeal 中传给 funcCode.code.invRateCur。
// gInvCurP  DispDataDeal 中传给 funcCode.code.iraCurDisplay。
Uint16 gInvCurG,gInvCurP;
// gPmFluxWeak  永磁电机弱磁调节量、积分历史和限幅参数。
extern PMSM_FLUX_WEAK_STRUCT   gPmFluxWeak;
// // 停机参数转换
// 根据机型和频率基准更新系统参数。
void SystemParChg2Ms()	
{
//    long	m_Long;
	// m_ULong  计算中间值，按 (((Ulong)gMotorInfo.Current)<<8) / gMotorInfo.CurrentGet 求得。
	Ulong	m_ULong;
    // minType  用于更新 gInvInfo.InvType。
    // maxType  计算中间值，按 *(pInvVolt + 5) 求得。
    Uint    minType, maxType;
    // pInvVolt  计算中间值，按 (Uint *)gInvVoltageInfo380T 求得。
    // pInvCur  计算中间值，按 (Uint *)gInvCurrentTable380T 求得。
    Uint    *pInvVolt, *pInvCur;
    // m_UData  参数换算的无符号暂存量。
    // m_Pointer  gInvTypeTable380To220T 的下标。
    // m_InvTypeSet  用于更新 gInvInfo.InvType。
    Uint 	m_UData,m_Pointer,m_InvTypeSet;
    //Uint	m_UData1,m_UData2,m_UData3;
    
// 获取变频器系统参数
	m_InvTypeSet = gInvInfo.InvTypeSet;
	if(1 == gInvInfo.GpTypeSet)
	{
		m_InvTypeSet = gInvInfo.InvTypeSet + 1;//P型机时机型加1
	}
    //gInvInfo.GPType = gInvInfo.GpTypeSet;
	if(100 > m_InvTypeSet)           // 380V
	{
        pInvVolt  = (Uint *)gInvVoltageInfo380T;
        pInvCur = (Uint *)gInvCurrentTable380T;
        gInvInfo.InvType  = m_InvTypeSet;
        gInvInfo.InvVoltageType = INV_VOLTAGE_380V;
        gInvInfo.GPType = gInvInfo.GpTypeSet;
	}
	else if(200 > m_InvTypeSet)      // 220T, 没有P型机
	{
	    pInvVolt  = (Uint *)gInvVoltageInfo220T;//使用380V变频器的额定电流，也就是被改制的机型
        pInvCur   = (Uint *)gInvCurrentTable220T;
        gInvInfo.InvType  = m_InvTypeSet - 100;
        gInvInfo.InvVoltageType = INV_VOLTAGE_220V;
        gInvInfo.GPType   = 0;                                      //所有G型机

        //****************************** 380V改制为220V机型温度曲线处理  
        m_Pointer = gInvInfo.InvType - 7;  
        gInvInfo.InvTypeGaiZhi = gInvTypeTable380To220T[m_Pointer];        
	}
    else if(300 > m_InvTypeSet) //220S
    {
        pInvVolt  = (Uint *)gInvVoltageInfo220S;
        pInvCur = (Uint *)gInvCurrentTable220S;
        gInvInfo.InvType  = m_InvTypeSet - 200;
        gInvInfo.InvVoltageType = INV_VOLTAGE_220V;  
        gInvInfo.GPType = gInvInfo.GpTypeSet;
    }
    else if(400 > m_InvTypeSet) //480V
    {
        pInvVolt  = (Uint *)gInvVoltageInfo480T;
        pInvCur = (Uint *)gInvCurrentTable380T;  // 与380V共用电流表
        gInvInfo.InvType  = m_InvTypeSet - 300;
        gInvInfo.InvVoltageType = INV_VOLTAGE_480V;
        gInvInfo.GPType = gInvInfo.GpTypeSet;
    }
    else if(500 > m_InvTypeSet) //690V                               //690V
    {
        pInvVolt  = (Uint *)gInvVoltageInfo690T;
        pInvCur = (Uint *)gInvCurrentTable690T;
        gInvInfo.InvType  = m_InvTypeSet - 400;
        gInvInfo.InvVoltageType = INV_VOLTAGE_690V;
        gInvInfo.GPType = gInvInfo.GpTypeSet;
    }
    else
    {
        pInvVolt  = (Uint *)gInvVoltageInfo1140T;
        pInvCur = (Uint *)gInvCurrentTable1140T;
        gInvInfo.InvType  = m_InvTypeSet - 500;
        gInvInfo.InvVoltageType = INV_VOLTAGE_1140V;
        gInvInfo.GPType = gInvInfo.GpTypeSet;
    }    
    
	gInvInfo.InvVolt       = *(pInvVolt + 0);  ///变频器电压
	gInvInfo.InvLowUdcStad = *(pInvVolt + 1);  ///未校正的欠压点
	gInvInfo.InvUpUDC      = *(pInvVolt + 2);  ///母线过压点
	gInvInfo.BaseUdc       = *(pInvVolt + 3);  ///母线电压基准
    minType                = *(pInvVolt + 4);  ///变频器允许的机型下限
    maxType                = *(pInvVolt + 5);  ///变频器允许的机型上限
    gInLose.ForeInvType    = *(pInvVolt + 6);  ///开始缺相保护的起始机型
    gUDC.uDCADCoff         = *(pInvVolt + 7);  ///AD采样值与实际值之间的对应系数(仅限690V及1140V机型)
    gVFPar.ovPointCoff     = *(pInvVolt + 8);  ///用于计算过压抑制点

	gInvInfo.InvOverVolADValue = (((long)gInvInfo.InvUpUDC + 400L)<<12)/625L;//防止电压采样系数设置太小而设置的过压点

	gInvInfo.InvType = (gInvInfo.InvType > maxType) ? maxType : gInvInfo.InvType;
	if(gInvInfo.InvType <= minType)
    {
        gInvInfo.GPType = 0;	                        //最小机型无法区分GP
        gInvInfo.InvType = minType;
	}

    if(gInvInfo.GPType == 0)    gInvInfo.InvTypeApply = gInvInfo.InvType;
    else                        gInvInfo.InvTypeApply = gInvInfo.InvType - 1;   //P型机采样电流低一挡
    
	gInvCurG  = *(pInvCur + gInvInfo.InvTypeApply - minType);		//电流采样使用的额定电流
    gInvCurP  = *(pInvCur + gInvInfo.InvType - minType);		//P型机使用的额定电流

	if(gMotorInfo.Power > 300)//电机功率大于30.0KW,电机电流1位小数点
	{
		gInvInfo.InvCurrent  = gInvCurG;
		gInvInfo.InvCurrForP = gInvCurP;

	}
	else
	{
		gInvInfo.InvCurrent  = gInvCurG * 10;
		gInvInfo.InvCurrForP = gInvCurP * 10;
	}


    if(gInvInfo.InvVoltageType == INV_VOLTAGE_220V)                             // 电流小数点的确定
    {   
        gMotorExtInfo.UnitCoff = (gInvInfo.InvType > 18) ? 10 : 1;
    }
    else
    {
        gMotorExtInfo.UnitCoff = (gInvInfo.InvType > 21) ? 10 : 1; 
    }
//功能传递机型不区分G\p类型，传递值全部为设定值
/*    
	if((0 != gInvInfo.GPType) && (22 == gInvInfo.InvType))
	{
        // 机型为22的P型机，电流应该是1位小数点，但是读取的采样电流是2位  
		gInvInfo.InvCurrent = (Ulong)gInvInfo.InvCurrent * 3264 >> 15;
    }
*/
//死区和死区补偿参数
	m_UData = (gInvInfo.InvTypeApply > 24) ? 24 : gInvInfo.InvTypeApply;
	m_UData = (m_UData < 12) ? 12 : m_UData;
    if(500 <= m_InvTypeSet)                //1140V死区和死区补偿量确定 2011.5.8 L1082
    {
        gDeadBand.DeadBand = DBTIME_1140V*gDeadBand.DeadTimeSet/10;          
        gDeadBand.Comp     = DCTIME_1140V*gDeadBand.DeadTimeSet/10;
    }
    else if(400 <= m_InvTypeSet)                //690V死区补偿和补偿量固定
    {
	    gDeadBand.DeadBand = gDeadBandTable[13];         //死区固定4.8us，补偿量2.5us
	    gDeadBand.Comp     = gDeadCompTable[13];
    }
    else
    {
	    gDeadBand.DeadBand = gDeadBandTable[m_UData - 12];
	    gDeadBand.Comp     = gDeadCompTable[m_UData - 12];
    }
	EALLOW;									//设置死区时间
	EPwm1Regs.DBFED = gDeadBand.DeadBand;
	EPwm1Regs.DBRED = gDeadBand.DeadBand;
	EPwm2Regs.DBFED = gDeadBand.DeadBand;
	EPwm2Regs.DBRED = gDeadBand.DeadBand;
	EPwm3Regs.DBFED = gDeadBand.DeadBand;
	EPwm3Regs.DBRED = gDeadBand.DeadBand;
	EDIS;
        
//启动ADC采样延迟时间
    #ifdef		DSP_CLOCK100
	gADC.DelayApply = gADC.DelaySet * 10;       // default: 0.5us
    #else
	gADC.DelayApply = gADC.DelaySet * 6;
    #endif

//计算电流系数和电压系数
	//电机电流太小的处理
	m_UData = gInvInfo.InvCurrent>>2;
	DINT;
	gMotorInfo.Current = (gMotorInfo.CurrentGet < m_UData) ? m_UData : gMotorInfo.CurrentGet;
	m_ULong = (((Ulong)gMotorInfo.Current)<<8) / gMotorInfo.CurrentGet;
	gMotorInfo.CurBaseCoff = (m_ULong > 32767) ? 32767 : m_ULong;
	EINT;
    
	//AD值32767对应变频器额定电流值的2倍 转换为电机额定电流的标么值表示(Q24)
	//AD转换值切换为电机标么值表示值的方法为: (AD/32767 * 2sqrt(2) * Iv/Im) << 24 *8
	// (1/32767 * 2sqrt(2) << 24) * 8 == 11586
	// CPU28035时，32767对应的电流值为: 2sqrt(2) *3.3/3.0 * Iv
/*
#ifdef TMS320F2808
    m_Long = ((long)gInvInfo.InvCurrent * 11586L)/gMotorInfo.Current;
#else
	m_Long = ((long)gInvInfo.InvCurrent * 12745L)/gMotorInfo.Current;
#endif
	gCurSamp.Coff = (m_Long * (long)gInvInfo.CurrentCoff) / 1000;

#ifdef TMS320F28035
    gUDC.uDCADCoff = (long)gUDC.uDCADCoff * 3300L / 3000;   // *1.1
#endif
	gUDC.Coff = ((Ulong)gUDC.uDCADCoff * (Ulong)gInvInfo.UDCCoff) / 1000;
*/

//计算不同分辨率的频率表示
    if( 0 == gExtendCmd.bit.FreqUint )      // unit: 1Hz
    {
        gMainCmd.si2puCoeff = 1;
        gMainCmd.pu2siCoeff = 100;
    }        
    else if(1 == gExtendCmd.bit.FreqUint)   // unit: 0.1Hz
    {
        gMainCmd.si2puCoeff = 10;
        gMainCmd.pu2siCoeff = 10;
    }
    else // 2 == frqUnit                    // unit: 0.01Hz
    {
        gMainCmd.si2puCoeff = 100;       // si 2 pu
        gMainCmd.pu2siCoeff = 1;         // pu 2 si
    }    

	///以50Hz为例,unit: 1Hz  0.1hz  0.01Hz
	///     FullFreq01: 7000 7000   7000	
	///       FullFreq: 70   700    7000	
	// 两种频率基准使用不同单位，先按 pu2siCoeff 或 si2puCoeff 对齐再加余量。
	gBasePar.FullFreq01 = (Ulong)gBasePar.MaxFreq * (Ulong)gMainCmd.pu2siCoeff + 2000;	//32767表示的频率值
	gBasePar.FullFreq =   gBasePar.MaxFreq + 20 * gMainCmd.si2puCoeff;	//频率基值
	gMotorInfo.FreqPer =  ((Ulong)gMotorInfo.Frequency <<15) / gBasePar.FullFreq;

    gMotorInfo.Motor_HFreq = gMotorInfo.FreqPer >> 1;
    gMotorInfo.Motor_LFreq = ((Ulong)gMotorInfo.FreqPer * 205) >>10;

    // 编码器一些常量的计算，节省cpu时间开销
    //gUVWPG.UvwPolesRatio = ((Ulong)gMotorExtInfo.Poles << 8) / gUVWPG.UvwPoles;    // Q8 电机
    gRotorTrans.PolesRatio = ((Ulong)gMotorExtInfo.Poles << 8) / gRotorTrans.Poles; // Q8
}

// // 运行中参数转换
// 换算运行状态相关参数。
void RunStateParChg2Ms()	
{
    //int     temp;
    // m_UData  参数换算的无符号暂存量。
    // tempU  计算中间值，按 ((Ulong)gMotorExtPer.I0 * gMotorInfo.FreqPer) / m_AbsFreq 求得。
    Uint    m_UData, tempU;
    // m_Long  计算中间值，按 (Ulong)gLineCur.CurPer * gMotorInfo.Current 求得。
    Ulong   m_Long;    
    // m_AbsFreq  计算中间值，按 abs(gMainCmd.FreqSyn) 求得。
    Uint    m_AbsFreq;
    //long    mCurM, mCurT;
     // tmpAmp  计算中间值，按 (long)gIAmpTheta.CurTmpM * gIAmpTheta.CurTmpM 求得。
     Ulong   tmpAmp;
	gIUVWQ12.U = (int)(gIUVWQ24.U>>12);				
	gIUVWQ12.V = (int)(gIUVWQ24.V>>12);
	gIUVWQ12.W = (int)(gIUVWQ24.W>>12);

    gIMTSetQ12.M = (int)(gIMTSetApply.M >> 12);
    gIMTSetQ12.T = (int)(gIMTSetApply.T >> 12);

	m_AbsFreq = abs(gMainCmd.FreqSyn);
    tempU = ((Ulong)gMotorExtPer.I0 * gMotorInfo.FreqPer) / m_AbsFreq;
    gMotorExtPer.IoVsFreq = (m_AbsFreq < gMotorInfo.FreqPer) ? gMotorExtPer.I0 : tempU;
      
    //计算线电流
    gIAmpTheta.CurTmpM = abs(gIMTQ12.M);
    gIAmpTheta.CurTmpT = abs(gIMTQ12.T);
    tmpAmp = (long)gIAmpTheta.CurTmpM * gIAmpTheta.CurTmpM;
    tmpAmp += (long)gIAmpTheta.CurTmpT * gIAmpTheta.CurTmpT;
    gIAmpTheta.Amp = (Uint)qsqrt((Ulong)tmpAmp);
    //...................................计算线电流
    if((gMainCmd.Command.bit.StartDC == 1) || 
       (gMainCmd.Command.bit.StopDC == 1))	/****直流制动状态表示电流放大处理****/
    {
        gIAmpTheta.Amp = ((Ulong)gIAmpTheta.Amp * 5792)>>12;  ///*1.414
    }
	gLineCur.CurPer = Filter2(gIAmpTheta.Amp, gLineCur.CurPer);   
	gLineCur.CurPerFilter += gLineCur.CurPer - (gLineCur.CurPerFilter>>7);  ///	gLineCur.CurPer<<7

	// 计算变频器额定电流为基值的标么值电流
	m_Long = (Ulong)gLineCur.CurPer * gMotorInfo.Current;
	//gLineCur.CurBaseInv = m_Long/gInvInfo.InvCurrentOvload;
	gLineCur.CurBaseInv = m_Long/gInvInfo.InvCurrForP;
    
    // 同步机 用于死区补偿
    gDeadBand.InvCurFilter = Filter2(gLineCur.CurBaseInv, gDeadBand.InvCurFilter);
	
	m_UData = abs(gMainCmd.FreqSyn);                                  
	gMainCmd.FreqReal = ((Ullong)m_UData * gBasePar.FullFreq01 + (1<<14))>>15;  ///实际输出频率,非标幺
    gMainCmd.FreqRealFilt += (gMainCmd.FreqReal>>4) - (gMainCmd.FreqRealFilt>>4);
	
    m_UData = abs(gMainCmd.FreqDesired);
    gMainCmd.FreqDesiredReal = ((Ullong)m_UData * gBasePar.FullFreq01 + (1<<14))>>15;  ///实际目标频率,非标幺

    // 给定可带方向，使用有符号宽乘积并在右移 15 位之前加入半个量化单位。
    gMainCmd.FreqSetReal = ((llong)gMainCmd.FreqSet * (llong)gBasePar.FullFreq01 + (1<<14))>>15;  ///实际设定频率,非标幺
    gMainCmd.FreqSetBak = gMainCmd.FreqSet;
    
	// 欠压点可根据功能码调整
	#if (SOFTSERIES == CM630SOFT)
	//gInvInfo.InvLowUDC = gInvInfo.LowUdcCoff;
	gInvInfo.InvLowUDC = (gInvInfo.LowUdcPointSet<3000)?3000:gInvInfo.LowUdcPointSet;
    #else
	//欠压点
	//MD380欠压点由百分比修改为实际值，比制动电阻电压高,A5-07
	//默认开启电压:220V:200V,380V:350V,480V:350V,660V:650V,1140V:1100
	m_UData = (long)gInvInfo.InvLowUdcStad * 35>>6;//欠压点下限值为默认值的55%
	gInvInfo.InvLowUDC = (gInvInfo.LowUdcPointSet<m_UData)?m_UData:gInvInfo.LowUdcPointSet;     
	#endif

// 调谐时两相增益处理
    if(gMainStatus.RunStep == STATUS_GET_PAR)
	{
		gUVCoff.UDivV = 4096;
	}
	else
	{
		//gUVCoff.UDivV = ((Ulong)gUVCoff.UDivVGet<<12)/1000;
        gUVCoff.UDivV = (Ulong)gUVCoff.UDivVGet * 4160L >> 10; // Q12
	}
    
// 根据母线电压计算最大输出相电压
    //当电机额定电压很小时，有可能溢出，需要特别处理	  
	//m_UData = gUDC.uDCBigFilter;//Min(gUDC.uDCBigFilter,gInvInfo.BaseUdc);
	///理论最大相电压有效值为:Udc/(sqrt(2)*sqrt(3)),母线电压是0.1V为单位,电机电压是1V,使用相电压为基值,Q12格式
	///2^12*srqt(3)/(10*sqrt(2)*srqt(3)*100)=371>>7;
	m_UData = (long)gUDC.uDCShow* 371L/gMotorInfo.Votage;
	gOutVolt.MaxOutVolt  = m_UData * ((long)gOutVolt.OverModleCoff + 100)>>7;///Q12///过调制电压提升值,F0-25(3,0~10)
	gOutVolt.MaxOutVoltPer = gOutVolt.MaxOutVolt;//((u32)gOutVolt.MaxOutVolt<<12)/(gMotorInfo.Votage*10); /*电流环上限*/	
	gOutVolt.LimitOutVolt = gOutVolt.MaxOutVolt - ((u32)gOutVolt.MaxOutVolt * (u32)gPmFluxWeak.FluxWeakDepth)/100;///F3-33(0~50)
	gOutVolt.LimitOutVoltPer = gOutVolt.LimitOutVolt;//((u32)gOutVolt.LimitOutVolt<<12)/(gMotorInfo.Votage*10); /*励磁电流调整电压*/
//*************************************************************//LJH1917
    if((gMainCmd.Command.bit.Start == 0)
        &&(MOTOR_TYPE_PM == gMotorInfo.MotorType))
    {
        gBrake.DelayClose ++;
    }
    gBrake.Ontimetotal++;
	if(gBrake.Ontimeset == 0)
	{
	    gBrake.Ontimetotal = 0;
	}
	if(gBrake.Ontimetotal > ((Ulong)gBrake.Ontimeset * 500))
	{
//		gError.ErrorCode.all |= ERROR_BRAKE_DETECT;//zzb160719
	}
//*************************************************************//
// VF 过励磁处理
    gVarAvr.CoffApply = gVFPar.VFOverExc;
   
// 同步机相关参数特殊处理 
	if(MOTOR_TYPE_PM == gMotorInfo.MotorType)
	{
        if(IDC_SVC_CTL == gMainCmd.Command.bit.ControlMode)
        {
            switch(gPmsmRotorPosEst.SvcLowSpeedMode)  ///P0-04(0,0~1) 
            {
                case 1:
					///实际频率低于2Hz && 目标频率低于0.2Hz, 生效
                    if((gMainCmd.FreqReal < gPmsmRotorPosEst.BrakeFreq) && (gMainCmd.FreqDesiredReal < 20))  
                    {
                        gPmsmRotorPosEst.BrakeFlagD = 1;
                    }
					///实际频率高于2.2Hz || 目标频率高于0.8Hz, 撤销
                    if((gMainCmd.FreqReal > (gPmsmRotorPosEst.BrakeFreq + 200)) || (gMainCmd.FreqDesiredReal > 80))
                    {
                        gPmsmRotorPosEst.BrakeFlagD = 0;
                    }
                    break;

                case 2:
                    if(gMainCmd.FreqReal < gPmsmRotorPosEst.BrakeFreq)
                    {
                        gPmsmRotorPosEst.BrakeFlagD = 1;
                    }
                    else if(gMainCmd.FreqReal > (gPmsmRotorPosEst.BrakeFreq + 200))   // 2.0Hz滞环
                    {
                        gPmsmRotorPosEst.BrakeFlagD = 0;        // 存在一个问题,加速时，由于低速没有跟踪速度给定，一旦进入正常速度环，转矩
                                                                //给定会迅速增大，导致加速过程不平滑
                    }
                    break;

                default:
                    if((1 == gMainCmd.Command.bit.StartDC) || (1 == gMainCmd.Command.bit.StopDC))
                    {
                        gCtrMotorType = DC_CONTROL;
                    }
					else if(gMainStatus.RunStep != STATUS_GET_PAR)
					{
						gCtrMotorType = (CONTROL_MOTOR_TYPE_ENUM)(gMainCmd.Command.bit.ControlMode + 10);  ///chzq	
					}
                    gPmsmRotorPosEst.BrakeFlagD = 0;
                    break;
            }
        }
        else
        {
            if((1 == gMainCmd.Command.bit.StartDC) || (1 == gMainCmd.Command.bit.StopDC))
            {
                gCtrMotorType = DC_CONTROL;
            }
			else if(gMainStatus.RunStep != STATUS_GET_PAR)
			{
				gCtrMotorType = (CONTROL_MOTOR_TYPE_ENUM)(gMainCmd.Command.bit.ControlMode + 10);  ///chzq	
			}
        }


    
        // 转换功能设定的编码器零点位置角
        //gIPMPos.RotorZero = ((Ulong)gIPMPos.RotorZeroGet<<16)/3600;
		if((TUNE_STEP_NOW == PM_EST_WITH_LOAD)&&(gPGData.PGType == PG_TYPE_RESOLVER)) 
		{
		    ;
		}
		else
		{
	        gIPMPos.RotorZero = (Ulong)gIPMPos.RotorZeroGet * 18641L >> 10;  ///18.2
		}
		
        //gUVWPG.UvwZeroPhase = (Ulong)gUVWPG.UvwZeroPhase_deg * 18641L >> 10;
        gUVWPG.UvwZeroPos = gUVWPG.UvwZeroPos_deg * 18641L >> 10;
        gUVWPG.UvwZIntErr_deg = (long)gUVWPG.UvwZIntErr * 180L >>15;
        gIPMPosCheck.UvwStopErr_deg = (long)gIPMPosCheck.UvwStopErr *180L >>15;
        gIPMPos.AbzErrPos_deg = (long)gIPMPos.AbzErrPos * 180L >>15;
        #if 0
        tempU = gUVWPG.UVWAngle + gUVWPG.UvwZeroPos;
        gUVWPG.UvwRealErr_deg = (int)(gIPMPos.RotorPos - tempU) * 180L >>15;
        #endif
        
        // 手动修改零点位置角时需要响应, 旋变会自动计算
        if(gPGData.PGMode == 0 && gMainStatus.ParaCalTimes == 1 && // 已经上电
            gMainStatus.RunStep != STATUS_GET_PAR &&
            gIPMPos.ZeroPosLast != gIPMPos.RotorZero)
        {
            tempU = gIPMPos.RotorZero - gIPMPos.ZeroPosLast;
            
            SetIPMPos(gIPMPos.RotorPos + tempU);
        }   
        gIPMPos.ZeroPosLast = gIPMPos.RotorZero;
        gPmDecoup.EnableDcp = 0;          
	}

    //编码器反馈方向矫正
	if(gCtrMotorType != RUN_SYNC_TUNE)
	{
	    EQepRegs->QDECCTL.bit.SWAP = gPGData.SpeedDir;
	}



// 电流电压校正系数实时计算，方便调试
	//AD值32767对应变频器额定电流值的2倍,转换为电机额定电流的标么值表示(Q24)
	//AD转换值切换为电机标么值表示值的方法为: (AD/32767 * 2sqrt(2) * Iv/Im) << 24 *8
	// (1/32767 * 2sqrt(2) << 24) * 8 == 11586
	// CPU28035时，32767对应的电流值为: 2sqrt(2) *3.3/3.0 * Iv
	m_Long = ((long)gInvInfo.InvCurrent * 12745L)/gMotorInfo.Current;  ///11586*1.1=12745
	gCurSamp.Coff = (m_Long * (Ulong)gInvInfo.CurrentCoff) * 33 >>15;  //33/32768~=0.001
	
#if((SOFTSERIES == CM530SOFT)||(SOFTSERIES == CM510SOFT)||(SOFTSERIES == CM500SOFT))
	if(gInvInfo.InvTypeSet < 100)//380V,>=18.5KW反向
	{
		if(gInvInfo.InvTypeApply > 16)  
		{
		   gCurSamp.Coff = -gCurSamp.Coff;
		}
	}
	else if(gInvInfo.InvTypeSet < 200)//三相220V,>=9KW反向
	{
		if(gInvInfo.InvTypeApply > 13)  
		{
		   gCurSamp.Coff = -gCurSamp.Coff;
		}
	} 
	else if(gInvInfo.InvTypeSet > 300)//690V
	{
		gCurSamp.Coff = -gCurSamp.Coff;
	}
#else //CM610
	   gCurSamp.Coff = -gCurSamp.Coff;
#endif

	if(gInvInfo.InvTypeSet > 300)//690V
	{
		gUDC.Coff = (Ulong)gUDC.uDCADCoff * gInvInfo.UDCCoff * 36 >>15;  /// *1.1
	}
	else
	{
		gUDC.Coff = (Ulong)10 * gInvInfo.UDCCoff + 50;  /// *3.3V->1000V->1005V	   	
	}
	//制动点电压
	//默认开启电压:220V:360V; 380V:690V; 480V:800V; 660V:1160V; 1140V:1850
 	gBrake.VoltageLim 	  = Max(gBrake.VoltageSet,gInvInfo.BaseUdc);  ///L2-04(690.0,330.0~1200.0)  
	
	//过压抑制点
	//MD380过压抑制点由百分比修改为实际值,比制动电阻电压至少高20V
	//默认开启电压:220V:380V; 380V:760V; 480V:850V; 660V:1250V; 1140V:1900
	m_UData = (Ulong)gInvInfo.InvUpUDC * 62>>6;//上限值为过压点的0.97
	m_UData = (gVFPar.VFOverVdcLimitPoint > m_UData) ? m_UData : gVFPar.VFOverVdcLimitPoint;///F9-04(760.0,200.0~1200.0)
	m_UData = (gInvInfo.BaseUdc > m_UData) ? gInvInfo.BaseUdc : m_UData;
	gOvUdc.Limit = (m_UData < (gBrake.VoltageLim+200)) ? (gBrake.VoltageLim+200) : m_UData;///至少高于制动电阻电压20V

}

/***************************************************************
参数计算程序：处理0.5Ms循环中，功能传递的参数，完成参数转换、运行参数准备等工作
1. update gCtrMotorType;
2. measure speed ;
*************************************************************/
// 刷新快速控制使用的系统参数。
void SystemParChg05Ms()
{    
// 电机类型更改
    if(gMotorInfo.LastMotorType != gMotorInfo.MotorType)
    {
        gMotorInfo.LastMotorType = gMotorInfo.MotorType;

        gPGData.PGType = PG_TYPE_NULL;     // 电机类型修改后，重新初始化编码器
    }
    
// PG卡类型更改
    if(gPGData.PGType != (PG_TYPE_ENUM_STRUCT)gPGData.PGTypeGetFromFun)
    {
        gPGData.PGType = (PG_TYPE_ENUM_STRUCT)gPGData.PGTypeGetFromFun;
        ReInitForPG();

        gIPMInitPos.Flag = 0;
    }
    
// QEP测速的处理 -- 选择QEP
	if(gPGData.QEPIndex != (QEP_INDEX_ENUM_STRUCT)gExtendCmd.bit.QepIndex)
	{
        gPGData.QEPIndex = (QEP_INDEX_ENUM_STRUCT)gExtendCmd.bit.QepIndex;
                
        if(gPGData.QEPIndex == QEP_SELECT_1) // 本地PG卡测速
        {
            EQepRegs = (struct EQEP_REGS *)&EQep1Regs;
            EALLOW;
            PieVectTable.EQEP1_INT = &PG_Zero_isr;
            PieCtrlRegs.PIEIER5.bit.INTx1 = 1;
            SysCtrlRegs.PCLKCR1.bit.EQEP1ENCLK = 1;
            EDIS;
        }
        #ifdef TMS320F2808                      // 28035 只有一个QEP
        if(gPGData.QEPIndex == QEP_SELECT_2)
        {
            EQepRegs = (struct EQEP_REGS *)&EQep2Regs;
            EALLOW;
            PieVectTable.EQEP2_INT = &PG_Zero_isr;
            PieCtrlRegs.PIEIER5.bit.INTx2 = 1;
            SysCtrlRegs.PCLKCR1.bit.EQEP2ENCLK = 1;
            EDIS;
        }
        #endif        
        InitSetQEP();        
    }    

    if(MOTOR_TYPE_PM != gMotorInfo.MotorType ||     // 异步机
        gPGData.PGMode != 0)                        // 绝对位置编码器 -- 旋变
    {
        EALLOW;
        (*EQepRegs).QEINT.all = 0x0;  //取消QEP的I信号中断
        EDIS;
    }
    else
    {
        EALLOW;
        (*EQepRegs).QEINT.all = 0x0400; //绝对位置编码器是否需要该中断?
        EDIS;
    }
}

/*************************************************************
	同步电机、异步电机参数变换(运行时不转换)
	
*************************************************************/
// 把电机铭牌及模型参数换算到控制尺度。
void ChangeMotorPar(void)
{
	// m_UData  参数换算的无符号暂存量。
	// m_BaseL  计算中间值，按 ((Ulong)gMotorInfo.Votage * 3678)/gMotorInfo.Current 求得。
	Uint m_UData,m_BaseL;
	// m_Ulong  写入值来自 (((Ulong)gMotorExtInfo.L1<<11) + m_BaseL)>>1。
	Ulong m_Ulong;
	//Uint m_AbsFreq;
	
	//....计算电机极对数,p=60*f/n
	m_Ulong = (((Ullong)gMotorInfo.Frequency * (Ullong)gMainCmd.pu2siCoeff * 19661L)>>15);  ///19661/2^15=0.6
	gMotorExtInfo.Poles = (m_Ulong + (gMotorExtInfo.Rpm>>1)) / gMotorExtInfo.Rpm;
	
	//电感基值为：阻抗基值/2*pi*最大频率
	//(100*10000/sqrt(3)/2*pi*50)*2=3676
	///100*100*10000/(sqrt(3)*2*pi) <<1 = 3676*5000 (Q1,0.1mH)
	m_BaseL = ((Ulong)gMotorInfo.Votage * 3678)/gMotorInfo.Current;  ///Q1
	m_BaseL = ((Ulong)m_BaseL * 5000)/gBasePar.FullFreq01;
	
	if(MOTOR_TYPE_PM != gMotorInfo.MotorType)
	{
		//阻抗基值为相电压/相电流,电阻标么值Q16格式
		// sqrt(3)/1000/100 <<16 = 18597 >>14
		m_UData = ((Ulong)gMotorExtInfo.R1 * (Ulong)gMotorInfo.Current)/gMotorInfo.Votage;	
		gMotorExtPer.R1 = ((Ulong)m_UData * 18597)>>14; 				// 异步机定子电阻
		
		m_UData = ((Ulong)gMotorExtInfo.R2 * (Ulong)gMotorInfo.Current)/gMotorInfo.Votage;	
		gMotorExtPer.R2 = ((Ulong)m_UData * 18597)>>14; 				// 异步机定子电阻

		gMotorExtInfo.L1 =	gMotorExtInfo.LM + ((Ulong)gMotorExtInfo.L0 * 102 >> 10);
		gMotorExtInfo.L2 = gMotorExtInfo.L1;

		m_Ulong = (((Ulong)gMotorExtInfo.L1<<11) + m_BaseL)>>1; 	
		gMotorExtPer.L1 = m_Ulong/m_BaseL;
		gMotorExtPer.L2 = gMotorExtPer.L1;							//定子、转子电感标么值Q9格式
		m_Ulong = (((Ulong)gMotorExtInfo.LM<<11) + m_BaseL)>>1;
		gMotorExtPer.LM = m_Ulong/m_BaseL;							//漏感标么值Q14格式
		gMotorExtPer.L0 = (gMotorExtPer.L1 - gMotorExtPer.LM)<<5;

		gMotorExtPer.I0 = (((Ulong)gMotorExtInfo.I0)<<12)/gMotorInfo.Current;	//空载电流

		m_Ulong = 4096L * 4096L - (long)gMotorExtPer.I0 * gMotorExtPer.I0;
		gMotorExtPer.ItRated = qsqrt(m_Ulong);
		gPowerTrq.rpItRated = (1000L<<12) / gMotorExtPer.ItRated;
		//0.01Hz为单位的额定转差率
		//m_Ulong = ((Ulong)gMotorExtInfo.Rpm * gMotorExtInfo.Poles * 100L)/60;
		m_Ulong = gMotorExtInfo.Rpm * gMotorExtInfo.Poles * 6830L >> 12;
		gMotorExtInfo.RatedComp = (Ulong)gMotorInfo.Frequency * gMainCmd.pu2siCoeff - m_Ulong;
								  
		//标么化的额定转差率	   
		gMotorExtPer.RatedComp = ((long)gMotorExtInfo.RatedComp << 15)/gBasePar.FullFreq01; 
	}
	else	// PMSM
	{
		///阻抗基值:相电压/相电流,电流:0.01A,电压:1V,电阻:0.001欧姆
		m_UData = ((Ulong)gMotorExtInfo.RsPm* (Ulong)gMotorInfo.Current)/gMotorInfo.Votage;	
		gMotorExtPer.RsPm = ((Ulong)m_UData * 18597)>>14;  //Q16  ///sqrt(3)/1000/100 <<16 = 18597 >>14

		///电感:0.01mH(0.00001H)
		m_Ulong = (((Ulong)gMotorExtInfo.LD <<15) + m_BaseL) >>1;
		gMotorExtPer.LD = m_Ulong / m_BaseL / 10;					///Q14-Q1=Q13, 0.01mH
		m_Ulong = (((Ulong)gMotorExtInfo.LQ <<15) + m_BaseL) >>1;
		gMotorExtPer.LQ = m_Ulong / m_BaseL / 10;					// 同步机q轴电感Q13

		// 计算同步机转子磁链(phi=e/w)
		m_Ulong = ((long)gMotorExtInfo.BemfVolt <<12) / (gMotorInfo.Votage );	   // Q12
		//gMotorExtPer.EMF = (u16)m_Ulong * 10;
		gMotorExtPer.FluxRotor = (m_Ulong << 15) / gMotorInfo.FreqPer;  // Q12

		//gMotorExtPer.ItRated = 4096L;
		//gPowerTrq.rpItRated = (1000L<<12) / gMotorExtPer.ItRated;
		gPowerTrq.rpItRated = 1000;
		gMotorExtInfo.RatedComp=0;
	}
	  
}

// // 变频器输出功率、转矩计算
// 计算变频器功率相关量。
void InvCalcPower(void)
{
    // m_Long  写入值来自 (m_Long * (s32)gPowerTrq.Cur_T)>>12。
    // m_PowerN  计算中间值，按 ((long)gMotorInfo.Current * gMotorInfo.Votage) >> 10 求得。
    long m_Long,m_PowerN;
   
	gPowerTrq.anglePF = Filter16(abs(gIAmpTheta.PowerAngle), gPowerTrq.anglePF);
    gPowerTrq.anglePF = (gMainStatus.StatusWord.bit.StartStop) ? gPowerTrq.anglePF : 0; 
	
	if(gPowerTrq.ShowMode == 1)   // 旧的输出功率显示方法
	{
	    gPowerTrq.Cur_Ft4 = Filter16(gLineCur.CurPer, gPowerTrq.Cur_Ft4);
	    gPowerTrq.Volt_Ft4 = Filter16(gOutVolt.VoltApply,gPowerTrq.Volt_Ft4);  // 对输出电压进行滤波，使显示的功率更平稳
	    gPowerTrq.InvPowerPU = (1732L * (long)gPowerTrq.Volt_Ft4 /1000L) * gPowerTrq.Cur_Ft4 >> 12;
	    gPowerTrq.InvPowerPU = (long)gPowerTrq.InvPowerPU * qsin(16384 - gPowerTrq.anglePF) >> 15;

		//m_PowerN = ((long)gMotorInfo.Current * gMotorInfo.Votage)/1000;
	    m_PowerN = ((long)gMotorInfo.Current * gMotorInfo.Votage) >> 10;
	    m_PowerN = (gInvInfo.InvTypeApply >= 22) ? m_PowerN : (m_PowerN*409L>>12);   // 0.01->0.1
		gPowerTrq.InvPower_si= ((long)gPowerTrq.InvPowerPU * m_PowerN) >> 12;    	
    }
	else                    // 修改后的输出功率计算方法
	{
		gRotorSpeed.SpeedBigFilter = Filter64(gRotorSpeed.SpeedApply,gRotorSpeed.SpeedBigFilter);
		gPowerTrq.Cur_T = Filter256(gIMTSetQ12.T,gPowerTrq.Cur_T);
	    m_Long = ((s32)gRotorSpeed.SpeedBigFilter << 15) / (s32)gMotorInfo.FreqPer;
		m_Long = (m_Long * (s32)gPowerTrq.Cur_T)>>12;
		gPowerTrq.InvPower_si= (m_Long * (s32)gMotorInfo.Power) >> 15;    	
	}

    gPowerTrq.InvPower_si = (gMainStatus.StatusWord.bit.StartStop) ? gPowerTrq.InvPower_si : 0;
	gPowerTrq.InvPower_si =  __IQsat(gPowerTrq.InvPower_si,(s16)gMotorInfo.Power,-((s16)gMotorInfo.Power));    
    
    gPowerTrq.TrqOutMotorPu = (long)gLineCur.CurTorque * gPowerTrq.rpItRated >> 12;
    gPowerTrq.TrqOutInvPu      = (long)gLineCur.CurTorque * (long)gMotorInfo.Current / ((long)gInvInfo.InvCurrent * 4);
	
    gPowerTrq.TrqOutHoAndFo_pu = (gIMTSetApply.T>>12) *  1000L >> 12;
    gPowerTrq.TrqOutMotorPu = (gMainStatus.StatusWord.bit.StartStop) ? gPowerTrq.TrqOutMotorPu : 0;       // 停机状态特殊处理
    gPowerTrq.TrqOutHoAndFo_pu = (gMainStatus.StatusWord.bit.StartStop) ? gPowerTrq.TrqOutHoAndFo_pu : 0; // 停机状态特殊处理 
}
#if 0
// 在线修正定子电阻参数。
void RsOnLineAdjust(void)
{  
	if((SYNC_SVC == gCtrMotorType)
		&&(gTestDataReceive.TestData16)
		&&((abs(gIMTSetQ12.T)==gAsr.NegTorqueLimit)||(abs(gIMTSetQ12.T)==gAsr.NegTorqueLimit))
		&&((int32)gRotorSpeed.SpeedApply*gMainCmd.FreqSetApply<-abs((int32)gRotorSpeed.SpeedApply*gMainCmd.FreqSetApply>>1)))
		{
			gMotorExtPer.RsPm=gMotorExtPer.RsPm-(gMotorExtPer.RsPm>>3);	//定子电阻太大(2倍以上)，会以转矩限幅电流反转人为减小定子电阻
		}
	gMotorExtPer.RsPm=Max(gMotorExtPer.RsPm,10);    
}
#endif

