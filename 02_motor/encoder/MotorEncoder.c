// 编码器初始化、方向判断与转子位置换算。
// 方向判定使用多次位置变化，速度滤波另见 MotorSpeed.c。
 /***************************************************************
文件功能： 所有编码器测速的处理，ABZ, UVW信号，旋变
文件版本： 
最新更新： 
	
****************************************************************/
// 说明:
//2808的gpio20-23可以配置为QEP用作编码器测速，也可以配置为spiC用作旋变测速， 在更改时需要初始化其gpio的复用；
//28035的gpio20-23可以配置为QEP，或者gpio口，用模拟旋变测速，需要注意区分；

#include "MotorEncoder.h"
#include "MotorPmsmMain.h"
#include "MotorPmsmParEst.h"
#include "MotorVCInclude.h"
#include "SubPrgInclude.h"

// 全局变量定义 
volatile struct EQEP_REGS       *EQepRegs;      // QEP 指针

//PG_DATA_STRUCT			gPGData;        // 编码器公用结构体
IPM_UVW_PG_STRUCT       gUVWPG;         // UVW编码器的数据结构
IPM_PG_DIR_STRUCT       gPGDir;         // 辨识编码器接线方式的结构体
//ROTOR_SPEED_STRUCT		gRotorSpeed;    // 编码器反馈速度数据结构 
ROTOR_TRANS_STRUCT		gRotorTrans;    // 旋转变压器速度位置反馈数据
BURR_FILTER_STRUCT		gSpeedFilter;   // 速度反馈滤波结构
// gSpeedLine  速度处理的线性换算参数。
CUR_LINE_STRUCT_DEF		gSpeedLine;	    // ..

Uint const gUVWAngleTable[6] = {        // UVW 角度编码表格
    //001                //010               //011
    (330*65536L/360), (210*65536L/360),	(270*65536L/360), 
    //100                //101                //110
    (90 *65536L/360), (30 *65536L/360), (150*65536L/360)       
};

// // 内部函数声明
void SpeedSmoothDeal( ROTOR_SPEED_SMOOTH * pSpeedError,int iSpeed );
void RotorTransCalVel_old(void);
u16 GetRotorTransPos();
/*************************************************************
    旋变硬件接口的初始化， 2808 和28035不一样
*************************************************************/
// 初始化旋变位置接口。
void InitRtInterface(void)
{
    EALLOW;
	// 28035 需要使用IO口模拟串口通讯
#if 0
    GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 0;        // REDVEL\  ->
    GpioCtrlRegs.GPAMUX2.bit.GPIO21 = 0;        // SO       <-
    GpioCtrlRegs.GPAMUX2.bit.GPIO23 = 0;        // SCLK     ->

    GpioCtrlRegs.GPAQSEL2.bit.GPIO20 = 0x0;              //滤波设定  
    GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 0x0;              //滤波设定  
    GpioCtrlRegs.GPAQSEL2.bit.GPIO23 = 0x0;              //滤波设定  
    GpioCtrlRegs.GPACTRL.bit.QUALPRD2 = 0x00; //PULS_IN滤波时间5*5*20ns = 300ns，端口滤波会造成静差

    GpioCtrlRegs.AIOMUX1.bit.AIO10 = 0;         // SAMPLE    AIO-port ->
    GpioCtrlRegs.AIOMUX1.bit.AIO12 = 0;         // RD\       AIO-port ->

    GpioCtrlRegs.GPADIR.bit.GPIO20 = 1;         // 
    GpioCtrlRegs.GPADIR.bit.GPIO21 = 0;         // 
    GpioCtrlRegs.GPADIR.bit.GPIO23 = 1;         //
    GpioCtrlRegs.AIODIR.bit.AIO10 = 1;
    GpioCtrlRegs.AIODIR.bit.AIO12 = 1;

    ROTOR_TRANS_RDVEL = 1;                      // 一直选择读取位置
#else
//CM580旋变配置端端口
//GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 0;		// REDVEL\	->
//端口功能选择
    GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 0;  // 编码器AX SO位置信号 input
	GpioCtrlRegs.GPAMUX2.bit.GPIO26 = 0;		// 	AD2S1210 旋变片选信号	->RD
	GpioCtrlRegs.GPBMUX1.bit.GPIO39 = 0;    //AD2S1210旋变  SAMPLE普通IO口 out 
	GpioCtrlRegs.GPBMUX1.bit.GPIO42 = 0;   // AD2S1210旋变      SCLK->
	GpioCtrlRegs.GPBMUX1.bit.GPIO43 = 0;  //AD2S1210旋变  SDI信号
	
	//GpioCtrlRegs.GPAQSEL2.bit.GPIO20= 0x0;			     //滤波设定
	//GpioCtrlRegs.GPAQSEL2.bit.GPIO26= 0x0; 			 //滤波设定  
	//GpioCtrlRegs.GPBQSEL1.bit.GPIO39= 0x0; 			 //滤波设定  
	//GpioCtrlRegs.GPBQSEL1.bit.GPIO42 =0x0; 			 //滤波设定
	//GpioCtrlRegs.GPBQSEL1.bit.GPIO43= 0x0; 			 //滤波设定  
	//GpioCtrlRegs.GPACTRL.bit.QUALPRD2 = 0x00; //PULS_IN滤波时间5*5*20ns = 300ns，端口滤波会造成静差
	//GpioCtrlRegs.GPBCTRL.bit.QUALPRD0= 0x00; //PULS_IN滤波时间5*5*20ns = 300ns，端口滤波会造成静差

	//GpioCtrlRegs.AIOMUX1.bit.AIO10 = 0; 		// SAMPLE	 AIO-port ->
	//GpioCtrlRegs.AIOMUX1.bit.AIO12 = 0; 		// RD\		 AIO-port ->
//初始化端口置一
	GpioDataRegs.GPADAT.bit.GPIO20   = 1;	// // 编码器AX SO位置信号 input
	GpioDataRegs.GPADAT.bit.GPIO26   = 1;		// 	AD2S1210 旋变片选信号	->RD
	GpioDataRegs.GPBDAT.bit.GPIO39   = 1;    //AD2S1210旋变  SAMPLE普通IO口 out 
	GpioDataRegs.GPBDAT.bit.GPIO42   = 1;// AD2S1210旋变      SCLK->
	GpioDataRegs.GPBDAT.bit.GPIO43   = 1;//AD2S1210旋变  SDI信号
//端口方向选?
	GpioCtrlRegs.GPADIR.bit.GPIO20   = 0;	// 编码器AX SO位置信号 input
	GpioCtrlRegs.GPADIR.bit.GPIO26  = 1;	//AD2S1210 旋变片选信号,out
	GpioCtrlRegs.GPBDIR.bit.GPIO39=  1;  //AD2S1210旋变  SAMPLE普通IO口 out 
	GpioCtrlRegs.GPBDIR.bit.GPIO42=  1;  //AD2S1210旋变SCLK out
	GpioCtrlRegs.GPBDIR.bit.GPIO43 = 1; //AD2S1210旋变  SDI信号 out
#endif

    EDIS;
}


/*************************************************************
	设置QEP接口
*************************************************************/
// 设置正交编码器计数与捕获参数。
void InitSetQEP(void)
{  
	/****************新测速修改，wyk******************/
	EALLOW;
	(*EQepRegs).QEPCTL.all = 0;
	(*EQepRegs).QDECCTL.all = 0;
	(*EQepRegs).QEPCTL.bit.PCRM = 1;
	(*EQepRegs).QEPCTL.bit.QPEN = 1;
	(*EQepRegs).QEPCTL.bit.QCLM = 0;
	(*EQepRegs).QEPCTL.bit.IEL = 1;

	(*EQepRegs).QPOSCTL.all = 0;

    (*EQepRegs).QCAPCTL.all = 0;
	(*EQepRegs).QCAPCTL.bit.CEN = 0;
	(*EQepRegs).QCAPCTL.bit.CCPS = 3;		//CAP时钟周期为10*4ns
    (*EQepRegs).QCAPCTL.bit.UPPS = 0;	
	(*EQepRegs).QCAPCTL.bit.CEN = 1;
	(*EQepRegs).QPOSCNT = 0;
	// 位置计数器使用完整的 32 位范围，后续位置差可能跨越计数器回绕点。
	(*EQepRegs).QPOSMAX = 0xFFFFFFFF;

	(*EQepRegs).QEINT.all = 0;
	(*EQepRegs).QCLR.all = 0x0FFF;			//清除中断标志

	(*EQepRegs).QCTMR = 0;
	(*EQepRegs).QEPSTS.bit.COEF = 0;
	(*EQepRegs).QEPSTS.bit.CDEF = 0;

	EDIS;

	ResetSpeedGetReg();
	/****************end***********************/
}

//**************************************************************************
// 修改PG卡类型后，需要重新初始化部分外设

//**************************************************************************
// 切换编码器参数后重建反馈状态。
void ReInitForPG(void)
{
    switch(gPGData.PGType)
    {
        case PG_TYPE_UVW:
            gPGData.PGMode = 0;
            EALLOW;
            GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 1;    //eQEP1A
            GpioCtrlRegs.GPAMUX2.bit.GPIO21 = 1;    //eQEP1B
            GpioCtrlRegs.GPAMUX2.bit.GPIO23 = 1;    //eQEP1I
            GpioCtrlRegs.GPAQSEL2.bit.GPIO20 = 0x2;              //滤波设定  
   			GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 0x2;              //滤波设定  
            GpioCtrlRegs.GPAQSEL2.bit.GPIO23 = 0x2;              //滤波设定  
			GpioCtrlRegs.GPACTRL.bit.QUALPRD2 = 0x01; //PULS_IN滤波时间5*5*20ns = 300ns，端口滤波会造成静差
        #ifdef TMS320F2808
            GpioCtrlRegs.GPAMUX2.bit.GPIO24 = 2;    //eQEP2A
            GpioCtrlRegs.GPAMUX2.bit.GPIO25 = 2;    //eQEP2B
            GpioCtrlRegs.GPAMUX2.bit.GPIO26 = 2;    //eQEP2I
        #endif   
        #ifdef TMS320F28035
            GpioCtrlRegs.AIOMUX1.bit.AIO6  = 2;     // ad uvw信号
            GpioCtrlRegs.AIOMUX1.bit.AIO10 = 2;
            GpioCtrlRegs.AIOMUX1.bit.AIO12 = 2;
        #endif
            EDIS;            
            break;
            
        case PG_TYPE_SPECIAL_UVW:
            gPGData.PGMode = 0;
            break;
            
        case PG_TYPE_RESOLVER:      // 区分2808和28035进行配置
            gPGData.PGMode = 1;
            EALLOW;
            SysCtrlRegs.PCLKCR1.bit.EQEP1ENCLK = 0;//不需要QEP模块
        #ifdef TMS320F2808
            SysCtrlRegs.PCLKCR1.bit.EQEP2ENCLK = 0;
        #endif
            EDIS;
            
            InitRtInterface();      // 初始化旋变硬件接口
            break;
            
        case PG_TYPE_SC:
            gPGData.PGMode = 0;
            break;
            
        default:        // PG_TYPE_ABZ
            gPGData.PGMode = 0;
            EALLOW;
            GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 1;    //eQEP1A
            GpioCtrlRegs.GPAMUX2.bit.GPIO21 = 1;    //eQEP1B
            GpioCtrlRegs.GPAMUX2.bit.GPIO23 = 1;    //eQEP1I
            GpioCtrlRegs.GPAQSEL2.bit.GPIO20 = 0x2;              //滤波设定  
   			GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 0x2;              //滤波设定  
            GpioCtrlRegs.GPAQSEL2.bit.GPIO23 = 0x2;              //滤波设定  
			GpioCtrlRegs.GPACTRL.bit.QUALPRD2 = 0x01; //PULS_IN滤波时间5*5*20ns = 300ns，端口滤波会造成静差
        #ifdef TMS320F2808
            GpioCtrlRegs.GPAMUX2.bit.GPIO24 = 2;    //eQEP2A
            GpioCtrlRegs.GPAMUX2.bit.GPIO25 = 2;    //eQEP2B
            GpioCtrlRegs.GPAMUX2.bit.GPIO26 = 2;    //eQEP2I
        #endif            
            EDIS;
            break;
    }

    // 确保编码器类型修改后，能正确初始化选定的qep
    if(gPGData.PGMode == 0)
    {
        gPGData.QEPIndex = QEP_SELECT_NONE;
    }
    else        // 如果是旋变，就不用再初始化qep接口电路
    {
        gPGData.QEPIndex = (QEP_INDEX_ENUM_STRUCT)gExtendCmd.bit.QepIndex;
    }
}

/************************************************************
    控制电机机械上正转(或者反转)一圈，识别AB信号的时序。
************************************************************/
// 用连续 AB 位置变化判断方向。
// @return 正向、反向或方向尚未确定的枚举值。
s16 JudgeABDir(void)
{
	// m_Deta  计算中间值，按 gIPMPos.RotorPos - gPGDir.ABAngleBak 求得。
	s16 m_Deta;

	m_Deta = gIPMPos.RotorPos - gPGDir.ABAngleBak;
	if(m_Deta > 1820)                               // 1820 = 10度
	{
		gPGDir.ABDirCnt++;
		gPGDir.ABAngleBak = gIPMPos.RotorPos;
	}
	else if(m_Deta < -1820)
	{
		gPGDir.ABDirCnt--;
		gPGDir.ABAngleBak = gIPMPos.RotorPos;
	}

	// 有效变化累计超过阈值才确认方向，反向变化会抵消先前的计数。
	if(gPGDir.ABDirCnt > 2)    		         return (DIR_FORWARD);
	else if(gPGDir.ABDirCnt < -2)           return (DIR_BACKWARD);
	else							         return (DIR_ERROR);
}

/************************************************************
    控制电机机械上正转(或者反转)一圈，识别UVW信号的时序。
************************************************************/
// 根据 UVW 扇区变化判断方向。
// @return 正向、反向或方向尚未确定的枚举值。
s16 JudgeUVWDir(void)
{
    // m_Deta  计算中间值，按 (int)gUVWPG.UVWAngle - (int)gPGDir.UVWAngleBak 求得。
    int m_Deta;
    
    // 先按当前 UVW 组合更新角度，再与上次记录的角度比较。
    GetUvwPhase(); 
    m_Deta = (int)gUVWPG.UVWAngle - (int)gPGDir.UVWAngleBak;
    
    if(m_Deta > 1820)   // 10度，10/360  *65536(Q16格式)
    {
        if(gPGDir.UVWDirCnt < 32767)
        {
            gPGDir.UVWDirCnt ++;
        }
        gPGDir.UVWAngleBak = gUVWPG.UVWAngle;
    }
    else if(m_Deta < -1820)
    {
        if(gPGDir.UVWDirCnt > -32767)
        {
            gPGDir.UVWDirCnt --;
        }
        gPGDir.UVWAngleBak = gUVWPG.UVWAngle;
    }

	if(gPGDir.UVWDirCnt > 2)    	        return (DIR_FORWARD);
	else if(gPGDir.UVWDirCnt < -2)         return (DIR_BACKWARD);
	else							        return (DIR_ERROR);
}

/*******************************************************************************
	函数:        UVW_GetUVWState(void)
	描述:        UVW编码器获取UVW绝对位置 ---- 在AD中断中执行
	             检查UVW编码器的UVW信号电平，用1~6表示,并计算对应角度
	判断方法:    首先判断编码器的接线方式，然后查表获取对应的角度
	输入:	 
	输出:        gUVWPG.UVWAngle
	
	被调用:      PG_Zero_isr(void)
*******************************************************************************/
// 将 UVW 输入组合映射到转子角度。
void GetUvwPhase()
{
    // m_UVWAngle  用于更新 gUVWPG.UVWAngle。
    u16  m_UVWAngle;
    if((MOTOR_TYPE_PM != gMotorInfo.MotorType) ||
        (gPGData.PGType != PG_TYPE_UVW)   ||
        (gMainCmd.Command.bit.ControlMode != IDC_FVC_CTL))
    {
        return;
    }
        
// 根据AD采样得到UVW信号的逻辑值

    gUVWPG.UVWData   = Get_UVW_PG_U() + Get_UVW_PG_V() + Get_UVW_PG_W();

    if((gUVWPG.UVWData > 0) && (gUVWPG.UVWData < 7))
    {
        m_UVWAngle =  gUVWAngleTable[gUVWPG.UVWData - 1];
    }
    else if((gMainCmd.Command.bit.Start)&&(gUVWPG.ErrorEnable == 1))
    {
        gError.ErrorCode.all |= ERROR_ENCODER;
        if(gUVWPG.UVWData == 7) gError.ErrorInfo[4].bit.Fault3 = 11;     // uvw信号反短线
        else                    gError.ErrorInfo[4].bit.Fault3 = 12;     // uvw逻辑错误（编码器或者pg卡损坏）
    }

    if(gUVWPG.UvwDir == 0)
    {
        gUVWPG.UVWAngle = m_UVWAngle;
    }
    else
    {
        gUVWPG.UVWAngle = 65536U - m_UVWAngle;
    }
}

/************************************************************
    获取旋转变压器位置信号
* 旋变高速时需要相位补偿；
* 由于辨识零点位置的需要，模拟了一个Z信号
************************************************************/
// 读取旋变位置并换算角度。
// @return (gRotorTrans.RtorBuffer)。
u16 GetRotorTransPos()
{    
	// mData  用于更新 gRotorTrans.RtorBuffer。
	// mBit  计算中间值，按 (ROTOR_TRANS_SO) << 15 求得。
	// m_ErrData  方向判定误差。
	Uint  mData,mBit,m_ErrData;

    mData = 0;
	DINT;
	 ROTOR_TRANS_RD=0;		
   //  ROTOR_TRANS_WR=0;          //begin to transmit data
	 asm(" RPT #20 || NOP ");
// 1st Fall-edge
	ROTOR_TRANS_SCLK = 1;
	asm(" RPT #5 || NOP ");   //提前发一个时钟信号*/
	ROTOR_TRANS_SCLK  = 0;
	mBit   = (ROTOR_TRANS_SO) << 15;     //MSB-bit15	    
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 2nd Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 14;     // bit14
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 3rd Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 13;     // bit13
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 4th Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 12;     // bit12
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 5th Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 11;     // bit11
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 6th Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 10;     // bit10
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 7th Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 9;     // bit9
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 8th Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 8;     // bit8
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 9th Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 7;     // bit7
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 10th Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 6;     // bit6
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 11th Fall-edge
	ROTOR_TRANS_SCLK  = 0;
//asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 5;     // bit5
	mData  = mData | mBit;	
	ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
// 12th Fall-edge
    ROTOR_TRANS_SCLK  = 0;
    //asm(" RPT #5 || NOP ");
	mBit   = (ROTOR_TRANS_SO) << 4;     // bit4
	mData  = mData | mBit;
	//ROTOR_TRANS_SCLK = 1;
    asm(" RPT #5 || NOP ");
	ROTOR_TRANS_RD=1;		//end to transmit data
	//ROTOR_TRANS_WR=1;
    EINT;
    
    gRotorTrans.RtorBuffer = (Uint)mData;

	 if(gCtrMotorType != RUN_SYNC_TUNE)
	{
		if( gPGData.SpeedDir )
	    {
			gRotorTrans.RtorBuffer = 0xFFFF - gRotorTrans.RtorBuffer;
		}
	}	 
	else
	{
	    if( gPGData.PGDir )
	    {
			gRotorTrans.RtorBuffer = 0xFFFF - gRotorTrans.RtorBuffer;
		}
	} 

    gRotorTrans.AbsRotPos = gRotorTrans.RtorBuffer >> 4;    // 供功能包含使用的旋变机械位置角度

#ifdef TMS320F2808
    // 准备下次读取
    SpicRegs.SPITXBUF = 0xFFFF;
#endif
    return(gRotorTrans.RtorBuffer);
}
/*************************************************************
	通过UVW编码器的UVW信号获取段恢?
*************************************************************/
// 由编码器信息计算转子绝对位置。
// @return (gUVWPG.UVWAngle + gIPMPos.RotorZero)、(gIPMPos.RotorPos)。
u16 IPMCalAbsPos(void)
{
	if(gPGData.PGType == PG_TYPE_UVW)
	{
		GetUvwPhase();
        return (gUVWPG.UVWAngle + gIPMPos.RotorZero);
	}// UVW编码器
	else if(gPGData.PGType == PG_TYPE_SPECIAL_UVW)
	{
        gUVWPG.UVWAngle = gUVWAngleTable[gUVWPG.UVWExtData - 1];
        return (gUVWPG.UVWAngle + gIPMPos.RotorZero);
	}// 省线方式UVW编码器   
    else
    {
        return (gIPMPos.RotorPos);
    }// 不需要校正角度的编码器类型，直接返回当前角度。
}
