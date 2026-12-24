// 三相 PWM 初始化和比较值更新。
// 区分调制计算出的 U、V、W 与最终写入 ePWM 的比较寄存器。
/****************************************************************
文件功能：PWM发送部分的程序，包括：死区补偿计算、VF下调制方法、VC下SVPWM计算、DSP模块BUG规避
文件版本： 
最新更新： 
	
****************************************************************/
#include "MotorPwmInclude.h"

// // 全局变量定义 
// gOutVolt  输出电压指令、相位和分离模式电压。
OUT_VOLT_STRUCT			gOutVolt;
// gPWM  三相比较值和本次应用的载波周期。
PWM_OUT_STRUCT			gPWM;
Uint 					gRatio;			//调制系数

Uint 	EPWMFlagU;						//用于解决EPWM模块BUG的变量
// EPWMFlagV  SendPWM 中判断条件为 EPWMFlagV != 0。
Uint	EPWMFlagV;
// EPWMFlagW  SendPWM 中判断条件为 EPWMFlagW != 0。
Uint	EPWMFlagW;

Uint 	iTrig1_Cpwm[12] = {0,0,1,1,1,1,2,2,2,2,0,0};	// U,V,W 哪一相脉宽最宽
// iTrig1_Dpwm  DPWM 第一触发位置。
Uint 	iTrig1_Dpwm[12] = {0,2,2,1,1,0,0,2,2,1,1,0};
Uint 	iTrig2_Pwm[12]  = {1,1,0,0,2,2,1,1,0,0,2,2};	// U,V,W 处于中间宽度的相
Uint 	iTrig3_Cpwm[12] = {2,2,2,2,0,0,0,0,1,1,1,1}; 	// U,V,W 哪一相脉宽最窄
// iTrig3_Dpwm  DPWM 第三触发位置。
Uint 	iTrig3_Dpwm[12] = {2,0,1,2,0,1,2,0,1,2,0,1};
u16     ZeroLengthPhase_Dpwm[12] = {0,2,2,1,1,0,0,2,2,1,1,0}; //U,V,W 哪一相为全脉宽
// MaxRatioNum  OutPutPWMVF 中判断条件为 MaxRatioNum < 10。
// m_FlagSixStep  OutPutPWMVF 访问的数据。
u16     MaxRatioNum,m_FlagSixStep;
// RatioGain  调制比增益。
s16     RatioGain[51] = {
                           /* 4104,4114,*/4125,4137,4145,4154,4162,4172,4181,
                            4192,4204,4219/*,4235*/,4251,4267,4283,4301,4324,
			    4345,4362,4395,4421,4447,4481,4514,4555,4601,
			    4678,4734,4835,4975,5055,5152,5358,5498,5644,
			    5817,6019,6203,6438,6697,6963,7283,7698,8138,
			    8752,9398,10240,11469,13651,15833,18015,20202,23000
                        }; 

/************************************************************
函数输入:无
函数输出:无
调用位置:主循环之前
调用条件:无
函数功能:初始PWM模块
************************************************************/
// 设置三相 PWM 时基、比较及保护动作。
void InitSetPWM(void)
{
    gCBCProtect.EnableFlag = 1;				//默认启动,防止参数辨识再次开启逐波限流使关闭无效zbz1812
	EALLOW;
	/////////////PWM1//////////////
//Set the Time-Base (TB) Module
	EPwm1Regs.TBPRD = C_INIT_PRD; 
	// CMPB 由周期减去采样延时得到，调整周期时应同时核对采样触发位置。
	EPwm1Regs.CMPB = EPwm1Regs.TBPRD - gADC.DelayApply;
	EPwm1Regs.TBPHS.all = 0;
	EPwm1Regs.TBCTL.all = 0xE012;
    //EPwm1Regs.TBCTL.bit.FREE_SOFT = 3;
	//EPwm1Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;//增减计数模式
	//EPwm1Regs.TBCTL.bit.PHSEN = TB_DISABLE;		//禁止从移相寄存器装载
	//EPwm1Regs.TBCTL.bit.PRDLD = TB_SHADOW;		//从影子寄存器装载
	//EPwm1Regs.TBCTL.bit.SYNCOSEL = TB_CTR_ZERO;	//定时器下溢产生同步信号
	EPwm1Regs.TBCTL.bit.HSPCLKDIV = PWM_CLK_DIV;	//PWM时钟等于系统时钟
	//EPwm1Regs.TBCTL.bit.PHSDIR = TB_UP;
//Set the Counter-compare (CC) Module
	EPwm1Regs.CMPCTL.all = 0x010A; //0x0100;
	//EPwm1Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	//EPwm1Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	//EPwm1Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;//CC_CTR_ZERO;
	//EPwm1Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO_PRD;//CC_CTR_ZERO;
	EPwm1Regs.CMPA.half.CMPA = C_INIT_PRD/2;		//50%占空比
//Set the Action-qualifier (AQ) Module
	EPwm1Regs.AQCTLA.all = 0x0090;
	//EPwm1Regs.AQCTLA.bit.CAD = AQ_SET;
	//EPwm1Regs.AQCTLA.bit.CAU = AQ_CLEAR;
//Set the Dead-Band Generator (DB) Module
	EPwm1Regs.AQSFRC.all  = 0x0;
	EPwm1Regs.AQCSFRC.all = 0x0;	
	EPwm1Regs.DBCTL.all = 0x0007;
	//EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
	//EPwm1Regs.DBCTL.bit.POLSEL = DB_ACTV_LOC;		//ALC 
	EPwm1Regs.DBFED = gDeadBand.DeadBand;//C_MAX_DB;
	EPwm1Regs.DBRED = gDeadBand.DeadBand;//C_MAX_DB;
//Set the PWM-chopper (PC) Module
//U相CBC设置
    //上桥
	EPwm1Regs.DCTRIPSEL.bit.DCAHCOMPSEL = 8;//DCA's input select the ADC COmp1
	EPwm1Regs.TZDCSEL.bit.DCAEVT2       = 1;//Low Active
    //下桥
	EPwm1Regs.DCTRIPSEL.bit.DCBHCOMPSEL = 8;//DCA's input select the ADC COmp1
	EPwm1Regs.TZDCSEL.bit.DCBEVT2       = 1;//Low Active
	//将比较器输出作为CBC的触发源
	EPwm1Regs.TZSEL.bit.DCAEVT2			= 1;
	EPwm1Regs.TZSEL.bit.DCBEVT2			= 1;
	//CBC最终输出动作
	EPwm1Regs.TZCTL.bit.DCAEVT2			= 1;//强制epwm1为高
	EPwm1Regs.TZCTL.bit.DCBEVT2			= 1;//强制epwm1为高
	
//Set the PWM-chopper (PC) Module
//Set the Trip-zone (TZ) Module
    EPwm1Regs.TZCLR.all                 = 0x07;///bit0~2:INT/CBC/OST
	//TZ1为oneshort触发源
    EPwm1Regs.TZSEL.bit.OSHT1			= 1;       // OHS1:TZ1;
    //TZ动作时pwm1\2均为高电平                                      
    EPwm1Regs.TZCTL.bit.TZA 			= 1;
	EPwm1Regs.TZCTL.bit.TZB 			= 1;
	
    //EPwm1Regs.TZEINT.all = 0x0004;
    EPwm1Regs.TZEINT.bit.OST 			= TZ_ENABLE; //Enable EPWMx_TZINT
	//EPwm1Regs.TZEINT.bit.DCAEVT2 		= 1;
	//EPwm1Regs.TZEINT.bit.DCBEVT2 		= 1;


//Set the Event-trigger (ET) Module	
	EPwm1Regs.ETCLR.bit.INT = 1;				//首先清除中断标志
	EPwm1Regs.ETSEL.all = 0x0B00;//0x0F09;
	//EPwm1Regs.ETSEL.bit.INTEN = 0;			//Disable EPWM1_INT
	//EPwm1Regs.ETSEL.bit.INTSEL = ET_DCAEVT1SOC;
	//EPwm1Regs.ETSEL.bit.SOCAEN = 1;			//Enable EPWMxSOCA pulse
	//EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_PRDZERO;	//过零点和周期点触发ADC采样
	EPwm1Regs.ETPS.all = 0x0100;//0x0101;
	//EPwm1Regs.ETPS.bit.INTPRD = 0;//1;
	//EPwm1Regs.ETPS.bit.SOCAPRD = 1;				//每一事件启动一次AD

	/////////////PWM2//////////////
//Set the Time-Base (TB) Module
	EPwm2Regs.TBPRD = C_INIT_PRD; 
	EPwm2Regs.TBPHS.all = 0;
	EPwm2Regs.TBCTL.all = 0xE006;
    //EPwm2Regs.TBCTL.bit.FREE_SOFT = 3;
	//EPwm2Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
	//EPwm2Regs.TBCTL.bit.PHSEN = TB_ENABLE;
	//EPwm2Regs.TBCTL.bit.PRDLD = TB_SHADOW;
	//EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;	//以PWM1同步信号为输出同步信号
	EPwm2Regs.TBCTL.bit.HSPCLKDIV = PWM_CLK_DIV;
	//EPwm2Regs.TBCTL.bit.PHSDIR = TB_UP;
//Set the Counter-compare (CC) Module
	EPwm2Regs.CMPCTL.all = 0x010A;//0x0100;
	//EPwm2Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	//EPwm2Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	//EPwm2Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;//CC_CTR_ZERO;
	//EPwm2Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO_PRD;//CC_CTR_ZERO;
	EPwm2Regs.CMPA.half.CMPA = C_INIT_PRD/2;
//Set the Action-qualifier (AQ) Module
	EPwm2Regs.AQCTLA.all = 0x0090;
	//EPwm2Regs.AQCTLA.bit.CAD = AQ_SET;
	//EPwm2Regs.AQCTLA.bit.CAU = AQ_CLEAR;
//Set the Dead-Band Generator (DB) Module
	EPwm2Regs.AQSFRC.all  = 0x0;
	EPwm2Regs.AQCSFRC.all = 0x0;	
	EPwm2Regs.DBCTL.all = 0x0007;
	//EPwm2Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
	//EPwm2Regs.DBCTL.bit.POLSEL = DB_ACTV_LOC;		//ALC 
	EPwm2Regs.DBFED = gDeadBand.DeadBand;//C_MAX_DB;
	EPwm2Regs.DBRED = gDeadBand.DeadBand;//C_MAX_DB;

//V相CBC设置
    //上桥
	EPwm2Regs.DCTRIPSEL.bit.DCAHCOMPSEL = 9;//DCA's input select the ADC COmp2
	EPwm2Regs.TZDCSEL.bit.DCAEVT2       = 1;//Low Active
    //下桥
	EPwm2Regs.DCTRIPSEL.bit.DCBHCOMPSEL = 9;//DCA's input select the ADC COmp2
	EPwm2Regs.TZDCSEL.bit.DCBEVT2       = 1;//Low Active
	//将比较器输出作为CBC的触发源
	EPwm2Regs.TZSEL.bit.DCAEVT2			= 1;
	EPwm2Regs.TZSEL.bit.DCBEVT2			= 1;
	//CBC最终输出动作
	EPwm2Regs.TZCTL.bit.DCAEVT2			= 1;//强制epwm1为高
	EPwm2Regs.TZCTL.bit.DCBEVT2			= 1;//强制epwmB为高
	
//Set the PWM-chopper (PC) Module
//Set the Trip-zone (TZ) Module
    EPwm2Regs.TZCLR.all                 = 0x07;
	//TZ1为oneshort触发源
    EPwm2Regs.TZSEL.bit.OSHT1			= 1; // OHS1:TZ1;
    //TZ动作时pwm1\2均为高电平                                      
    EPwm2Regs.TZCTL.bit.TZA 			= 1;
	EPwm2Regs.TZCTL.bit.TZB 			= 1;

	EPwm2Regs.TZEINT.bit.OST 			= 1; //Enable EPWMx_TZINT
	//EPwm2Regs.TZEINT.bit.DCAEVT2 		= 1;
	//EPwm2Regs.TZEINT.bit.DCBEVT2 		= 1;


//	EPwm2Regs.TZEINT.bit.DCBEVT2		= 1;

//Set the Event-trigger (ET) Module	
    EPwm2Regs.ETSEL.all = 0;
    EPwm2Regs.ETPS.all  = 0;
    
	/////////////PWM3//////////////
//Set the Time-Base (TB) Module
	EPwm3Regs.TBPRD = C_INIT_PRD; 
	EPwm3Regs.TBPHS.all = 0;
	EPwm3Regs.TBCTL.all = 0xE006;
    //EPwm3Regs.TBCTL.bit.FREE_SOFT = 3;
	//EPwm3Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
	//EPwm3Regs.TBCTL.bit.PHSEN = TB_ENABLE;
	//EPwm3Regs.TBCTL.bit.PRDLD = TB_SHADOW;
	//EPwm3Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;	//产生同步信号
	EPwm3Regs.TBCTL.bit.HSPCLKDIV = PWM_CLK_DIV;
	//EPwm3Regs.TBCTL.bit.PHSDIR = TB_UP;
//Set the Counter-compare (CC) Module
	EPwm3Regs.CMPCTL.all = 0x010A;//0x0100;
	//EPwm3Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	//EPwm3Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	//EPwm3Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;//CC_CTR_ZERO;
	//EPwm3Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO_PRD;//CC_CTR_ZERO;
	EPwm3Regs.CMPA.half.CMPA = C_INIT_PRD/2;
//Set the Action-qualifier (AQ) Module
	EPwm3Regs.AQCTLA.all = 0x0090;
	//EPwm3Regs.AQCTLA.bit.CAD = AQ_SET;
	//EPwm3Regs.AQCTLA.bit.CAU = AQ_CLEAR;
//Set the Dead-Band Generator (DB) Module
	EPwm3Regs.AQSFRC.all  = 0x0;
	EPwm3Regs.AQCSFRC.all = 0x00;	
	EPwm3Regs.DBCTL.all = 0x0007;
	//EPwm3Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
	//EPwm3Regs.DBCTL.bit.POLSEL = DB_ACTV_LOC;		//ALC  
	EPwm3Regs.DBFED = gDeadBand.DeadBand;//C_MAX_DB;
	EPwm3Regs.DBRED = gDeadBand.DeadBand;//C_MAX_DB;
//Set the PWM-chopper (PC) Module
//Set the Trip-zone (TZ) Module
//W相CBC设置
    //上桥
	EPwm3Regs.DCTRIPSEL.bit.DCAHCOMPSEL = 10;//DCA's input select the ADC COmp3
	EPwm3Regs.TZDCSEL.bit.DCAEVT2       = 1;//Low Active
    //下桥
	EPwm3Regs.DCTRIPSEL.bit.DCBHCOMPSEL = 10;//DCA's input select the ADC COmp3
	EPwm3Regs.TZDCSEL.bit.DCBEVT2       = 1;//Low Active
	//将比较器输出作为CBC的触发源
	EPwm3Regs.TZSEL.bit.DCAEVT2			= 1;
	EPwm3Regs.TZSEL.bit.DCBEVT2			= 1;
	//CBC最终输出动作
	EPwm3Regs.TZCTL.bit.DCAEVT2			= 1;//强制epwmA为高
	EPwm3Regs.TZCTL.bit.DCBEVT2			= 1;//强制epwmB为高
	
//Set the Trip-zone (TZ) Module
    EPwm3Regs.TZCLR.all                 = 0x07;
    //TZ1为oneshort触发源
    EPwm3Regs.TZSEL.bit.OSHT1			= 1;       // OHS1:TZ1;
    //TZ动作时pwm1\2均为高电平                                      
    EPwm3Regs.TZCTL.bit.TZA 			= 1;
	EPwm3Regs.TZCTL.bit.TZB 			= 1;

	EPwm3Regs.TZEINT.bit.OST 			= TZ_ENABLE; //Enable EPWMx_TZINT
	//EPwm3Regs.TZEINT.bit.DCAEVT2 		= 1;
	//EPwm3Regs.TZEINT.bit.DCBEVT2 		= 1;


//Set the PWM-chopper (PC) Module
    EPwm3Regs.TZCLR.all = 0x07;
    EPwm3Regs.TZCTL.all = 0x0005;
	EDIS;

//Set the Event-trigger (ET) Module	
	EDIS;
	gCBCProtect.EnableFlag = 1;  //避免参数辨识后，CBC设置与功能码配置不符
 
}

/*************************************************************
说明：输出电压相位gPhase.OutPhase为0的时候，表示U相电压最大的时候，
因此，需要用余弦方式计算输出电压。
gPWM.U最小，表示U相电压最大。
*************************************************************/
/************************************************************
	方波发送程序（当前频率比较低，直接调用同步调制程序）
************************************************************/
/*
void SquarePWMAngleCal(void)
{

}
*/

/*************************************************************
	VC运行时候，发送PWM波(直接按照余弦方式调制得到)
*************************************************************/
// 将矢量控制指令转换为三相比较值。
void OutPutPWMVC(void)
{
	// SinU  计算中间值，按 qsin(16384 - phase) + Comp3 求得。
	// SinV  计算中间值，按 qsin(16384 - phase) + Comp3 求得。
	// SinW  计算中间值，按 qsin(16384 - phase) + Comp3 求得。
	// Comp3  计算中间值，按 qsin(phase3)>>2 求得。
	int   	SinU,SinV,SinW,Comp3;
	// phase  取自 gPhase.OutPhase。
	// phase3  计算中间值，按 16384 - phase 求得。
	int   	phase,phase3;
	// m_Ratio  计算中间值，按 ((long)gRatio * 4710)>>12 求得。
	int     m_Ratio;
    
	phase = gPhase.OutPhase;
	phase3= 16384 - phase;
	phase3= phase3 + (phase3<<1);
	Comp3 = qsin(phase3)>>2;
    //Comp3 = 0;

	SinU  = qsin(16384 - phase) + Comp3;
	phase = phase - 21845;
	SinV  = qsin(16384 - phase) + Comp3;
	phase = phase - 21845;
	SinW  = qsin(16384 - phase) + Comp3;

	m_Ratio = ((long)gRatio * 4710)>>12;			//乘1.15系数
	SinU = 4096 - (((long)m_Ratio * (long)SinU) >> 15);
	SinV = 4096 - (((long)m_Ratio * (long)SinV) >> 15);
	SinW = 4096 - (((long)m_Ratio * (long)SinW) >> 15);

	gPWM.U = (((long)SinU * (long)gPWM.gPWMPrdApply)>>13);
	gPWM.V = (((long)SinV * (long)gPWM.gPWMPrdApply)>>13);
	gPWM.W = (((long)SinW * (long)gPWM.gPWMPrdApply)>>13);

	// 先补偿三相比较值，再由 SendPWM 统一处理边界并写入寄存器。
	DeadBandComp();
	SendPWM();
}

/************************************************************
	VF运行时候，发送PWM波(按照空间矢量法得到)

现有发波方式：CPWM，DPWM，方波；
选择方式：
1. 如果手动选择，则遵循手动选择；
2. 选择自动切换，则遵循280的切换方法；
自动切换原则：
      1. 如果为同步调制，或者载波小于1.5kHz，固定为CPWM；
      2. 如果为异步调制，并且载波大于1.5kHz，固定为DPWM；
      3. 自动切换存在12.5~15Hz的滞环；
************************************************************/
// 根据 V/F 电压和角度生成比较值。
void OutPutPWMVF(void)
{
	// m_iSec30  ZeroLengthPhase_Dpwm 的下标。
	u16     m_iSec30;
	// m_iSec60  计算中间值，按 m_iSec30 >> 1 求得。
	u16 	m_iSec60;		
	// m_iSec120  计算中间值，按 m_iSec60 >> 1 求得。
	u16 	m_iSec120;
	// m_iRamainPhase  计算中间值，按 phase - ((u32)m_iSec120<<16)/3 求得。
	u16 	m_iRamainPhase;
	// GainStepNum  RatioGain 的下标。
	// m_Ratio  取自 RatioGain[GainStepNum]。
	s16     GainStepNum,m_Ratio;

	// SinAlfa  计算中间值，按 qsin(m_iRamainPhase) 求得。
	// SinAlfa120  计算中间值，按 qsin(21845 - m_iRamainPhase) 求得。
	u16 	SinAlfa,SinAlfa120;
	// m_iTaLength  用于更新 gPWM.U。
	// m_iTbLength  用于更新 gPWM.V。
	// m_iTcLength  用于更新 gPWM.W。
	// m_iZeroLength  用于更新 m_iTcLength。
	u16		m_iTaLength,m_iTbLength,m_iTcLength,m_iZeroLength;
//	u16 	m_UVWSel1,m_UVWSel2;
	// phase  计算中间值，按 gPhase.OutPhase+ 32768 求得。
	u16		phase;
    // m_iTALength  用于更新 m_iTaLength。
    // m_iTBLength  用于更新 m_iTbLength。
    // m_iTmaxLength  计算中间值，按 Max(m_iTALength,m_iTBLength) 求得。
    // m_iTminLength  计算中间值，按 Min(m_iTALength,m_iTBLength) 求得。
    // m_iTmidLength  用于更新 m_iTbLength。
   	u32     m_iTALength,m_iTBLength,m_iTmaxLength,m_iTminLength,m_iTmidLength;
	 

    gPWM.OverModule = OVER_MODULE;  //此处必须采用开启模式，否则将导致调制系数在灵界点附近时电流纹波加大

    
//	phase = gPWM.Phase + 32768;		        //确保gPhase.OutPhase=0对应U相电压最大值
    phase = gPhase.OutPhase+ 32768;
    phase = (phase > 65531)?65531:phase;	//避免后面计算出现溢出
    
//...计算30度范围的扇区等
   	m_iSec30 = ((u32)phase * 12) >> 16;		 //5461对应30度=65536/12=(1L<<16)/12
	m_iSec60 = m_iSec30 >> 1;       
	m_iSec120 = m_iSec60 >> 1;
	//m_iRamainPhase = phase - (m_iSec30 * 5461);	
	m_iRamainPhase = phase - ((u32)m_iSec120<<16)/3;///m_iRamainPhase = phase - ((u32)m_iSec120*21845);
	
	SinAlfa120 = qsin(21845 - m_iRamainPhase);  //21845对应120度
	SinAlfa = qsin(m_iRamainPhase);

//...过调制区的调制比处理
	if((gPWM.Ratio > 4096)&&(gPWM.OverModule == OVER_MODULE))
	{
	    GainStepNum = (gPWM.Ratio - 4096)>>3;
		GainStepNum = Min(GainStepNum,47);
		m_Ratio = RatioGain[GainStepNum];
	}
	else
	{
	    m_Ratio = gPWM.Ratio;
	}
//..六阶梯波切换滞环
	if(gPWM.Ratio < 4504)
	{
	    if(MaxRatioNum < 10)
		{
		    MaxRatioNum = 0;
			m_FlagSixStep = 0;
		}
		else
		{
		    MaxRatioNum--;
		}
	}
	else
	{
	    if(MaxRatioNum >= 10)
		{
		    MaxRatioNum   = 20;
			m_FlagSixStep = 1;
		}
		else
		{
		    MaxRatioNum++;
		}
	}

    if(gPWM.Ratio < 4712)//m_FlagSixStep == 0)
	{
	    m_iTALength = ((u32)SinAlfa120 * (u32)m_Ratio)>>15;
	    m_iTALength = (m_iTALength * (u32)gPWM.gPWMPrdApply)>>12;

	    m_iTBLength = ((u32)SinAlfa * (u32)m_Ratio)>>15;
	    m_iTBLength = (m_iTBLength * (u32)gPWM.gPWMPrdApply)>>12;
	}
	else                           //输出标准的六阶梯波
	{
	    if(m_iRamainPhase < 5461)
		{
		    	m_iTALength = gPWM.gPWMPrdApply;
            	m_iTBLength = 0;
		}
		else if(m_iRamainPhase >= 16384)
		{
		    	m_iTALength = 0;
            	m_iTBLength = gPWM.gPWMPrdApply;
   		}
		else
		{
		    	m_iTALength = gPWM.gPWMPrdApply;
            	m_iTBLength = gPWM.gPWMPrdApply;
   		}
	}

    m_iTmaxLength = Max(m_iTALength,m_iTBLength);
	m_iTminLength = Min(m_iTALength,m_iTBLength);

    if(m_iTmaxLength > gPWM.gPWMPrdApply)
	{
	    m_iTmidLength = (m_iTmaxLength - (u32)gPWM.gPWMPrdApply)>>1;
			
		if(m_iTmidLength >= m_iTminLength)
		{
		    m_iTmidLength = 0;
		}
		else
		{
		    m_iTmidLength = m_iTminLength - m_iTmidLength;
		}
		if(m_iTmidLength > gPWM.gPWMPrdApply)
		{
		    m_iTmidLength = (u32)gPWM.gPWMPrdApply;
		}

		switch(m_iSec60)
		{
		    case 0:
			{
			    m_iTaLength = gPWM.gPWMPrdApply;
				m_iTbLength = (u16)m_iTmidLength;
				m_iTcLength = 0;
			}
			break;
			case 1:
			{
			    m_iTaLength = (u16)m_iTmidLength;
				m_iTbLength = gPWM.gPWMPrdApply;
				m_iTcLength = 0;
			}
			break;
			case 2:
			{
			    m_iTaLength = 0;
				m_iTbLength = gPWM.gPWMPrdApply;
				m_iTcLength = (u16)m_iTmidLength;
			}
			break;
			case 3:
			{
			    m_iTaLength = 0;
				m_iTbLength = (u16)m_iTmidLength;
				m_iTcLength = gPWM.gPWMPrdApply;
			}
			break;
			case 4:
			{
			    m_iTaLength = (u16)m_iTmidLength;
				m_iTbLength = 0;
				m_iTcLength = gPWM.gPWMPrdApply;
			}
			break;
			case 5:
			{
			   	 m_iTaLength = gPWM.gPWMPrdApply;
				m_iTbLength = 0;
				m_iTcLength = (u16)m_iTmidLength;
			}
			break;
		}
	}
	else                                                   //没有发生过调制的发波处理
	{
    	if(gPWM.PWMModle == MODLE_CPWM)
		{
	        m_iZeroLength = (u16)(((u32)gPWM.gPWMPrdApply - m_iTmaxLength)>>1);
			m_iTALength = m_iTALength + (u32)m_iZeroLength;
			m_iTBLength = m_iTBLength + (u32)m_iZeroLength;
			gPWM.gZeroLengthPhase = ZERO_VECTOR_NONE;
	    }
		else
		{
		    m_iZeroLength = 0;
			gPWM.gZeroLengthPhase = ZeroLengthPhase_Dpwm[m_iSec30];

//..........DPWM模式全脉宽高低电平切换处理
			if((((m_iSec30+1)>>1)&0x01) == 0)
			{
				if(m_iTALength > m_iTBLength)
				{
				 	m_iZeroLength = (u16)((u32)gPWM.gPWMPrdApply - m_iTALength);
					m_iTALength = (u32)gPWM.gPWMPrdApply;
					m_iTBLength = m_iTBLength + (u32)m_iZeroLength;
				}
				else
				{
					m_iZeroLength = (u16)((u32)gPWM.gPWMPrdApply - m_iTBLength);				
					m_iTBLength = (u32)gPWM.gPWMPrdApply;
					m_iTALength = m_iTALength + (u32)m_iZeroLength;
				}
			}
		}

	    switch(m_iSec120)
		{
		    case 0:
			{
			    m_iTaLength = (u16)m_iTALength;
				m_iTbLength = (u16)m_iTBLength;
				m_iTcLength = m_iZeroLength;
			}
			break;
			case 1:
			{
			    m_iTaLength = m_iZeroLength;
				m_iTbLength = (u16)m_iTALength;
				m_iTcLength = (u16)m_iTBLength;
			}
			break;
			case 2:
			{
			    m_iTaLength = (u16)m_iTBLength;
				m_iTbLength = m_iZeroLength;
				m_iTcLength = (u16)m_iTALength;
			}
			break;
		}
	}

    //开始设置输出UVW的比较值
	gPWM.U  = m_iTaLength;
	gPWM.V  = m_iTbLength;
	gPWM.W = m_iTcLength;
	//DeadBandComp();   
	//SendPWM();
}

/*******************************************************************************
* Function Name  : PWM输出函数,约13us
* Description    : 执行PWM计算/死区补偿/设置PWM/DSP的BUG规避
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
// 根据控制方式选择电压调制路径。
void OutPutVolt(void)
{
    if(DEADBAND_COMP_280 == gExtendCmd.bit.DeadCompMode)  
    {
         CalDeadBandComp();
    }
    else  
    {
	     gDeadBand.CompU = 0;
	     gDeadBand.CompV = 0;
	     gDeadBand.CompW = 0;      
    }
	DeadBandComp();   
	SendPWM();
}
/*************************************************************
	死区补偿和最大脉宽、最小脉宽限制。
*************************************************************/
// 补偿死区并约束比较值范围。
void DeadBandComp(void)
{
	//long m_Max,m_Min,m_Deta;

    if(gRatio != 0)
    {
        if(ZERO_VECTOR_U != gPWM.gZeroLengthPhase )
        {
            gPWM.U += (long)gDeadBand.CompU;
        }
        if(ZERO_VECTOR_V != gPWM.gZeroLengthPhase )
        {
            gPWM.V += (long)gDeadBand.CompV;
        }
        if(ZERO_VECTOR_W != gPWM.gZeroLengthPhase )
        {
            gPWM.W += (long)gDeadBand.CompW;
        }
    }

    /* 取消窄脉冲2011.05.07 L1082*/
    gPWM.U = __IQsat(gPWM.U, gPWM.gPWMPrdApply, 0);
    gPWM.V = __IQsat(gPWM.V, gPWM.gPWMPrdApply, 0);
    gPWM.W = __IQsat(gPWM.W, gPWM.gPWMPrdApply, 0);
    
#if 0               
    if(gSubCommand.bit.CancelNarrorP == 0)      //不加窄脉冲控制
    {
        gPWM.U = __IQsat(gPWM.U, gPWM.gPWMPrdApply, 0);
        gPWM.V = __IQsat(gPWM.V, gPWM.gPWMPrdApply, 0);
        gPWM.W = __IQsat(gPWM.W, gPWM.gPWMPrdApply, 0);
    }
    else                                        // 去掉窄脉冲
    {                                            
        m_Min = (long)gDeadBand.DeadBand + 1;
        m_Max = (long)(gPWM.gPWMPrdApply - m_Min);
// U相窄脉冲控制
        m_Deta = gPWM.U - m_Max;
        if(gPWM.U < (m_Min>>1))
        {
            gPWM.U = 0; 
        }
        else if(gPWM.U < m_Min)	
        {
            gPWM.U = m_Min;
        }
        else if(m_Deta < 0)				
        {
            ;   // 不处理
        }
        else if(m_Deta < (m_Min>>1))	
        {
            gPWM.U = m_Max;
        }
        else    // m_Deta > (m_Min>>1)
        {
            gPWM.U = gPWM.gPWMPrdApply;
        }
// V相窄脉冲控制
        m_Deta = gPWM.V - m_Max;
        if(gPWM.V < (m_Min>>1))	
        {
            gPWM.V = 0; 
        }
        else if(gPWM.V < m_Min)	
        {
            gPWM.V = m_Min;
        }
        else if(m_Deta < 0)	
        {
            ;
        }
        else if(m_Deta < (m_Min>>1))
        {
            gPWM.V = m_Max;
        }
        else
        {
            gPWM.V = gPWM.gPWMPrdApply;
        }
// W相窄脉冲控制
        m_Deta = gPWM.W - m_Max;
        if(gPWM.W < (m_Min>>1))
        {
            gPWM.W = 0; 
        }
        else if(gPWM.W < m_Min)
        {
            gPWM.W = m_Min;
        }
        else if(m_Deta < 0)
        {
            ;
        }
        else if(m_Deta < (m_Min>>1))
        {
            gPWM.W = m_Max;
        }
        else
        {
            gPWM.W = gPWM.gPWMPrdApply;
        }
    }
#endif

}

/*************************************************************
	设置EPWM模块的寄存器，实际发送PWM波形，包括对EPWM模块BUG的规避
*************************************************************/
// 处理端点切换后写入各相周期及比较寄存器。
void SendPWM()
{
    // DirectActFlagU  判断条件为 DirectActFlagU != 0。
    static Uint DirectActFlagU = 0;
    // DirectActFlagV  判断条件为 DirectActFlagV != 0。
    static Uint DirectActFlagV = 0;
    // DirectActFlagW  判断条件为 DirectActFlagW != 0。
    static Uint DirectActFlagW = 0;
//#ifdef TMS320F2808                  // ePWM模块bug规避, 28035无需规避
	//...恢复寄存器柚?
	EALLOW;

	if(EPWMFlagU != 0)
	{
		EPWMFlagU = 0;
		EPwm1Regs.AQCTLA.all = 0x90;
        if(DirectActFlagU != 0)
        {
            EPwm1Regs.CMPCTL.bit.SHDWAMODE = 0;
            DirectActFlagU = 0;
        }
	}
	if(EPWMFlagV != 0)
	{
		EPWMFlagV = 0;
		EPwm2Regs.AQCTLA.all = 0x90;
        if(DirectActFlagV != 0)
        {
            EPwm2Regs.CMPCTL.bit.SHDWAMODE = 0;
            DirectActFlagV = 0;
        }        
	}
	if(EPWMFlagW != 0)
	{
		EPWMFlagW = 0;
		EPwm3Regs.AQCTLA.all = 0x90;
        if(DirectActFlagW != 0)
        {
            EPwm3Regs.CMPCTL.bit.SHDWAMODE = 0;
            DirectActFlagW = 0;
        }
	}

	//...(CMPR=!0)=>(CMPR=0)、(CMPR=!0)=>(CMPR=0)第一拍修改寄存器
	if(EPwm1Regs.TBSTS.bit.CTRDIR == 0)    //下降沿执行的中断
    {
        // 零比较值和满周期比较值分别处理，还要检查上一次写入的 CMPA 才能识别边界切换。
        if(gPWM.U == 0)
    	{
    		if(EPwm1Regs.CMPA.half.CMPA != 0)
    		{
    			EPwm1Regs.AQCTLA.all = 0x91;
    			EPWMFlagU = 1;
    		}
    	}
    	else
    	{
    		if(EPwm1Regs.CMPA.half.CMPA == 0)
    		{
    			EPwm1Regs.AQCTLA.all = 0x12;
                EPwm1Regs.CMPCTL.bit.SHDWAMODE = 1;
                EPWMFlagU = 1;
                DirectActFlagU = 1;
    		}
    	}

    	if(gPWM.V == 0)
    	{
    		if(EPwm2Regs.CMPA.half.CMPA != 0)
    		{
    			EPwm2Regs.AQCTLA.all = 0x91;
    			EPWMFlagV = 1;
    		}
    	}
    	else
    	{
    		if(EPwm2Regs.CMPA.half.CMPA == 0)
    		{
    			EPwm2Regs.AQCTLA.all = 0x12;
                EPwm2Regs.CMPCTL.bit.SHDWAMODE = 1;
    			EPWMFlagV = 1;
                DirectActFlagV = 1;
    		}
    	}

    	if(gPWM.W == 0)
    	{
    		if(EPwm3Regs.CMPA.half.CMPA != 0)
    		{
    			EPwm3Regs.AQCTLA.all = 0x91;
    			EPWMFlagW = 1;
    		}
    	}
    	else
    	{
    		if(EPwm3Regs.CMPA.half.CMPA == 0)
    		{
    			EPwm3Regs.AQCTLA.all = 0x12;
                EPwm3Regs.CMPCTL.bit.SHDWAMODE = 1;
    			EPWMFlagW = 1;
                DirectActFlagW = 1;
    		}
    	}

        //EPwm1Regs.CMPB = gADC.DelayApply;
    }
    else     //上升沿执行的中断   
    {
        if(gPWM.U == gPWM.gPWMPrdApply)
        {
            if(EPwm1Regs.CMPA.half.CMPA != gPWM.gPWMPrdApply)
            {
                EPwm1Regs.AQCTLA.all = 0x98;
                EPWMFlagU = 1;
            }
        }
        else
        {
            if(EPwm1Regs.CMPA.half.CMPA == gPWM.gPWMPrdApply)
            {
                EPwm1Regs.CMPCTL.bit.SHDWAMODE = 1;
                EPwm1Regs.AQCTLA.all = 0x84; 
                EPWMFlagU = 1;
                DirectActFlagU = 1;
            }
        }

        if(gPWM.V == gPWM.gPWMPrdApply)
        {
            if(EPwm2Regs.CMPA.half.CMPA != gPWM.gPWMPrdApply)
            {
                EPwm2Regs.AQCTLA.all = 0x98;
                EPWMFlagV = 1;
            }
        }
        else
        {
            if(EPwm2Regs.CMPA.half.CMPA == gPWM.gPWMPrdApply)
            {
                EPwm2Regs.CMPCTL.bit.SHDWAMODE = 1;                
                EPwm2Regs.AQCTLA.all = 0x84;                
                EPWMFlagV = 1;
                DirectActFlagV = 1;
            }
        }


        if(gPWM.W == gPWM.gPWMPrdApply)
        {
            if(EPwm3Regs.CMPA.half.CMPA != gPWM.gPWMPrdApply)
            {
                EPwm3Regs.AQCTLA.all = 0x98;
                EPWMFlagW = 1;
            }
        }
        else
        {
            if(EPwm3Regs.CMPA.half.CMPA == gPWM.gPWMPrdApply)
            {
                EPwm3Regs.CMPCTL.bit.SHDWAMODE = 1;
                EPwm3Regs.AQCTLA.all = 0x84;
                EPWMFlagW = 1;
                DirectActFlagW = 1;
            }
        }

        //6EPwm1Regs.CMPB = EPwm1Regs.TBPRD - gADC.DelayApply;
    }    

	// 三路共用本次应用的周期，随后按 U、V、W 顺序写入 ePWM1、2、3 的 CMPA。
	EPwm1Regs.TBPRD = gPWM.gPWMPrdApply; 
	//EPwm1Regs.CMPB  = EPwm1Regs.TBPRD - gADC.DelayApply;
	EPwm2Regs.TBPRD = gPWM.gPWMPrdApply;
	EPwm3Regs.TBPRD = gPWM.gPWMPrdApply;    

    EPwm1Regs.CMPA.half.CMPA = gPWM.U;
    EPwm2Regs.CMPA.half.CMPA = gPWM.V;
    EPwm3Regs.CMPA.half.CMPA = gPWM.W;   
	EDIS;        
}

