// Motor 侧软件保护分别维护过载、缺相和限流等状态。
// 故障位可同时置位，功能层负责选择要显示的故障。
/************************************************************
文件功能:电机和变频器保护程序
文件版本： 
最新更新： 

*************************************************************/
#include "MotorInvProtectInclude.h"

// // 全局变量定义
// gOverLoad  电机及变频器的过载累计状态。
OVER_LOAD_PROTECT		gOverLoad;
// gPhaseLose  输出缺相检测的各相统计。
PHASE_LOSE_STRUCT		gPhaseLose;
// gInLose  输入缺相判据的采样和计时。
INPUT_LOSE_STRUCT		gInLose;
// gLoadLose  掉载检测状态和持续时间。
LOAD_LOSE_STRUCT		gLoadLose;
// gFanCtrl  风扇启停请求与延时。
FAN_CTRL_STRUCT			gFanCtrl;
Ulong					gBuffResCnt;	//缓冲电阻保护变量
Uint16                  gErrUdc;//故障时母线电压
// gCBCProtect  逐周期限流事件标志及分相统计。
CBC_PROTECT_STRUCT		gCBCProtect;
// gError  电机保护位图与故障现场。
struct FAULT_CODE_INFOR_STRUCT_DEF  gError;

//变频器和电机的过载表
Uint const gInvOverLoadTable[10] =      /*表长度10；表步长10%；表最小值:120%；表最大值:210%*/
{
	36000,				//120%变频器电流		1小时过载  
	15000,				//130%变频器电流		25分钟过载
	2400,				//140%变频器电流		4分钟过载
	600,				//150%变频器电流		1分钟过载 
	300,				//160%变频器电流		30s过载  
	120,				//170%变频器电流		12秒过载   
	60,					//180%变频器电流		6秒过载	
	20, 				//190%变频器电流		2秒过载    
	10, 				//200%变频器电流		1秒过载    
	5,					//210%变频器电流		0.5秒过载	增加一个最大值		
};
Uint const gInvOverLoadTableForP[9] =       /*表长度10；表步长4%；表最小值:105%；表最大值:141%*/
{
		18000,				//110%变频器电流   30.0分钟
        6000,				//117%变频器电流   10.0分钟
        1800,				//124%变频器电流   3.0分钟
        600,				//131%变频器电流   1.0分钟
        400,				//138%变频器电流   40 秒
        250,				//145%变频器电流   25 秒
        90,					//152%变频器电流   9 秒
        50,					//159%变频器电流   5 秒
        20					//166%变频器电流   2 秒
};

//变频器过载累计量的消除系数
// gInvOverLoadDecTable  变频器过载累计量的衰减参数表。
Ulong const gInvOverLoadDecTable[12] =
{
        (65536L*60/2),      //0%变频器电流    0.2分钟消除过载
        (65536L*60/3),		//10%变频器电流   0.3分钟消除过载
        (65536L*60/4),		//20%变频器电流   0.4分钟消除过载
        (65536L*60/5),		//30%变频器电流   0.5分钟消除过载
        (65536L*60/6),		//40%变频器电流   0.6分钟消除过载
        (65536L*60/7),		//50%变频器电流   0.7分钟消除过载
        (65536L*60/8),		//60%变频器电流   0.8分钟消除过载
        (65536L*60/9),		//70%变频器电流   0.9分钟消除过载
        (65536L*60/12),		//80%变频器电流   1.2分钟消除过载
        (65536L*60/17),		//90%变频器电流   1.7分钟消除过载
		(65536L*60/28),		//100%变频器电流  2.8分钟消除过载
};

#define C_MOTOR_OV_TAB_NUM      15
// gMotorOverLoadBaseTable  电机过载计算的基准表。
Uint const gMotorOverLoadBaseTable[C_MOTOR_OV_TAB_NUM] =
{
		6000,			//110%电机电流  2小时过载,单位1s
		4800,			//120%电机电流  1小时20分钟过载
		1800,			//130%电机电流  30分钟过载 
		480,				//140%电机电流  8分钟过载
		360,				//150%电机电流  6分钟过载
		180,				//160%电机电流  3分钟过载
		150,				//170%电机电流  2.5分钟过载

		 120,			//180%电机电流  2分钟过载
		 90,				//190%电机电流  1.5分钟过载
		 60,				//200%电机电流  60S过载
		 48,				//210%电机电流  48S过载
		 36,				//220%电机电流  36S过载
		 30,				//230%电机电流  30S过载
		 18,				//240%电机电流  18S过载
		 6             //250%电机电流  6S过载
};

// gMotorOverLoadTable  MotorOverLoadTimeGenerate 中写入值来自 mMotorOverLoadTime。
Uint gMotorOverLoadTable[C_MOTOR_OV_TAB_NUM] =
{
		72000,				//110%电机电流  2小时过载，单位0.1s
		48000,				//120%电机电流  1小时20分钟过载
		18000,				//130%电机电流  30分钟过载 
		4800,				//140%电机电流  8分钟过载
		3600,				//150%电机电流  6分钟过载
		1800,				//160%电机电流  3分钟过载
		1500,				//170%电机电流  2.5分钟过载

		 1200,				//180%电机电流  2分钟过载
		 900,				//190%电机电流  1.5分钟过载
		 600,				//200%电机电流  60S过载
		 480,				//210%电机电流  48S过载
		 360,				//220%电机电流  36S过载
		 300,				//230%电机电流  30S过载
		 180,				//240%电机电流  18S过载
		 60,				//250%电机电流  6S过载
};
#define C_MOTOR_OV_MAX_CUR      2500
#define C_MOTOR_OV_MIN_CUR      1100
#define C_MOTOR_OV_STEP_CUR     100

//电机过载累计量的消除系数
// gMotorOverLoadDecTable  电机过载量的衰减参数表。
Ulong const gMotorOverLoadDecTable[12] =
{
        (65536L*60/10),     //0%电机电流    1.0分钟消除过载
        (65536L*60/20),		//10%电机电流   2.0分钟消除过载
        (65536L*60/30),		//20%电机电流   3.0分钟消除过载
        (65536L*60/40),		//30%电机电流   4.0分钟消除过载
        (65536L*60/50),		//40%电机电流   5.0分钟消除过载
        (65536L*60/60),		//50%电机电流   6.0分钟消除过载
        (65536L*60/70),		//60%电机电流   7.0分钟消除过载
        (65536L*60/80),		//70%电机电流   8.0分钟消除过载
        (65536L*60/90),		//80%电机电流   9.0分钟消除过载
        (65536L*60/100),	//90%电机电流   10.0分钟消除过载
		(65536L*60/110),	//100%电机电流  11.0分钟消除过载
};

// //温度曲线表
// gTempTableP44X  P44X 温度查表数据。
Uint const gTempTableP44X[23] =
{
		624,614,603,590,576,561,		//6
		544,525,506,485,464,442,		//6
		419,395,373,350,327,305,		//6
		284,264,244,226,208				//5
};
// gTempTableP8XX  P8XX 温度查表数据。
Uint const gTempTableP8XX[23] =
{
		475,451,426,400,374,348,		//6
		323,299,275,253,232,212,		//6
		193,176,161,146,133,121,		//6
		110,100,91, 83, 76				//5
};
#if 0
// gTempTableBSMXX  TemperatureCheck 访问的数据。
Uint const gTempTableBSMXX[23] =
{
		486,461,435,412,386,361,		//6
		337,313,291,269,248,228,		//6
		209,193,176,161,148,135,		//6
		123,113,103,94, 86				//5		
};
#else
//温度曲线表,每一间隔点为4度
// gTempTableBSMXX  TemperatureCheck 访问的数据。
Uint const gTempTableBSMXX[23] =
{
		486,461,435,412,378,345,		//6
		//0,   1,  2,   3,   4,    5
		310,280,256,234,213,193,		//6
		//6,   7,  8,   9,   10,   11
		176,161,148,136,124,112,		//6
		//12,  13,  14, 15,  16,   17
		101,90,80,72, 65				//5
		//18,  19,  20, 21,  22
};
#endif
// gTempTableSEMIKON  SEMIKON 温度查表数据。
Uint const gTempTableSEMIKON[23] =
{
		558,519,480,451,418,392,		//6
		369,350,331,314,302,288,		//6
		278,269,262,254,247,243,		//6
		237,233,229,226,224				//5
};
// gTempTableWAIZHI  外置温度传感器查表数据。
Uint const gTempTableWAIZHI[23] =
{
		655,609,563,518,473,430,		//6
		389,350,314,282,251,224,		//6
		199,177,158,140,124,111,		//6
		99, 88, 78, 70, 62				//5		
};

// //文件内部函数声明
void    SoftWareErrorDeal(void);	
void	TemperatureCheck(void);					//温度检查
void	OutputPhaseLoseDetect(void);			//输出缺相检测
void 	OutputLoseReset(void);		
void	InputPhaseLoseDetect(void);				//输入缺相检测
void	ControlFan(void);						//风扇控制
void	OverLoadProtect(void);					//过载保护
void	LoadLoseDetect(void);
void	CBCLimitCurProtect(void);
void 	SetCBCEnable(void);
void 	SetCBCDisable(void);
void 	BufferResProtect(void);
void    BrakeResShortProtect(void);
/************************************************************
	变频器保护处理
************************************************************/
//电机过载曲线生成函数
// 生成电机过载时间参数。
void MotorOverLoadTimeGenerate(void)
{
	// i  gMotorOverLoadBaseTable 的下标。
	u16 i;
	// mMotorOverLoadTime  用于更新 gMotorOverLoadTable[i]。
	u32 mMotorOverLoadTime;
	// s_MotorOvloadGain  取自 gComPar.MotorOvLoad。
	static int s_MotorOvloadGain;

//只有当电机过载保护增益发生变化时才更新保护点，节省运行时间
	if(s_MotorOvloadGain != gComPar.MotorOvLoad)
	{
		for(i=0;i<14;i++)
		{
			mMotorOverLoadTime = gMotorOverLoadBaseTable[i]*(u32)gComPar.MotorOvLoad/10;
		
			if(mMotorOverLoadTime > 60000)//上限100分钟
			{
				mMotorOverLoadTime = 60000;
			}
			else if(mMotorOverLoadTime < 60)//下限6S
			{
				mMotorOverLoadTime = 60;
			}
		
			gMotorOverLoadTable[i] = mMotorOverLoadTime;
		}
	}
	
	s_MotorOvloadGain = gComPar.MotorOvLoad;
}
// 执行各项保护检查与辅助设备控制。
void InvDeviceControl(void)			
{
	SoftWareErrorDeal();				//出错处理
	TemperatureCheck();					//温度检查
	// 输出和输入缺相使用不同判据，两项检测都在本轮保护处理中执行。
	OutputPhaseLoseDetect();			//输出缺相检测
	InputPhaseLoseDetect();				//输入缺相检测
	ControlFan();						//风扇控制
	OverLoadProtect();					//过载保护
	
	LoadLoseDetect();					//掉载处理

    CBCLimitCurPrepare();				//逐波限流保护程序
	CBCLimitCurProtect();				//逐波限流情况下的过载判断

	BufferResProtect();
    BrakeResShortProtect();             //制动电阻短路保护处理
}

/*************************************************************
	软件故障处理
停机状态也可能报过流故障、过压故障
*************************************************************/
// 合并软件判据并更新故障位。
void SoftWareErrorDeal(void)					
{
// 开始判断软件故障
	if(gLineCur.CurBaseInv > 10240)			// 2.5倍过流点判断
	// (采样电流为2倍额定电流，所以实际的过流保护没有)
	{
	    DINT;
		DisableDrive();
		// 按位并入过流故障，保留此前已经置位的其他保护标志。
		gError.ErrorCode.all |= ERROR_OVER_CUR;
        gError.ErrorInfo[0].bit.Fault1 = 2;
		gLineCur.ErrorShow = gLineCur.CurPer;
        EINT;
	}
    
    if(gUDC.uDCFilter > gInvInfo.InvUpUDC)
	{
	    DisableDrive(); //停机也允许报过压，提醒用户输入电压过高
	    gError.ErrorCode.all |= ERROR_OVER_UDC;
        if(!GetOverUdcFlag())
        {
            gError.ErrorInfo[0].bit.Fault2 = 2;//软件过压
        }
        else
        {
            gError.ErrorInfo[0].bit.Fault2 = 1; //硬件过压
        }
	}
	else if(gUDC.uDCBigFilter < gInvInfo.InvLowUDC) //欠压判断,使用大滤波电压
	{
	    DisableDrive();
        if(STATUS_GET_PAR == gMainStatus.RunStep)   //避免参数辨识过程中欠压导致寄存器配置修改后没有恢复
        {
            EndOfParIdentify();
        }         
        gMainStatus.RunStep = STATUS_LOW_POWER;
        gMainStatus.SubStep = 0;
		DisConnectRelay();	
		gError.ErrorCode.all |= ERROR_UNDER_UDC;
        gMainStatus.StatusWord.bit.LowUDC = 0;
	}

	if(//(gMainStatus.RunStep == STATUS_LOW_POWER) ||                         // 欠压
	   (gError.ErrorCode.all & ERROR_SHORT_EARTH) == ERROR_SHORT_EARTH)
	{
		gUDC.uDCBigFilter = gUDC.uDCFilter;
		return;										//欠压状态下不判断软件故障
	}
	if((STATUS_STOP == gMainStatus.RunStep) &&
        (gError.LastErrorCode != gError.ErrorCode.all) && 
        (gError.ErrorCode.all != 0))
	{
	    // 记录变化后的故障字，持续存在且位图未变的故障不会重复进入这一分支。
	    gError.LastErrorCode = gError.ErrorCode.all;
        if(0 != gError.ErrorCode.all)
        {
			gPhase.IMPhase += 0x4000L;				//故障复位后运行角度发生变化
        }
    }
    
// 开始故障复位
	if(gSubCommand.bit.ErrorOK == 1) 			
	{
		gError.ErrorCode.all = 0;
        gError.ErrorInfo[0].all = 0;
        gError.ErrorInfo[1].all = 0;
        gError.ErrorInfo[2].all = 0;
        gError.ErrorInfo[3].all = 0;
        gError.ErrorInfo[4].all = 0;
        gBrake.ErrCode = 0;
        gLineCur.ErrorShow = 0;
        //CBC中断复位
        EALLOW;
        EPwm2Regs.TZCLR.bit.CBC = 1;
        EPwm2Regs.TZCLR.bit.INT = 1;
        EDIS;
		if(gMainStatus.ErrFlag.bit.OvCurFlag == 1)
		{
			gMainStatus.ErrFlag.bit.OvCurFlag = 0;
			//gPhase.IMPhase += 16384;
			EALLOW;
			EPwm2Regs.TZCLR.bit.OST = 1;
			EPwm3Regs.TZCLR.bit.OST = 1;
			EPwm1Regs.TZCLR.bit.OST = 1;
			EPwm1Regs.TZCLR.bit.INT = 1;
			EDIS;
		}
	}


}

/************************************************************
温度检查,说明如下:

1、机型小于等于10       (2.2Kw 以下)
	温度曲线:	     1		TABLE_P44X
				2		TABLE_P8XX
				3		TABLE_SEMIKON
				4		TABLE_BSMXX

2、机型在（11～18之间） (11Kw 到 30Kw)
	温度曲线:	     1		TABLE_BSMXX
				2		TABLE_P44X
				3~4		TABLE_SEMIKON

3、机型在（19～26之间） (37Kw 到 200Kw,并且包含37, 不包含200)
	温度采样外置：		TABLE_WAIZHI

4、机型大于等于27		TABLE_BSMXX

5、机型大于等于27时，温度采样电路不同，需要进行3.3V和3V的转换；

6、机型大于等于19的85度保护；其他机型95度保护；

表格排列方式：每4度作一个数据，起始地址数据为12度，数据值为AD采样值
AD采样值：AD_RESULT>>6
************************************************************/
// 检查温度是否满足保护条件。
void TemperatureCheck(void)
{
	// m_pTable  计算中间值，按 (Uint *)gTempTableBSMXX 求得。
	Uint    * m_pTable;
	// m_TempAD  计算中间值，按 (gTemperature.TempAD>>6) 求得。
	// m_IndexLow  m_pTable 的下标。
	// m_IndexHigh  m_pTable 的下标。
	// m_Index  用于更新 m_IndexHigh。
	// m_ErrTemp  取自 85。
	Uint    m_TempAD,m_IndexLow,m_IndexHigh,m_Index,m_ErrTemp;
	// m_LimtCnt  判断条件为 m_LimtCnt < 7。
	Uint    m_LimtCnt;
    // mType  用于更新 gTemperature.TempBak。
    Uint    mType;

	//...准备温度表,690V的温度采样和保护与380V机型大于27的一致
	if(INV_VOLTAGE_690V == gInvInfo.InvVoltageType)
    {
       mType = 28;
    }
    else  if(INV_VOLTAGE_1140V == gInvInfo.InvVoltageType)
    {
       
       mType = 20;  /*1140V 过温点和温度曲线设定为外置温度曲线 2011.7.26 L1082*/
    }
    else
    {
        mType = gInvInfo.InvTypeApply;
    }

    if((gInvInfo.InvTypeSet>100) && (gInvInfo.InvTypeSet<200))    //380V改制为220V机型温度曲线处理
    {
        mType = gInvInfo.InvTypeGaiZhi; 
    }

    
// 温度曲线的选定,保护温度点的确定,<=7.5KW或大于37KW 85度,其他95度
	m_pTable = (Uint *)gTempTableBSMXX;
	if((mType <= 13)||(mType >=21))
	{
		m_ErrTemp = 85;
	}
	else
	{
		m_ErrTemp = 95;
	}


// 硬件采样，以及采样电路的修正
    m_TempAD = (gTemperature.TempAD>>6);


// 开始查询温度表
	m_IndexLow  = 0;
	m_IndexHigh = 22;
	m_Index = 11;
	if(m_TempAD >= m_pTable[m_IndexLow])
	{	
		mType = 12<<4;//最低温度12度
	}
	else if(m_TempAD <= m_pTable[m_IndexHigh])
	{
		mType = 100<<4;//最高温度100度
	}
	else
	{
		m_LimtCnt = 0;
		while(m_LimtCnt < 7)
		{
			m_LimtCnt++;					//避免死循环
			if(m_TempAD == m_pTable[m_Index])
			{
				mType = (m_Index<<6) + (12 * 16);
				break;
			}
			else if(m_IndexLow+1 == m_IndexHigh)
			{
				mType = (m_IndexLow<<6) + (12 * 16) 
							+ ((m_pTable[m_IndexLow] - m_TempAD)<<6)
				                /(m_pTable[m_IndexLow] - m_pTable[m_IndexHigh]);
				break;
			}
			
			if(m_TempAD > m_pTable[m_Index])
			{
				m_IndexHigh = m_Index;
			}
			else
			{
				m_IndexLow = m_Index;
			}
			m_Index = (m_IndexLow + m_IndexHigh)>>1;
		}
	}
	if(mType - gTemperature.TempBak >= 8)			//温度变化超过0.5度才赋值
	{
		gTemperature.TempBak = mType;
		gTemperature.Temp = mType>>4;
	}

// 开始作温度判断和报警处理
	gTemperature.ErrCnt++;
	if(gTemperature.Temp < m_ErrTemp)
	{	
		gTemperature.ErrCnt = 0;
	}

	if(gTemperature.ErrCnt >= 5)
	{
		gTemperature.ErrCnt = 0;
		gError.ErrorCode.all |= ERROR_INV_TEMPERTURE;		//过热报警
	}

}

/************************************************************
	输出缺相检测
************************************************************/
// 根据三相输出判断缺相。
void OutputPhaseLoseDetect(void)			
{
	// m_U  计算中间值，按 gPhaseLose.TotalU/gPhaseLose.Cnt 求得。
	// m_V  计算中间值，按 gPhaseLose.TotalV/gPhaseLose.Cnt 求得。
	// m_W  计算中间值，按 gPhaseLose.TotalW/gPhaseLose.Cnt 求得。
	Uint m_U,m_V,m_W;
	// m_Max  用于更新 gPhaseLose.errMaxCur。
	// m_Min  用于更新 gPhaseLose.errMinCur。
	Uint m_Max,m_Min;

	/*gPhaseLose.TotalU += abs(gIUVWQ24.U >> 12);
	gPhaseLose.TotalV += abs(gIUVWQ24.V >> 12);
	gPhaseLose.TotalW += abs(gIUVWQ24.W >> 12);

    //gPhaseLose.Time   += gPWM.gPWMPrdApply;
    //gPhaseLose.Time += 2000L * DSP_CLOCK;
	gPhaseLose.Time += gMainCmd.FreqReal;
	*/
    //gPhaseLose.Cnt ++;
    
	if((gSubCommand.bit.OutputLost == 0) ||	
	   (gMainCmd.FreqReal < 80) ||		//0.8Hz以下不检测 缺相电机跑不起来，矢量运行频率可能到不了0.8Hz，报不出来
	   //(gMainCmd.FreqSetReal < 80) ||          //给定频率0.8Hz以下不检测，不会存在漏报情况
	   (gMainCmd.Command.bit.StartDC == 1) ||		//直流制动状态下不检测
	   (gMainCmd.Command.bit.StopDC  == 1) ||
	   ((gMainStatus.RunStep != STATUS_RUN) && 		//不是运行或者速度搜索阶段
	    (gMainStatus.RunStep != STATUS_SPEED_CHECK)))
	{
		OutputLoseReset();
		return;
	}    

	if(gPhaseLose.Cnt < 2000)  ///1000ms
	{
		return;
	}

	m_U = gPhaseLose.TotalU/gPhaseLose.Cnt;
	m_V = gPhaseLose.TotalV/gPhaseLose.Cnt;
	m_W = gPhaseLose.TotalW/gPhaseLose.Cnt;

	m_Max = (m_U > m_V) ? m_U : m_V;
	m_Min = (m_U < m_V) ? m_U : m_V;
	m_Max = (m_Max > m_W) ? m_Max : m_W;
	m_Min = (m_Min < m_W) ? m_Min : m_W;
	m_Min = Max(m_Min,1);

	//if((m_Max > 1000) && (m_Max/m_Min > 10))  ///1024(25%)
	if((m_Max > 410) && (m_Max/m_Min > 10))//电流有效值大于10%
	{
		gError.ErrorCode.all |= ERROR_OUTPUT_LACK_PHASE;
		if(gMainStatus.RunStep == STATUS_RUN) gError.ErrorInfo[1].bit.Fault4 = 1;
		else gError.ErrorInfo[1].bit.Fault4 = 2;
		gPhaseLose.errMaxCur = m_Max;
		gPhaseLose.errMinCur = m_Min;			
	}

	OutputLoseReset();			
}

// 累积输出缺相检测数据。
void OutputLoseAdd(void)		//输出缺相检测累加电流处理
{
	gPhaseLose.TotalU += abs(gIUVWQ24.U >> 12);
	gPhaseLose.TotalV += abs(gIUVWQ24.V >> 12);
	gPhaseLose.TotalW += abs(gIUVWQ24.W >> 12);

    gPhaseLose.Time += gMainCmd.FreqReal;
	gPhaseLose.Cnt ++;
}

// 清除输出缺相统计。
void OutputLoseReset(void)		//输出缺相检测复位寄存器处理
{
	gPhaseLose.Cnt = 0;
	gPhaseLose.TotalU = 0;
	gPhaseLose.TotalV = 0;
	gPhaseLose.TotalW = 0;
	gPhaseLose.Time   = 0;
}

/************************************************************
	输入缺相检测
缺相检测原理: 
    继电器故障信号与缺相信号复合， 正常的时候一直为高；
    若PL一直为低，则继电器没有吸合；
    若PL为方波，则缺相；    
2808Dsp PL信号与VOE(硬件过压)信号在硬件上复合在一起，VOE有效时，采样为低(0)；
28035Dsp的VOE信号是单独的，缺相采样为PL信号；
18.5kw 以上才有缺相电路
************************************************************/
// 判断输入侧缺相条件。
void InputPhaseLoseDetect(void)			
{
	if(((STATUS_RUN!=gMainStatus.RunStep)&&(STATUS_SPEED_CHECK!=gMainStatus.RunStep)  //运行或转速跟踪状态才检测
	    &&(STATUS_GET_PAR!=gMainStatus.RunStep))||
	   (gInvInfo.InvTypeApply < gInLose.ForeInvType))
	{
		gInLose.Cnt = 0;
		gInLose.UpCnt = 0;
		gInLose.ErrCnt = 0;
		gInLose.CntRes = 0;
		gInLose.UpCntRes = 0;
		return;
	}
    
	if(PL_INPUT_HIGH)           // PL是高电平		
	{
		gInLose.UpCnt ++;
		gInLose.UpCntRes ++;
	}
    
	if(gInLose.UpCntRes != 0)	// 持续500ms的PL低电平判断为继电器故障
	{
		gInLose.CntRes++;	
		if(gInLose.CntRes >= 250)       // 500ms
		{
            if((gSubCommand.bit.RelayEnalbe == 1) &&          //F9-12-十位
	       (gInLose.UpCntRes >= 249) && (gInvInfo.InvTypeApply >= 19))
			{
			    gError.ErrorCode.all |= ERROR_RESISTANCE_CONTACK;
			}
			gInLose.CntRes = 0;
			gInLose.UpCntRes = 0;
		}
	}

	gInLose.Cnt++;	
	if(gInLose.Cnt < 500)       //  缺相检测1sec一个循环 
    {
        return;
    }

	if((gSubCommand.bit.InputLost == 1) &&              //F9-12-个位
	   (gInLose.UpCnt > 5) && (gInLose.UpCnt < 485))    // 1sec内PL存在低电平，为缺相方波
	{
		gInLose.ErrCnt++;
		if(gInLose.ErrCnt >= 2)
		{
			gError.ErrorCode.all |= ERROR_INPUT_LACK_PHASE;
			gInLose.ErrCnt = 0;
		}
	}
	else
	{
		gInLose.ErrCnt = 0;
	}
	gInLose.Cnt = 0;
	gInLose.UpCnt = 0;
}

/************************************************************
	风扇控制
1）	上电缓冲状态结束后1秒钟内风扇不运行；
2）	运行状态，风扇运行；
3）	直流制动等待期间，风扇运行
4）	模块温度低于40度，风扇停止；温度高于42度风扇运行；40～42度之间不变化。
5)	风扇启动后至少10秒才关闭
************************************************************/
// 按当前运行及散热条件控制风扇。
void ControlFan(void)						
{
	if(gMainStatus.RunStep == STATUS_LOW_POWER)
	{
		TurnOffFan();
		gFanCtrl.EnableCnt = 0;
		return;
	}

	gFanCtrl.EnableCnt++;
	if(gFanCtrl.EnableCnt < 500)
	{
		TurnOffFan();
		return;
	}
	gFanCtrl.EnableCnt = 500;

	if((gMainCmd.Command.bit.Start == 1) ||
	   (gTemperature.Temp > 42) ||
	   (gSubCommand.bit.FanNoStop == 1))
	{
		gFanCtrl.RunCnt = 0;
		TurnOnFan();
	}
	else if(gTemperature.Temp < 40)
	{
		gFanCtrl.RunCnt++;
		if(gFanCtrl.RunCnt >= 5000)
		{
			gFanCtrl.RunCnt = 5000;
			TurnOffFan();
		}
	}
}

/************************************************************
	变频器和电机过载保护
************************************************************/
// 累计变频器和电机的过载量。
void OverLoadProtect(void)				
{
	// m_LDeta  保护判据的长整型差值。
	Ulong m_LDeta = 0;
	// m_Cur  取自 gLineCur.CurPer。
	// m_Data  计算中间值，按 gOverLoad.FilterRealFreq * 3 + 31207 求得。
	// m_Index  gMotorOverLoadTable 的下标。
	// m_CurBaseInv  取自 gLineCur.CurBaseInv。
	Uint m_Cur,m_Data,m_Index,m_CurBaseInv;
	// m_TorCurBottom  取自 1200。
	// m_TorCurUpper  取自 2100。
	// m_TorCurStep  取自 100。
	// m_TorCurData  用于更新 m_Data。
	Uint m_TorCurBottom,m_TorCurUpper,m_TorCurStep,m_TorCurData;
    // m_TorCurLine  计算中间值，按 (Uint *)gInvOverLoadTable 求得。
    Uint *m_TorCurLine;

    m_CurBaseInv = gLineCur.CurBaseInv;
	m_Cur = gLineCur.CurPer;


    if(gCtrMotorType == DC_CONTROL)	//****直流制动状态表示电流放大1.414处理****
    {
        m_CurBaseInv = ((Ulong)m_CurBaseInv * 5792)>>12;
		m_Cur 		 = ((Ulong)m_Cur * 5792)>>12;
    }
    
	gOverLoad.FilterInvCur = Filter16(m_CurBaseInv,gOverLoad.FilterInvCur);
	gOverLoad.FilterMotorCur = Filter16(m_Cur,gOverLoad.FilterMotorCur);
	gOverLoad.FilterRealFreq = Filter16(gMainCmd.FreqReal,gOverLoad.FilterRealFreq);

	if(gMainStatus.RunStep == STATUS_LOW_POWER)
	{
		gOverLoad.InvTotal.all = 0;
		gOverLoad.MotorTotal.all = 0;
		gOverLoad.Cnt = 0;
		gMainStatus.StatusWord.bit.PerOvLoadInv = 0;
		gMainStatus.StatusWord.bit.PerOvLoadMotor = 0;
		return;
	}

	gOverLoad.Cnt++;
	if(gOverLoad.Cnt < 5)		
	{
        return;		    //每10ms判断一次
	}
	gOverLoad.Cnt = 0;

	////////////////////////////////////////////////////////////////
	//选择过载曲线

    if(0 == gInvInfo.GPType)        //G型机过载曲线，恒转矩负载机型
    {
		m_TorCurLine    = (Uint *)gInvOverLoadTable;				
        m_TorCurBottom  = 1200;     //115%变频器电流
        m_TorCurUpper   = 2100;     //最大值210%过载   
        m_TorCurStep    = 100;
        m_TorCurData    = 5;        //>=210%,0.5s过载
    }
    else                            //P型机过载曲线，风机、水泵类负载机型
    {       
        m_TorCurLine    = (Uint *)gInvOverLoadTableForP;
        m_TorCurBottom  = 1050;
        m_TorCurUpper   = 1410;     //最大值140%过   
        m_TorCurStep    = 40;
        m_TorCurData    = 10;        //>=150%,1.0s过载
    }

	////////////////////////////////////////////////////////////////
	//开始判断变频器的过载
	m_Cur = ((Ulong)gOverLoad.FilterInvCur * 1000L) >> 12;
	if(m_Cur < m_TorCurBottom)//按照当前电流大小消除过载累计量
    {
		if(gOverLoad.InvTotal.half.MSW < 32)
		{
			gOverLoad.InvTotal.all = 0;
		}
        else if(gMainStatus.RunStep == STATUS_STOP)
		{
			gOverLoad.InvTotal.all -= gInvOverLoadDecTable[0];  
		}
		else if(m_Cur < 1000)       
		{
			gOverLoad.InvTotal.all -= gInvOverLoadDecTable[m_Cur/100 + 1];
		}
	}
	else
	{
		if(gOverLoad.FilterRealFreq < 500)		//Imax = 1.05I
		{
			m_Data = gOverLoad.FilterRealFreq * 3 + 31207;
			m_Cur  = (((Ulong)m_Cur)<<15)/m_Data;
		}
		if(m_Cur >= m_TorCurUpper)
		{
			m_Data = m_TorCurData;
		}
		else
		{
			m_Index = (m_Cur - m_TorCurBottom)/m_TorCurStep;
			m_Data = *(m_TorCurLine + m_Index) -
			         (((long)(*(m_TorCurLine + m_Index)) - (*(m_TorCurLine + m_Index + 1))) * 
					  (long)(m_Cur - m_TorCurBottom - m_Index * m_TorCurStep))/m_TorCurStep;
		}
		m_LDeta = ((Ulong)3600<<16)/(Uint)m_Data;
		gOverLoad.InvTotal.all += m_LDeta;
	    	
		if(gOverLoad.InvTotal.half.MSW >= 36000)
		{
			gOverLoad.InvTotal.half.MSW = 36000;
			//AddOneError(ERROR_INV_OVER_LOAD,1);

			gMainStatus.StatusWord.bit.PerOvLoadInv = 0;
			gError.ErrorCode.all |= ERROR_INV_OVER_LAOD;
            gError.ErrorInfo[1].bit.Fault1 = 2;
            gLineCur.ErrorShow = gLineCur.CurPer; //zzb1812
		}
	}
	gOverLoad.InvShow = gLineCur.CurPer;
    //变频器过载预报警处理
	if(((gOverLoad.InvTotal.all + m_LDeta * 1000UL)>>16) > 36000)
	{
		gMainStatus.StatusWord.bit.PerOvLoadInv = 1;
	}
	else
	{
		gMainStatus.StatusWord.bit.PerOvLoadInv = 0;
	}

	MotorOverLoadTimeGenerate();//电机过载曲线生成函数
	////////////////////////////////////////////////////////////////
	//开始判断电机的过载
	//if(gMainCmd.SubCmd.bit.MotorOvLoadEnable == 0)
	if(gSubCommand.bit.MotorOvLoad == 0)
	{
		gOverLoad.MotorTotal.all = 0;
		gMainStatus.StatusWord.bit.PerOvLoadMotor = 0;
		return;
	}
	//m_Cur = ((Ulong)gOverLoad.FilterMotorCur * 1000L)>>12;
	//m_Cur = ((Ulong)m_Cur * 100L)/gBasePar.MotorOvLoad;
	//m_LDeta = (Ulong)m_Cur * (Ulong)gMotorInfo.CurBaseCoff;
	m_Cur = ((Ulong)gOverLoad.FilterMotorCur * 1000L)>>12;
//	m_Cur = ((Ulong)m_Cur * gComPar.MotorOvLoadCurCoff)/100;//电机过载保护电流系数用于实现额定电流以下的电机过载保护
                                                            	//然后用该保护电流查询过载保护曲线
	m_LDeta = (Ulong)m_Cur * (Ulong)gMotorInfo.CurBaseCoff;
	if(m_LDeta >= (C_MOTOR_OV_MAX_CUR * 256L))
	{
		m_Cur = C_MOTOR_OV_MAX_CUR;
	}
	else
	{
		m_Cur = m_LDeta>>8;
	}

	if(m_Cur < C_MOTOR_OV_MIN_CUR)
	{
		if(gOverLoad.MotorTotal.half.MSW < 10)
		{
			gOverLoad.MotorTotal.all = 0;
		}
        else if(gMainStatus.RunStep == STATUS_STOP)
		{
			gOverLoad.MotorTotal.all -= gMotorOverLoadDecTable[0];  
		}
		else if(m_Cur < 1000)                   /*小于100%额定电流按照电流消除电机过载*/
		{
			gOverLoad.MotorTotal.all -= gMotorOverLoadDecTable[m_Cur/100 + 1];  
		}
	}
	else
	{
		if(m_Cur >= C_MOTOR_OV_MAX_CUR)
		{
			m_Data = gMotorOverLoadTable[C_MOTOR_OV_TAB_NUM - 1];
		}
		else
		{
			m_Index = (m_Cur - C_MOTOR_OV_MIN_CUR)/C_MOTOR_OV_STEP_CUR;
			m_Data = gMotorOverLoadTable[m_Index] -
			         ((long)(gMotorOverLoadTable[m_Index] - gMotorOverLoadTable[m_Index+1]) * 
					  (long)(m_Cur - C_MOTOR_OV_MIN_CUR - m_Index * C_MOTOR_OV_STEP_CUR))/C_MOTOR_OV_STEP_CUR;
		}
		m_LDeta = ((Ulong)3600<<16)/(Uint)m_Data;
		gOverLoad.MotorTotal.all += m_LDeta;

		if(gOverLoad.MotorTotal.half.MSW > 36000)
		{
			gOverLoad.MotorTotal.half.MSW = 36000;
			//AddOneError(ERROR_MOTOR_OVER_LOAD,1);
			gMainStatus.StatusWord.bit.PerOvLoadMotor = 0;
			gError.ErrorCode.all |= ERROR_MOTOR_OVER_LOAD;
		}		
	}
    //电机过载预报警处理   
	//if(gOverLoad.MotorTotal.half.MSW > gBasePar.PerMotorOvLoad * 360)
	if(gOverLoad.MotorTotal.half.MSW > gComPar.PerMotorOvLoad * 360)
	{
		gMainStatus.StatusWord.bit.PerOvLoadMotor = 1;
	}
	else
	{
		gMainStatus.StatusWord.bit.PerOvLoadMotor = 0;
	}
}


/************************************************************
	处于逐波限流状态下的过载保护
//单管持续逐波限流时间超过5000ms保护，对应2500个2ms
三相合成逐波限流脉冲个数超过150个保护，10s内无脉冲，之前影响清除
************************************************************/
// 按各相超限持续情况判断逐周期限流保护。
void CBCLimitCurProtect(void)
{
	// m_CurU  计算中间值，按 (int)(((long)gIUVWQ12.U * (long)m_Coff)>>10) 求得。
	// m_CurV  计算中间值，按 (int)(((long)gIUVWQ12.V * (long)m_Coff)>>10) 求得。
	// m_CurW  计算中间值，按 (int)(((long)gIUVWQ12.W * (long)m_Coff)>>10) 求得。
	// m_Coff  计算中间值，按 (((long)gMotorInfo.Current)<<10) / gInvInfo.InvCurrent 求得。
	int     m_CurU,m_CurV,m_CurW,m_Coff;
	// m_Max  判断条件为 m_Max > gCBCProtect.TotalW。
	// m_Add  取自 2。
	// m_Sub  保护计算的差值。
	int	    m_Max,m_Add,m_Sub;
    // m_Limit  取自 10。
    Uint    m_Limit;
    
	if(gSubCommand.bit.CBCEnable == 1)
	{
		if(gCBCProtect.EnableFlag == 0) SetCBCEnable();	//启用逐波限流功能
	}
	else
	{
		if(gCBCProtect.EnableFlag == 1) SetCBCDisable();//取消逐波限流功能
	}
		
	//开始分别计算三相电流绝对值的积分
	m_Coff = (((long)gMotorInfo.Current)<<10) / gInvInfo.InvCurrent;
	m_CurU = (int)(((long)gIUVWQ12.U * (long)m_Coff)>>10);
	m_CurU = abs(m_CurU);
	m_CurV = (int)(((long)gIUVWQ12.V * (long)m_Coff)>>10);
	m_CurV = abs(m_CurV);
	m_CurW = (int)(((long)gIUVWQ12.W * (long)m_Coff)>>10);
	m_CurW = abs(m_CurW);
    
	//开始判断是否有一相持续大电流超过5秒
	// 各相超限时独立累加，未超限时计数减半，短时回落仍保留部分历史。
	if(m_CurU > 9267)	gCBCProtect.CntU++;             // 9267 = 4096 * 1.414 * 1.6
	else				gCBCProtect.CntU = gCBCProtect.CntU>>1;
	gCBCProtect.CntU = (gCBCProtect.CntU > 3000)?3000:gCBCProtect.CntU;

	if(m_CurV > 9267)	gCBCProtect.CntV++;
	else				gCBCProtect.CntV = gCBCProtect.CntV>>1;
	gCBCProtect.CntV = (gCBCProtect.CntV > 3000)?3000:gCBCProtect.CntV;

	if(m_CurW > 9267)	gCBCProtect.CntW++;
	else				gCBCProtect.CntW = gCBCProtect.CntW>>1;
	gCBCProtect.CntW = (gCBCProtect.CntW > 3000)?3000:gCBCProtect.CntW;
    
	if(gMainCmd.FreqReal > 20)
	{
		gCBCProtect.CntU = 0;
		gCBCProtect.CntV = 0;
		gCBCProtect.CntW = 0;
	}

	if((gCBCProtect.CntU > 2500) || 		//单相大电流报过载, 任何一相持续5000ms
	   (gCBCProtect.CntV > 2500) || 
	   (gCBCProtect.CntW > 2500) )
	{
		gError.ErrorCode.all |= ERROR_INV_OVER_LAOD;
        gError.ErrorInfo[1].bit.Fault1 = 1;
	}
    
	if(gCBCProtect.EnableFlag == 0)
	{
		gCBCProtect.TotalU = 0;
		gCBCProtect.TotalV = 0;
		gCBCProtect.TotalW = 0;
		return;
	}

    if((INV_VOLTAGE_690V == gInvInfo.InvVoltageType)||(INV_VOLTAGE_1140V == gInvInfo.InvVoltageType)) 
    {
        if(INV_VOLTAGE_1140V == gInvInfo.InvVoltageType)
        {
            m_Limit = 10; 
        } 
        else
        {
            m_Limit = 150;  //逐波限流脉冲允许个数
        }
        
        if(0 == gCBCProtect.CbcFlag)              // 无逐波限流脉冲发生
        {
            gCBCProtect.NoCbcTimes++;
            if(5000 <= gCBCProtect.NoCbcTimes)   //持续10秒没有逐波限流发生，之前的影响可以清除
            {
                gCBCProtect.NoCbcTimes = 5000;
                gCBCProtect.CbcTimes = 0;
            }
        }
        else                                     // 有逐波限流脉冲发生
        {
            gCBCProtect.NoCbcTimes = 0;
            gCBCProtect.CbcFlag = 0;
        }

        if(m_Limit <= gCBCProtect.CbcTimes) 
        {
            gError.ErrorCode.all |= ERROR_TRIP_ZONE;
            gCBCProtect.CbcTimes = m_Limit - 1;      //避免逐波限流后无法复位
        } 
    }
    else
    {
        m_Limit = 500;     
    	m_Add = 2;
    	m_Sub = 1;
    	if(gMainStatus.RunStep == STATUS_STOP)
        {
            m_Sub = 2;
        }

    	if(gCBCProtect.Flag.bit.CBC_U == 1)   	//计算U相电流的积分
    	{
    		gCBCProtect.TotalU += m_Add;
    	}
    	else //if(m_CurU < 8688)					//小于1.5倍变频器峰值电流后累加值递减 : 4096*1.5*sqrt(2)
    	{
    		gCBCProtect.TotalU -= m_Sub;
    	}

    	if(gCBCProtect.Flag.bit.CBC_V == 1) 	//计算V相电流的积分
    	{
    		gCBCProtect.TotalV += m_Add;
    	}
    	else //if(m_CurV < 8688)					//小于1.5倍变频器电流后累加值递减
    	{
    		gCBCProtect.TotalV -= m_Sub;
    	}

    	if(gCBCProtect.Flag.bit.CBC_W == 1) 	//计算W相电流的积分
    	{
    		gCBCProtect.TotalW += m_Add;
    	}
    	else //if(m_CurW < 8688)					//小于1.5倍变频器电流后累加值递减
    	{
    		gCBCProtect.TotalW -= m_Sub;
    	}

    	gCBCProtect.Flag.all = 0;

    	//电流积分值限幅
    	gCBCProtect.TotalU = __IQsat(gCBCProtect.TotalU, m_Limit, 0);
    	gCBCProtect.TotalV = __IQsat(gCBCProtect.TotalV, m_Limit, 0);
    	gCBCProtect.TotalW = __IQsat(gCBCProtect.TotalW, m_Limit, 0);

    	m_Max = (gCBCProtect.TotalU > gCBCProtect.TotalV) ? gCBCProtect.TotalU : gCBCProtect.TotalV;
    	m_Max = (m_Max > gCBCProtect.TotalW) ? m_Max : gCBCProtect.TotalW;
        if(m_Max >= m_Limit)      //逐波限流报40号故障
        {
            gError.ErrorCode.all |= ERROR_TRIP_ZONE;
        }          
    }
}

/*************************************************************
	开启逐波限流功能
*************************************************************/
// 启用逐周期限流路径。
void SetCBCEnable(void)
{
	gCBCProtect.EnableFlag = 1;
    EALLOW;
    
#ifdef TMS320F2808	
    EPwm1Regs.TZSEL.bit.CBC2 = TZ_ENABLE;
	EPwm1Regs.TZSEL.bit.CBC3 = TZ_ENABLE;		// EPWM1的逐波限流
	EPwm1Regs.TZSEL.bit.CBC4 = TZ_ENABLE;
        
	EPwm2Regs.TZSEL.bit.CBC2 = TZ_ENABLE;       // EPWM2
    EPwm2Regs.TZSEL.bit.CBC3 = TZ_ENABLE;
    EPwm2Regs.TZSEL.bit.CBC4 = TZ_ENABLE;

    EPwm3Regs.TZSEL.bit.CBC2 = TZ_ENABLE;
    EPwm3Regs.TZSEL.bit.CBC3 = TZ_ENABLE;
	EPwm3Regs.TZSEL.bit.CBC4 = TZ_ENABLE;       // EPWM3
#else
    EPwm1Regs.TZSEL.bit.CBC2 = TZ_ENABLE;
    EPwm2Regs.TZSEL.bit.CBC2 = TZ_ENABLE;
    EPwm3Regs.TZSEL.bit.CBC2 = TZ_ENABLE;
#endif

	EDIS;
}
/*************************************************************
	关闭逐波限流功能
*************************************************************/
// 关闭逐周期限流路径。
void SetCBCDisable(void)
{
	gCBCProtect.EnableFlag = 0;

	EALLOW;
    EPwm2Regs.TZEINT.all = 0x0000;//禁止TZ2中断，逐波限流中断
#ifdef TMS320F2808
    EPwm1Regs.TZSEL.bit.CBC2 = TZ_DISABLE;
	EPwm1Regs.TZSEL.bit.CBC3 = TZ_DISABLE;		// EPWM1的逐波限流
	EPwm1Regs.TZSEL.bit.CBC4 = TZ_DISABLE;
        
	EPwm2Regs.TZSEL.bit.CBC2 = TZ_DISABLE;       // EPWM2
    EPwm2Regs.TZSEL.bit.CBC3 = TZ_DISABLE;
    EPwm2Regs.TZSEL.bit.CBC4 = TZ_DISABLE;

    EPwm3Regs.TZSEL.bit.CBC2 = TZ_DISABLE;
    EPwm3Regs.TZSEL.bit.CBC3 = TZ_DISABLE;
	EPwm3Regs.TZSEL.bit.CBC4 = TZ_DISABLE;       // EPWM3
#else
    EPwm1Regs.TZSEL.bit.CBC2 = TZ_DISABLE;
    EPwm2Regs.TZSEL.bit.CBC2 = TZ_DISABLE;
    EPwm3Regs.TZSEL.bit.CBC2 = TZ_DISABLE;
#endif

	EDIS;
}

/*************************************************************
	输出掉载处理

在运行状态，电流小于电机额定电流5%，并持续100ms认为是掉载
*************************************************************/
// 检测负载丢失条件。
void LoadLoseDetect(void)
{
	// m_Limit  写入值来自 (long)m_Limit * 1447L >> 10。
	// m_LimitFreq  计算中间值，按 ((Ulong)gMotorInfo.FreqPer * 1638) >> 15 求得。
	Uint m_Limit,m_LimitFreq;

	//掉载判断阀值为电机额定电流的5%。
	m_Limit = (gLoadLose.ChkLevel * (Ulong)gMotorInfo.CurrentGet) / gMotorInfo.Current << 2; // *4096/1000
	m_Limit = (long)m_Limit * 1447L >> 10;              // * sqrt(2)
	m_Limit = (m_Limit < 20) ? 20 : m_Limit;
	m_LimitFreq = ((Ulong)gMotorInfo.FreqPer * 1638) >> 15;

	if((gSubCommand.bit.LoadLose != 1)
        || (abs(gMainCmd.FreqSyn) < m_LimitFreq)			//电机额定频率5%以下不检测
	    || (gMainCmd.Command.bit.StartDC == 1)
	    || (gMainCmd.Command.bit.StopDC  == 1)				//直流制动状态不检测
	    || (gMainStatus.RunStep != STATUS_RUN)				//非运行状态不检测
	    || (abs(gIUVWQ12.U) >= m_Limit)                     //任何一相电流大于200 (5%) 认为不掉载
	    || (abs(gIUVWQ12.V) >= m_Limit) 
	    || (abs(gIUVWQ12.W) >= m_Limit) 
	    )							
	{
		gLoadLose.ErrCnt = 0;
		gMainStatus.StatusWord.bit.OutOff = 0;
		return;
	}
	
	gLoadLose.ErrCnt++;
    if((gLoadLose.ErrCnt<<1) > (gLoadLose.ChkTime*100))     // 掉载检出时间确定
	//if(gLoadLose.ErrCnt > 50)
	{
		gLoadLose.ErrCnt = 50;
        gError.ErrorCode.all |= ERROR_LOAD_LOST;
		gMainStatus.StatusWord.bit.OutOff = 1;
	}
}

/*************************************************************
	缓冲电阻保护处理
	
持续的进入欠压状态，认为是缓冲电阻故障
*************************************************************/
// 检查缓冲电阻保护条件。
void BufferResProtect(void)
{
	if(gBuffResCnt >= 150000)			//缓冲电阻保护处理
	{
		gError.ErrorCode.all |= ERROR_RESISTER_HOT;
	}
	gBuffResCnt--;	
	gBuffResCnt = __IQsat(gBuffResCnt,200000,0);					
}

/*************************************************************
	制动电阻电短路保护处理
	
检测条件:
1、sizeD\SizeE,即7.5KW-30KW才进行制动电阻短路保护检测
2、停机状态、制动单元没有打开也检测

*************************************************************/
// 判断制动电阻短路条件。
void  BrakeResShortProtect(void)
{
    if((19 > gInvInfo.InvTypeApply)&&(12 < gInvInfo.InvTypeApply))
    {
        gBrake.BreResShotDetFlag = 1;            //7.5KW-30KW才需要检测
    }
    else
    {
        gBrake.BreResShotDetFlag = 0;
    } 

    if((gBrake.BreResShotDetFlag == 1)&&(gBrake.ErrCode == ERROR_OVER_CUR))//只有第一次为过流故障时需要区分制动电阻短路与过流
    {                                                          //若第一次记录为过压故障，则直接报过压 
        gBrake.WaitTime++;
        if(gBrake.WaitTime < 6)  //10ms
        {
            EALLOW;
        	EPwm1Regs.TZCLR.bit.OST = 1;
        	EDIS;
        }
        else
        {                                              
            if(EPwm1Regs.TZFLG.bit.OST == 1)
            {
                //gError.ErrorCode.all |= ERROR_SHORT_BRAKE; //60 不能手动复位    ,zzb160719 
                gError.ErrorInfo[0].bit.Fault1 = 1;
            }
            else
            {
                gError.ErrorCode.all |= ERROR_OVER_CUR ;       
                gError.ErrorInfo[0].bit.Fault1 = 1;
            }
            gBrake.WaitTime = 0;
        }
    }
    else
    {
        gBrake.WaitTime = 0;
    }
}
