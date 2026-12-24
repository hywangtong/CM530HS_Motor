// 测速路径根据反馈来源取得转子速度，再保留滤波状态。
// 调试时应分别观察 SpeedFeed 和 SpeedFeedFilter。
/***********************************Inovance***********************************
功能描述（Function Description）:编码器反馈文件，包括位置反馈和速度反馈的处理
    1) M法测速
    2) T法测速
    3) 旋转变压器测速
最后修改日期（Date）：
修改日志（History）:（以下记录为第一次转测试后，开始记录）
	作者 		时间 		更改说明
1 	xx 		xxxxx 		xxxxxxx
2 	yy 		yyyyy 		yyyyyyy
************************************Inovance***********************************/

/* Includes ------------------------------------------------------------------*/
#include "MotorInclude.h"
#include "MotorEncoder.h"

/* Private variables ---------------------------------------------------------*/
// gPGData  编码器类型、位置反馈及异常标志。
PG_DATA_STRUCT			gPGData;
// gRotorSpeed  转子速度的瞬时、滤波及实际使用值。
ROTOR_SPEED_STRUCT		gRotorSpeed;

/* Private function prototypes -----------------------------------------------*/

/* Private functions ---------------------------------------------------------*/
//void    ResetPGType(void);
void    ResetSpeedGetReg(void);
void    GetFeedRotorSpeed(void);
void    GetFeedSpeedQEP(void);
s32     CalFeedSpeed(s16 DetaPos, u32 DetaTime);
void    QEPGetRealPos(void);              
void    ReadRTPos(void);
void    CalRTSpeed(void);
extern  u16 GetRotorTransPos();
/****************************************************************
	通用滤波程序(Long格式)
	LastOne     上一拍滤波后的数据
	Input       本拍采样数据
	FilterTime  滤波时间（ms单位）
算法：OutPut = LastOne + (Input - LastOne) * Coff
      Coff是必须小于32的值。
*****************************************************************/
// 根据上次输出和滤波系数平滑速度。
// @param LastOne 上一轮滤波输出。
// @param Input 本轮输入样本。
// @param Coff 定点滤波系数。
// @return 叠加滤波增量后的速度值。
s32 FilterL(s32 LastOne, s32 Input, s32 Coff)
{
	// m_Deta  计算中间值，按 Input - LastOne 求得。
	// m_Add  计算中间值，按 ((s64)m_Deta * (s64)Coff)>>15 求得。
	s32   m_Deta,m_Add;
	
	m_Deta = Input - LastOne;
	m_Add = ((s64)m_Deta * (s64)Coff)>>15;
	if((m_Add == 0) && (m_Deta != 0))
	{
		m_Add = (m_Deta > 0)?1:-1;
	}
	return (LastOne + m_Add);	
}

/*******************************************************************************
* Function Name  : 读取QEP捕获计数器锁存值
* Description    :  编写人于兆凯（1918）
* Input          : 
* Output         : None
* Return         : None
*******************************************************************************/
// 读取锁存捕获计时值 QCTMRLAT。
// @return ((*EQepRegs).QCTMRLAT)。
u16 GetQepTimLat(void)
{
	return((*EQepRegs).QCTMRLAT);
}

/*******************************************************************************
* Function Name  : 读取QEP捕获计数器周期锁存值
* Description    :  编写人于兆凯（1918）
* Input          : 
* Output         : None
* Return         : None
*******************************************************************************/
// 读取锁存捕获周期 QCPRDLAT。
// @return ((*EQepRegs).QCPRDLAT)。
u16 GetQepTimPrdLat(void)
{
	return((*EQepRegs).QCPRDLAT);
}
/*******************************************************************************
* Function Name  : 初始化测速用的寄存器
* Description    : 
* Input          : SetpTime 以主定制器为计数的测速间隔，如2ms间隔，系统时钟100MHz，设置为200000
                   MaxQepCnt QEP计数器最大值，32位计数器为(1UL<<32),16位计数器为(1UL<<16)
* Output         : None
* Return         : None
*******************************************************************************/
// 复位测速历史及计数基准。
void ResetSpeedGetReg(void)
{
    gRotorSpeed.Pos              = GetQepCnt();
    gRotorSpeed.Time             = GetTime();
    gRotorSpeed.DetaPos          = 0;
	gRotorSpeed.CapTimeLast      = 0;			//对捕获单元前一次锁存值进行初始化
    gRotorSpeed.DetaTimeAdd      = C_TIME_4MS;
    gRotorSpeed.SpeedFeed        = 0;
    gRotorSpeed.PrescaFlag       = 0;
    gRotorSpeed.ChangeFlag       = 0;
}

/*******************************************************************************
* Function Name  : 编码器速度反馈函数，区分不同编码器类型
* Description    : 
* Input          : 
* Output         : 
* Return         : None
*******************************************************************************/
// 按反馈来源更新转子速度。
void GetFeedRotorSpeed(void)
{
    // m_tempLong  计算中间值，按 (long)gRotorSpeed.SpeedFeedQ12 * gRotorSpeed.TransRatio 求得。
    // m_Data  计算中间值，按 163840L / (20 + 3*gVCPar.VCSpeedFilter) 求得。
    // m_SpeedFeed  取自 gRotorSpeed.SpeedFeedFilter>>9。
    s32 m_tempLong,m_Data,m_SpeedFeed;

    if(gPGData.PGType == PG_TYPE_RESOLVER)
    {	    
	    // 模拟一个Z信号， 用于带载辨识；产生条件是: 连续两拍负角度，当前拍正角度, 同时满足4ms 间隔时间
	    if(gMainStatus.RunStep == STATUS_GET_PAR)
	    {        
	        if(((int)gRotorTrans.RtorBuffer > 0) &&
	            ((int)gRotorTrans.SimuZBack <= 0) &&
	            ((int)gRotorTrans.SimuZBack2 <= 0) &&
	            (gIPMZero.zFilterCnt == 4))
	        {
				gIPMPos.ZSigNumSet++;
			    gIPMZero.zFilterCnt = 0;
	        }
	        gRotorTrans.SimuZBack2 = gRotorTrans.SimuZBack;
	        gRotorTrans.SimuZBack = gRotorTrans.RtorBuffer;
	    } 
	       
	    if(gVCPar.VCSpeedFilter <= 10)    // 旋变滤波时间比较长
		{
		    m_Data =  163840L / (20 + 3*gVCPar.VCSpeedFilter);  
		}
		else
		{
		    m_Data =  163840L / (40 + gVCPar.VCSpeedFilter);
		}	
		gAsr.KPLowCoff = 10;	                                     	
    }
    else
    {
    	GetFeedSpeedQEP();                                /*ABZ测速程序*/
        m_Data =  163840L / (10 + 3*gVCPar.VCSpeedFilter);
		gAsr.KPLowCoff = 15;
    } 
	// 滤波器保留额外精度，下一步右移 9 位才得到使用值。
	gRotorSpeed.SpeedFeedFilter = FilterL(gRotorSpeed.SpeedFeedFilter,gRotorSpeed.SpeedFeed,m_Data);  
    m_SpeedFeed = gRotorSpeed.SpeedFeedFilter>>9;
	gRotorSpeed.SpeedFeedQ12 = (s16)__IQsat(m_SpeedFeed,32767,-32767);
	m_tempLong = (long)gRotorSpeed.SpeedFeedQ12 * gRotorSpeed.TransRatio;
    m_SpeedFeed= (llong)m_tempLong * 16777 >> 24;
	gRotorSpeed.SpeedEncoder = (s16)__IQsat(m_SpeedFeed,32767,-32767); 	  
}
/*******************************************************************************
* Function Name  : 捕获方式测速，修正了整数脉冲数的准确时间
* Description    : 仍然存在的问题:
                    1)无法捕获4个脉冲的准确时间
                    2)低速下，测速周期内无法捕捉到脉冲，如何计算速度
                    3)测速时刻和速度闭环、生效时刻有时间差，需要考虑速度变化
* Input          : 
* Output         : gRotorSpeed.MSpeed
* Return         : None
*******************************************************************************/
// 通过 QEP 位置及捕获时间求速度。
void GetFeedSpeedQEP(void)
{
    // m_Speed  用于更新 gRotorSpeed.SpeedFeed。
    s32 m_Speed;
    u32 m_QEPCnt;              //当前位置
    u32 m_Time;                //当前时间
    u16 m_CaptureTime;         //捕获单元计数器的锁存值
	u16 m_CapturePeriod;       //捕获单元锁存值
	// m_Cnt  测速计数。
	u16 m_Cnt;	

    m_Cnt = 0;
    do
    {
        DINT;
        m_QEPCnt        = GetQepCnt();
        m_Time          = GetTime();
        // 同时读取锁存的计时值与捕获周期，二者分别来自 QCTMRLAT 和 QCPRDLAT。
        m_CaptureTime   = GetQepTimLat(); 
        m_CapturePeriod = GetQepTimPrdLat();
        EINT;
        if((m_Cnt++) > 4)   break;                          /*避免死循环*/
    }while((0 == m_CaptureTime) || (m_CaptureTime == m_CapturePeriod));

    gRotorSpeed.DetaPos   = (s16)(m_QEPCnt - gRotorSpeed.Pos); 
    gRotorSpeed.DetaTime  = ((gRotorSpeed.Time - m_Time) & 0xFFFFFFUL); 
    gRotorSpeed.DetaTime += gRotorSpeed.DetaTimeAdd;

    /*测速计算*/
    if(gRotorSpeed.DetaPos != 0) 
    {
        if(gRotorSpeed.DetaTimeAdd == 0)
        {
	        gRotorSpeed.DetaTime = gRotorSpeed.DetaTime + ((u32)gRotorSpeed.CapTimeLast<<3) - ((u32)m_CaptureTime<<3);
        }
        gRotorSpeed.DetaTimeAdd = 0;
        gRotorSpeed.Pos         = m_QEPCnt;
        gRotorSpeed.Time        = m_Time;
        gRotorSpeed.CapTimeLast = m_CaptureTime;            //保存上次的捕获值
        gRotorSpeed.PulseNum    = gPGData.PulseNum;
        m_Speed = CalFeedSpeed(gRotorSpeed.DetaPos,gRotorSpeed.DetaTime);/*调用速度计算函数计算速度*/
    }
    else if(gRotorSpeed.DetaTime >= C_TIME_4MS)		        //低速的处理                                                                  
    {
        gRotorSpeed.DetaTimeAdd     = C_TIME_4MS;
        gRotorSpeed.Pos             = m_QEPCnt;
        gRotorSpeed.Time            = m_Time;
        gRotorSpeed.CapTimeLast     = 0;
        m_Speed = 0;
    }
    else
    {
        m_Speed = gRotorSpeed.SpeedFeedFilter;   // 如果本拍没有检测到脉冲，沿用上一拍的速度
    } 
    gRotorSpeed.SpeedFeed = m_Speed;
}

/*******************************************************************************
* Function Name  : 通过位置偏差和时间偏差计算速度
* Description    : 使用4个全局变量:
                    gMotorExtInfo.Poles   电机极对数
                    gPGData.PulseNum	  编码器线数
                    gBasePar.FullFreq01   32768对应的频率(0.01Hz单位)
                    gSysClock             系统时钟, (1MHz单位)
* Input          : DetaTime 时间差内计量的DetaPos QEP脉冲数(4倍频后的值)
* Output         : 频率，标幺值s32格式，会超过32767，应贸绦蚴侗?
* Return         : None

编码器输出脉冲频率F = 位置偏差/时间偏差
电机旋转一圈产生Z(Z= 编码器线数* 倍频系数)个脉冲
电机转速n=F/Z
电机频率f=极对数*转速=P*F/Z
         =P*DetaPos/(DetaTime/DSP_CLOCK*10^6)/(PulseNum*4)/(FullFreq01/100)
         =10^6*100/4*DSP_CLOCK*P*DetaPos/(DetaTime*PulseNum*FullFreq01)
*******************************************************************************/
// 把测速结果换算为反馈速度。
// @param DetaPos 两次采样的位置差。
// @param DetaTime 两次采样的时间差。
// @return 由位置差确定符号的速度值，幅值限制为 1 左移 24 位。
s32 CalFeedSpeed(s16 DetaPos, u32 DetaTime)
{
    // m_DetaPos  计算中间值，按 abs(DetaPos) 求得。
    s16 m_DetaPos;
    // m_Speed  计算中间值，按 (s32)(m_Llong/m_Long) 求得。
    s32 m_Speed;
    // m_DetaTime  当前计数与上次时隙基准的差。
    u32 m_DetaTime;
    // m_Long  计算中间值，按 gRotorSpeed.PulseNum * (u32)gBasePar.FullFreq01 求得。
    // m_Long1  计算中间值，按 (u32)gMotorExtInfo.Poles * (u32)m_DetaPos 求得。
    // m_Long2  计算中间值，按 (25000000UL * (u32)DSP_CLOCK)/m_DetaTime 求得。
    u32 m_Long,m_Long1,m_Long2;
    // m_Llong  计算中间值，按 ((u64)m_Long1 * (u64)m_Long2) 求得。
    u64 m_Llong;

    m_DetaPos  = abs(DetaPos);
    m_DetaTime = DetaTime;
    
	m_Long1 = (u32)gMotorExtInfo.Poles * (u32)m_DetaPos;
	m_Long2 = (25000000UL * (u32)DSP_CLOCK)/m_DetaTime;
	m_Llong = ((u64)m_Long1 * (u64)m_Long2);
    if(m_Llong > ((u64)1 << (63 - 24)))
    {
        m_Llong = ((u64)1 << 63);
    }
    else
    {
        m_Llong = m_Llong<<24;                              /*反馈速度修改为Q24格式*/
    }
	m_Long  = gRotorSpeed.PulseNum * (u32)gBasePar.FullFreq01;

	m_Speed = (s32)(m_Llong/m_Long);
    m_Speed = Min(m_Speed,(1UL<<24));
	if(DetaPos < 0)
	{
		m_Speed = -m_Speed;
	}
    return m_Speed;
}

/*******************************************************************************
* Function Name  : 计算编码器的相对位置
* Description    : 同步机控制下gPGData.RefPos和gPGData.RotorPos在上电、编码器零点位置角
                   调谐结束后会重置
                   同步机控制下gPGData.RotorPos在基准Z信号到达后会修正
* Input          : None 
* Output         : None
* Return         : None
*******************************************************************************/
// 由 QEP 计数换算实际位置。
void QEPGetRealPos(void)              
{
    // m_QepCnt  用于更新 gIPMPos.QepCntPosCal。
    u32 m_QepCnt;
    // m_s32  计算中间值，按 (((s32)m_DetaQep<<14) * gMotorExtInfo.Poles + m_RemainAbs) 求得。
    s32 m_s32;
	// m_DetaQep  计算中间值，按 (s16)(m_QepCnt - gIPMPos.QepBak) 求得。
	// m_Add  计算中间值，按 m_s32/gPGData.PulseNum 求得。
	s16	m_DetaQep,m_Add;
    // m_Remain  速度换算余数。
    static s16 m_Remain = 0;
    // m_RemainAbs  速度余数的绝对值。
    static s16 m_RemainAbs = 0;	

	m_QepCnt             = GetQepCnt();									//获取QEP计数值
    gIPMPos.QepCntPosCal = m_QepCnt;
	m_DetaQep       = (s16)(m_QepCnt - gIPMPos.QepBak);
	m_s32 = (((s32)m_DetaQep<<14) * gMotorExtInfo.Poles + m_RemainAbs);
    m_Add = m_s32/gPGData.PulseNum;       	
	gIPMPos.RotorPos += m_Add; 	
	gIPMPos.QepBak  = m_QepCnt;
	m_RemainAbs = m_s32 - ((s32)m_Add * (s32)gPGData.PulseNum);/*余数*/ 
		
    // 计算相对位置gPGData.PgPos，该位置在基准Z信号达到后不会更改,用于速度环和对ABZ编码器防护飞车
    m_s32 = (((s32)m_DetaQep<<14) * gMotorExtInfo.Poles + m_Remain);/*认为不会溢出*/
    m_Add = m_s32/gPGData.PulseNum; 
    gPGData.RefPos += ((s32)m_Add<<8);
	//gPGData.RefPosLast = gPGData.RefPos;                                  /*Q24格式*/                           
    m_Remain = m_s32 - ((s32)m_Add * (s32)gPGData.PulseNum);/*余数*/
    // 计算相对位置gPGData.PgPosAbs，该位置在基准Z信号达到后会重新复位，用于同步机的转子磁场定向
    	                          	
    gIPMPos.RotorPos += gIPMPos.ZDetaPos;
    gIPMPos.ZDetaPos  = 0;
}
/*************************************************************
	旋转变压器获取位置函数，通过SPI读取位置信号,下溢中断中执行
注意:要求电机极对数是旋变极对数的整数倍，旋变极对数小于等于电机极对数
*************************************************************/
// 读取旋变反馈位置。
void ReadRTPos(void)
{
	// m_DetaPos  计算中间值，按 (s16)(m_Pos - gRotorTrans.PosBak) 求得。
	s16     m_DetaPos;
    // m_Pos  用于更新 gRotorTrans.PosBak。
    u16     m_Pos;
    // m_s32  计算中间值，按 ((s32)m_DetaPos * gMotorExtInfo.Poles + gRotorTrans.Remain) 求得。
    // m_Mod  用于更新 gRotorTrans.PosComp。
    s32     m_s32,m_Mod;
	// m_DetaTime  当前计数与上次时隙基准的差。
	u32     m_DetaTime;

 	gRotorTrans.ReadPos = GetRotorTransPos();                  // 获取SPI数据(旋变位置)
    RT_SAMPLE_START; 
                                         // 为下一次获取位置设置SAMPLE信号有效
   	m_Pos = gRotorTrans.ReadPos;                                           
	m_DetaPos           = (s16)(m_Pos - gRotorTrans.PosBak);
	gRotorTrans.PosBak  = m_Pos;       	
    m_s32 = ((s32)m_DetaPos * gMotorExtInfo.Poles + gRotorTrans.Remain);
    m_Mod = (s16)(m_s32/gRotorTrans.Poles);
	gRotorTrans.PosComp   = m_Mod;
    gRotorTrans.AddPos   += (m_Mod<<8);                                       // 累加电角度(速度环用)，Q24格式   
    gRotorTrans.Remain    = m_s32 - (m_Mod * gRotorTrans.Poles);                  // 余数 

    // 旋变机械角度转换为电角度处理(同步机直接使用的角度)，同时考虑了补偿角.
    gRotorTrans.RTPos = ((u32)m_Pos * (u32)gMotorExtInfo.Poles)/gRotorTrans.Poles;   //辨识磁极初始位置时使用
 
    gRotorTrans.SampleTime = GetTime();    
    m_DetaTime = abs((s32)(gRotorTrans.TimeBak - gRotorTrans.SampleTime));	
		
    if(m_DetaTime >= C_TIME_045MS)
    {   
        gRotorTrans.TimeBak  = gRotorTrans.SampleTime; 
        gRotorTrans.DetaTime = m_DetaTime;
    	m_DetaPos = (s16)(m_Pos - gRotorTrans.PosRTBak);  
        gRotorTrans.PosRTBak = m_Pos;      
        gRotorTrans.DetaPos  = (m_DetaPos>>2);                              // 为了匹配CalFeedSpeed函数调用，不会损失精度。
        CalRTSpeed();
    }
}

/*************************************************************
	同步机SVC停机下，通过检测反电动势进行测速函数
*************************************************************/
// 计算同步机估算速度。
void CalPMSpeedEst(void)
{
	// m_DetaPos  计算中间值，按 (s16)(m_Pos - gRotorTrans.PosRTBak) 求得。
	s16     m_DetaPos;
    // m_Pos  用于更新 gRotorTrans.PosRTBak。
    u16     m_Pos;

	DINT; 
   	m_Pos = gPMPosEst.RotorPosEst;  ///Q16                                           
    gRotorTrans.SampleTime = GetTime();       
    gRotorTrans.DetaTime = abs((s32)(gRotorTrans.TimeBak - gRotorTrans.SampleTime));	   
	m_DetaPos = (s16)(m_Pos - gRotorTrans.PosRTBak);  	
    gRotorTrans.PosRTBak = m_Pos;    
    gRotorTrans.TimeBak  = gRotorTrans.SampleTime;   
    gRotorTrans.DetaPos  = (m_DetaPos>>2)/ (s16)gMotorExtInfo.Poles;          // 为了匹配CalFeedSpeed函数调用，不会损失精度。
    EINT;
    CalRTSpeed();
	gRotorSpeed.SpeedFeedFilter = FilterL(gRotorSpeed.SpeedFeedFilter,gRotorSpeed.SpeedFeed,3276);   // 3276相当于旋变的默认滤波 
}
/*************************************************************
	旋转变压器情况下，计算速度函数,最多支持32对极的旋变。
*************************************************************/
// 按旋变位置差换算转速。
void CalRTSpeed(void)
{
    // m_Speed  用于更新 gRotorSpeed.SpeedFeed。
    s32     m_Speed;
    // m_DetaPos  取自 gRotorTrans.DetaPos。
    s16     m_DetaPos;
    // m_DetaTime  当前计数与上次时隙基准的差。
    u32     m_DetaTime;
    
    DINT;
    m_DetaTime = gRotorTrans.DetaTime;
    m_DetaPos  = gRotorTrans.DetaPos;  ///Q16
    EINT;
    // 计算反馈频率
    gRotorSpeed.PulseNum = (u32)gRotorTrans.Poles<<12;                         // 旋变固定为4096线
    m_Speed              = CalFeedSpeed(m_DetaPos,m_DetaTime);
    gRotorSpeed.SpeedFeed = m_Speed;     /*Q24格式的速度*/
}
/******************************* END OF FILE***********************************/
