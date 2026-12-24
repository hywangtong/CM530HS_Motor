// 公共定点调节器和滤波器。各入口的增益移位、积分范围与历史状态不同，参数须与具体实现配套。
/****************************************************************
文件功能：主程序中调用的大的模块函数
文件版本：
最新更新：
	
****************************************************************/
#include "MotorDefine.h"
#include "SubPrgInclude.h"

/****************************************************************
函数说明：反正切函数，该函数输入x，y，求得的反正切角度以及4象限的角度
****************************************************************/
// 根据两个分量及象限求相角。
// @param x 相角计算的横轴分量。
// @param y 相角计算的纵轴分量。
// @return 带象限修正的定点相角，半周对应 32768。
int atan(int x, int y)
{
	// result  计算中间值，按 qatan(m_Input) 求得。
	int  result;
	// m_Input  计算中间值，按 (((long)y)<<16)/x 求得。
	long m_Input;

	if(x == 0)
	{
		if(y < 0)			
		{
			return(-16384);
		}
		else
		{
			return(16384);
		}
	}
	m_Input = (((long)y)<<16)/x;
	result = qatan(m_Input);
	if(x < 0)
	{
		result += 32768;
	}
	return result;
}

/****************************************************************
函数说明：PID函数(暂时不考虑D增益的作用)
输入偏差为int型变量
输出结果为long型变量。右移16位得到需要的结果
比例增益在pid内部倍左移 4位
****************************************************************/
// 按定点增益更新比例项和积分状态。
// @param pid 调节器参数、偏差、积分历史和输出。
void PID(PID_STRUCT * pid)
{
	// m_Max  计算中间值，按 ((long)pid->Max)<<16 求得。
	// m_Min  计算中间值，按 ((long)pid->Min)<<16 求得。
	// m_Out  计算中间值，按 pid->Total + m_OutKp 求得。
	// m_OutKp  计算中间值，按 (long)pid->KP * (long)pid->Deta 求得。
	// m_OutKi  计算中间值，按 (long)pid->KI * (long)pid->Deta 求得。
	long m_Max,m_Min,m_Out,m_OutKp,m_OutKi;
    // vMax  取自 0x7FFFFFFF。
    long vMax = 0x7FFFFFFF;
    
    SETOVM;
 	m_Max = ((long)pid->Max)<<16;						// 最大值
	m_Min = ((long)pid->Min)<<16;						// 最小值
	
	m_OutKp = (long)pid->KP * (long)pid->Deta;			// 比例  ///Q7+Q15=Q22
	m_OutKp = __IQsat(m_OutKp, (vMax>> (4+ pid->QP)), -(vMax>> (4+ pid->QP))); //保证使用算术右移
    m_OutKp = m_OutKp << (4+ pid->QP);  ///Q22+Q(4+2)=Q28
    
 	m_OutKi = (long)pid->KI * (long)pid->Deta;// 积分  ///Q10+Q15=Q25
    m_OutKi = __IQsat(m_OutKi, (vMax >> pid->QI), -(vMax >> pid->QI));
    m_OutKi = m_OutKi << pid->QI;///Q25+Q3=Q28
    
    // 饱和情况下的去饱和处理
    if((m_OutKp > m_Max) && (pid->Total > 0))
    {
        pid->Total -= (pid->Total>>8) + 1;  //加1去掉滤波静差
        m_OutKi = 0;
    }
    else if((m_OutKp < m_Min) && (pid->Total < 0))
    {
        pid->Total -= (pid->Total>>8) - 1; 
        m_OutKi = 0;
    }
	pid->Total += m_OutKi;	 
	m_Out       = pid->Total + m_OutKp;
 	pid->Out    = __IQsat(m_Out,m_Max,m_Min);  ///Q28
    pid->Total  = __IQsat(pid->Total,m_Max,m_Min);
    CLROVM;
}
/****************************************************************
函数说明：
PID函数(暂时不考虑D增益的作用)
输入偏差为long型变量;上下限需要与偏差的Q值相同

输出为llong型变量，右移16位得到需要的结果
*考虑增加饱和情况下的去饱和处理*

比例增益在pid内部倍左移 4位
****************************************************************/
// 以长整数执行调节运算。
// @param pid 调节器参数、偏差、积分历史和输出。
void PIDLongRegulate(PID_STRUCT_LONG * pid)
{
	// m_Max  用于更新 Out。
	// m_Min  用于更新 Out。
	// m_Out  用于更新 Out。
	// m_OutKp  计算中间值，按 (llong)pid->KP * (llong)pid->Deta << 4 求得。
	// m_OutKi  计算中间值，按 (llong)pid->KI * (llong)pid->Deta 求得。
	llong  m_Max,m_Min,m_Out,m_OutKp,m_OutKi;
 	m_Max = ((llong)pid->Max)<<16;						//最大值
	m_Min = ((llong)pid->Min)<<16;						//最小值
    m_OutKp = (llong)pid->KP * (llong)pid->Deta << 4;		//比例
	
	m_OutKi = (llong)pid->KI * (llong)pid->Deta;

// 饱和情况下的去饱和处理
    if(((m_OutKp > m_Max) && (pid->Total > 0)) ||
       ((m_OutKp < m_Min) && (pid->Total < 0))) 
    {
        pid->Total -= (pid->Total>>8);
        m_OutKi = 0;
    }

	pid->Total += m_OutKi;		
	m_Out      = pid->Total + m_OutKp;
    if(m_Out < m_Min)               pid->Out = m_Min;
    else if(pid->Out > m_Max)       pid->Out = m_Max;
    else                            pid->Out = m_Out;

    if(pid->Total < m_Min)          pid->Total = m_Min;
    else if(pid->Total > m_Max)     pid->Total = m_Max;      
}

/****************************************************************
函数说明：长整型的PI函数，用Q24格式表示
	long  	Deta;			//偏差值(Q24.7,最大为2.0)
	long 	Out;			//输出值(Q24.7)
	long 	Total;			//积分累加值(Q24.7)
	long  	Max;			//最大值限制(Q24.7,不要超过64)
	long  	Min;			//最小值限制(Q24.7,不要超过-64)
	long  	KP;				//KP增益(Q12.19) 相当于是Q12格式
	long  	KI;				//KI增益(Q16.15) 相当于是Q16格式
注意：PID函数中KP的作用比KI的作用放大了16倍。
****************************************************************/
// 以宽乘积计算比例积分项并分别限幅。
// @param pid 调节器参数、偏差、积分历史和输出。
void PID32(PID32_STRUCT * pid)
{
	// m_OutKp  计算中间值，按 ((llong)pid->KP * (llong)pid->Deta) >> (16-4) 求得。
	// m_OutKi  计算中间值，按 ((llong)pid->KI * (llong)pid->Deta)>>16 求得。
	long  m_OutKp,m_OutKi;
	// mTotalMax  计算中间值，按 pid->Max - m_OutKp 求得。
	// mTotalMin  取自 pid->Min。
	long  mTotalMax,mTotalMin;

	//if(pid->Deta == 0)		return;

	//计算比例作用，并调整积分作用
	m_OutKp = ((llong)pid->KP * (llong)pid->Deta) >> (16-4);	
	//调整积分的上下限
	if(pid->Deta > 0)		
	{
		mTotalMax = pid->Max - m_OutKp;
		if(mTotalMax < 0)	mTotalMax  = 0;

		mTotalMin = pid->Min;
	}
	else
	{
		mTotalMin = pid->Min - m_OutKp;
		if(mTotalMin > 0)	mTotalMin  = 0;

		mTotalMax = pid->Max;
	}

    //计算积分作用
	m_OutKi = ((llong)pid->KI * (llong)pid->Deta)>>16;
	pid->Total = pid->Total + m_OutKi;
	// 积分更新后单独限幅，避免积分状态超出本轮允许的范围。
	pid->Total = __IQsat(pid->Total, mTotalMax, mTotalMin);

	//计算PID的输出
	pid->Out = pid->Total + m_OutKp;
	pid->Out = __IQsat(pid->Out, pid->Max, pid->Min);
}

/****************************************************************
	通用滤波程序
	LastOne     上一拍滤波后的数据
	Input       本拍采样数据
	FilterTime  滤波时间（ms单位）
算法：OutPut = LastOne + (Input - LastOne) * Coff
      Coff是Q15格式的数据，数据必须小于Q15值。
*****************************************************************/
// 按 Q15 系数更新一阶滤波并避免停在零步长。
// @param LastOne 上一轮滤波输出。
// @param Input 本轮输入样本。
// @param Coff 定点滤波系数。
// @return 上次输出加本次滤波增量，输入不变时保持原值。
int Filter(int LastOne, int Input, int Coff)
{
	// m_Deta  计算中间值，按 (long)Input - (long)LastOne 求得。
	long   m_Deta;
    // m_Add  计算中间值，按 ((long)m_Deta * (long)Coff)>>15 求得。
    int   m_Add;
	
	m_Deta = (long)Input - (long)LastOne;
	if(m_Deta == 0)	
	{
		return (LastOne);
	}

	m_Add = ((long)m_Deta * (long)Coff)>>15;
	// 定点乘法截断可能得到零增量，此分支按偏差方向补一个最小步长。
	if(m_Add == 0)
	{
		m_Add = (m_Deta > 0)?1:-1;
	}

	return (LastOne + m_Add);	
}

/****************************************************************
	剔除毛刺滤波处理程序
*****************************************************************/
// 根据偏差历史抑制突变样本。
// @param filter 滤波参数及跨周期状态。
void BurrFilter(BURR_FILTER_STRUCT * filter)
{
	// m_Deta  计算中间值，按 abs((filter->Input) - (filter->Output)) 求得。
	int 	m_Deta;

	m_Deta = abs((filter->Input) - (filter->Output));
	if(m_Deta > filter->Err)
	{
		filter->Err = filter->Err << 1;
	}
	else
	{
		filter->Output = filter->Input;
	  	if(m_Deta < (filter->Err >> 1))
		{
			filter->Err = filter->Err >> 1;
		}
	}
	filter->Err = (filter->Err > filter->Max)?filter->Max:filter->Err;
	filter->Err = (filter->Err < filter->Min)?filter->Min:filter->Err;
}

/****************************************************************
	滑动滤波程序(根据滤波时间常数设定加全平均的数据个数)
*****************************************************************/
// 将新样本移入 16 点缓冲，按 FilterTime 选取最近样本并对较新值赋更高权重。
// @param pCur 输入样本、历史缓冲、窗口长度与滤波输出。
void SlipFilter(CUR_LINE_STRUCT_DEF * pCur)
{
	// m_Index  Data 的下标。
	// m_IndexStart  当前滤波窗口在 16 点历史缓冲中的首项下标。
	// m_Coff  循环索引。
	// m_TotalCoff  累计权重。
	int  m_Index,m_IndexStart,m_Coff,m_TotalCoff;
	// m_Total  滤波累计量。
	long m_Total;
	// m_pCur  取自 pCur。
	CUR_LINE_STRUCT_DEF * m_pCur = pCur;

	for(m_Index = 0;m_Index<(16-1);m_Index++)
	{
		m_pCur->Data[m_Index] = m_pCur->Data[m_Index+1];
	}
	m_pCur->Data[15] = m_pCur->Input;

	m_Total = 0;
	m_TotalCoff = 0;
	m_IndexStart = 16 - m_pCur->FilterTime;
	for(m_Coff = 0;m_Coff<(m_pCur->FilterTime);m_Coff++)
	{
		m_Total += (long)m_pCur->Data[m_IndexStart + m_Coff] * (m_Coff +1);
		m_TotalCoff += (m_Coff+1);
	}
	m_pCur->Output = m_Total/m_TotalCoff;
}

// 用本次及上次输入更新一阶滤波，保留截位余数供下一轮补偿。
// @param x 本次输入样本。
// @param y0 滤波初值。
// @param pFilStr 滤波参数及跨周期状态。
// @return 右移 15 位后的本轮滤波输出。
int Filter_1st(int x, int y0, FILTER_1ST *pFilStr)  
{
    // g1  计算中间值，按 (1L << 15) / (1 + 2* pFilStr->taoVsTs)  求得。
    long g1 ;
    // g2  历史输出反馈系数。
    long g2 ;
    // tempL  计算中间值，按 g1 * ((long)x + pFilStr->x0) - g2 * y0 + pFilStr->resFilt 求得。
    long tempL ;
    // out  计算中间值，按 tempL >> 15  求得。
    int  out ;

    g1 = (1L << 15) / (1 + 2* pFilStr->taoVsTs) ;     // Q15
    g2 = ((1L - 2* pFilStr->taoVsTs) << 15) / (1 + 2* pFilStr->taoVsTs) ;   // Q15

    tempL = g1 * ((long)x + pFilStr->x0) - g2 * y0 + pFilStr->resFilt;
    out = tempL >> 15 ;
    
    pFilStr->resFilt = tempL - ((long)out << 15) ;
    pFilStr->x0 = x ;
    
    return(out);
}
