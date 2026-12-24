// 采样路径维护电流零偏、母线电压及模拟输入累计量。
// 三相电流结果交给 MotorCurrentTransform.c 做坐标变换。
/****************************************************************
文件功能: AD模块初始化，模拟量采样和转换
文件版本：
最新更新：
	
****************************************************************/
#include "MotorInfoCollectInclude.h"

// // 全局变量定义
ADC_STRUCT				gADC;		    //ADC数据采集结构
UDC_STRUCT				gUDC;		    //母线电压数据
// gCurSamp  电流采样的定标和通道参数。
IUVW_SAMPLING_STRUCT	gCurSamp;

UVW_STRUCT				gIUVWQ12;		//定子三相坐标轴电流
UVW_STRUCT_Q24          gIUVWQ24;       //Q24格式的三相定子电流
MT_STRUCT				gIMTQ12;		//MT轴系下的电流,Q12表示
MT_STRUCT_Q24           gIMTQ24;        //MT轴系下的电流,Q24表示
// gIMTSetQ12  定点 Q12 表示的励磁及转矩电流给定。
MT_STRUCT               gIMTSetQ12;
ALPHABETA_STRUCT		gIAlphBeta;	    //定子两相坐标轴电流
ALPHABETA_STRUCT		gIAlphBetaQ12;	    //定子两相坐标轴电流
AMPTHETA_STRUCT			gIAmpTheta;	    //极坐标表示的电流
// gLineCur  线电流测量及换算结果。
LINE_CURRENT_STRUCT		gLineCur;	
CUR_EXCURSION_STRUCT	gExcursionInfo; //检测零漂使用的结构
// gTemperature  温度通道的 ADC 采样及滤波状态。
TEMPLETURE_STRUCT		gTemperature;
// gAI  模拟输入各通道的采样和及有效次数。
AI_STRUCT				gAI;

/************************************************************
	计算零漂程序
************************************************************/
// 使能等待结束后累计两路电流零偏。
void GetCurExcursion(void)
{
	// m_ErrIu  用于更新 gExcursionInfo.ErrIu。
	// m_ErrIv  用于更新 gExcursionInfo.ErrIv。
	int m_ErrIu,m_ErrIv;
	
	if((gMainStatus.RunStep != STATUS_LOW_POWER) && 
	   (gMainStatus.RunStep != STATUS_STOP))
	{
		gExcursionInfo.EnableCount = 0;
		return;
	}

	gExcursionInfo.EnableCount++;
	gExcursionInfo.EnableCount = (gExcursionInfo.EnableCount>200)?200:gExcursionInfo.EnableCount;
	// 使能计数达到门限前持续清空累加量，避免把前期样本带入零偏统计。
	if((gExcursionInfo.EnableCount < 200))
	{
		gExcursionInfo.TotalIu = 0;
		gExcursionInfo.TotalIv = 0;
		gExcursionInfo.Count = 0;
		return;		
	}
	gExcursionInfo.TotalIu += gExcursionInfo.Iu;
	gExcursionInfo.TotalIv += gExcursionInfo.Iv;
	gExcursionInfo.Count++;

	if(gExcursionInfo.Count >= 32)					//每32拍检测一次零漂
	{
		m_ErrIu = gExcursionInfo.TotalIu >> 5;
		m_ErrIv = gExcursionInfo.TotalIv >> 5;
        if(-32768 == m_ErrIu)                       //防止取绝对值时溢出
            m_ErrIu = -32767;
        if(-32768 == m_ErrIv)
            m_ErrIv = -32767;		
		gExcursionInfo.TotalIu = 0;
		gExcursionInfo.TotalIv = 0;
		gExcursionInfo.Count = 0;
		
		gMainStatus.StatusWord.bit.RunEnable = 1;
		if( (abs(m_ErrIu) < 13107) && (abs(m_ErrIv) < 13107) )//20%
		{
			gExcursionInfo.ErrIu = m_ErrIu;
			gExcursionInfo.ErrIv = m_ErrIv;
			gExcursionInfo.ErrCnt = 0;
		}
		else if((gExcursionInfo.ErrCnt++) > 5)		//连续5次零漂检测过大才报18故障
		{
			gError.ErrorCode.all |= ERROR_CURRENT_CHECK;
			gExcursionInfo.ErrCnt = 0;
			gExcursionInfo.EnableCount = 0;
		}
	}
}

/****************************************************************
	获取母线电压数据，输出gUDC, 单位0.1V
*****************************************************************/
// 按采样系数换算母线电压并更新各档滤波。
void GetUDCInfo(void)
{
	// m_uDC  计算中间值，按 ((Uint32)ADC_UDC * gUDC.Coff)>>16 求得。
	Uint m_uDC;
	//int	 m_DetaUdc;

   	m_uDC = ((Uint32)ADC_UDC * gUDC.Coff)>>16;                  //9
   	gUDC.uDC = (gUDC.uDC + m_uDC)>>1;
    // 母线电压同时维护多种滤波结果，比较显示值和控制值时应考虑不同的响应速度。
   	gUDC.uDCFilter = gUDC.uDCFilter - (gUDC.uDCFilter>>3) + (gUDC.uDC>>3);
    gUDC.uDCShow = Filter32(gUDC.uDC,gUDC.uDCShow);  // 用于键盘显示的母线电压
	gUDC.uDCBigFilter = Filter128(gUDC.uDC,gUDC.uDCBigFilter);   // Wc = 1Hz; trise > 1ms
	gUDC.uDcOrgFilter = Filter32((Uint32)ADC_UDC,gUDC.uDcOrgFilter);   // Wc = 1Hz; trise > 1ms
	 //17、18功率段才对母线电压采样值进行滤波处理
    if(((17 == gInvInfo.InvTypeApply) || (18 == gInvInfo.InvTypeApply))
        &&((gMainCmd.Command.bit.SpeedFlag & 0x7FFF) == C_SPEED_FLAG_CON))//恒速判断条件
    {
        gUDC.uDCFilter3 = gUDC.uDCBigFilter;
        gUDC.uDCBigFilterFlag = UDC_BIGFILTER_FLAG;  //母线大滤波标志位
    }
    else//非目标功率段或非恒速状态下，对母线采样电压不进行滤波，保证急加减速、突加载突卸载动态性能
    {
        gUDC.uDCFilter3 = gUDC.uDC;
        gUDC.uDCBigFilterFlag = 0;
    }


}

/****************************************************************
	获取电流采样数据，输出gCurSamp
*****************************************************************/
// 校正 U、V 通道并重建 W 相电流。
void GetCurrentInfo(void)
{
	// m_Iu  用于更新 gExcursionInfo.IuValue。
	// m_Iv  用于更新 gExcursionInfo.IvValue。
	long  m_Iu,m_Iv;
//	BURR_FILTER_STRUCT m_Filter;

	gExcursionInfo.Iu = (int)(ADC_IU - (Uint)32768);
	m_Iu = (long)gExcursionInfo.Iu - (long)gExcursionInfo.ErrIu;	//去除零漂
    gExcursionInfo.IuValue = m_Iu;                                  //用于参数辨识，参数辨识优化后将不再使用该变量                       
	gShortGnd.ShortCur = Filter32(m_Iu, gShortGnd.ShortCur);
	m_Iu = (m_Iu * gCurSamp.Coff) >> 3;//Q24,电机额定电流的标幺值
	// U 相先在内部定标范围内限幅，V 相还要经过两通道间的比例校正。
	m_Iu = __IQsat(m_Iu, C_MAX_PER, -C_MAX_PER);   
    
	gExcursionInfo.Iv = (int)(ADC_IV - (Uint)32768);
	m_Iv = (long)gExcursionInfo.Iv - (long)gExcursionInfo.ErrIv;	//去除零漂
    gExcursionInfo.IvValue = m_Iv;    
	m_Iv = (m_Iv * gUVCoff.UDivV) >> 12;						    //纠正增益偏差
	m_Iv = (m_Iv * gCurSamp.Coff) >> 3;	
	m_Iv = __IQsat(m_Iv, C_MAX_PER, -C_MAX_PER);

    gIUVWQ24.U = m_Iu;                      /*不使用剔除毛刺滤波函数2011.05.07 L1082*/
    gIUVWQ24.V = m_Iv;

	// 由三相电流之和为零重建 W 相，再对重建结果单独限幅。
	gIUVWQ24.W = - (gIUVWQ24.U + gIUVWQ24.V);
	gIUVWQ24.W = __IQsat(gIUVWQ24.W,C_MAX_PER,-C_MAX_PER);

    gTemperature.TempAD = Filter16((ADC_TEMP &0xFFF0), gTemperature.TempAD);
    gAI.ai1Total += (ADC_AI1);
    gAI.ai2Total += (ADC_AI2);
    gAI.ai3Total += (ADC_AI3);
    gAI.aiCounter ++;
}


