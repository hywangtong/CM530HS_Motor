// 采样和坐标变换的数据格式。
// UVW、静止坐标与旋转坐标的分量含义不同，Q24 转 Q12 时需右移 12 位。
/***************************************************************
文件功能：电流转换使用的结构声明
文件版本：VERSION 1.0
最新更新：2008.05.29
************************************************************/
#ifndef MOTOR_CURRENT_INCLUDE_H
#define  MOTOR_CURRENT_INCLUDE_H
#ifdef  __cplusplus
extern "C" {
#endif

//********************************************************
#include "SystemDefine.h"
#include "MotorDefine.h"

typedef struct MT_STRUCT_DEF{
	// M  励磁轴分量。
	int  	M;      // Q12
	// T  转矩轴分量。
	int  	T;
}MT_STRUCT;	//MT轴系下的电流、电压结构
typedef struct MT_STRUCT_Q24_DEF{
    // M  励磁轴分量。
    long    M;
    // T  转矩轴分量。
    long    T;
}MT_STRUCT_Q24;
typedef struct ALPHABETA_STRUCT_DEF{
	// Alph  静止坐标系的第一轴分量。
	long  	Alph;
	// Beta  静止坐标系的第二轴分量。
	long  	Beta;
}ALPHABETA_STRUCT;//定子两相坐标轴电流、电压结构
typedef struct ADC_STRUCT_DEF{					
	Uint	DelaySet;			//ADC采样延时时间(0.1us单位)
	Uint	DelayApply;			//ADC采样延时时间(PWM定时器周期单位)
	//Uint  	ResetTime;			//ADC已经启动的次数
	// ZeroTotal  零点采样累计值。
	long	ZeroTotal;
	// ZeroCnt  零点检测累计次数。
	int		ZeroCnt;
	// Comp  补偿幅值。
	int		Comp;
}ADC_STRUCT;	//定子三相坐标轴电流
typedef struct UDC_STRUCT_DEF {
	// DetaUdc  母线电压变化量。
	int		DetaUdc;
	// uDCBak  上次保存的母线电压。
	Uint	uDCBak;
	Uint 	uDC;				//母线电压			单位0.1V
	Uint 	uDCFilter;			//大滤波母线电压	单位0.1V	
	Uint    uDCShow;            //键盘显示用   单位0.1V
	Uint 	uDCBigFilter;		//过压、欠压判断用母线电压	单位0.1V
	Uint 	Coff;				//母线电压计算系数
	Uint    uDCADCoff;          //AD采样值与实际值之间的系数
	Uint    uDcCalMax;          //计算最大电压使用的母线电压
	Uint    uDcOrgFilter;       //AD采样值滤波,过压处理用
	// uDCFilter3  GetUDCInfo 中写入值来自 gUDC.uDCBigFilter。
	Uint    uDCFilter3;
	// uDCBigFilterFlag  GetUDCInfo 中写入值来自 UDC_BIGFILTER_FLAG。
	Uint    uDCBigFilterFlag;
}UDC_STRUCT;	//母线电压数据
typedef struct IUVW_SAMPLING_STRUCT_DEF{					
	long  	U;					//Q24格式，以电机额定电流为标么值基值
	// V  对应相的分量。
	long  	V;
	// W  对应相的分量。
	long  	W;
	long	UErr;				//U相毛刺滤波
	long 	VErr;				//V相毛刺滤波
	long    Coff;				//采样电流转换为标么值电流的系数
}IUVW_SAMPLING_STRUCT;	//电流采样结构
typedef struct UVW_STRUCT_DEF_Q24{					
	long  	U;					//Q24格式，以电机额定值为标么值基值
	// V  对应相的分量。
	long  	V;
	// W  对应相的分量。
	long  	W;
}UVW_STRUCT_Q24;	//定子三相坐标轴电流
typedef struct UVW_STRUCT_DEF{					
	int  	U;					//Q12格式，以电机额定值为标么值基值
	// V  对应相的分量。
	int  	V;
	// W  对应相的分量。
	int  	W;
}UVW_STRUCT;	//定子三相坐标轴电流

typedef struct LINE_CURRENT_STRUCT_DEF{
	Uint  	CurPer;				//Q12 以电机电流为基值表示的线电流有效值
	Uint  	CurBaseInv;			//Q12 以变频器电流为基值表示的线电流有效值
	Ulong  	CurPerFilter;		//Q12 以电机电流为基值表示的线电流有效值
	Uint  	CurPerShow;			//Q12 以电机电流为基值表示的线电流有效值
	int     CurTorque;          //Q12 以电机电流为基值表示的转矩电流
	// Temp  CalCarrierWaveFreq、ParSend2Ms、TemperatureCheck 访问的成员。
	int     Temp;
	Uint  	ErrorShow;			//过流时刻记录的线电流有效值

    // Cur_Ft4  InvCalcPower 访问的成员。
    Uint    Cur_Ft4;
}LINE_CURRENT_STRUCT;//计算过程中使用的线电流表示
typedef struct AMPTHETA_STRUCT_DEF{
	// Amp  矢量幅值。
	Uint  	Amp;				//Q12
	// Theta  相角。
	int  	Theta;				//Q15
	// ThetaFilter  CalDeadBandComp 中写入值来自 gIAmpTheta.Theta。
	int     ThetaFilter;        //Q15 ----DBcomp
	int     PowerAngle;         // 功率因素角
	
    // CurTmpM  RunStateParChg2Ms 中写入值来自 abs(gIMTQ12.M)。
    int     CurTmpM;
    // CurTmpT  RunStateParChg2Ms 中写入值来自 abs(gIMTQ12.T)。
    int     CurTmpT;
}AMPTHETA_STRUCT;//极坐标表示的电流、电压结构

/************************************************************/
/*******************供外部引用函数声明***********************/
// 按给定电角度旋转到 M、T 轴。
void AlphBetaToDQ(ALPHABETA_STRUCT* , int , MT_STRUCT_Q24* );


#ifdef __cplusplus
}
#endif  /* extern "C" */

#endif
/*===========================================================================*/
// End of file.
/*===========================================================================*/






