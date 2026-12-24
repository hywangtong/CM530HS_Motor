// 采样结果与零偏统计的共享声明。
// gIUVWQ24 由采样模块更新，旋转坐标分量由 ChangeCurrent 计算。
/***************************************************************
文件功能：模拟量采样
文件版本：VERSION 1.0
最新更新：2009.09.27
************************************************************/
#ifndef MOTORINFO_COLLECT_INCLUDE_H
#define  MOTORINFO_COLLECT_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "MotorInclude.h"

// // 结构体定义 
typedef struct CUR_EXCURSION_STRUCT_DEF{
	// TotalIu  U 相电流零偏采样和。
	long	TotalIu;
	// TotalIv  V 相电流零偏采样和。
	long	TotalIv;
	int		Iu;                             // 去零漂前
	// Iv  V 相电流采样。
	int		Iv;
    long    IuValue;                        //用于参数辨识
    long    IvValue;                        //用于参数辨识
	int		ErrIu;				            //U相零漂大小
	int		ErrIv;				            //V相零漂大小
	// Count  GetCurExcursion 中判断条件为 Count >= 32。
	int  	Count;
	// EnableCount  GetCurExcursion 中判断条件为 EnableCount >200。
	int  	EnableCount;
	// ErrCnt  TemperatureCheck 中判断条件为 ErrCnt >= 5。
	int  	ErrCnt;
}CUR_EXCURSION_STRUCT;                  //检测零漂使用的结构

typedef struct TEMPLETURE_STRUCT_DEF{
	Uint	TempAD;				            //AD获取值，由于温度查表
	Uint	Temp;				            //用度表示的实际温度值
	Uint	TempBak;			            //用度表示的实际温度值
	// ErrCnt  TemperatureCheck 中判断条件为 ErrCnt >= 5。
	Uint	ErrCnt;
}TEMPLETURE_STRUCT;                     //和变频器温度相关的数据结构

typedef struct AI_STRUCT_DEF {
	// gAI1  对应模拟通道的输入数据。
	Uint 	gAI1;
	// gAI2  对应模拟通道的输入数据。
	Uint 	gAI2;
    // gAI3  对应模拟通道的输入数据。
    Uint    gAI3;

    // ai1Total  模拟输入 1 的采样和。
    Ulong   ai1Total;
    // ai2Total  模拟输入 2 的采样和。
    Ulong   ai2Total;
    // ai3Total  模拟输入 3 的采样和。
    Ulong   ai3Total;
    // aiCounter  模拟量累计采样次数。
    int     aiCounter;
}AI_STRUCT;	//

// // 供外部引用变量声明 
extern ADC_STRUCT				gADC;		//ADC数据采集结构
extern UDC_STRUCT				gUDC;		//母线电压数据
// gCurSamp  电流采样的定标和通道参数。
extern IUVW_SAMPLING_STRUCT	    gCurSamp;
extern UVW_STRUCT				gIUVWQ12;	//定子三相坐标轴电流
extern UVW_STRUCT_Q24           gIUVWQ24;   //Q24格式的三相定子电流
extern ALPHABETA_STRUCT		    gIAlphBeta;	//定子两相坐标轴电流
extern ALPHABETA_STRUCT		    gIAlphBetaQ12;	//定子两相坐标轴电流
extern MT_STRUCT				gIMTQ12;    //MT轴系下的电流
// gIMTSetQ12  定点 Q12 表示的励磁及转矩电流给定。
extern MT_STRUCT                gIMTSetQ12;
// gIMTQ24  电流环使用的 M、T 轴 Q24 瞬时反馈。
extern MT_STRUCT_Q24            gIMTQ24;
extern AMPTHETA_STRUCT			gIAmpTheta;	//极坐标表示的电流
// gLineCur  线电流测量及换算结果。
extern LINE_CURRENT_STRUCT		gLineCur;	
extern CUR_EXCURSION_STRUCT	    gExcursionInfo;//检测零漂使用的结构
// gTemperature  温度通道的 ADC 采样及滤波状态。
extern TEMPLETURE_STRUCT		gTemperature;
// gAI  模拟输入各通道的采样和及有效次数。
extern AI_STRUCT				gAI;

// gWspid  转差调节器的偏差与积分历史。
extern PID_STRUCT               gWspid;

// // 供外部引用函数声明 
// 使能等待结束后累计两路电流零偏。
void GetCurExcursion(void);
// 按采样系数换算母线电压并更新各档滤波。
void GetUDCInfo(void);
// 处理 ADC 转换结果。
void ADCProcess(void);
// 校正 U、V 通道并重建 W 相电流。
void GetCurrentInfo(void);

#ifdef __cplusplus
}
#endif /* extern "C" */


#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================


