// 编码器配置、方向判定与速度反馈状态。
// 位置和方向处理见 MotorEncoder.c，锁存计数与测速滤波见 MotorSpeed.c。
/***************************************************************************
文件说明：
文件功能：
文件版本：
最新更新：
更新日志：
***************************************************************************/
#ifndef MOTOR_ENCODER_INCLUDE_H
#define MOTOR_ENCODER_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif


//***************************************************************************
#include "MotorInclude.h"
#include "SystemDefine.h"
#include "MotorDefine.h"


//***************************************************************************
#define C_MAX_C_ZERO            200             //正余弦编码器Z信号到达时候C信号最大电平
#define C_MIN_D_ZERO            19000           //正余弦编码器Z信号到达时候D信号最小电平
#define C_UVW_FOR_ZERO          5
#define C_UVW_BACK_ZERO         6

#define DIR_FORWARD   1
#define DIR_BACKWARD  -1
#define DIR_ERROR     0

//#define	RCK	(GpioDataRegs.GPBDAT.bit.GPIO34) // 与74HC594/165的配合
#define GetQepCnt()				(*EQepRegs).QPOSCNT
#define SetQepCnt(X)		    (*EQepRegs).QPOSCNT = X;


// UVW编码器的UVW信号定义,通过模拟量ABC的电平判断UVW信号的高低(UVW信号也被抬升了1.5V)
#define Get_UVW_PG_U()	            (((u16)UVW_PG_U > 39719)?4:0)   //bit2 //65536对应3.3V ,39719对应2V
#define Get_UVW_PG_V()	            (((u16)UVW_PG_V > 39719)?2:0)   //bit1
#define Get_UVW_PG_W()	    	    (((u16)UVW_PG_W > 39719)?1:0)   //bit0
// 省线方式UVW编码器的UVW定义 = ABZ端口
#define EXT_UVW_PG_U()	         GpioDataRegs.GPADAT.bit.GPIO20
#define EXT_UVW_PG_V()	         GpioDataRegs.GPADAT.bit.GPIO21
#define EXT_UVW_PG_W()	    	 GpioDataRegs.GPADAT.bit.GPIO23

#define C_Z_RESET_POS_LIMIT         0       // PG_DATA_STRUCT结构的ZResetFlag幅值参数
#define C_Z_RESET_POS_NOLIMIT       1   
#define C_Z_DONT_RESET_POS          2
#define C_MAX_DETA_POS_Z            (65536*45/360)      // 基准Z信号到达，期望复位角度和当前角度偏差的阀值
#define C_MAX_DETA_POS_ABS          (65536*40/360)      // 通过UVW信号检测的绝对位置和当前位置偏差的阀值
/***********************结构体定义***************************/
typedef enum PG_TYPE_ENUM_STRUCT_DEF{  
    PG_TYPE_ABZ,                //普通ABZ编码器
    PG_TYPE_UVW,                //带UVW信号的ABZ差分编码器
    PG_TYPE_SPECIAL_UVW,        //省线方式UVW编码器
    PG_TYPE_RESOLVER,           //旋转变压器
    PG_TYPE_SC,                 //带正余弦信号的ABZ差分编码器 
    PG_TYPE_NULL=100,           //没有接编码器
}PG_TYPE_ENUM_STRUCT;       //编码器类型

typedef enum QEP_INDEX_ENUM_STRUCT_DEF{
    QEP_SELECT_1,               //选定外设QEP1用于测速
    QEP_SELECT_2,               //选定外设QEP2用于测速
    QEP_SELECT_PULSEIN,         //使用PULSE输入测速
    QEP_SELECT_NONE=100         //未选定用来测速的QEP模块
}QEP_INDEX_ENUM_STRUCT;

typedef struct PG_DATA_STRUCT_DEF {
	// PGType  GetUvwPhase 中判断条件为 PGType != PG_TYPE_UVW。
	Uint 	PGType;
    QEP_INDEX_ENUM_STRUCT   QEPIndex;   //当前测速使用的QEP模块，要求在280xDSP的两个QEP模块之间切换

    Uint    PGMode;                     //区分增量式编码器和非增量式。0为增量式
    Uint    PGTypeGetFromFun;           //功能传递的PG卡类型
	Uint 	PulseNum;				    //编码器线数
    Uint    SpeedDir;                   //ABZ,UVW编码器代表AB信号，旋变代表旋变信号
    // SpeedDirLast  上一周期判定的速度方向。
    Uint    SpeedDirLast;               //
    Uint    PGDir;                      //辨识得到的编码器速度正反向
    Uint    PGErrorFlag;                //辨识得到的编码器错误信息 0-正常;1-未检测到编码器;2-编码器线数设定错误 

    Uint    imPgEstTick;                // im 编码器辨识计数器
    // imDirAdder  方向累计量。
    int     imDirAdder;
    long    imFreqErr;                  // 积分编码器测速误差
    // imFrqEncoder  编码器频率换算量。
    long    imFrqEncoder;               // 
    u16 	PGTypeBak;              /*编码器类型*/
    //s16     ZeroPos;                /*编码器零点位置(编码器安装角度,同步机用)*/
    s32     RefPos;                 /*编码器相对位置,折算到电角度，基准位置到达后不复位角度，用于速度环*/
    s32     RefPosLast;             /*用于记录上一拍的电角度*/
    s16     RotorPos;               /*编码器绝对位置,折算到电角度，同步机控制用*/
	s16     ZRotorPos;              /*z信号到达时编码器的位置*/
	u32     ZQepBak;                /*为Z信号到达记录脉冲数*/
	s16     ZRemainAbs;             /*为Z信号到达记录脉冲余数*/
    u16     Poles;                  /*编码器极对数(只对旋变有用)*/
    u16     PGErrDetTime;           /*编码器断线检测时间*/
    s16     MoveDircetion;              //记录功能设定的运行方向

}PG_DATA_STRUCT;	            //编码器相关参数

typedef struct ROTOR_SPEED_SMOOTH_DEF {
    // LastSpeed  上次测速结果。
    int     LastSpeed;
    // SpeedMaxErr  速度偏差门限。
    int     SpeedMaxErr;
}ROTOR_SPEED_SMOOTH;

typedef struct ROTOR_SPEED_STRUCT_DEF {
	int 	SpeedApply;			//实际使用转子速度 Q15
	s16     SpeedBigFilter;     // 用于键盘显示计算的速度 Q15
	int 	SpeedEncoder;		// 通过编码器检测到的转子频率, 传动比折算后
	int     SpeedTemp;          // 折算前编码器测速值
	// SpeedApplyFilter  实际使用速度的滤波值。
	int		SpeedApplyFilter;
	// Flag  CalCarrierWaveFreq、SynPWMAngleCal、CBCLimitCurProtect 访问的成员。
	int		Flag;
    // DetaTimer  两次定时采样的计数差。
    int     DetaTimer;
    // DetaPhase  更新前后的相位差。
    int     DetaPhase;
    // MTZeroCnt  M/T 测速零速计数。
    Uint    MTZeroCnt;		//
	//SVC测速变量
	// SvcLastFluxPos  上次观测的磁链位置。
	int		SvcLastFluxPos;
	// SvcSynSpeed  估算同步速度。
	int		SvcSynSpeed;
	// SvcWs  估算角速度。
	int		SvcWs;
	// SvcRotorSpeed  无速度传感器模式下估算的转速。
	int		SvcRotorSpeed;
	// SvcSignal  无传感器控制状态。
	Uint	SvcSignal;
	// SvcLastTime  上次估算时刻。
	Ulong	SvcLastTime;
	// Timer  测速定时值。
	Ulong	Timer;

    // IntCnt  中断累计次数。
    Uint    IntCnt;
    // IntNum  中断编号或计数。
    Uint    IntNum;
    
    Uint    TransRatio;         //电机测速传动比
	// FirstCnt  首次采样计数。
	Uint	FirstCnt;
	s16     SpeedFeedQ12;           //速度检测值  Q15格式
	s32     SpeedFeedFilter;        //滤波后的速度检测值  Q24格式
    s32     SpeedFeed;              //速度检测值  Q24格式
	s32     SpeedFeedLast;          //记录上次的速度检测值
    u32     PulseNum;               //测速用的编码器线速
    u32     Pos;                    //当前位置
    u32     Time;                   //当前时间
    s16     DetaPos;                //位置偏差
	s16     DetaPosC;               //位置偏差记录值
	s16     DetaPosLast;            //上次的位置偏差
    u32     DetaTime;               //时间偏差
	u32     DetaTimeLast;           //上次的时间偏差
    u32     DetaTimeAdd;            //第一次捕捉到脉冲需要增加的时间
    u16     CapTimeLast;            //用于记录上次读取位置时的捕获值
    // CapTimeLast1  上次捕获时间。
    u16     CapTimeLast1;           //
    // PrescaFlag  ResetSpeedGetReg 访问的成员。
    u16     PrescaFlag;
    // ChangeFlag  配置或状态发生变化的标志。
    u16     ChangeFlag;
    // Speed  速度反馈。
    s32     Speed;
	// FreWindow  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[106] 。
	s16     FreWindow;
	u16     SvcSpeed;              // svc模式下是否开通编码器测速
}ROTOR_SPEED_STRUCT;	//速度反馈部分数据结构

typedef struct IPM_UVW_PG_STRUCT_DEF {
	// UVWData  GetUvwPhase 中写入值来自 Get_UVW_PG_U() + Get_UVW_PG_V() + Get_UVW_PG_W()。
	Uint	UVWData;
	Uint    UVWExtData;     // 省线式编码器上电初始角度
	Uint	UVWAngle;       // UVW信号绝对位置角度, 由于编码器和电机极对数相等，因此表示电角度
	
	// U_Value  U 相输入值。
	Uint    U_Value;
	// V_Value  V 相输入值。
	Uint    V_Value;
	// W_Value  W 相输入值。
	Uint    W_Value;
	// ZeroCnt  零点检测累计次数。
	Uint	ZeroCnt;

    Uint    LogicU;         // U信号逻辑
    Uint    LogicV;         // V信号逻辑
    Uint    LogicW;         // W信号逻辑

    Uint	UvwDir;                 // UVW信号正反向

    // debugdeta1  第一路差值观察量。
    Uint    debugdeta1;
    // debugdeta2  第二路差值观察量。
    Uint    debugdeta2;
    
    // lastAgl  上一次位置角。
    Uint    lastAgl;
    // NewAgl  本次位置角。
    Uint    NewAgl;
    // ErrAgl  位置角误差。
    Uint    ErrAgl;
    // TuneFlag  辨识状态标志。
    Uint    TuneFlag;
    
    // TotalErr  偏差累计值。
    llong   TotalErr;
    // UvwCnt  UVW 状态计数。
    Ulong   UvwCnt;

    int     UvwZIntErr;      // Z中断uvw误差
    // UvwZIntErr_deg  RunStateParChg2Ms 中写入值来自 (long)gUVWPG.UvwZIntErr * 180L >>15。
    int     UvwZIntErr_deg;
    
    Uint    UvwZeroPos;     // uvw的零点位置角度
    // UvwZeroPos_deg  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[69] 。
    Uint    UvwZeroPos_deg;

    // UvwEstStep  UVW 位置估计步骤。
    Uint    UvwEstStep;
    int     UvwCnt2;        // 机械周期计数器
	u16     ErrorEnable;    // UVW故障使能
}IPM_UVW_PG_STRUCT;//永磁同步电机上UVW编码器的数据结构

typedef struct IPM_PG_DIR_STRUCT_DEF {
	// ABAngleBak  JudgeABDir 中写入值来自 gIPMPos.RotorPos。
	int	    ABAngleBak;
    // ABDirCnt  JudgeABDir 中判断条件为 ABDirCnt > 2。
    int     ABDirCnt;
    // ABDir  AB 正交脉冲判定的方向。
    int     ABDir;
	// UVWAngleBak  JudgeUVWDir 中写入值来自 gUVWPG.UVWAngle。
	int	    UVWAngleBak;
    // UVWDirCnt  JudgeUVWDir 中判断条件为 UVWDirCnt < 32767。
    int     UVWDirCnt;
    // UVWDir  UVW 扇区判定的方向。
    int     UVWDir;
	// CDAngleBak  上次 CD 相角度。
	int	    CDAngleBak;
    // CDDirCnt  CD 信号方向判定计数。
    int     CDDirCnt;
    // CDDir  CD 信号判定的方向。
    int     CDDir;
    // CDErr  CD 信号异常状态。
    int     CDErr;
    // RtPhaseBak  上次旋变相位。
    int     RtPhaseBak;
    // RtDirCnt  旋变方向判定计数。
    int     RtDirCnt;
}IPM_PG_DIR_STRUCT; //永磁同步电机上用于识别编码器接线方向的数据结构

typedef struct ROTOR_TRANS_STRUCT_DEF{
    // RealTimeSpeed  实时转速。
    int     RealTimeSpeed;
	// ConFlag  位置接口控制标志。
	int     ConFlag;
    // SimuZBack  GetFeedRotorSpeed 中写入值来自 gRotorTrans.RtorBuffer。
    Uint    SimuZBack;
    // SimuZBack2  GetFeedRotorSpeed 中写入值来自 gRotorTrans.SimuZBack。
    Uint    SimuZBack2;

    // IntNum  中断编号或计数。
    Uint    IntNum;
    // IntCnt  中断累计次数。
    Uint    IntCnt;

	u32 	TimeBak;				//上一次测速的基准时间
	// SampleTime  ReadRTPos 中写入值来自 GetTime()。
	u32     SampleTime;
	// SampleRTPos  采样得到的旋变位置。
	u16     SampleRTPos;
	// DetaTime  两次采样的时间差。
	u32	    DetaTime;
    // ReadPos  ReadRTPos 中写入值来自 GetRotorTransPos()。
    u16     ReadPos;
	u16		RTPos;                  // 机械角度
	s32     AddPos;                // 间接累加角(异步机用)
	// PosBak  ReadRTPos 中写入值来自 m_Pos。
	u16		PosBak;
    // PosRTBak  ReadRTPos 中写入值来自 m_Pos。
    u16		PosRTBak;
	// DetaPos  两次采样的位置差。
	s16		DetaPos;
    // Remain  ReadRTPos 中写入值来自 m_s32 - (m_Mod * gRotorTrans.Poles)。
    s16     Remain;
	// FreqFeed  Main05msMotor 中写入值来自 gRotorSpeed.SpeedEncoder。
	s32		FreqFeed;
    // PosComp  ReadRTPos 中写入值来自 m_Mod。
    s16     PosComp;
    
    // EstZero  估算的零位。
    u16    EstZero;
    // RtorBuffer  GetRotorTransPos 中写入值来自 (Uint)mData。
    u16    RtorBuffer; 
    u16    Poles;  				///旋变极对数
    u16    PolesRatio;  		// 旋变极对数比例
    u16    RtRealPos;          // 旋变的时候角度，加了补偿角度之后

    s16    AbsRotPos;          // 旋变绝对位置，0-4096
	// PgPos  编码器位置。
	int     PgPos;
    // QepBak  QEPGetRealPos 中写入值来自 m_QepCnt。
    Ulong   QepBak; 
    u16    RtError;        // 旋变故障（主要是未接编码器）   
}ROTOR_TRANS_STRUCT; 	// 旋变数据结构


/* Private typedef -----------------------------------------------------------*/


#define QEPSetRefPos(x)     gPGData.RefPosLast = ((s32)(x)<<8)          //重置gPGData.RefPos
#define QEPSetRotorPos(x)   gPGData.RotorPos = x                    //重置gPGData.RotorPos
#define QEPGetRefPos()      (gPGData.RefPos)                        //返回gPGData.RefPos
#define QEPGetRotorPos()    (gPGData.RotorPos)                      //返回gPGData.RotorPos


/* Private define ------------------------------------------------------------*/


/* Private macro -------------------------------------------------------------*/
#define MIN_DETA_QEP            4                       /*测速最少捕获的脉冲个数*/

#define C_SPEED_M_METHOD        0                       /*测速方法选择，作为VCGetFeedBackSpeed()函数的输入值*/
#define C_SPEED_MT_METHOD       1
#define OLDSPEED
/* Private function prototypes -----------------------------------------------*/
// 重置编码器类型配置。
extern void    ResetPGType(void);
// 复位测速历史及计数基准。
extern void    ResetSpeedGetReg(void);
// 按反馈来源更新转子速度。
extern void    GetFeedRotorSpeed(void);
// 通过 QEP 位置及捕获时间求速度。
extern void    GetFeedSpeedQEP(void);
// 把测速结果换算为反馈速度。
extern s32     CalFeedSpeed(s16 DetaPos, u32 DetaTime);
// 由 QEP 计数换算实际位置。
extern void    QEPGetRealPos(void);              
// 响应编码器索引事件。
extern void    QEPIndexIsr(void);

//***************************************************************************
// EQepRegs  SystemParChg05Ms 中写入值来自 (struct EQEP_REGS *)&EQep1Regs。
extern volatile struct EQEP_REGS        *EQepRegs;
// gUVWPG  UVW 输入组合及其对应的电角度。
extern IPM_UVW_PG_STRUCT        gUVWPG;
// gPGData  编码器类型、位置反馈及异常标志。
extern PG_DATA_STRUCT			gPGData;
// gPGDir  AB 及 UVW 方向判定的角度历史和计数。
extern IPM_PG_DIR_STRUCT        gPGDir;
// gSpeedFilter  测速滤波器的历史状态。
extern BURR_FILTER_STRUCT		gSpeedFilter;
// gSpeedLine  速度处理的线性换算参数。
extern CUR_LINE_STRUCT_DEF		gSpeedLine;
// gRotorTrans  旋变位置缓存和速度换算状态。
extern ROTOR_TRANS_STRUCT		gRotorTrans;
// gRotorSpeed  转子速度的瞬时、滤波及实际使用值。
extern ROTOR_SPEED_STRUCT		gRotorSpeed;

// 将 UVW 输入组合映射到转子角度。
extern void GetUvwPhase(void);
// 用连续 AB 位置变化判断方向。
extern s16  JudgeABDir(void);
// 根据 UVW 扇区变化判断方向。
extern s16  JudgeUVWDir(void);
// 获取 M/T 测速计时数据。
extern void GetMTTimeNum(void);
// 获取测速区间的位置变化量。
extern void GetMDetaPos(void);
// 根据旋变反馈计算速度。
extern void RotorTransCalVel(void);
// 读取旋变位置并换算角度。
extern u16  GetRotorTransPos(void);
// 采样旋变位置。
extern void RotorTransSamplePos(void);
// 取得矢量控制使用的反馈速度。
extern void VCGetFeedBackSpeed(void);
// 切换编码器参数后重建反馈状态。
extern void ReInitForPG(void);
// 设置正交编码器计数与捕获参数。
extern void InitSetQEP(void);

// gRotorSpeed  转子速度的瞬时、滤波及实际使用值。
extern ROTOR_SPEED_STRUCT		gRotorSpeed;
// gPGData  编码器类型、位置反馈及异常标志。
extern PG_DATA_STRUCT			gPGData;
#ifdef __cplusplus
}
#endif /* extern "C" */

#endif  // end of definition

/*===========================================================================*/
// End of file.
/*===========================================================================*/

