// 永磁同步电机的位置校正、解耦与弱磁状态。
// 编码器零位校正和弱磁电流给定在 MotorPmsmMain.c 中分别处理。
/***************************************************************
文件功能：
文件版本：VERSION 1.0
最新更新：
************************************************************/
#ifndef MOTOR_PMSM_INCLUDE_H
#define MOTOR_PMSM_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif


//**************************************************************************
typedef struct IPM_POS_CHECK_STRUCT_DEF {
	Uint	FirstPos;				//第一次位置
	Uint	Cnt;					//计数器
	long	TotalErr;				//位置偏差累加
	Ulong	TotalErrAbs;			//位置偏差的绝对值累加
	// UvwStopErr  停机时的 UVW 位置误差。
	int     UvwStopErr;
    int     UvwStopErr_deg;              // uvw的误差角度
    Uint    UvwRevCnt;              // 被UVW信号修正次数计数器
}IPM_POS_CHECK_STRUCT;         //永磁同步电机上电检测当前绝对位置角的数据结构

typedef struct IPM_POSITION_STRUCT_DEF {
    Uint	InitPosMethod;          //初始磁极位置检测方法
    
	Uint   	RotorPos;				//转子位置角标么值
	Uint    RotorPosBak;            // 记录上一拍转子位置值，在空载辨识时使用
	Uint	RealPos;				//转子实时角度(360.0度范围)

    Uint    InitPos;                // 磁极辨识得到的位置
    Uint    InitAngle_deg;          // 辨识得到的磁极位置，0-360.0deg
	
	Uint	RotorZero;				//编码器零点位置角（65536范围）
	Uint	RotorZeroGet;			//编码器零点位置角(360.0度范围)
	Uint    ZeroPosLast;            // 配合ABZ编码器时手动修改零点位置角

    Uint    PowerOffPos;            // 上次掉电视的角度
	Uint	PowerOffPosDeg;			//上次下电时候的角度(360.0度范围)
	
	long	QepBak;					//上一拍QEP累加数值
	// QepTotal  正交编码器累计计数。
	long	QepTotal;
    
	Uint    ZErrCnt;			    //Z信号错误计数器
	// AbzErrPos  ABZ 编码器位置偏差。
	int     AbzErrPos;   
    // AbzErrPos_deg  RunStateParChg2Ms 中写入值来自 (long)gIPMPos.AbzErrPos * 180L >>15。
    int     AbzErrPos_deg;
    
    u16     ZSigNumSet;             //Z信号中断响应次数累积
    u16     ZSigNum;                //主循环中， 基准Z信号计数器
    
    Uint32  QepCntBak;              //Z信号中断中记录QPOSCNT的值
	// QepCnt  正交编码器计数。
	u32     QepCnt;
    // QepCntPosCal  QEPGetRealPos 中写入值来自 m_QepCnt。
    Uint32  QepCntPosCal;
    Uint32  QepCntPosCalBak;        //Z信号中断之前，计算转子位置使用的QPOSCNT的值
    u16     ZBakRotorPos;           //Z信号中断之前，记录的转子位置
    
    u16	    ZBakUVW;                //Z信号中断中记录UVW管脚状态
    u16     ZPosWindage;            //Z信号发生时，位置的随机变动
    s16     ZResetFlag;             // 基准Z信号到达时候，角度是否复位的标志
                                    // 0:表示角度偏差在一定范围时复位角度；
                                    // 1:任何时候无条件复位角度
                                    // 2:表示Z信号到的时候，不复位角度    
   // ZDetaPos  IPMPosAdjustZIndex 中写入值来自 m_DetaPos。
   s16     ZDetaPos;
   // ZBakDetaPos  IPMPosAdjustZIndex 中写入值来自 m_DetaPos。
   s16     ZBakDetaPos;
   // AdjustZDetaAngle  零位索引角度修正。
   s16     AdjustZDetaAngle;
   u16     ZIntFlag;                //用于标记Z信号到达时，主中断是否处于位置计算状态
   u16     ZSigEnable;             // Z信号校正使能标志位，1为使能
   u16     ZSigEnableApply;             // Z信号校正使能使用标志位，1使能，主要用来互锁
   s16     DetaPosShow;             // 用于显示实际位置和参考位置的偏差
   u16     LoadTuneErrorEnable;         // 带在零点位置辨识故障使能 
   u16     TuneDetaPosDisable;      // 用于屏蔽编码器线数设错报故障使能

}IPM_POSITION_STRUCT; //永磁同步电机和转子角度相关的结构

typedef struct PM_INIT_POSITION_DEF
{
	// SubStep  当前主步骤内部的执行阶段。
	int SubStep;
	// PeriodCnt  SynInitPosDetect 中判断条件为 PeriodCnt >= 6。
	int PeriodCnt;
	// Section  发波扇区或特殊开关组合编号。
	int Section;	
	// CurFirst  首次采样的电流。
	int CurFirst;
	// Cur  SynInitPosDetect、SynCalLabAndLbc、SynInitPosDetCal 访问的成员。
	int Cur[12];
	// Timer  控制计时。
	int Timer;
	// PWMTs  SynInitPosDetect、SynCalLabAndLbc、SynInitPosDetSetTs 访问的成员。
	unsigned int PWMTs;
	// PWMTGet  PWM 周期测量值。
	unsigned int PWMTGet;
}PM_INIT_POSITION;

typedef struct PM_FLUX_WEAK_DEF
{
    Uint    Mode;              // 弱磁模式选择 0: 不弱磁；1: 弱磁直接计算；2: 弱磁自动调整, F3-30(1,0~2)
    int     DecoupleMode;      // 解耦模式 0: 不解耦；1: 解耦
    int     CsrGainMode;        // 电流环参数修正模式 0: 不修正，1: 修正
    int     CoefFlux;          // 弱磁系数,F3-31(5,0~50)
	// VoltCoef  电压换算系数。
	long     VoltCoef;          // voltage coefficient (%)
    long    FluxD;             // d轴总磁链 PhiD = PhiSd + FluxRotor
    // FluxSd  直轴磁链。
    int     FluxSd;            // PhiSd = Ld * gIMTQ12.M
	// IqLpf  ResetParForPmsmFwc、PmsmMaxTorqCtrl、PmsmFwcCalMethod 访问的成员。
	long     IqLpf;
    int     VoltLpf;            // 输出电压滤波值
    // AbsFrqLpf  PrepPmsmCsrPrar 中判断条件为 AbsFrqLpf <= gMotorInfo.FreqPer。
    int     AbsFrqLpf;			// 0
    // IdSet  直轴电流给定。
    int     IdSet;
    int     IdMax;              // 弱磁d 轴电流限制 1%
    // Vd  直轴电压。
    int     Vd;
    // Vq  交轴电压。
    int     Vq;
	int     AdjustId;           // 模式2 调整量
    int     AdjustLimit;        // 模式2 调整量上限
	int     CoefAdj;            // 模式2 调整系数 
    int     CoefKI;             // 弱磁时电流环积分增益调整系数

    //另外增加的变量
    // VoltMax  输出电压上限。
    long    VoltMax;
    // CurrCoef  电流换算系数。
    long    CurrCoef;
    long    Iq;   // Q轴电流 单位为uH ，也可当做Q24格式
    long    Omg;  // 实际角速度，Q10格式
    long    Id;   // 弱磁电流，Q12格式表么值
    long    IqFBLpf;// Q轴滤波电流,Q12格式表么值
    // IqLimit  交轴电流限制。
    long    IqLimit;
    long    TorqeCurr;//程序中没有使用
    long    AdjustId1;// 程序中没有使用
    int     CoefIdComp;// IS300 中gSendToMotorDataBuff1[14]
    long    IqErr;     // Q轴电流偏差，Q12格式表么值
    // IqErrAbs  交轴电流误差绝对值。
    int     IqErrAbs;
    long    OmgQ15;   // 实际频率的滤波值
    // Ratio  OutPutPWMVF 中判断条件为 Ratio > 4096。
    int     Ratio;   
    // VoltOut  输出电压。
    int     VoltOut;


    // data0  记录槽位 0。
    long    data0;
    // data1  记录槽位 1。
    long    data1;
    // data2  记录槽位 2。
    long    data2;
    // data3  记录槽位 3。
    long    data3;
    // data4  记录槽位 4。
    long    data4;
    // data5  记录槽位 5。
    long    data5;
    // data6  记录槽位 6。
    long    data6;
    // data7  记录槽位 7。
    long    data7;
    // data8  记录槽位 8。
    long    data8;
    // data9  记录槽位 9。
    long    data9;
    // ud  直轴电压。
    long    ud;
    // uq  交轴电压。
    long    uq;
   
        
}PM_FLUX_WEAK;

typedef struct PM_DECOUPLE_DEF{
    // Omeg  旋转角速度。
    int Omeg;   // Q15
    // Isd  定子电流直轴分量。
    int Isd;    // Q12
    // Isq  定子电流交轴分量。
    int Isq;    // Q12
    int PhiSd;  // Q12      d轴全磁链
    // PhiSq  PmDecoupleDeal 中写入值来自 (long)gPmDecoup.Isq * gMotorExtPer.LQ >> 13。
    int PhiSq;  // Q12
    // RotVd  PmDecoupleDeal 中写入值来自 -(long)gPmDecoup.Omeg * gPmDecoup.PhiSq >> 15。
    int RotVd;  // Q12
    // RotVq  PmDecoupleDeal 中写入值来自 (long)gPmDecoup.Omeg * gPmDecoup.PhiSd >> 15。
    int RotVq;  // Q12
    // EnableDcp  ParGet2Ms 中写入值来自 gSendToMotor2MsDataBuff[81] 。
    int EnableDcp; ///F3-37(0,0~2)
	//Uint Amp;   // Q12      幅值
	// IsdSet  PmDecoupleDeal 中写入值来自 gIMTSetApply.M>>12。
	int IsdSet;    // Q12
    // IsqSet  PmDecoupleDeal 中写入值来自 gIMTSetApply.T>>12。
    int IsqSet;    // Q12
    int PhiSdSet;  // Q12      d轴全磁链设定值
    // PhiSqSet  PmDecoupleDeal 中写入值来自 (long)gPmDecoup.IsqSet * gMotorExtPer.LQ >> 13。
    int PhiSqSet;  // Q12
    // RotVdSet  PmDecoupleDeal 中写入值来自 -(long)gPmDecoup.Omeg * gPmDecoup.PhiSqSet >> 15。
    int RotVdSet;  // Q12
    // RotVqSet  PmDecoupleDeal 中写入值来自 (long)gPmDecoup.Omeg * gPmDecoup.PhiSdSet >> 15。
    int RotVqSet;  // Q12
	// IsqSetMax  交轴给定上限。
	int IsqSetMax;
	s16 EMF;       //Q12    反电动势前馈量
}PM_DECOUPLE;

typedef struct PM_FW_IN_DEF
{
	int  Time;			//弱磁控制时间间隔,0.5MS
	int  Bemf;			//1mv/(rad/s),反电动势系数的峰值
	int  Udc;			//0.1V，母线电压
	int  R;				//1mohm,相电阻
	int  IsSetMax;      //设定的最大输出相电流有效值，以电机额定电流为基值，Q12
	int  IsAsrSetMax;	//设定的速度环PI调节最大相电流有效值，以电机额定电流为基值，Q12
	int  IqSet;			//Q轴设定电流有效值，以电机额定电流为基值，Q12
	int  IqFeed;		//Q轴反馈电流有效值，以电机额定电流为基值，Q12	
	int  IdSet;			//Q轴设定电流有效值，以电机额定电流为基值，Q12
	int  IdFeed;		//Q轴反馈电流有效值，以电机额定电流为基值，Q12
	int  VolCsrOut;		//电流环PI调节输出的线电压有效，以电机额定线电压为基值，Q12
	int  UdCsrOut;		//电流环D轴PI调节输出的线电压有效，以电机额定线电压为基值，Q12
	int  UqCsrOut;		//电流环Q轴PI调节输出的线电压有效，以电机额定线电压为基值，Q12

	int  IsAsrOut;		//速度环PI调节输出的相电流有效值，以电机额定电流为基值，Q12
	int  MotorPoles;	//电机磁极对数
	int  FullFreq;		//0.1HZ，电机基准频率
	int  FreqFeed;		//电机反馈速度，以FullFreq为基值，Q15
	int  MotorVol;		//1V,电机额定电压
	long MotorCurr;		//0.01A,电机额定电流

	int  MaxSetUdc;		//0.1V,设定的最大输出母线电压，为0时输出直流母线电压
	int  RatioSet;		//弱磁控制时输出电压设定值，用于确定弱磁电流
						//以变频器能输出的最大电压为基值，Q12
						//必须小于4096，推荐值3700（Udc==540V)
						//母线电压越小该值应该设的越小
	long KpId;			//弱磁电流调节KP

	long MaxDelId;		//每次最大减小ID给定的数值;
	int  AdjuMode;		//自整定模式，0：不整定，1：整定最大转矩电流,
						//2:整定最大弱磁电流，3：整定最大转矩电流、弱磁电流

	int  UdForIqMax;	//弱磁控制时Q轴输出电压设定值,用于确定最大转矩电流
						//以变频器能输出的最大电压为基值，Q12
						//必须大于RatioSet，推荐值3900（Udc==540V)
						//母线电压越小该值应该设的越小

	long KpIqMax;		//最大转矩电流减小调节KP
	long KpIqMax1;		//最大转矩电流增大调节KP
							
	int  UqForIdMax;	//弱磁控制时Q轴输出电压设定值，用于确定最大弱磁电流
						//以变频器能输出的最大电压为基值，Q12
						//推荐值100（Udc==540V)，母线电压越小该值应该设的越大
	long KpIdMax;		//最大弱磁电流调节KP
	int  CsrMaxVolt;	//电流环D、Q轴最大输出电压
	
}PM_FW_IN;

typedef struct PM_FW_DEF
{	
	
	// IdMax  ResetParForPmsmFwc 中写入值来自 (s16)m_Current。
	int  IdMax;
	// IdMax1  第一组直轴电流上限。
	int  IdMax1;
	// PhiPerLd  磁链与直轴电感之比。
	int  PhiPerLd;
	// UdcLpf  母线电压低通结果。
	int  UdcLpf;
	// UdLpf  直轴电压低通结果。
	int  UdLpf;
	// UqLpf  交轴电压低通结果。
	int  UqLpf;
	// RatioLpf  调制比滤波结果。
	int  RatioLpf;
	// UdForIqMax  计算交轴电流上限的直轴电压。
	int  UdForIqMax;
	// RatioLpf1  另一组调制比滤波结果。
	long  RatioLpf1;
	// CurPerLpf  电流标幺值低通结果。
	int  CurPerLpf;
	// TorqPerAmp  单位电流转矩。
	int  TorqPerAmp;
	// IqErrLpf  交轴电流偏差的低通结果。
	int  IqErrLpf;
	// IdErrLpf  直轴电流偏差的低通结果。
	int  IdErrLpf;
	// IdForTorq  PmsmFwcAdjMethod 中写入值来自 PmsmMaxTorqCtrl()。
	int  IdForTorq;
	
	// AbsOmgPer  角速度标幺值的绝对值。
	long AbsOmgPer;
	// Omg  角速度。
	long Omg;
	// OmgLpf  角速度低通结果。
	long OmgLpf;
	// CurrCoef  电流换算系数。
	long CurrCoef;
	// CoefIqMax  最大交轴电流换算系数。
	long CoefIqMax;
	
	// AdId  直轴电流调节分量。
	long AdId;
	// AdIdIntg  PmsmFwcAdjMethod 中写入值来自 __IQsat(m_s32, 0, -((long)gPmFluxWeak.IdMax)<<15)。
	long AdIdIntg;

	// AdIqMax  交轴调整量上限。
	long AdIqMax;	
	// AdIqMaxIntg  交轴上限调节的积分量。
	long AdIqMaxIntg;
	// AdIqMaxIntgMax  交轴积分上界。
	long AdIqMaxIntgMax;
	// AdIqMaxIntgMin  交轴积分下界。
	long AdIqMaxIntgMin;
	// AdIdMaxIntg  直轴调节积分上限。
	long AdIdMaxIntg;
	// TorqueCurr  转矩电流。
	long TorqueCurr;
	// TorqueCurrMax  转矩电流上限。
	long TorqueCurrMax;
	// MinUqLpf  位置补偿下限。
	long MinUqLpf;
	// IqMax  交轴电流上限。
	long IqMax;
	// IqMax1  交轴电流上限。
	long IqMax1;
	// PowerLpf  功率低通结果。
	long PowerLpf;
	// TorqueEst  转矩估算值。
	long TorqueEst;	
	// Ld  直轴电感。
	long Ld;
	// Lq  交轴电感。
	long Lq;
	// Lq1  交轴电感参数。
	long Lq1;
	// TorqRevi  转矩修正值。
	int  TorqRevi;
	// TReviCoef1  转矩修正系数。
	int  TReviCoef1;
	// PosComp  ReadRTPos 中写入值来自 m_Mod。
	int  PosComp;
	// MaxPosComp  正向位置补偿上限。
	int  MaxPosComp;
	// MpcBack  交轴最低电压滤波结果。
	int  MpcBack;
	// MinPosComp  上次保存的控制量。
	int  MinPosComp;
	// IqSetLpf  交轴电流给定的滤波结果。
	long IqSetLpf;
	// UqCompStat  交轴电压补偿状态。
	int  UqCompStat;
	// UqRatio  交轴电压比例。
	int  UqRatio;
	// imSet  励磁电流给定。
	int  imSet;
	// itSet  转矩电流给定。
	int  itSet;
	// umSet  励磁轴电压给定。
	int  umSet;
	// utSet  转矩轴电压给定。
	int  utSet;
	// utSetLpf  转矩轴电压给定滤波结果。
	int  utSetLpf;
}PM_FW;
typedef struct PM_FW_OUT_DEF
{	
	
	int  IdSet;			//电流环D轴给定值，以电定电流为基值，Q12
	int  IqSet;			//电流环Q轴给定值，以电机额定电流为基值，Q12
	int  IsLimit;	   //速度环PI调节输出限定值，以电机额定电流为基值，Q12
	int  UqComp;		//Q轴补偿电压，以电机额定电压为基值，Q12
    // PosComp  ReadRTPos 中写入值来自 m_Mod。
    int  PosComp;
	// ClearKID  积分清除请求。
	int  ClearKID;
}PM_FW_OUT;
typedef struct PM_POS_EST_STRUCT_DEF
{
	// Usr  GetPMPosEst 访问的成员。
	int Usr;
	// Ust  GetPMPosEst 访问的成员。
	int Ust;
    // Urt  GetPMPosEst 访问的成员。
    int Urt;

	// Ur  GetPMPosEst 访问的成员。
	int Ur;
	// Us  GetPMPosEst 访问的成员。
	int Us;
	// Ut  GetPMPosEst 访问的成员。
	int Ut;

	// Ualfa  GetPMPosEst 中写入值来自 gPMPosEst.Ur。
	int Ualfa;
	// Ubeta  GetPMPosEst 中写入值来自 m_temp。
	int Ubeta;
	
	Uint RotorPosEst;     //通过反电动势辨识的转子磁极位置
	// RotorPosEstLast  GetPMPosEst 中写入值来自 gPMPosEst.RotorPosEst。
	Uint RotorPosEstLast;
    // RotorPosEstLastOne  上次估算的转子位置。
    Uint RotorPosEstLastOne;
	Ulong RotorPosEstTotal;//零点位置角累加和
	Uint MotorFreq;      //电机运行频率

	long ITAcrTotal;     //用于电压前馈

	Uint Uamp;           //反电动势幅值

	Uint Cnt;             //零点位置累加计数器

	int JudgeDirFlag;    //旋转方向标志位 1：顺着RST  2：逆着RST
	int JudgeDirOKFlag;  //旋转方向判断结束标志位
	int OverFlag;        //零点位置角判断结束标志位
	int JudgeDirCnt;     //判断旋转方向计数器

	Uint IdentifyErrorFlag;//零点位置角未辨识完启动会报错
	Uint StartErrorFlag; //停机再启动时，低于10Hz启动会报错
	Uint ADErrorFlag;    //AD转换过程中用时过长会报错
	Uint SpeedObst;      //通过反电动式估计的速度
	Uint Flag;           //0为反电动势在周期中断里算，1为为反电动势在z中断里算
	// EstErrCnt  估算误差计数。
	Uint EstErrCnt;
	
}PM_POS_EST_STRUCT;//永磁同步电机零点位置角辨识相关的结构--ligang 2012.9


//**************************************************************************
// gIPMPos  转子当前位置和索引中断锁存的位置。
extern IPM_POSITION_STRUCT		gIPMPos;
// gPMInitPos  永磁电机初始位置辨识状态。
extern PM_INIT_POSITION         gPMInitPos;
// gFluxWeak  弱磁控制的运行状态。
extern PM_FLUX_WEAK             gFluxWeak;
// gPmDecoup  同步机电压解耦参数和补偿分量。
extern PM_DECOUPLE              gPmDecoup;
// gIPMPosCheck  启动位置检测的状态和偏差。
extern IPM_POS_CHECK_STRUCT	    gIPMPosCheck;
// gPMFwIn  弱磁控制输入量。
extern PM_FW_IN				   gPMFwIn;
// gPMFwCtrl  弱磁控制器的中间状态。
extern PM_FW				   gPMFwCtrl;
// gPMFwOut  弱磁控制输出量。
extern PM_FW_OUT			   gPMFwOut;
//PM_POS_EST_STRUCT       gPMPosEst;

//**************************************************************************
// 检查启动位置是否有效。
extern void IPMCheckInitPos(void);
// 复位永磁电机初始位置检测。
extern void PmChkInitPosRest(void);
// 推进初始位置检测阶段。
extern void RunCaseIpmInitPos(void);
// 由辨识数据换算直轴与交轴电感。
extern void SynCalLdAndLq(Uint m_Pos);
// 计算电流调节器比例积分系数。
extern void IPMCalAcrPIDCoff(void);
// 执行永磁电机弱磁调节。
extern void PmFluxWeakDeal();
// 计算轴间耦合补偿电压。
extern void PmDecoupleDeal(void);
// 计算永磁电机弱磁直轴电流。
extern void PMClacFluxWeakId(void);
// 设置永磁电机弱磁参数。
extern void PMSetFwPara1(void);
// 设置永磁电机弱磁参数。
extern void PMSetFwPara(void);
#ifdef __cplusplus
}
#endif /* extern "C" */

#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================
