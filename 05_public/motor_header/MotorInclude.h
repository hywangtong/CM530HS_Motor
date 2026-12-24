// 电机层公共声明入口。
// 共享变量的存储定义见 MotorVar.c 等实现文件，ADC 回调的安装和恢复见 MotorMain.c。
/***************************************************************
文件功能：电机控制模块程序的头文件.主要是用到的全局变量和函数的声明.
          变量声明次序与MotorVar.c文件中的定义顺序相同
文件版本：VERSION 1.0
最新更新：2007.09.27
************************************************************/
#ifndef MOTOR_INCLUDE_H
#define MOTOR_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif

//#include "SystemDefine.h"
//#include "MotorDefine.h"
#include "MotorCurrentTransform.h"
#include "SubPrgInclude.h"
#include "MotorVFInclude.h"
#include "MotorVCInclude.h"
#include "MotorSvcInclude.h"
#include "MotorInvProtectInclude.h"
#include "MotorPwmInclude.h"
#include "MotorStructDefine.h"
#include "MotorInfoCollectInclude.h"
#include "MotorParaIDinclude.h"
#include "MotorPublicCalInclude.h"
#include "MotorSpeedCheceInclude.h"
#include "MotorDataExchange.h"
#include "MotorPmsmMain.h"
#include "MotorEncoder.h"
#include "MotorPmsmParEst.h"
#include "MotorIPMSVC.h"

/************************************************************
    变量引用 BEGIN
************************************************************/
/*****************以下为基本变量声明*************************/
extern INV_STRUCT 				gInvInfo;		//变频器信息
extern CONTROL_MOTOR_TYPE_ENUM  gCtrMotorType;  //电机类型和控制模式的组合
extern MOTOR_STRUCT 			gMotorInfo;		//电机信息
extern MOTOR_EXTERN_STRUCT		gMotorExtInfo;	//电机扩展信息（实际值表示）
extern MOTOR_EXTERN_STRUCT		gMotorExtPer;	//电机扩展信息（标么值表示）
extern RUN_STATUS_STRUCT 		gMainStatus;	//主运行状态
extern BASE_COMMAND_STRUCT		gMainCmd;		//主命令
extern MAIN_COMMAND_EXTEND_UNION gExtendCmd;   //主命令字扩展
extern SUB_COMMAND_UNION         gSubCommand;	//辅命令字结构
/************************************************************/

/**********以下为和电机控制相关设定参数声明******************/
extern BASE_PAR_STRUCT			gBasePar;	//基本运行参数
extern COM_PAR_INFO_STRUCT		gComPar;	//公共参数
// gPowerTrq  输出功率和转矩估计量。
extern MOTOR_POWER_TORQUE       gPowerTrq;
//extern PMSM_FLUX_WEAK_STRUCT    gPmFluxWeak;  //弱磁控制参数
// gPMPosEst  永磁电机转子位置估计状态。
extern PM_POS_EST_STRUCT       gPMPosEst;
/**********************独立模块变量声明**********************/
// gCpuTime  各后台时隙和中断的运行耗时记录。
extern CPU_TIME_STRUCT			 gCpuTime;
extern MOTOR_DEBUG_DATA_RECEIVE_STRUCT     gTestDataReceive;//预留的用于驱动部分调试的数据
extern MOTOR_DEBUG_DATA_DISPLAY_STRUCT     gTestDataDisplay;//预留的用于显示驱动部分调试数据

/************************************************************/
/**********************以下为常量声明************************/
// gDeadBandTable  按机型选取的死区时间表。
extern Uint const gDeadBandTable[];
// gDeadCompTable  配套的死区补偿量表。
extern Uint const gDeadCompTable[];
// gInvCurrentTable220S  220S 系列的机型额定电流表。
extern Uint const gInvCurrentTable220S[];
//extern Uint const gInvCurrentTable220T[];
// gInvTypeTable380To220T  380 V 到三相 220 V 机型索引映射。
extern Uint const gInvTypeTable380To220T[];
// gInvCurrentTable380T  380T 系列的机型额定电流表。
extern Uint const gInvCurrentTable380T[];
// gInvCurrentTable690T  690T 系列的机型额定电流表。
extern Uint const gInvCurrentTable690T[];
// gInvCurrentTable1140T  1140T 系列的机型额定电流表。
extern Uint const gInvCurrentTable1140T[];
// gInvCurrentTable220T  220T 系列的机型额定电流表。
extern Uint const gInvCurrentTable220T[];
// gInvVoltageInfo220S  220S 系列电压等级的定标与保护参数。
extern Uint  const gInvVoltageInfo220S[]; 
// gInvVoltageInfo220T  220T 系列电压等级的定标与保护参数。
extern Uint  const gInvVoltageInfo220T[];
// gInvVoltageInfo380T  380T 系列电压等级的定标与保护参数。
extern Uint  const gInvVoltageInfo380T[];
// gInvVoltageInfo480T  480T 系列电压等级的定标与保护参数。
extern Uint  const gInvVoltageInfo480T[];
// gInvVoltageInfo690T  690T 系列电压等级的定标与保护参数。
extern Uint  const gInvVoltageInfo690T[]; 
// gInvVoltageInfo1140T  1140T 系列电压等级的定标与保护参数。
extern Uint  const gInvVoltageInfo1140T[];
/**********************调试用变量*************************/
// pVD1  第一调试通道地址。
extern int * pVD1;
// pVD2  第二调试通道地址。
extern int * pVD2;
// pVD3  第三调试通道地址。
extern int * pVD3;
// pVD4  第四调试通道地址。
extern int * pVD4;
// pVD5  第五调试通道地址。
extern int * pVD5;
// pVD6  第六调试通道地址。
extern int * pVD6;
// startSave  启动记录的标志。
extern int   startSave;

/**********************调试函数说明*************************/
// 记录 16 位调试数据。
extern void SaveDebugData16(Uint);
// 记录 32 位调试数据。
extern void SaveDebugData32(unsigned long);
// 重置记录位置并清理历史采样。
extern void ResetDebugBuffer(void);

/**********************以下是中断程序说明*********************/
// 调用当前采样回调并应答 PIE 第一组。
extern interrupt void ADC_Over_isr(void);
// 进入硬件跳闸处理并应答第二组。
extern interrupt void EPWM1_TZ_isr(void);
// 处理 ePWM1 计数器零点事件。
extern interrupt void EPWM1_zero_isr(void);
// 应答编码器索引中断并锁存零位信息。
extern interrupt void PG_Zero_isr(void);
// 记录逐周期限流事件供 ADC 回调处理。
extern interrupt void EPWM2_TZ_isr(void);

/*********************系统初始化函数声明*********************/
// 配置系统时钟并准备 RAM 执行区。
extern void InitSysCtrl(void);   
// 初始化中断控制器和向量映射。
extern void InitInterrupt(void);   
// 初始化控制所需的外设与引脚。
extern void InitPeripherals(void);   
// 初始化电机对象、回调和首次反馈。
extern void InitForMotorApp(void);
// 建立功能层初始状态并准备首次层间交换。
extern void InitForFunctionApp(void);   
// 开放已配置的外设中断通道。
extern void SetInterruptEnable(void);
// 启用看门狗监控。
extern void EnableDog(void);
// 关闭看门狗计时。
extern void DisableDog(void);
// 按规定顺序写入看门狗服务键。
extern void KickDog(void);
// 恢复常规 ADC 处理入口。
extern void ResetADCEndIsr(void);
// 切换共享 ADC 向量使用的回调函数。
extern  void SetADCEndIsr(void (*p_mADCIsr)());
// 配置 ADC 采样通道与触发时序。
void InitSetAdc(void);

/************************************************************
函数引用 END
************************************************************/

#ifdef __cplusplus
}
#endif /* extern "C" */

#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================

