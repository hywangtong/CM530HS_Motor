// 从电机层看，ParGet 读取功能层给定，ParSend 写回反馈。
// 主循环的实际调用顺序见 MotorMain.c 的 A、D 任务。
// 本文件与 MotorInclude.h 共用 MOTOR_INCLUDE_H，若后者先被包含，下面的声明会被跳过。
/***************************************************************
文件功能:
文件版本：VERSION 1.0
最新更新：2007.09.27
************************************************************/
#ifndef MOTOR_INCLUDE_H
#define MOTOR_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif


/***********************外部函数的声明********************************/
/*********************************************************************/
// 写回实时反馈缓冲。
extern void ParSend05Ms(void);
// 解包运行命令、辨识编号和快速给定。
extern void ParGet05Ms(void);
// 写回状态字、故障位和监视数据。
extern void ParSend2Ms(void);
// 读取机型、额定值及控制参数。
extern void ParGet2Ms(void);
// 把辨识结果放入专用回传区。
extern void ParSendTune(void);

#ifdef __cplusplus
}
#endif /* extern "C" */

#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================
