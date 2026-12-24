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
extern void ParSend05Ms(void);
extern void ParGet05Ms(void);
extern void ParSend2Ms(void);
extern void ParGet2Ms(void);
extern void ParSendTune(void);

#ifdef __cplusplus
}
#endif /* extern "C" */

#endif  // end of definition

//===========================================================================
// End of file.
//===========================================================================
