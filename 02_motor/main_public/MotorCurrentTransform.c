// 三相电流先投影到静止坐标，再按 IMPhase 旋转到 M、T 轴。
// 保留高精度结果供电流环使用。
/****************************************************************
文件功能：电流、电压的坐标变换
文件版本：
最新更新：
	
****************************************************************/
#include "MotorCurrentTransform.h"
#include "MotorInclude.h"
#include "MotorEncoder.h"

//extern MT_STRUCT_Q24           gIMTQ24_obs;
//extern MT_STRUCT_Q24           gIMTQ12_obs;
/*******************************************************************
    由于采用了标么值系统，要求所有的坐标变换都必须保证幅值相等的变换，
理由：标么值系统下，基值确保恒磁场变换。
********************************************************************/
/*******************************************************************
Date Type Q24(保证幅值不变的坐标变换)(三相有效值为1的弦波，坐标变换后值为1)
	Alph= U * (1/2)^0.5 
	Beta= (1/3/2)^0.5 * (V - W)
	UVW电流是以峰值表示的，ALPH BETA和M T轴电流都是有效值概念。
********************************************************************/
// 将三相电流投影到静止正交坐标。
// @param uvw 三相坐标下的输入电流。
// @param AlphBeta 静止坐标系的两轴分量。
void inline UVWToAlphBetaAxes(UVW_STRUCT_Q24 * uvw, ALPHABETA_STRUCT * AlphBeta)
{
	AlphBeta->Alph = ((llong)uvw->U * 23170L)>>15;	

	AlphBeta->Beta = ((llong)((long)uvw->V - (long)uvw->W) * 13377L)>>15;
}

/*******************************************************************
Date Type Q12 （q轴超d轴90度）
	d= cos(theta)*alph + sin(theta)*beta;
	q= -sin(theta)*alph + cos(theta)*beta;
********************************************************************/
// 按给定电角度旋转到 M、T 轴。
// @param AlphBeta 静止坐标系的两轴分量。
// @param angle 坐标旋转使用的电角度。
// @param MT 旋转坐标系下的励磁和转矩分量。
void AlphBetaToDQ(ALPHABETA_STRUCT * AlphBeta, int angle, MT_STRUCT_Q24 * MT)
{
	// m_sin  计算中间值，按 qsin(angle) 求得。
	// m_cos  计算中间值，按 qsin(16384 - angle) 求得。
	int m_sin,m_cos;

	m_sin  = qsin(angle);
	m_cos  = qsin(16384 - angle);
	MT->M = ( ((llong)m_cos * (llong)(AlphBeta->Alph)) + 
	          ((llong)m_sin * (llong)(AlphBeta->Beta)) )>>15;
	MT->T = (-((llong)m_sin * (llong)(AlphBeta->Alph)) + 
	          ((llong)m_cos * (llong)(AlphBeta->Beta)) )>>15;
}

/*******************************************************************
Date Type Q12
	A= (d*d + q*q)^0.5
	q= atan(q/d)
********************************************************************/
// 由正交分量求幅值与相角。
// @param MT 旋转坐标系下的励磁和转矩分量。
// @param AmpTheta 幅值和相角的组合结果。
void DQToAmpTheta(MT_STRUCT * MT,AMPTHETA_STRUCT * AmpTheta)
{
	// m_Input  计算中间值，按 (((long)MT->M * (long)MT->M) + ((long)MT->T * (long)MT->T)) 求得。
	long m_Input;

	m_Input = (((long)MT->M * (long)MT->M) + ((long)MT->T * (long)MT->T));
	AmpTheta->Amp = (Uint)qsqrt(m_Input);

	AmpTheta->Theta = atan(MT->M,MT->T);
}

/*************************************************************
	电流变换程序
	16384 -> 90° 
*************************************************************/
// 更新坐标变换结果及低精度滤波副本。
void ChangeCurrent(void)
{
    //Ulong   m_Long;    
    // temp  计算中间值，按 gOutVolt.VoltPhaseApply - gIAmpTheta.Theta 求得。
    int temp;
    //gIUVWQ24.U = gCurSamp.U;
    //gIUVWQ24.V = gCurSamp.V;
    //gIUVWQ24.W = gCurSamp.W;

    // 获取三相电流瞬时值, 三相电流转换为定子两相坐标轴下的电流
	UVWToAlphBetaAxes((UVW_STRUCT_Q24*)&gIUVWQ24,(ALPHABETA_STRUCT*)&gIAlphBeta);
    // 静止坐标的 Q12 副本直接截位，旋转变换仍读取原精度的 gIAlphBeta。
    gIAlphBetaQ12.Alph = gIAlphBeta.Alph>>12;
    gIAlphBetaQ12.Beta = gIAlphBeta.Beta>>12;
	// 定子两相坐标轴下电流转换为DQ下的电流
	AlphBetaToDQ((ALPHABETA_STRUCT*)&gIAlphBeta,gPhase.IMPhase, &gIMTQ24);
    
	// M、T 轴先右移到 Q12 再滤波，结果与本轮 Q24 瞬时值存在滤波延迟。
	gIMTQ12.M = Filter2((gIMTQ24.M>>12), gIMTQ12.M);
	gIMTQ12.T = Filter2((gIMTQ24.T>>12), gIMTQ12.T);
    
    //gIAmpTheta.Theta = atan(gIMTSetQ12.M, gIMTSetQ12.T);	//计算MT轴夹角
    gIAmpTheta.Theta = atan(gIMTQ12.M, gIMTQ12.T);	//计算MT轴夹角
    temp = gOutVolt.VoltPhaseApply - gIAmpTheta.Theta;
    gIAmpTheta.PowerAngle = Filter8(temp, gIAmpTheta.PowerAngle);
}

