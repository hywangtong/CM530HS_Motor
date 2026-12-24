// 电机层的平台选择、硬件访问和时间基准。
// 主循环用 GetTime 的计数差与 C_TIME_05MS 比较来推进时隙。
/************************************************************
 28035版本定义系统中使用的宏和常量
            
************************************************************/
#ifndef MAIN_DEFINE_28035_H
#define MAIN_DEFINE_28035_H

#ifdef __cplusplus
extern "C" {
#endif
#include "DSP2803x_Device.h"

//软件平台
#define CM630SOFT 0
#define CM610SOFT 1
#define CM530SOFT 2
#define CM580SOFT 3
#define SOFTSERIES CM610SOFT  

//------------------性能版本号显示--------//
// 定义通用软件版本信息
/************************************************************************
F7-73:性能版本号,F7-74:功能版本号
注意:版本升级号不能超过相应的位数,例如"通用软件版本升级号"不能超过8位二进制

*************************************************************************/
#define CORE_SOFTWARE_VERSION           1       // 通用软件版本

#define CORE_SOFTWARE_VERSION_TEMP      1        // 通用软件版本升级过程

// 定义非标软件版本信息
#define CORE_NON_STANDARD_VERSION       0        // 非标号
#define CORE_NON_STANDARD_VERSION_TEMP  0        // 非标的升级过程

// 定义临时版本软件信息
#define CORE_TEMP_SOFTWARE_NO           0        // 临时软件号
#define CORE_TEMP_SOFTWARE_VERSION      7        // 临时软件升级过程

#define CORE_SOFT_TYPE                  0         // 软件类型       0:通用    1:非标
#define CORE_IS_TEMP_SOFTWARE           0         // 是否为临时软件 0:非临时  1:临时
        

/************************************************************
************************************************************/

// // 定义DSP芯片和时钟
//#define    TMS320F2801		1		                            //2801芯片
//#define    TMS320F2802		2		                            //2802芯片
//#define      TMS320F2808		8		                            //2808芯片
#define      TMS320F28035   3                               //28035芯片

//#define    	 DSP_CLOCK100			100		                        //100MHz时钟
//#define      DSP_CLOCK80        80                                  // 80MHz
#define    DSP_CLOCK60			60		                     //60MHz时钟 

//SysClkOut = oscclk * PLLCCR_DIV/PLLSTS_DIV
#define    PLLCCR_DIV           12
#define    PLLSTS_DIV           2


#ifdef		 DSP_CLOCK100
	#define    	DSP_CLOCK			100		                //100MHz时钟
	#define		PWM_CLK_DIV			0
	#define     PWM_CLOCK           100                     //PWM模块时钟周期 
	#define     DBTIME_1140V         50                      //1140V死区时间
    #define     DCTIME_1140V         14                      //1140V死区补偿
#endif
#ifdef      DSP_CLOCK80
	#define    	DSP_CLOCK			80		                //80MHz时钟
	#define		PWM_CLK_DIV			0
	#define     PWM_CLOCK           80                      //PWM模块时钟周期   
#endif
#ifdef      DSP_CLOCK60
	#define    	DSP_CLOCK			60		                //60MHz时钟
	#define		PWM_CLK_DIV			0
	#define     PWM_CLOCK           60                      //PWM模块时钟周期   
    #define     DBTIME_1140V         30                     //1140V死区时间
    #define     DCTIME_1140V         8                     //1140V死区补偿
#endif

#define     PWM_CLOCK_HALF      (PWM_CLOCK/2)               //PWM时钟除以2
#define C_TIME_01MS		    (DSP_CLOCK * 1000000 / 10000)
#define C_TIME_045MS		(DSP_CLOCK * 1000000 / 2222)
#define C_TIME_05MS		    (DSP_CLOCK * 1000000 / 2000)
#define C_TIME_1MS		    (DSP_CLOCK * 1000000 / 1000)
#define C_TIME_2MS		    (DSP_CLOCK * 1000000 / 500)
#define C_TIME_4MS		    (DSP_CLOCK * 1000000 / 250)
#define C_TIME_10MS         (DSP_CLOCK * 1000000 / 100)
#define C_TIME_20MS         (DSP_CLOCK * 1000000 / 50)
#define C_TIME_50MS         (CPU_CLK * 1000000 / 20)


#define  READ_RAND_FLASH_WAITE		3		                //Flash中运行的等待时间
#define  READ_PAGE_FLASH_WAITE		3		                //
#define  READ_OTP_WAITE				8		                //OTP中读数据的等待时间


/************************************************************
与芯片相关的寄存器定义
************************************************************/

#if 0
#define ADC_GND              (AdcResult.ADCRESULT0<<4)          //28035采样结果右对齐，为了跟2808兼容，左移4位
#define	ADC_IU				 (AdcResult.ADCRESULT1<<4)
#define ADC_IW               (AdcResult.ADCRESULT2<<4)
#define	ADC_UDC				 (AdcResult.ADCRESULT3<<4)

#define	ADC_TEMP			 (AdcResult.ADCRESULT4<<4)
#define	ADC_IV               (AdcResult.ADCRESULT5<<4)          // 这个地方是由于硬件驱动板到DSP版时接口反掉了
#define ADC_AI1              (AdcResult.ADCRESULT6<<4)
#define ADC_VREFLO           (AdcResult.ADCRESULT6<<4)          //选择ADCINB5与参考地连接，矫正零飘
#define	ADC_AI2				 (AdcResult.ADCRESULT7<<4)

#define ADC_AI3              (AdcResult.ADCRESULT8<<4)
#define	ADC_UU4              (AdcResult.ADCRESULT9<<4)          //PG-SinCos/UVW共用端子
#define ADC_UU5              (AdcResult.ADCRESULT10<<4)         //PG-SinCos/UVW共用端子
#define ADC_UU6              (AdcResult.ADCRESULT11<<4)         //PG-SinCos/UVW共用端子
#define ADC_UU7              (AdcResult.ADCRESULT12<<4)         //PG-SinCos用端子
#define	PL_VOE_PROTECT		 (AdcResult.ADCRESULT13<<4)

#define UVW_PG_U                (AdcResult.ADCRESULT11<<4)         //PG-SinCos/UVW共用端子
#define UVW_PG_V                (AdcResult.ADCRESULT10<<4)         //PG-SinCos/UVW共用端子
#define UVW_PG_W                (AdcResult.ADCRESULT9 <<4)         //PG-SinCos/UVW共用端子
#else

//28035采样结果右对齐，
#define ADC_IABS         (AdcResult.ADCRESULT0<<4)         
#define	ADC_IU			 (AdcResult.ADCRESULT1<<4)
#define ADC_IV           (AdcResult.ADCRESULT2<<4)
#define	ADC_UDC			 (AdcResult.ADCRESULT3<<4)
#define	ADC_CBC_IU		 (AdcResult.ADCRESULT4<<4)
#define	ADC_CBC_IV       (AdcResult.ADCRESULT5<<4)          
#define ADC_CBC_IW       (AdcResult.ADCRESULT6<<4)
#define	ADC_IW			 (AdcResult.ADCRESULT7<<4)
#define ADC_AI1          (AdcResult.ADCRESULT8<<4)
#define	ADC_AI2          (AdcResult.ADCRESULT9<<4)          
#define ADC_AI3          (AdcResult.ADCRESULT10<<4)         
#define UVW_PG_U         (AdcResult.ADCRESULT11<<4)         
#define UVW_PG_V         (AdcResult.ADCRESULT12<<4)         
#define	UVW_PG_W		 (AdcResult.ADCRESULT13<<4)
#define ADC_KEY_LCD      (AdcResult.ADCRESULT14<<4)         
#define ADC_TEMP         (AdcResult.ADCRESULT15<<4)         

#endif
// // 与芯片相关的寄存器定义
#define PIE_VECTTABLE_ADCINT    PieVectTable.ADCINT1                    //ADC中断向量
#define ADC_CLEAR_INT_FLAG      AdcRegs.ADCINTFLGCLR.bit.ADCINT1 = 1    //清除ADC模块的中断标志
#define ADC_RESET_SEQUENCE      AdcRegs.SOCPRICTL.bit.RRPOINTER = 0x20  //reset the sequence
#define ADC_START_CONVERSION   	AdcRegs.ADCSOCFRC1.all = 0xFFFF 		//软件启动AD
#define ADC_END_CONVERSIN       AdcRegs.ADCINTFLG.bit.ADCINT1           //AD转换完成标志位

#define  ADC_VOLTAGE_08         ( 8L*65535/33)  // AD输入0.8V对应的采样值   28035AD范围是0-3.3V
#define  ADC_VOLTAGE_10         (10L*65535/33)  // AD输入1.0V对应的采样值
#define  ADC_VOLTAGE_20         (20L*65535/33)  // AD输入2.0V对应的采样值
#define  ADC_VOLTAGE_25         (25L*65535/33)  // AD输入2.5V对应的采样值

#define  CBC_VOL_COMP           512             //硬件已经完成比较，此处只是设置高低电平电压比较值
#define PL_INPUT_HIGH           GpioDataRegs.GPADAT.bit.GPIO25        //输入缺相信号电平判断

#define PHASE_LOSE_CNT          20                             // 输出缺相累计计算的电流周期数

#define DisConnectRelay()   	GpioDataRegs.GPASET.bit.GPIO11   = 1
#define ConnectRelay()    	    GpioDataRegs.GPACLEAR.bit.GPIO11 = 1    //上电缓冲继电器控制

#define EnableDrive()    	    GpioDataRegs.GPACLEAR.bit.GPIO10  = 1	//PWM输出允许控制					  
#define DisableDrive()     		GpioDataRegs.GPASET.bit.GPIO10  = 1	    
//#define GetOverUdcFlag()      	GpioDataRegs.GPADAT.bit.GPIO26 == 0       // 28035通过io口做硬件过压
#define GetOverUdcFlag()     	(gUDC.uDcOrgFilter > gInvInfo.InvOverVolADValue)

// //旋转变压器用到的宏定义
#define RT_SAMPLE_START         (GpioDataRegs.GPBCLEAR.bit.GPIO39=1)    // 旋变信号开始采样
#define RT_SAMPLE_END           (GpioDataRegs.GPBSET.bit.GPIO39=1)      // 旋变信号采样完成

//#define ROTOR_TRANS_RDVEL	    GpioDataRegs.GPADAT.bit.GPIO20
#define ROTOR_TRANS_RD			GpioDataRegs.GPADAT.bit.GPIO26
#define ROTOR_TRANS_SDI        	GpioDataRegs.GPBDAT.bit.GPIO43
#define ROTOR_TRANS_SCLK	    GpioDataRegs.GPBDAT.bit.GPIO42
#define ROTOR_TRANS_SO		    GpioDataRegs.GPADAT.bit.GPIO20

///过零点装载与过零和周期点装载
#define LOADAMODE_ZERO			EALLOW;\
								EPwm1Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;\
								EPwm2Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;\
								EPwm3Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;\
								EDIS;
#define LOADAMODE_ZERO_PRD		EALLOW;\
								EPwm1Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;\
								EPwm2Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;\
								EPwm3Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;\
								EDIS;

#ifdef __cplusplus
}
#endif /* extern "C" */
#endif  // end of definition

