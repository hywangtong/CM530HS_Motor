// 主循环按计时器分配后台任务，ADC 和跳闸中断独立响应。
// 跟踪一次控制更新时需同时确认当前时隙和 ADC 回调。
/****************************************************************
文件说明：基于TMS320F280X DSP的电机控制软件
          深圳市日业电气有限公司
文件版本： 
最新更新： 
作者:曾智波
时间:20140926
****************************************************************/
#include "MotorInclude.h"

extern void ADCOverInterrupt(void);
extern void PWMZeroInterrupt(void);
extern void HardWareErrorDeal(void);

extern void Main2msMotorA(void);
extern void Main2msMotorB(void);
extern void Main2msMotorC(void);
extern void Main2msMotorD(void);

extern void Main05msMotor(void);     
extern void Main0msMotor(void);

//extern void Main2msFunction(void);
//extern void Main05msFunction(void);     
extern void Main05msFunctionA(void);
extern void Main05msFunctionB(void);
extern void Main05msFunctionC(void);
extern void Main05msFunctionD(void);
extern void Main0msFunction(void);
// gTestView  main 中写入值来自 m_DetaTime。
// gTestView1  调度观察用的第二个调试量。
u16 gTestView,gTestView1;
/***************************************************************
-------------------------主程序部分-----------------------------
****************************************************************/
// 初始化两层应用后按倒计时差调度四个时隙。
#ifdef CM530_PLATFORM_PC
static Ulong m_BaseTime, m_DetaTime;
static Uint m_LoopFlag;
void pc_boot(void)
{
#else
void main(void)
{					
	// m_BaseTime  下计数定时器的时隙基准。
	// m_DetaTime  当前计数与上次时隙基准的差。
	Ulong m_BaseTime,m_DetaTime;
	// m_LoopFlag  自增后取低两位选择主循环时隙。
	Uint  m_LoopFlag;
   
#endif
   	InitSysCtrl();						// Step 1. Initialize System Control
   
   	InitInterrupt();					// Step 2. Initialize Interrupt service program:
   
   	InitPeripherals(); 					// Step 3. Initialize all the Device Peripherals:
   
   	InitForMotorApp();					// Step 4. User specific code
   	InitForFunctionApp();

	EnableDog();                  		// d
	SetInterruptEnable();				// Step 5. enable interrupts:
   	EINT;   							    
   	ERTM;   							    

	// 计数器先自增再取低两位，因此上电后首次命中时隙 3，随后按 0、1、2、3 轮转。
	m_LoopFlag = 2;
	m_BaseTime = GetTime();
    
#ifdef CM530_PLATFORM_PC
}

void pc_poll(void)
{
#else
  	while(1)							// Step 6. User Application function:
   	{
#endif
		m_DetaTime = m_BaseTime - GetTime();		
		if(m_DetaTime >= C_TIME_05MS)	//判断0.5MS周期
        {            
			gTestView = m_DetaTime;
			m_LoopFlag ++;			
			// 基准按固定步长回退，保留本次超出的计数，避免把执行延迟累积到下一个周期。
			m_BaseTime -= C_TIME_05MS;
 			KickDog();

            #ifdef CPU_TIME_DEBUG
            gCpuTime.Motor05MsBase = GetTime();
            #endif
            // 每个时隙都先执行电机快速任务，下面四个分支各自的标称周期为 2 ms。
            Main05msMotor();                        // 驱动0.5ms程序
            #ifdef CPU_TIME_DEBUG
            gCpuTime.Motor05Ms = gCpuTime.Motor05MsBase - GetTime();
            #endif          
                    
			if((m_LoopFlag & 0x03) == 0)            // prA
			{    
			    #ifdef CPU_TIME_DEBUG
				gCpuTime.MFA2msBase = GetTime();
                #endif       
                Main05msFunctionA();
                Main05msFunctionB();
                #ifdef CPU_TIME_DEBUG
				gCpuTime.MFA2ms = gCpuTime.MFA2msBase - GetTime();
                #endif						
			}
            else if((m_LoopFlag & 0x03) == 1)       // prB
            {                                
                #ifdef CPU_TIME_DEBUG
				gCpuTime.MFB2msBase = GetTime();
                #endif
                //Main05msFunctionB();
                Main05msFunctionC();
                //Main05msFunctionD();
                #ifdef CPU_TIME_DEBUG
				gCpuTime.MFB2ms = gCpuTime.MFB2msBase - GetTime();
                #endif	
            }
			else if((m_LoopFlag & 0x03) == 2)       // prC
			{    
			    #ifdef CPU_TIME_DEBUG
				gCpuTime.MFC2msBase = GetTime();
                #endif  
                // 本时隙先由功能层提交参数，再由电机层读取慢速参数和上一时隙的快速给定。
                Main05msFunctionD();
                Main2msMotorA(); 
				//Main2msMotorB(); 
                #ifdef CPU_TIME_DEBUG
				gCpuTime.MFC2ms = gCpuTime.MFC2msBase - GetTime();
                #endif	
                
				//Main2msFunction();  // 执行时间几乎为0
			}
            else if((m_LoopFlag & 0x03) == 3)       // prD
            {            
                #ifdef CPU_TIME_DEBUG
				gCpuTime.MFD2msBase = GetTime();
                #endif 
                Main2msMotorB(); 
                Main2msMotorC(); 
				Main2msMotorD(); 
                #ifdef CPU_TIME_DEBUG
				gCpuTime.MFD2ms = gCpuTime.MFD2msBase - GetTime();
                #endif	
            }

            // 计算cpu忙碌系数1
            gCpuTime.Det05msClk = __IQsat(m_DetaTime, 65535, C_TIME_05MS);
        }

		// 这两个后台入口位于定时判断之外，调用间隔取决于本轮主循环耗时。
		Main0msFunction();				//不等待循环－执行功能部分程序
		Main0msMotor();					//不等待循环－执行电机控制部分程序
#ifndef CM530_PLATFORM_PC
   	}
#endif
} 


/***************************************************************
-----------------------中断程序部分-----------------------------
****************************************************************/
/***************************************************************
	EPWM的周期中断(两次发波不小于约63.5us, 单次发波不小于48.5us)
****************************************************************/
// 调用当前采样回调并应答 PIE 第一组。
interrupt void ADC_Over_isr(void)
{
    EALLOW;             //28035改为EALLOW保护
    ADC_CLEAR_INT_FLAG;
    EDIS;
	EINT;
	gCpuTime.ADCIntBase = GetTime();
	//ADCOverInterrupt();
	// 正常控制和辨识共用中断入口，具体处理函数由 SetADCEndIsr 和 ResetADCEndIsr 切换。
	gMainCmd.pADCIsr();                         /*修改为函数指针方式执行ADC结束中断程序，默认ADCEndIsr()*/					
	gCpuTime.ADCInt = gCpuTime.ADCIntBase - GetTime();
	DINT;
    EALLOW;
    ADC_RESET_SEQUENCE;
   	PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;	// Acknowledge this interrupt
    EDIS;
}
/***************************************************************
	EPWM的过流中断，对硬件过流信号处理
****************************************************************/
// 进入硬件跳闸处理并应答第二组。
interrupt void EPWM1_TZ_isr(void)
{
	DisableDrive();								//首先封锁输出
	// EPWM1 跳闸直接进入硬件故障处理，区别于下方 EPWM2 的逐周期限流标志。
	HardWareErrorDeal();					    //处理硬件故障－电机控制模块处理
                // 
   	PieCtrlRegs.PIEACK.all = PIEACK_GROUP2;	    // Acknowledge this interrupt
}

/***************************************************************
	CBC触发的TZ中断，中断中强制关闭驱动使能信号
****************************************************************/
// 记录逐周期限流事件供 ADC 回调处理。
interrupt void EPWM2_TZ_isr(void)
{               
	DisableDrive();								//首先封锁输出,周期中断中开启
    // 此处只记录事件并应答中断组，常规 ADCEndIsr 在满足恢复条件时清标志。
    gCBCProtect.CBCIntFlag = 1;  
   	PieCtrlRegs.PIEACK.all = PIEACK_GROUP2;	    // Acknowledge this interrupt
}

/*----------------------------END---------------------------------
****************************************************************/
