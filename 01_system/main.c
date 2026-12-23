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
u16 gTestView,gTestView1;
/***************************************************************
-------------------------主程序部分-----------------------------
****************************************************************/
void main(void)
{					
	Ulong m_BaseTime,m_DetaTime;
	Uint  m_LoopFlag;
   
   	InitSysCtrl();						// Step 1. Initialize System Control
   
   	InitInterrupt();					// Step 2. Initialize Interrupt service program:
   
   	InitPeripherals(); 					// Step 3. Initialize all the Device Peripherals:
   
   	InitForMotorApp();					// Step 4. User specific code
   	InitForFunctionApp();

	EnableDog();                  		// d
	SetInterruptEnable();				// Step 5. enable interrupts:
   	EINT;   							    
   	ERTM;   							    

	m_LoopFlag = 2;
	m_BaseTime = GetTime();
    
  	while(1)							// Step 6. User Application function:
   	{
		m_DetaTime = m_BaseTime - GetTime();		
		if(m_DetaTime >= C_TIME_05MS)	//判断0.5MS周期
        {            
			gTestView = m_DetaTime;
			m_LoopFlag ++;			
			m_BaseTime -= C_TIME_05MS;
 			KickDog();

            #ifdef CPU_TIME_DEBUG
            gCpuTime.Motor05MsBase = GetTime();
            #endif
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

		Main0msFunction();				//不等待循环－执行功能部分程序
		Main0msMotor();					//不等待循环－执行电机控制部分程序
   	}
} 


/***************************************************************
-----------------------中断程序部分-----------------------------
****************************************************************/
/***************************************************************
	EPWM的周期中断(两次发波不小于约63.5us, 单次发波不小于48.5us)
****************************************************************/
interrupt void ADC_Over_isr(void)
{
    EALLOW;             //28035改为EALLOW保护
    ADC_CLEAR_INT_FLAG;
    EDIS;
	EINT;
	gCpuTime.ADCIntBase = GetTime();
	//ADCOverInterrupt();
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
interrupt void EPWM1_TZ_isr(void)
{
	DisableDrive();								//首先封锁输出
	HardWareErrorDeal();					    //处理硬件故障－电机控制模块处理
                // 
   	PieCtrlRegs.PIEACK.all = PIEACK_GROUP2;	    // Acknowledge this interrupt
}

/***************************************************************
	CBC触发的TZ中断，中断中强制关闭驱动使能信号
****************************************************************/
interrupt void EPWM2_TZ_isr(void)
{               
	DisableDrive();								//首先封锁输出,周期中断中开启
    gCBCProtect.CBCIntFlag = 1;  
   	PieCtrlRegs.PIEACK.all = PIEACK_GROUP2;	    // Acknowledge this interrupt
}

/*----------------------------END---------------------------------
****************************************************************/
