// 系统启动先准备时钟和 RAM 运行代码，再配置中断向量与外设。
// 全局中断由 main 在两层初始化后打开。
/***************************************************************************
 该文件提供对所有需要使用的外设初始化操作，主要包括：
1、系统时钟初始化
2、搬移部分程序到RAM中运行
3、FLASH初始化
4、为需要使用的外设提供时钟
5、所有GPIO口应用情况初始化
6、初始化定时器
****************************************************************************
注意:

  此处只包含性能部分的初始化,功能模块的初始化在性能初始化完成后执行，调试时
  首先要判断此处的初始化结果，有没有被功能的初始化意外修改
***************************************************************************/
#include "MotorDefine.h"
#include "MotorInclude.h"


/**修改FLASH寄存器的程序需要搬移到FLASH中执行**/
#pragma CODE_SECTION(InitFlash, "ramfuncs");
// prginRAM  链接器提供的 RAM 代码复制表。
extern COPY_TABLE prginRAM;

void 	copy_prg(COPY_TABLE *tp);
void   	DisableDog(void);   
void    InitPll(Uint PLLCRDIV,Uint PLLSTSDIV);
void	InitFlash(void);
void	InitPeripheralClocks(void);

void 	InitPieCtrl(void);
void 	InitPieVectTable(void);
void    InitADCCompForCBC(void);

void 	InitSetGpio(void);
extern interrupt void SCI_RXD_isr(void);
extern interrupt void SCI_TXD_isr(void);

/************************************************************
初始化DSP系统，包括初始化时钟和配置寄存器
************************************************************/
// 配置系统时钟并准备 RAM 执行区。
void InitSysCtrl()
{   
    DisableDog();			// Disable the watchdog

    // *IMPORTANT*
    // The Device_cal function, which copies the ADC & oscillator calibration values
    // from TI reserved OTP into the appropriate trim registers, occurs automatically
    // in the Boot ROM. If the boot ROM code is bypassed during the debug process, the
    // following function MUST be called for the ADC and oscillators to function according
    // to specification. The clocks to the ADC MUST be enabled before calling this
    // function.
    // See the device data manual and/or the ADC Reference
    // Manual for more information.
        EALLOW;
        //SysCtrlRegs.PCLKCR0.bit.ADCENCLK = 1; // Enable ADC peripheral clock
        //(*Device_cal)();
        //SysCtrlRegs.PCLKCR0.bit.ADCENCLK = 0; // Return ADC clock to original state
        EDIS;

    // Select Internal Oscillator 1 as Clock Source (default), and turn off all unused clocks to
    // conserve power.
    // Initialize the PLL control: PLLCR and CLKINDIV
    // DSP28_PLLCR and DSP28_CLKINDIV are defined in DSP2803x_Examples.h
    InitPll(PLLCCR_DIV,PLLSTS_DIV);	//setting the sysclkout   
    // InitFlash 位于 ramfuncs，先按链接器提供的复制表搬运，再调用该函数。
    copy_prg(&prginRAM);		// Move the program from FLASH to RAM
    InitFlash();				// Initializes the Flash Control registers

    InitPeripheralClocks();	// Initialize the peripheral clocks
}

/************************************************************
初始化中断服务程序
************************************************************/
// 初始化中断控制器和向量映射。
void InitInterrupt()
{
   DINT;							//Clear all interrupts and initialize PIE vector table:
   InitPieCtrl();  					//Disable PIE
   IER = 0x0000;
   IFR = 0x0000;

   InitPieVectTable();				//Enable PIE

   EALLOW;  						//设置用户服务程序
   //PieVectTable.TINT0 		= &cpu_timer0_isr;		//定时中断	
   // ADC 向量固定指向分发入口，运行时切换的是 gMainCmd.pADCIsr。
   PieVectTable.ADCINT1     = &ADC_Over_isr;		//ADC结束中断
   PieVectTable.EPWM1_TZINT = &EPWM1_TZ_isr;		//过流中断
   //PieVectTable.EPWM1_INT 	= &EPWM1_zero_isr;		//下溢中断   
   PieVectTable.SCIRXINTA 	= &SCI_RXD_isr; 		//通讯接收中断
   PieVectTable.SCITXINTA 	= &SCI_TXD_isr; 		//通讯发送中断
  // PieVectTable.EPWM2_TZINT = &EPWM2_TZ_isr;        //CBC中断
   EDIS;    	
}

/************************************************************
开启已经使用的中断
************************************************************/
// 开放已配置的外设中断通道。
void SetInterruptEnable()
{
   IER |= (M_INT1 | M_INT2 | M_INT3 | M_INT5 | M_INT9);	//  Enable interrupts:
   PieCtrlRegs.PIEIER1.bit.INTx1 = 1;           //  ADC1INT
   PieCtrlRegs.PIEIER2.bit.INTx1 = 1;           // 	EPWM1_TZ
   PieCtrlRegs.PIEIER3.bit.INTx1 = 1;           // 	EPWM1_INT
   PieCtrlRegs.PIEIER9.bit.INTx1 = 1;			//  SCIRX_Int
   PieCtrlRegs.PIEIER9.bit.INTx2 = 1;			//  SCITX_Int
}

/************************************************************
初始化DSP的所有外设，为电机控制和接口做准备
************************************************************/
// 初始化控制所需的外设与引脚。
void InitPeripherals(void)
{
   	InitSetGpio();  
   	InitSetPWM();
   	InitSetAdc();
	InitADCCompForCBC();
	//InitSetQEP();			                //初始化QEP(默认是ABZ编码器，所以在此初始化)

   	InitCpuTimers();
   	//ConfigCpuTimer(&CpuTimer0, DSP_CLOCK, 1000000L);//100MHz CPU, 1 millisecond Period
   	//StartCpuTimer0();					 //暂时没用的定时器中断
   	StartCpuTimer1();				     //作为主程序的时间基准
}

//---------------------------------------------------------------------------
// Move program from FLASH to RAM size < 65535 words
//---------------------------------------------------------------------------
// 按链接复制表将程序段从加载区搬到运行区。
// @param tp 链接器生成的程序段复制表。
void copy_prg(COPY_TABLE *tp)
{
	// size  计算中间值，按 (Uint)crp->size - 1 求得。
	Uint size;
	// crp  计算中间值，按 &tp->recs[0] 求得。
	COPY_RECORD *crp = &tp->recs[0];

	size = (Uint)crp->size - 1;

	// 每条记录分别给出加载地址和运行地址，搬运范围取自当前记录。
	MovePrgFrFlashToRam(crp->src_addr, crp->dst_addr, size);
}

//---------------------------------------------------------------------------
// This function initializes the Flash Control registers
//                   CAUTION 
// This function MUST be executed out of RAM. Executing it
// out of OTP/Flash will yield unpredictable results
//---------------------------------------------------------------------------
// 从 RAM 配置 Flash 访问时序。
void InitFlash(void)
{
   EALLOW;
   //Enable Flash Pipeline mode to improve performance of code executed from Flash.
   //FlashRegs.FOPT.bit.ENPIPE = 1;
   FlashRegs.FOPT.all = 0x01;
   //Set the Random Waitstate for the Flash
   FlashRegs.FBANKWAIT.bit.RANDWAIT = READ_RAND_FLASH_WAITE;
   //Set the Paged Waitstate for the Flash
   FlashRegs.FBANKWAIT.bit.PAGEWAIT = READ_PAGE_FLASH_WAITE;
   //Set the Waitstate for the OTP
   FlashRegs.FOTPWAIT.bit.OTPWAIT = READ_OTP_WAITE;
   
   //Set number of cycles to transition from sleep to standby
   //FlashRegs.FSTDBYWAIT.bit.STDBYWAIT = 0x01FF;       
   //Set number of cycles to transition from standby to active
   //FlashRegs.FACTIVEWAIT.bit.ACTIVEWAIT = 0x01FF;   
   EDIS;
   asm(" RPT #7 || NOP");	
}	

//---------------------------------------------------------------------------
// This function resets the watchdog timer.
//---------------------------------------------------------------------------
// 按规定顺序写入看门狗服务键。
void KickDog(void)
{
    EALLOW;
    SysCtrlRegs.WDKEY = 0x0055;
    SysCtrlRegs.WDKEY = 0x00AA;
    EDIS;
}

//---------------------------------------------------------------------------
// This function disables the watchdog timer.
//---------------------------------------------------------------------------
// 关闭看门狗计时。
void DisableDog(void)
{
    EALLOW;
    SysCtrlRegs.WDCR= 0x0068;
    EDIS;
}

//---------------------------------------------------------------------------
// This function Enables the watchdog timer.
//---------------------------------------------------------------------------
// 启用看门狗监控。
void EnableDog(void)
{
    EALLOW;
    SysCtrlRegs.WDCR= 0x002A;
    EDIS;
}

/*---------------------------------------------------------------------------
// This function initializes the PLLCR register.

   系统时钟频率配置:
   系统时钟频率 = oscclk * SysCtrlRegs.PLLCR.bit.DIV/SysCtrlRegs.PLLSTS.bit.DIVSEL
   				= 10Mhz * 6
//---------------------------------------------------------------------------*/
// 设置锁相环和系统分频。
// @param PLLCRDIV 锁相环倍频配置。
// @param PLLSTSDIV 系统时钟分频配置。
void InitPll(Uint PLLCRDIV,Uint PLLSTSDIV)
{
    // select Osc source: external crystal-ocs, and turn off other osc-source
    EALLOW;
    SysCtrlRegs.CLKCTL.bit.XTALOSCOFF = 0;     // Turn on XTALOSC
    SysCtrlRegs.CLKCTL.bit.XCLKINOFF = 1;      // Turn off XCLKIN
    SysCtrlRegs.CLKCTL.bit.OSCCLKSRC2SEL = 0;  // Switch to external clock
    SysCtrlRegs.CLKCTL.bit.OSCCLKSRCSEL = 1;   // Switch from INTOSC1 to INTOSC2/ext clk
    SysCtrlRegs.CLKCTL.bit.WDCLKSRCSEL = 1;    // Switch Watchdog Clk Src to external clock
    SysCtrlRegs.CLKCTL.bit.INTOSC2OFF = 1;     // Turn off INTOSC2
    SysCtrlRegs.CLKCTL.bit.INTOSC1OFF = 1;     // Turn off INTOSC1
    EDIS;

    // configure the PLL
    if (SysCtrlRegs.PLLSTS.bit.MCLKSTS != 1)	// Make sure the PLL is not running in limp mode
    {
        // DIVSEL MUST be 0 before PLLCR can be changed from
        // 0x0000. It is set to 0 by an external reset XRSn
        // This puts us in 1/4
        if (SysCtrlRegs.PLLSTS.bit.DIVSEL != 0)
        {
            EALLOW;
            SysCtrlRegs.PLLSTS.bit.DIVSEL = 0;
            EDIS;
        }

        EALLOW;
        // Before setting PLLCR turn off missing clock detect logic
        SysCtrlRegs.PLLSTS.bit.MCLKOFF = 1;
        SysCtrlRegs.PLLCR.bit.DIV = PLLCRDIV;
        EDIS;

        // Optional: Wait for PLL to lock.
        // During this time the CPU will switch to OSCCLK/2 until
        // the PLL is stable.  Once the PLL is stable the CPU will
        // switch to the new PLL value.
        //
        // This time-to-lock is monitored by a PLL lock counter.
        //
        // Code is not required to sit and wait for the PLL to lock.
        // However, if the code does anything that is timing critical,
        // and requires the correct clock be locked, then it is best to
        // wait until this switching has completed.

        // Wait for the PLL lock bit to be set.

        // The watchdog should be disabled before this loop, or fed within
        // the loop via ServiceDog().

        // Uncomment to disable the watchdog
        DisableDog();

        while(SysCtrlRegs.PLLSTS.bit.PLLLOCKS != 1)
        {
          // Uncomment to service the watchdog
          // ServiceDog();
        }

        EALLOW;
        SysCtrlRegs.PLLSTS.bit.MCLKOFF = 0;     // turn off missing clock detect
        EDIS;

        EALLOW;
        SysCtrlRegs.PLLSTS.bit.DIVSEL = PLLSTSDIV;      // configure PLLSTS.DIVSEL = 2  (default)
        EDIS;
    }
}
//--------------------------------------------------------------------------
// This function initializes the clocks to the peripheral modules.
//---------------------------------------------------------------------------
// 选择需要时钟的外设模块。
void InitPeripheralClocks(void)
{
   EALLOW;

   //SysCtrlRegs.HISPCP.all = 0x0001;	//50MHz for ADC / 30MHz
   SysCtrlRegs.LOSPCP.all = 0x0002;		//Low speed clock = SYSCLKOUT/4

   //SysCtrlRegs.XCLK.bit.XCLKOUTDIV = 2;	//Set ClockOut Pin = SYSCLKOUT
   SysCtrlRegs.XCLK.all = 0x02;

   SysCtrlRegs.PCLKCR0.all = 0x071C;
   //SysCtrlRegs.PCLKCR0.bit.ADCENCLK = 1;    // ADC
   //SysCtrlRegs.PCLKCR0.bit.I2CAENCLK = 1;   // I2C
   //SysCtrlRegs.PCLKCR0.bit.SPIAENCLK = 1;     // SPI-A
   //SysCtrlRegs.PCLKCR0.bit.SPIBENCLK = 1;     // SPI-B
   
   //SysCtrlRegs.PCLKCR0.bit.SPICENCLK = 0;     // SPI-C
   //SysCtrlRegs.PCLKCR0.bit.SPIDENCLK = 0;     // SPI-D
   //SysCtrlRegs.PCLKCR0.bit.SCIAENCLK = 1;     // SCI-A
   //SysCtrlRegs.PCLKCR0.bit.SCIBENCLK = 0;     // SCI-B

   //SysCtrlRegs.PCLKCR0.bit.ECANAENCLK = 0;    // eCAN-A
   //SysCtrlRegs.PCLKCR0.bit.ECANBENCLK = 0;    // eCAN-B   
   //SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;   // Enable TBCLK within the ePWM


   SysCtrlRegs.PCLKCR1.all = 0x4307;

   //SysCtrlRegs.PCLKCR1.bit.ECAP1ENCLK = 1;  // eCAP1
   //SysCtrlRegs.PCLKCR1.bit.ECAP2ENCLK = 1;  // eCAP2
   //SysCtrlRegs.PCLKCR1.bit.ECAP3ENCLK = 0;  // eCAP3
   //SysCtrlRegs.PCLKCR1.bit.ECAP4ENCLK = 0;  // eCAP4
   
   //SysCtrlRegs.PCLKCR1.bit.EPWM1ENCLK = 1;  // ePWM1
   //SysCtrlRegs.PCLKCR1.bit.EPWM2ENCLK = 1;  // ePWM2
   //SysCtrlRegs.PCLKCR1.bit.EPWM3ENCLK = 1;  // ePWM3
   //SysCtrlRegs.PCLKCR1.bit.EPWM4ENCLK = 0;  // ePWM4
   
   //SysCtrlRegs.PCLKCR1.bit.EPWM5ENCLK = 0;  // ePWM5
   //SysCtrlRegs.PCLKCR1.bit.EPWM6ENCLK = 0;  // ePWM6
   //SysCtrlRegs.PCLKCR1.bit.EQEP1ENCLK = 1;  // eQEP1
   //SysCtrlRegs.PCLKCR1.bit.EQEP2ENCLK = 0;  // eQEP2

   SysCtrlRegs.PCLKCR3.all |= 0x0007;
   //SysCtrlRegs.PCLKCR3.bit.COMP1ENCLK = 1;
   //SysCtrlRegs.PCLKCR3.bit.COMP2ENCLK = 1;
   //SysCtrlRegs.PCLKCR3.bit.COMP3ENCLK = 1;

   EDIS;
}

//--------------------------------------------------------------------------
// 
//---------------------------------------------------------------------------
// 复位 PIE 使能和挂起状态。
void InitPieCtrl(void)
{
	// m_Point1  计算中间值，按 (Uint *)&PieCtrlRegs.PIEIER1.all 求得。
	// m_Point2  计算中间值，按 (Uint *)&PieCtrlRegs.PIEIFR1.all 求得。
	Uint * m_Point1,* m_Point2;
	// m_Index  循环索引。
	Uint   m_Index;

    DINT;    
    
    PieCtrlRegs.PIECTRL.bit.ENPIE = 0;	// Disable the PIE
	// Clear all PIEIER registers:
	m_Point1 = (Uint *)&PieCtrlRegs.PIEIER1.all;
	m_Point2 = (Uint *)&PieCtrlRegs.PIEIFR1.all;
	for(m_Index = 0;m_Index<12;m_Index++)
	{
		*(m_Point1++) = 0;
		*(m_Point2++) = 0;
	}
}	

/************************************************************
所有误操作的中断处理
************************************************************/
// gErrorIntCnt  故障中断累计次数。
int gErrorIntCnt;
// 接收未分配向量的中断。
interrupt void rsvd_ISR(void)      
{
	gErrorIntCnt++;				//监控是否有错误进入中断的情况
}

//--------------------------------------------------------------------------
//初始化的时候首先把所有的中断服务程序 都初始化为默认服务程序
//---------------------------------------------------------------------------
// 填充 PIE 向量表的初始入口。
void InitPieVectTable(void)
{
	// i  循环索引。
	int16	i;
	// pPieTable  计算中间值，按 (void *) &PieVectTable 求得。
	PINT *pPieTable = (void *) &PieVectTable;
		
	EALLOW;	
	for(i=0; i < 128; i++)
	{
		*pPieTable++ = rsvd_ISR;	
	}
	EDIS;

	// Enable the PIE Vector Table
	PieCtrlRegs.PIECTRL.bit.ENPIE = 1;	
			
}

/*---------------------------------------------------------------------------			
文件功能: GPIO端口功能配置,包括复用(Mux)、方向(Dir)、数据(DAT)、置位(SET)
		  清除(Clear)、上拉(Pud)、采样周期(QUAL)、切换(Toggle)
文件版本： 
作者:

最新更新：20141012 

输入变量：无 
输出变量：无
使用外部全局变量：
              
修改外部全局变量：

注:功能相关引脚由功能初始化配置方向完成

---------------------------------------------------------------------------*/
// 设置引脚复用、方向及初始状态。
void InitSetGpio(void)
{
   EALLOW;
   
   // 1、GPIO口上拉选择，功能使用端口同样进行上拉
   GpioCtrlRegs.GPAPUD.all = 0x00000000;
   GpioCtrlRegs.GPBPUD.all = 0x00000000;

   // 2、GPIO口采样窗口即采样周期设置
   GpioCtrlRegs.GPAQSEL1.all = 0x00000000;
   GpioCtrlRegs.GPAQSEL2.all = 0x00000000;

   GpioCtrlRegs.GPBQSEL1.all = 0x0000000FL; 
   //GpioCtrlRegs.GPBQSEL1.bit.GPIO32 = 3;  	// Asynch input GPIO32 (SDAA)
   //GpioCtrlRegs.GPBQSEL1.bit.GPIO33 = 3;  	// Asynch input GPIO33 (SCLA)

   //3、GPIO口功能设置
    GpioCtrlRegs.GPAMUX1.all = 0x7F050555L;
    //GpioCtrlRegs.GPAMUX1.bit.GPIO0    = 1;  // GPIO0 = PWM1A
    //GpioCtrlRegs.GPAMUX1.bit.GPIO1    = 1;  // GPIO1 = PWM1B
    
    //GpioCtrlRegs.GPAMUX1.bit.GPIO2    = 1;  // GPIO2 = PWM2A
    //GpioCtrlRegs.GPAMUX1.bit.GPIO3    = 1;  // GPIO3 = PWM2B
    
    //GpioCtrlRegs.GPAMUX1.bit.GPIO4    = 1;  // GPIO4 = PWM3A
    //GpioCtrlRegs.GPAMUX1.bit.GPIO5    = 1;  // GPIO5 = PWM3B 
    
	//GpioCtrlRegs.GPAMUX1.bit.GPIO6	= 0;  // PWM4A,Brake
    //GpioCtrlRegs.GPAMUX1.bit.GPIO7    = 0;  // R/LB-DSP使能
    
    //GpioCtrlRegs.GPAMUX1.bit.GPIO8    = 1;  // AO1-PWM输出
	//GpioCtrlRegs.GPAMUX1.bit.GPIO9	= 1;  // A02-PWM输出
	
    //GpioCtrlRegs.GPAMUX1.bit.GPIO10   = 0;  // PWM使能DRIVE
    //GpioCtrlRegs.GPAMUX1.bit.GPIO11   = 0;  // 母线软启动信号RELAY 
    
    //GpioCtrlRegs.GPAMUX1.bit.GPIO12   = 3;  // SPISIMOB /DIDO
    //GpioCtrlRegs.GPAMUX1.bit.GPIO13   = 3;  // SPISOMIB
    
    //GpioCtrlRegs.GPAMUX1.bit.GPIO14   = 3;  // SPICLKB
    //GpioCtrlRegs.GPAMUX1.bit.GPIO15   = 1;  // 硬件故障FAULT,TZ1
 #if(SOFTSERIES == CM510SOFT)   
    GpioCtrlRegs.GPAMUX2.all = 0x05000015L;
  //GpioCtrlRegs.GPAMUX2.bit.GPIO20	 = 0;  // DI1,GPIO,input
  //GpioCtrlRegs.GPAMUX2.bit.GPIO21	 = 0;  // DI2,GPIO,input
  //GpioCtrlRegs.GPAMUX2.bit.GPIO23	 = 0;  // DI3,GPIO,input
  //GpioCtrlRegs.GPAMUX2.bit.GPIO25	 = 0;  // DI4,GPIO,input
  //GpioCtrlRegs.GPAMUX2.bit.GPIO24  = 0;  // T ,GPIO,out
 #else
    GpioCtrlRegs.GPAMUX2.all = 0x05014515L;
 #endif
    //GpioCtrlRegs.GPAMUX2.bit.GPIO16   = 1;  // SPI_SIMO/Key
    //GpioCtrlRegs.GPAMUX2.bit.GPIO17   = 1;  // SPI_SOMI
    
    //GpioCtrlRegs.GPAMUX2.bit.GPIO18   = 1;  // SPI_CLK
	//GpioCtrlRegs.GPAMUX2.bit.GPIO19	  = 0;  // GPIOSPI_ST/L

    //GpioCtrlRegs.GPAMUX2.bit.GPIO20   = 1;  // 编码器AX-
    //GpioCtrlRegs.GPAMUX2.bit.GPIO21   = 1;  // 编码器BX
    
	//GpioCtrlRegs.GPAMUX2.bit.GPIO22	  = 0;  // FAN
    //GpioCtrlRegs.GPAMUX2.bit.GPIO23   = 1;  // 编码器ZX
    
    //GpioCtrlRegs.GPAMUX2.bit.GPIO24   = 1;  // 高速HDI 
    //GpioCtrlRegs.GPAMUX2.bit.GPIO25   = 0;  // 输入缺相PL
    
    //GpioCtrlRegs.GPAMUX2.bit.GPIO26   = 0;  // 过压HOU
    //GpioCtrlRegs.GPAMUX2.bit.GPIO27   = 0;  // 485转换芯片SCIRTS发送接收选择
    
	//GpioCtrlRegs.GPAMUX2.bit.GPIO28	  = 1;  // SCIRXD
    //GpioCtrlRegs.GPAMUX2.bit.GPIO29   = 1;  // SCITXD
    
    //GpioCtrlRegs.GPAMUX2.bit.GPIO30   = 0;  // GPIO30-CAN保留 
    //GpioCtrlRegs.GPAMUX2.bit.GPIO31   = 0;  // GPIO31-CAN保留
  #if(SOFTSERIES == CM510SOFT)   
    GpioCtrlRegs.GPBMUX1.all = 0x0000005;
  	//GpioCtrlRegs.GPBMUX1.bit.GPIO40   = 0;//DO1,out
  #else
    GpioCtrlRegs.GPBMUX1.all = 0x0010005;
  #endif
	//GpioCtrlRegs.GPBMUX1.bit.GPIO32   = 1;//GPIO32-EEPROM_DATA
	//GpioCtrlRegs.GPBMUX1.bit.GPIO33   = 1;//GPIO33-EEPROM_CLK
	
	//GpioCtrlRegs.GPBMUX1.bit.GPIO34   = 0;//SCI BOOT-GPIO34
	//GpioCtrlRegs.GPBMUX1.bit.GPIO35   = 0;//TDI-GPIO35
	
	//GpioCtrlRegs.GPBMUX1.bit.GPIO36   = 0;//TMS-GPIO36
	//GpioCtrlRegs.GPBMUX1.bit.GPIO37   = 0;//TDO-GPIO37
	
	//GpioCtrlRegs.GPBMUX1.bit.GPIO38   = 0;//TCK-GPIO38
	//GpioCtrlRegs.GPBMUX1.bit.GPIO39   = 0;//保留-GPIO39
	
	//GpioCtrlRegs.GPBMUX1.bit.GPIO40   = 1;//高速脉冲FM-GPIO40,硬件暂时没使用
	//GpioCtrlRegs.GPBMUX1.bit.GPIO41   = 0;//IPM-HOC-GPIO41
	
	//GpioCtrlRegs.GPBMUX1.bit.GPIO42   = 0;//保留-GPIO42
	//GpioCtrlRegs.GPBMUX1.bit.GPIO43   = 0;//保留-GPIO43
	
	//GpioCtrlRegs.GPBMUX1.bit.GPIO44   = 0;//IO_595使能-GPIO44

   //4、初始化GPIO正常时需要的状态值
#if(SOFTSERIES == CM510SOFT)
	GpioDataRegs.GPADAT.all = 0x03F00C40L;
//GpioDataRegs.GPADAT.bit.GPIO20  = 1;	// DI1,GPIO,input
//GpioDataRegs.GPADAT.bit.GPIO21  = 1;	// DI2,GPIO,input
//GpioDataRegs.GPADAT.bit.GPIO23  = 1;	// DI3,GPIO,input
//GpioDataRegs.GPADAT.bit.GPIO25  = 1;	// DI4,GPIO,input
//GpioDataRegs.GPADAT.bit.GPIO24  = 1;	  // T ,GPIO,out

#else
	GpioDataRegs.GPADAT.all = 0x00400C40L;
#endif
	//GpioDataRegs.GPADAT.bit.GPIO6  = 1;  制动管驱动信号
	//GpioDataRegs.GPADAT.bit.GPIO10 = 1;  Drive驱动信号       
	//GpioDataRegs.GPADAT.bit.GPIO11 = 1;  母线继电器Relay
	//GpioDataRegs.GPADAT.bit.GPIO22 = 1;  风扇控制
#if(SOFTSERIES == CM510SOFT)
	GpioDataRegs.GPBDAT.all = 0x00001000L;
	//GpioDataRegs.GPADAT.bit.GPIO40 = 1; //DO1,out,高有效
#else
	GpioDataRegs.GPBDAT.all = 0x00001000L;
#endif
	//GpioDataRegs.GPADAT.bit.GPIO44 = 1;  初始化不使能SPI_DIDO使能信号，防止上电瞬间误动作低有效，初始化时关闭

	//5、GPIO口方向选择1：复位为输入
#if(SOFTSERIES == CM510SOFT)
	GpioCtrlRegs.GPADIR.all = 0x09480CC0L;
	//GpioDataRegs.GPADIR.bit.GPIO20  = 0;	// DI1,GPIO,input
	//GpioDataRegs.GPADIR.bit.GPIO21  = 0;	// DI2,GPIO,input
	//GpioDataRegs.GPADIR.bit.GPIO23  = 0;	// DI3,GPIO,input
	//GpioDataRegs.GPADIR.bit.GPIO25  = 0;	// DI4,GPIO,input
	//GpioDataRegs.GPADIR.bit.GPIO24  = 1;	  // T ,GPIO,out
#else
	GpioCtrlRegs.GPADIR.all = 0x08480CC0L;
#endif
	//GpioDataRegs.GPADIR.bit.GPIO6  = 1;  制动管驱动信号 
	//GpioDataRegs.GPADIR.bit.GPIO7  = 1;  SPIBSHL 
	//GpioDataRegs.GPADIR.bit.GPIO10 = 1;  Drive驱动信号       
	//GpioDataRegs.GPADIR.bit.GPIO11 = 1;  母线继电器Relay
	//GpioDataRegs.GPADIR.bit.GPIO19 = 1;  SPIASHL
	//GpioDataRegs.GPADIR.bit.GPIO22 = 1;  风扇控制
    //GpioDataRegs.GPADIR.bit.GPIO27 = 1;  485转换芯片接收发送选择
  #if(SOFTSERIES == CM510SOFT)  
	GpioCtrlRegs.GPBDIR.all = 0x1100;
  	//GpioDataRegs.GPADIR.bit.GPIO40  = 1;	  // T ,GPIO,out
  #else
  	GpioCtrlRegs.GPBDIR.all = 0x1000;
  #endif
	//GpioDataRegs.GPADIR.bit.GPIO44 = 1;  IO_595使能

	//6、逐波限流AI输入配置，
    GpioCtrlRegs.AIOMUX1.bit.AIO2 = 2;	 // AIO2 CMP1A 
    GpioCtrlRegs.AIOMUX1.bit.AIO4 = 2;	 // AIO4 CMP2A
    GpioCtrlRegs.AIOMUX1.bit.AIO6 = 2;	 // AIO6 CMP3A

    EDIS;
}	

/************************************************************
函数输入:无
函数输出:无
调用位置:主循环之前
调用条件:无
函数功能:初始化DSP的AD采样模块
************************************************************/
// 配置 ADC 采样通道与触发时序。
void InitSetAdc(void)
{
    // waite  循环索引。
    int waite;
    
    EALLOW;
    AdcRegs.ADCCTL1.bit.ADCBGPWD  = 1;      // Power ADC BG
    AdcRegs.ADCCTL1.bit.ADCREFPWD = 1;      // Power reference
    AdcRegs.ADCCTL1.bit.ADCPWDN   = 1;      // Power ADC
    AdcRegs.ADCCTL1.bit.ADCENABLE = 1;      // Enable ADC
    AdcRegs.ADCCTL1.bit.ADCREFSEL = 0;      // Select interal BG
	EDIS;
    
    for(waite = 0;waite<5000;waite++)
	{
		NOP;								//增加控指令，防止被编译器优化
	}  //延时1ms
    
	//以下开始设置ADC的控制寄存器、转换通道选择寄存器等
    EALLOW;    
	AdcRegs.ADCOFFTRIM.all = 0;
    AdcRegs.INTSEL1N2.all = 0x0025;         //通道5转换完成产生中断ADCINT1
    AdcRegs.ADCSAMPLEMODE.all = 0;          //采样模式为0: 顺序采样(非同时采样)
	AdcRegs.ADCCTL1.bit.INTPULSEPOS	= 1;	//ADCINT1 trips after AdcResults latch

    //ADCSOC0xTL对应位功能说明
    //15-11bit:Trigger Source Select;10bit:reserved
    //9-6:select the channel to be converted when socx is received by ADC
    //5-0:Socx acquisition prescal
    AdcRegs.ADCSOC0CTL.all  = 0x2A48;    //ADCINB1-Iabs,ePWM1 ADCSOCA触发，采样间隔8+1个周期
    AdcRegs.ADCSOC1CTL.all  = 0x2BC8;    //ADCINA7-IU
    AdcRegs.ADCSOC2CTL.all  = 0x29C8;    //ADCINB7-IV
    AdcRegs.ADCSOC3CTL.all  = 0x28C8;    //ADCINA3-UDC
    AdcRegs.ADCSOC4CTL.all  = 0x2888;    //ADCINA2-CBC_Iu
    AdcRegs.ADCSOC5CTL.all  = 0x2908;    //ADCINA4-CBC_IV
    AdcRegs.ADCSOC6CTL.all  = 0x2988;    //ADCINA6-CBC_IW
    AdcRegs.ADCSOC7CTL.all  = 0x2B88;    //ADCINB6-IW
    AdcRegs.ADCSOC8CTL.all  = 0x2948;    //ADCINA5-AI1
    AdcRegs.ADCSOC9CTL.all  = 0x2B48;    //ADCINB5-AI2   
    AdcRegs.ADCSOC10CTL.all = 0x2848;    //ADCINA1-AI3   
    AdcRegs.ADCSOC11CTL.all = 0x2808;    //ADCINA0-UVW_u   
    AdcRegs.ADCSOC12CTL.all = 0x2A08;    //ADCINB0-UVW_V 
    AdcRegs.ADCSOC13CTL.all = 0x2AC8;    //ADCINB3-UVW_W  
    AdcRegs.ADCSOC14CTL.all = 0x2A88;    //ADCINB2-Key_LCD 
    AdcRegs.ADCSOC15CTL.all = 0x2B08;    //ADCINB4-Temp

    EDIS;    
}	

// 配置逐周期限流使用的比较器。
void InitADCCompForCBC()
{
	//-------------------------------------------------------------------
	//COM1A > COM1B ---> output = 1  ---> 反相 ---> 低电平时过流
	EALLOW;

	Comp1Regs.COMPCTL.bit.COMPSOURCE = 0;		  // 内部DAC参
	Comp1Regs.DACVAL.bit.DACVAL 	 = CBC_VOL_COMP;   
	Comp1Regs.COMPCTL.bit.COMPDACEN  = 1;		  // 比较器使能上电 
 
    //Comp1Regs.COMPCTL.bit.CMPINV	   = 1; 		反相 
  
	//COM2A > COM2B ---> output = 1 ---> 反相 ---> 低电平时过流
	Comp2Regs.COMPCTL.bit.COMPSOURCE = 0;		  //内部DAC参考		
	Comp2Regs.DACVAL.bit.DACVAL 	 = CBC_VOL_COMP;   
	Comp2Regs.COMPCTL.bit.COMPDACEN  = 1;		  //比较器使能上电 	

	//COM3A > COM3B ---> output = 1 ---> 反相 ---> 低电平时过流
	Comp3Regs.COMPCTL.bit.COMPSOURCE = 0;		  // 内部DAC参考		
	Comp3Regs.DACVAL.bit.DACVAL 	 = CBC_VOL_COMP;   
	Comp3Regs.COMPCTL.bit.COMPDACEN  = 1;		  //比较器使能上电 	

	EDIS;	
}


//===========================================================================
// End of file.
//===========================================================================
