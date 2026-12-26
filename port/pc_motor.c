/* Host event clock. The original main.c owns initialization and task dispatch. */
#include "cm530.h"
#include "MotorInclude.h"

volatile uint16_t IER, IFR;
extern uint16_t gInvCurG;
void pc_boot(void);
void pc_poll(void);
int pc_storage(const char *image);
void pc_func_state(Cm530State *s);

static Cm530State trace;
static uint64_t now, next_adc, next_slot;
static int initialized, booting, up, stopped;

void pc_no_response(void)
{
    stopped = CM530_NO_CURRENT_RESPONSE;
}
static uint16_t di = 0xfff;
static uint32_t timer_start;
static uint8_t tx[256], head, tail;

_Static_assert(sizeof(Uint) == 2 && sizeof(Ulong) == 4, "C28x word sizes");
_Static_assert(__builtin_offsetof(struct ADC_RESULT_REGS, rsvd) == 32, "ADC result layout");
_Static_assert(C_TIME_05MS == 30000, "60 MHz clock");

uint32_t pc_timer_read(void)
{
    /* EEPROM and panel polling need a progressing clock before interrupts start. */
    if (booting)
        CpuTimer1Regs.TIM.all -= 600;
    return CpuTimer1Regs.TIM.all;
}

void pc_task(unsigned id)
{
    trace.task[id]++;
    trace.phase = (id < 2) ? 0 : (id == 2) ? 1 : (id < 5) ? 2 : 3;
}

void cm530_set_di(uint16_t levels)
{
    /* CM610 DI5 is GPIO24. DI6/7 follow DI4 on the SPI shift register. */
    GpioDataRegs.GPADAT.bit.GPIO24 = (levels >> 4) & 1;
    di = (levels & 15) | ((levels >> 1) & 0x30);
}

uint16_t pc_spib_read(void)
{
    unsigned count = SpibRegs.SPIFFRX.bit.RXFFST;
    if (!count)
        return 0;
    SpibRegs.SPIFFRX.bit.RXFFST = count - 1;
    return (di >> (count == 2 ? 0 : 6)) & 63;
}

void pc_sci_write(uint16_t value)
{
    SciaRegs.SCITXBUF = value;
    if ((uint8_t)(head + 1) != tail)
        tx[head++] = value;
}

void cm530_rx(uint8_t byte)
{
    if (!initialized)
        return;
    SciaRegs.SCIRXBUF.all = byte;
    PieVectTable.SCIRXINTA();
}

int cm530_tx(void)
{
    if (head == tail)
        return -1;
    int value = tx[tail++];
    PieVectTable.SCITXINTA();
    return value;
}

void cm530_set_encoder(uint32_t count, uint16_t timer, uint16_t period)
{
    EQep1Regs.QPOSCNT = count;
    EQep1Regs.QCTMRLAT = timer;
    EQep1Regs.QCPRDLAT = period;
}

int cm530_index(void)
{
    if (!initialized || !EQep1Regs.QEPCTL.bit.QPEN)
        return -1;
    EQep1Regs.QPOSILAT = EQep1Regs.QPOSCNT;
    EQep1Regs.QFLG.bit.IEL = 1;
    if (!EQep1Regs.QEINT.bit.IEL || !PieCtrlRegs.PIEIER5.bit.INTx1)
        return 0;
    if (PieVectTable.EQEP1_INT != PG_Zero_isr)
        return -1;
    EQep1Regs.QFLG.bit.INT = 1;
    EQep1Regs.QCLR.all = 0;
    PieVectTable.EQEP1_INT();
    /* Apply the ISR's write-one-to-clear on the plain PC register mock. */
    EQep1Regs.QFLG.all &= ~EQep1Regs.QCLR.all;
    EQep1Regs.QCLR.all = 0;
    return 0;
}

void cm530_capture(uint32_t cap1, uint32_t cap2)
{
    ECap1Regs.CAP1 = cap1;
    ECap1Regs.CAP2 = cap2;
    ECap1Regs.ECFLG.bit.CEVT2 = 1;
}

int cm530_set_adc(const uint16_t samples[16])
{
    if (!samples)
        return -1;
    for (int i = 0; i < 16; i++)
        if (samples[i] > 4095)
            return -1;
    memcpy((void *)&AdcResult, samples, 16 * sizeof *samples);
    return 0;
}

static void latch_gpio(void)
{
    GpioDataRegs.GPADAT.all |= GpioDataRegs.GPASET.all;
    GpioDataRegs.GPADAT.all &= ~GpioDataRegs.GPACLEAR.all;
    GpioDataRegs.GPASET.all = GpioDataRegs.GPACLEAR.all = 0;
    GpioDataRegs.GPBDAT.all |= GpioDataRegs.GPBSET.all;
    GpioDataRegs.GPBDAT.all &= ~GpioDataRegs.GPBCLEAR.all;
    GpioDataRegs.GPBSET.all = GpioDataRegs.GPBCLEAR.all = 0;
}

void cm530_trip(void)
{
    if (!initialized)
        return;
    EPwm1Regs.TZFLG.bit.OST = 1;
    AdcRegs.ADCINTFLG.bit.ADCINT1 = 1;
    PieVectTable.EPWM1_TZINT();
    latch_gpio();
    trace.trip++;
}

int cm530_init(const char *image)
{
    if (initialized || pc_storage(image))
        return -1;
    EQepRegs = &EQep1Regs;
    booting = 1;
    pc_boot();
    booting = 0;
    /* First ADC and Motor C/D precede the first parameter import at 2 ms.
       Seed divisors only during boot. Normal firmware writes replace them. */
    gInvInfo.InvUpUDC = gInvVoltageInfo380T[2];
    gInvInfo.InvLowUDC = gInvVoltageInfo380T[1];
    gUDC.Coff = gInvVoltageInfo380T[7];
    gUDC.uDC = gUDC.uDCBigFilter = 1;
    up = 1;
    gPmsmRotorPosEst.SvcSpeedLpfCoef = 30;
    gInvCurG = gPGData.PulseNum = gMotorInfo.FreqPer = 1;
    gInvInfo.InvCurrent = 1;
    gInvInfo.InvVolt = gInvVoltageInfo380T[0];
    gMotorInfo.Current = gMotorInfo.Votage = 1;
    gPWM.gPWMPrdApply = EPwm1Regs.TBPRD;
    cm530_set_di(0x7f);
    timer_start = CpuTimer1Regs.TIM.all;
    SciaRegs.SCICTL2.bit.TXEMPTY = 1;
    latch_gpio();
    next_slot = C_TIME_05MS;
    next_adc = EPwm1Regs.TBPRD;
    initialized = 1;
    return 0;
}

static Cm530Advance callback;
static void *context;

void cm530_set_advance(Cm530Advance fn, void *arg)
{
    callback = fn;
    context = arg;
}

static int advance(uint64_t target)
{
    if (callback && target > now) {
        if (stopped)
            return stopped;
        stopped = callback(now, target, context);
        if (stopped)
            return stopped;
    }
    now = target;
    CpuTimer1Regs.TIM.all = timer_start - (uint32_t)now;
    return 0;
}

int cm530_step(void)
{
    if (!initialized)
        return -1;
    if (stopped || advance(next_adc < next_slot ? next_adc : next_slot))
        return stopped;
    if (now == next_adc) {
        EPwm1Regs.TBSTS.bit.CTRDIR = up;
        EPwm1Regs.TBCTR = up ? 0 : EPwm1Regs.TBPRD;
        if (EPwm1Regs.ETSEL.bit.SOCAEN && PieCtrlRegs.PIEIER1.bit.INTx1) {
            AdcRegs.ADCINTFLG.bit.ADCINT1 = 1;
            PieVectTable.ADCINT1();
            AdcRegs.ADCINTFLG.bit.ADCINT1 = 0;
            trace.adc++;
            if (stopped) {
                DisableDrive();
                latch_gpio();
                return stopped;
            }
        }
        up = !up;
        if (!EPwm1Regs.TBPRD)
            return -2;
        next_adc += EPwm1Regs.TBPRD;
        latch_gpio();
    }
    if (now == next_slot) {
        SpibRegs.SPIFFRX.bit.RXFFST = 2;
        next_slot += C_TIME_05MS;
        trace.slots++;
    }
    pc_poll();
    latch_gpio();
    return 0;
}

int cm530_run_us(uint64_t us)
{
    if (!initialized || us > (UINT64_MAX - now - 65536) / DSP_CLOCK)
        return -1;
    uint64_t target = now + us * DSP_CLOCK;
    while (next_adc <= target || next_slot <= target) {
        int rc = cm530_step();
        if (rc)
            return rc;
    }
    return advance(target);
}

void cm530_state(Cm530State *s)
{
    *s = trace;
    s->ticks = now;
    s->period = EPwm1Regs.TBPRD;
    s->cmp[0] = EPwm1Regs.CMPA.half.CMPA;
    s->cmp[1] = EPwm2Regs.CMPA.half.CMPA;
    s->cmp[2] = EPwm3Regs.CMPA.half.CMPA;
    s->dead_rise = EPwm1Regs.DBRED;
    s->dead_fall = EPwm1Regs.DBFED;
    s->gpio_a = GpioDataRegs.GPADAT.all;
    s->gpio_b = GpioDataRegs.GPBDAT.all;
    s->drive = !GpioDataRegs.GPADAT.bit.GPIO10;
    s->relay = !GpioDataRegs.GPADAT.bit.GPIO11;
    s->ao[0] = EPwm5Regs.CMPA.half.CMPA;
    s->ao[1] = EPwm5Regs.CMPB;
    s->status = gMainStatus.StatusWord.all;
    s->fault = gError.ErrorCode.all;
    s->command = gMainCmd.Command.all;
    s->bus = gUDC.uDC;
    s->position = EQep1Regs.QPOSCNT;
    pc_func_state(s);
}
