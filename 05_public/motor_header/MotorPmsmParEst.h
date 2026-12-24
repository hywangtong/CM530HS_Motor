// Âö³å¶¨Î»¡¢±àÂëÆ÷ÁãµãÓë·´µçÊÆ±æÊ¶µÄÖĞ¼äÁ¿¡£Çø·ÖÖĞ¶Ï²ÉÑùµÄÂö³åÏìÓ¦ºÍÖ÷Á÷³Ì×îÖÕ»Ø´«µÄ±æÊ¶Öµ¡£
/***************************************************************************
ÎÄ¼şËµÃ÷£º 
ÎÄ¼ş¹¦ÄÜ£º
ÎÄ¼ş°æ±¾£ºV1.0
×îĞÂ¸üĞÂ£º2009.08.26
¸üĞÂÈÕÖ¾£º
zhuozhe : linxib
***************************************************************************/
#ifndef MOTOR_PM_INCLUDE_H
#define MOTOR_PM_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif


//Í¬²½»ú³õÊ¼´Å¼«Î»ÖÃÍÆ¶Ï·½Ê½Ñ¡Ôñ
#define INIT_POS_NULL			0		//Ó²¼ş¼ì²â·½Ê½
#define INIT_POS_VOLT_PULSE		1		//µçÑ¹Âö³å·¨


/*******************½á¹¹Ìå¶¨Òå******************************************/
typedef struct IPM_ZERO_POS_STRUCT_DEF {
	// FirstPos  SynTunePGZero_No_Load ä¸­å†™å…¥å€¼æ¥è‡ª m_DetaPosã€‚
	s16	FirstPos;				//
	// Cnt  CalCarrierWaveFreqã€ParSend2Msã€OutputPhaseLoseDetect è®¿é—®çš„æˆå‘˜ã€‚
	Uint	Cnt;
	//Uint	ABAngleBak;
	// QepBak  QEPGetRealPos ä¸­å†™å…¥å€¼æ¥è‡ª m_QepCntã€‚
	long	QepBak;
	// DetectCnt  æ£€æµ‹æŒç»­æ¬¡æ•°ã€‚
	int		DetectCnt;
    //int     UvwCnt;
	long	TotalErr;				//ÉÏ´ÎÏÂµçÊ±ºòµÄ½Ç¶È

    // CurLimit  SynTunePGZero_No_Load ä¸­å†™å…¥å€¼æ¥è‡ª temp / gMotorInfo.Currentã€‚
    Uint    CurLimit;
    // time  å½“å‰è¾¨è¯†é˜¶æ®µè®¡æ—¶ã€‚
    Uint    time;
	// zFilterCnt  GetFeedRotorSpeed ä¸­åˆ¤æ–­æ¡ä»¶ä¸º zFilterCnt == 4ã€‚
	Uint    zFilterCnt; 
	// Flag  CalCarrierWaveFreqã€SynPWMAngleCalã€CBCLimitCurProtect è®¿é—®çš„æˆå‘˜ã€‚
	Uint    Flag;
}IPM_ZERO_POS_STRUCT;          //ÓÀ´ÅÍ¬²½µç»ú¼ì²â±àÂëÆ÷ÁãµãÎ»ÖÃ½ÇµÄÊı¾İ½á¹¹

typedef struct IPM_INITPOS_PULSE_STRUCT_DEF {
	// Waite  SynTuneInitPos ä¸­åˆ¤æ–­æ¡ä»¶ä¸º Waite > 10ã€‚
	Uint	Waite;
	Uint	Step;					// ±êÖ¾, ÉèÖÃStepÎª1Æğ¶¯¾²Ì¬±æÊ¶, ½áÊøºóÎª0
	Uint	Flag;					// 1ÒÑ¾­¾­¹ı´Å¼«³õÊ¼Î»ÖÃ¼ì²âµÄ±êÖ¾
	Uint    OkFlag;                 // ³õÊ¼Î»ÖÃ½Ç±æÊ¶½áÊø£¬±ÜÃâÖØ¸´±æÊ¶
	// PeriodCnt  SynInitPosDetect ä¸­åˆ¤æ–­æ¡ä»¶ä¸º PeriodCnt >= 6ã€‚
	Uint	PeriodCnt;
	// Section  å‘æ³¢æ‰‡åŒºæˆ–ç‰¹æ®Šå¼€å…³ç»„åˆç¼–å·ã€‚
	Uint	Section;
	// PWMTs  SynInitPosDetectã€SynCalLabAndLbcã€SynInitPosDetSetTs è®¿é—®çš„æˆå‘˜ã€‚
	Uint	PWMTs;
	// InitPWMTs  InitForMotorApp ä¸­å†™å…¥å€¼æ¥è‡ª (50 * DSP_CLOCK)ã€‚
	Uint	InitPWMTs;
	Uint	LPhase[3];				// Ë³±ã¼ì²â³öµç»úÏàµç¸Ğ
	Uint    Ld;						// »úĞÍ >22£¬µ¥Î»0.001mH£¬»úĞÍ <22£¬µ¥Î»0.01mH
	Uint    Lq;						// »úĞÍ >22£¬µ¥Î»0.001mH£¬»úĞÍ <22£¬µ¥Î»0.01mH
	// CurLimit  SynTunePGZero_No_Load ä¸­å†™å…¥å€¼æ¥è‡ª temp / gMotorInfo.Currentã€‚
	Uint	CurLimit;
	// CurFirst  é¦–æ¬¡é‡‡æ ·çš„ç”µæµã€‚
	int		CurFirst;
	u16     CurLimitAdj;            // ³õÊ¼Î»ÖÃ½Ç¼ì²âµçÁ÷ÏµÊı,F3-28(80,30~150)
	// Cur  SynInitPosDetectã€SynCalLabAndLbcã€SynInitPosDetCal è®¿é—®çš„æˆå‘˜ã€‚
	int		Cur[12];
    int     PhsChkStep;             // Í¬²½»úÈ±Ïà¼ì²â²½Öè
    Uint    InitTestFlag;           // Æô¶¯Ç°ÊÇ·ñĞèÒª´Å¼«Î»ÖÃ¼ì²â 0-²»¼ì²â£¬1-Ã¿´ÎÔËĞĞ¶¼¼ì²â,2-ÉÏµçµÚÒ»´Î¼ì²â
    // ErrorIintPosEnable  ParGet2Ms ä¸­å†™å…¥å€¼æ¥è‡ª gSendToMotor2MsDataBuff[104] ã€‚
    u16     ErrorIintPosEnable;
    // CurBase  SynInitPosDetect ä¸­å†™å…¥å€¼æ¥è‡ª m_Curã€‚
    s16     CurBase;
	// CurIU  ADCEndIsrTune_POLSE_POS ä¸­å†™å…¥å€¼æ¥è‡ª (s16)(gIUVWQ24.U >> 12)ã€‚
	s16     CurIU;
    // CurIV  ADCEndIsrTune_POLSE_POS ä¸­å†™å…¥å€¼æ¥è‡ª (s16)(gIUVWQ24.V >> 12)ã€‚
    s16     CurIV;
	// CurIW  ADCEndIsrTune_POLSE_POS ä¸­å†™å…¥å€¼æ¥è‡ª (s16)(gIUVWQ24.W >> 12)ã€‚
	s16     CurIW;
}IPM_INITPOS_PULSE_STR;        //ÓÀ´ÅÍ¬²½µç»úÉÏµç³õÊ¼Î»ÖÃ¼ì²âµÄÊı¾İ½á¹¹(µçÑ¹Âö³å·¨)

typedef struct PMSM_EST_PARAM_DEF
{
	Uint    IdKp;               // µçÁ÷»·pi²ÎÊı
	// IdKi  ç›´è½´è°ƒèŠ‚å™¨ç§¯åˆ†å¢ç›Šã€‚
	Uint    IdKi;
	// IqKp  äº¤è½´è°ƒèŠ‚å™¨æ¯”ä¾‹å¢ç›Šã€‚
	Uint    IqKp;
	// IqKi  äº¤è½´è°ƒèŠ‚å™¨ç§¯åˆ†å¢ç›Šã€‚
	Uint    IqKi;
	u16     IsKpK;              // PI²ÎÊıĞŞÕıÁ¿
	// IsKiK  ParGet2Ms ä¸­å†™å…¥å€¼æ¥è‡ª gSendToMotor2MsDataBuff[NUM_2ms_FUNC_TO_MOTOR + 1 ] ã€‚
	u16     IsKiK;

    Uint    CoderPos_deg;       // ±àÂëÆ÷ÁãµãÎ»ÖÃ½Ç£»
    Uint    EstZero;            // ´øÔØ±æÊ¶Ê±Ê¹ÓÃµÄÁãµãÎ»ÖÃ½Ç
    
    //Uint    UvwZeroPhase_deg;   // UVWĞÅºÅÁãµãÎ»ÖÃ½Ç£»
    Uint    UvwDir;             // ±àÂëÆ÷¾ø¶ÔÎ»ÖÃ·½ÏòÕı·´£¬ UVW±àÂëÆ÷±íÊ¾UVWĞÅºÅÕı·´
    Uint    UvwZeroAng;         // uvw Áãµã½Ç¶È
    // UvwZeroAng_deg  PrepareParForTune ä¸­å†™å…¥å€¼æ¥è‡ª gUVWPG.UvwZeroPos_degã€‚
    Uint    UvwZeroAng_deg;

    // UvwZPos  UVW ä¸ç¼–ç å™¨ç´¢å¼•çš„ç›¸å¯¹ä½ç½®ã€‚
    Uint    UvwZPos;
}PMSM_EST_PARAM_DATA;

typedef struct PMSM_EST_BEMF_DEF
{
    Uint    TuneFreq;           // ¼ÇÂ¼·´µç¶¯ÊÆ±æÊ¶ÔËĞĞÆµÂÊ
    Ulong   TotalId1;           // »ı·ÖµÚÒ»µãµçÁ÷Öµ
    Ulong   TotalId2;           // »ı·ÖµÚ¶şµãµçÁ÷Öµ
    Ulong   TotalVq1;           // »ı·ÖµÚÒ»µãµçÑ¹Öµ
    Ulong   TotalVq2;           // »ı·ÖµÚ¶şµãµçÑ¹Öµ

    int     IdSet;              // M ÖáµçÁ÷Éè¶¨
    // IdSetFilt  ç›´è½´ç”µæµç»™å®šçš„æ»¤æ³¢å€¼ã€‚
    int     IdSetFilt;			///Q12
    // IqSet  äº¤è½´ç”µæµç»™å®šã€‚
    int     IqSet;
    int     TuneFreqSet;        // ÊµÊ±µÄËÙ¶È¸ø¶¨
    int     TuneFreqAim;		// µ÷Ğ³Ê±Ä¿±êÆµÂÊ
    Ulong   AccDecTick;         // ¼Ó¼õËÙÊ±¼ä, 2ms Ticker¸öÊı
    // FreqStep  å•å‘¨æœŸçš„é¢‘ç‡æ­¥é•¿ã€‚
    int     FreqStep;
    // FreqRem  é¢‘ç‡è¿ç®—ä¿ç•™çš„ä½™é‡ã€‚
    long    FreqRem;
    
    Uint    BemfVolt;           // ·´µç¶¯ÊÆ,±êÃ´»¯¼´Îª×ª×Ó´ÅÁ´,µ¥Î»1V
    // Cnt  CalCarrierWaveFreqã€ParSend2Msã€OutputPhaseLoseDetect è®¿é—®çš„æˆå‘˜ã€‚
    Uint    Cnt;
}PMSM_EST_BEMF;


//***************************************************************************
// gIPMZero  é›¶ä½è¾¨è¯†è®°å½•å’Œç´¢å¼•äº‹ä»¶æ»¤æ³¢è®¡æ•°ã€‚
extern IPM_ZERO_POS_STRUCT		gIPMZero;
// gIPMInitPos  æ³¨å…¥è„‰å†²å®šä½çš„æ‰‡åŒºã€é˜¶æ®µåŠé‡‡æ ·å“åº”ã€‚
extern IPM_INITPOS_PULSE_STR	gIPMInitPos;
// gPmParEst  æ°¸ç£ç”µæœºå‚æ•°è¾¨è¯†çš„æµ‹è¯•çŠ¶æ€ã€‚
extern PMSM_EST_PARAM_DATA		gPmParEst;
// gEstBemf  åç”µåŠ¿è¾¨è¯†çš„æµ‹è¯•ç»™å®šå’Œé‡‡æ ·ç´¯è®¡å€¼ã€‚
extern PMSM_EST_BEMF            gEstBemf;


//***************************************************************************
// æŒ‰æ‰‡åŒºé€‰æ‹©å„ç›¸ PWM ç»„åˆã€‚
extern void SynInitPosDetSetPwm(Uint Section);
// åè°ƒåˆå§‹ç£æä½ç½®è¾¨è¯†ã€‚
extern void SynTuneInitPos(void);
// é€æ‰‡åŒºæ–½åŠ å®šä½è„‰å†²å¹¶æ”¶é›†å“åº”ã€‚
extern void SynInitPosDetect(void);
// åœ¨ç©ºè½½æ¡ä»¶ä¸‹è¾¨è¯†ç¼–ç å™¨é›¶ä½ã€‚
extern void SynTunePGZero_No_Load(void);
// åœ¨å¸¦è½½æ¡ä»¶ä¸‹è¾¨è¯†ç¼–ç å™¨é›¶ä½ã€‚
extern void SynTunePGZero_Load(void);
// è®¾ç½®åŒæ­¥æœºå½“å‰è½¬å­ä½ç½®ã€‚
extern void SetIPMPos(Uint Pos);
// ç”±æµ‹è¯•ç”µå‹ç”µæµä¼°ç®—åç”µåŠ¿ã€‚
extern void SynTuneBemf(void);


#ifdef __cplusplus
}
#endif /* extern "C" */

#endif  // end of definition

/*===========================================================================*/
// End of file.
/*===========================================================================*/

