#include "stm32f10x.h"                  // Device header
#include "Serial.h"
#include "Sweep.h"

/*============== 08B 角速度 PI 相位滞后：NCO 角度激励与 50Hz/9600 回传 ==============
  一、激励改成“角度扫频”，让车被角度环稳住不跑走
      被测链路：05 角度环 AngleLoop_Update(θref, θ, &PidAng) → ωref
                → 05 角速度环 RateLoop_Update(ωref, ω, &PidRate) → 电流
      NCO 正弦作为目标俯仰角 θref（角度 LSB，幅度硬限幅 ≤10.0°），
      角度环 P（KpQ=20000、限幅 ±BAL_RATE_MAX=±90°/s）把它变成 ωref，
      角速度环再闭环跟踪；车体被稳在 θref 附近，不再像直接扫 ωref 那样
      积分跑到 40° 倒地保护。

  二、幅度与分辨率
      [sweep,F_mHz,AMP_x10,SETTLE_ms,CAP_ms] 的 AMP_x10 单位 0.1°：
      允许 1..100（0.1..10.0°），Sweep_ParamOk 硬性拒绝 >100；
      AmpLSB = (Amp_x10 × 18204 + 500) / 1000（1° = 65536/360 = 182.044 角度LSB）；
      例 10.0° → AmpX10=100 → 1820 LSB，|θref| ≤ 1820 LSB。
      32 位相位累加器：PhaseInc = F_mHz × 2^32 / 1e6；1024 点 1/4 波 Q15 表。

  三、回传的是角速度 PI 的输入/输出
      REF（第一通道）取角度环输出 ωref（角速度 PI 输入，陀螺 LSB）；
      ACT（第二通道）取 RateLoop_Update 的电流指令 BalCurCmd（PI 输出，mA）。
      上位机在 -ωref 与 BalCurCmd 之间做鉴相，记录角速度 PI 的相位滞后。

  四、时序（全部以 1ms 中断计数 SweepMs 为准）
      0 .. SettleMs-1       只跑角度环+角速度环，不录数；
      SettleMs .. Total-1   录数：每 20 拍取均值得到 50Hz 样本，组 6 字节帧；
                            每 10 帧（200ms）拼成 60 字节突发入一次发送环；
      SweepMs == Total      状态置 DONE，余帧补发完；主循环回 [sweep,done] 后
                            保留控制与点间载波，等下一频点或 stop 平滑回 0°。

  五、帧格式（小端，6 字节）
      80|seq7  refL refH  actL actH  chk      chk = (80|seq7)^refL^refH^actL^actH
      帧头最高位恒为 1，低 7 位是帧序号（0..127，50Hz 下 2.56s 回绕）；
      发送走 Serial_SendBinary 的环形缓冲（TXE 中断逐字节搬），
      环满则整批丢帧并计 SweepDrops，seq 跳号可在上位机发现。

  六、为什么 50Hz（9600 波特率预算）
      HC-04BLE 的 UART 固定 9600（改不了），960B/s 上限。
      6 字节 × 50Hz = 300B/s（31%）；200ms 一次突发 60B → BLE 透传约 15 个
      通知/s（每包 ≤20B）。REF/ACT 在同一次 20 拍均值里经过同一个 20ms
      盒式滤波，两者比值 T 的幅值/相位不受该滤波影响。
  ========================================================================*/

#define SWEEP_IDLE		0
#define SWEEP_RUN		1
#define SWEEP_DONE		2
#define SWEEP_ABORT		3

/* 角度 LSB 换算：1° = 65536/360 = 182.044 角度LSB，0.1° = 18.2044 LSB
   AmpLSB = (Amp_x10 × 18204 + 500) / 1000；10.0° → 1820 LSB
   硬限幅：AMP_x10 最大 100（10.0°） */
#define SWEEP_AMP_NUM	18204
#define SWEEP_AMP_DEN	1000
#define SWEEP_AMP_MAX_X10	100

/* 50Hz 采样：每 SWEEP_SAMPLE_CNT 个 1ms 拍取均值出 1 帧；
   每 SWEEP_BURST_FRAMES 帧（200ms）拼成一次突发写发送环，减少 BLE 通知次数 */
#define SWEEP_SAMPLE_CNT	20
#define SWEEP_BURST_FRAMES	10
#define SWEEP_FRAME_LEN		6

/* 点间连续载波：
   一个频点采完后不回 0，而是继续按最后频率、最后幅度推进 NCO 相位，
   下一条 [sweep,...] 直接换频，因此 θref 在多个频点之间不跳变。
   如果超过 SWEEP_HOLD_TIMEOUT_MS 没有下一条指令（上位机退出/断线），
   幅度按 SWEEP_AMP_SLEW_LSB 每 1ms 线性降到 0，再回到空闲 0°。
   4 LSB/ms 下满幅 10° 约 455ms 回零；首点从 0°相位全幅起步（sin(0)=0），
   不需要幅度斜坡，因此不影响 SETTLE 时间里的测量。 */
#define SWEEP_HOLD_TIMEOUT_MS	2000
#define SWEEP_AMP_SLEW_LSB		4

static volatile uint8_t  SweepState;
static volatile uint8_t  SweepAbortFlg;
static int32_t  SweepFreqMHz;		//本频率，单位 mHz
static int16_t  SweepAmpLSB;		//正弦角度峰值（目标），角度 LSB（≤1820 即 10.0°）
static int16_t  SweepAmpNow;		//当前输出幅度（点间/回零时按斜率过渡）
static uint8_t  SweepCarrierOn;		//1=点间载波仍推进 NCO 相位
static uint32_t SweepHoldMs;		//点结束后等待下一条指令的 1ms 计数
static int32_t  SweepSettleMs;		//建立时间，ms
static int32_t  SweepTotalMs;		//SettleMs + CapMs
static int32_t  SweepMs;			//已执行的 1ms 拍数
static uint32_t SweepPhase;			//NCO 相位累加器
static uint32_t SweepPhaseInc;		//每 1ms 的相位增量
static uint8_t  SweepSeq;			//帧序号（0..127）
static int32_t  SweepSumRef;		//20 拍累加，出帧后清零
static int32_t  SweepSumAct;
static uint8_t  SweepSampleCnt;		//20 拍计数
static uint8_t  SweepBurstBuf[SWEEP_BURST_FRAMES * SWEEP_FRAME_LEN];	//200ms 突发缓冲 60B
static uint8_t  SweepBurstCnt;		//突发缓冲内帧数
static uint32_t SweepFrames;		//已入队帧数
static volatile uint32_t SweepDrops;	//发送环满丢弃帧数

/* sin(2π·i/4096) 的 1/4 波，Q15，i=0..1023 覆盖 0..90°（4096 点/周期） */
static const int16_t SweepSinQ15[1024] = {
	     0,     50,    101,    151,    201,    251,    302,    352,
	   402,    452,    503,    553,    603,    653,    704,    754,
	   804,    854,    905,    955,   1005,   1055,   1106,   1156,
	  1206,   1256,   1307,   1357,   1407,   1457,   1507,   1558,
	  1608,   1658,   1708,   1758,   1809,   1859,   1909,   1959,
	  2009,   2059,   2110,   2160,   2210,   2260,   2310,   2360,
	  2410,   2461,   2511,   2561,   2611,   2661,   2711,   2761,
	  2811,   2861,   2911,   2962,   3012,   3062,   3112,   3162,
	  3212,   3262,   3312,   3362,   3412,   3462,   3512,   3562,
	  3612,   3662,   3712,   3761,   3811,   3861,   3911,   3961,
	  4011,   4061,   4111,   4161,   4210,   4260,   4310,   4360,
	  4410,   4460,   4509,   4559,   4609,   4659,   4708,   4758,
	  4808,   4858,   4907,   4957,   5007,   5056,   5106,   5156,
	  5205,   5255,   5305,   5354,   5404,   5453,   5503,   5552,
	  5602,   5651,   5701,   5750,   5800,   5849,   5899,   5948,
	  5998,   6047,   6096,   6146,   6195,   6245,   6294,   6343,
	  6393,   6442,   6491,   6540,   6590,   6639,   6688,   6737,
	  6786,   6836,   6885,   6934,   6983,   7032,   7081,   7130,
	  7179,   7228,   7277,   7326,   7375,   7424,   7473,   7522,
	  7571,   7620,   7669,   7718,   7767,   7815,   7864,   7913,
	  7962,   8010,   8059,   8108,   8157,   8205,   8254,   8303,
	  8351,   8400,   8448,   8497,   8545,   8594,   8642,   8691,
	  8739,   8788,   8836,   8885,   8933,   8981,   9030,   9078,
	  9126,   9175,   9223,   9271,   9319,   9367,   9416,   9464,
	  9512,   9560,   9608,   9656,   9704,   9752,   9800,   9848,
	  9896,   9944,   9992,  10039,  10087,  10135,  10183,  10231,
	 10278,  10326,  10374,  10421,  10469,  10517,  10564,  10612,
	 10659,  10707,  10754,  10802,  10849,  10897,  10944,  10992,
	 11039,  11086,  11133,  11181,  11228,  11275,  11322,  11370,
	 11417,  11464,  11511,  11558,  11605,  11652,  11699,  11746,
	 11793,  11840,  11886,  11933,  11980,  12027,  12074,  12120,
	 12167,  12214,  12260,  12307,  12353,  12400,  12446,  12493,
	 12539,  12586,  12632,  12679,  12725,  12771,  12817,  12864,
	 12910,  12956,  13002,  13048,  13094,  13141,  13187,  13233,
	 13279,  13324,  13370,  13416,  13462,  13508,  13554,  13599,
	 13645,  13691,  13736,  13782,  13828,  13873,  13919,  13964,
	 14010,  14055,  14101,  14146,  14191,  14236,  14282,  14327,
	 14372,  14417,  14462,  14507,  14553,  14598,  14643,  14688,
	 14732,  14777,  14822,  14867,  14912,  14956,  15001,  15046,
	 15090,  15135,  15180,  15224,  15269,  15313,  15358,  15402,
	 15446,  15491,  15535,  15579,  15623,  15667,  15712,  15756,
	 15800,  15844,  15888,  15932,  15976,  16019,  16063,  16107,
	 16151,  16195,  16238,  16282,  16325,  16369,  16413,  16456,
	 16499,  16543,  16586,  16630,  16673,  16716,  16759,  16802,
	 16846,  16889,  16932,  16975,  17018,  17061,  17104,  17146,
	 17189,  17232,  17275,  17317,  17360,  17403,  17445,  17488,
	 17530,  17573,  17615,  17657,  17700,  17742,  17784,  17827,
	 17869,  17911,  17953,  17995,  18037,  18079,  18121,  18163,
	 18204,  18246,  18288,  18330,  18371,  18413,  18454,  18496,
	 18537,  18579,  18620,  18661,  18703,  18744,  18785,  18826,
	 18868,  18909,  18950,  18991,  19032,  19072,  19113,  19154,
	 19195,  19236,  19276,  19317,  19357,  19398,  19438,  19479,
	 19519,  19560,  19600,  19640,  19680,  19721,  19761,  19801,
	 19841,  19881,  19921,  19961,  20000,  20040,  20080,  20120,
	 20159,  20199,  20238,  20278,  20317,  20357,  20396,  20436,
	 20475,  20514,  20553,  20592,  20631,  20670,  20709,  20748,
	 20787,  20826,  20865,  20904,  20942,  20981,  21019,  21058,
	 21096,  21135,  21173,  21212,  21250,  21288,  21326,  21364,
	 21403,  21441,  21479,  21516,  21554,  21592,  21630,  21668,
	 21705,  21743,  21781,  21818,  21856,  21893,  21930,  21968,
	 22005,  22042,  22079,  22116,  22154,  22191,  22227,  22264,
	 22301,  22338,  22375,  22411,  22448,  22485,  22521,  22558,
	 22594,  22631,  22667,  22703,  22739,  22776,  22812,  22848,
	 22884,  22920,  22956,  22991,  23027,  23063,  23099,  23134,
	 23170,  23205,  23241,  23276,  23311,  23347,  23382,  23417,
	 23452,  23487,  23522,  23557,  23592,  23627,  23662,  23697,
	 23731,  23766,  23801,  23835,  23870,  23904,  23938,  23973,
	 24007,  24041,  24075,  24109,  24143,  24177,  24211,  24245,
	 24279,  24312,  24346,  24380,  24413,  24447,  24480,  24514,
	 24547,  24580,  24613,  24647,  24680,  24713,  24746,  24779,
	 24811,  24844,  24877,  24910,  24942,  24975,  25007,  25040,
	 25072,  25105,  25137,  25169,  25201,  25233,  25265,  25297,
	 25329,  25361,  25393,  25425,  25456,  25488,  25519,  25551,
	 25582,  25614,  25645,  25676,  25708,  25739,  25770,  25801,
	 25832,  25863,  25893,  25924,  25955,  25986,  26016,  26047,
	 26077,  26108,  26138,  26168,  26198,  26229,  26259,  26289,
	 26319,  26349,  26378,  26408,  26438,  26468,  26497,  26527,
	 26556,  26586,  26615,  26644,  26674,  26703,  26732,  26761,
	 26790,  26819,  26848,  26876,  26905,  26934,  26962,  26991,
	 27019,  27048,  27076,  27104,  27133,  27161,  27189,  27217,
	 27245,  27273,  27300,  27328,  27356,  27384,  27411,  27439,
	 27466,  27493,  27521,  27548,  27575,  27602,  27629,  27656,
	 27683,  27710,  27737,  27764,  27790,  27817,  27843,  27870,
	 27896,  27923,  27949,  27975,  28001,  28027,  28053,  28079,
	 28105,  28131,  28157,  28182,  28208,  28234,  28259,  28284,
	 28310,  28335,  28360,  28385,  28411,  28436,  28460,  28485,
	 28510,  28535,  28560,  28584,  28609,  28633,  28658,  28682,
	 28706,  28730,  28755,  28779,  28803,  28827,  28850,  28874,
	 28898,  28922,  28945,  28969,  28992,  29016,  29039,  29062,
	 29085,  29108,  29131,  29154,  29177,  29200,  29223,  29246,
	 29268,  29291,  29313,  29336,  29358,  29380,  29403,  29425,
	 29447,  29469,  29491,  29513,  29534,  29556,  29578,  29599,
	 29621,  29642,  29664,  29685,  29706,  29728,  29749,  29770,
	 29791,  29812,  29832,  29853,  29874,  29894,  29915,  29936,
	 29956,  29976,  29997,  30017,  30037,  30057,  30077,  30097,
	 30117,  30136,  30156,  30176,  30195,  30215,  30234,  30253,
	 30273,  30292,  30311,  30330,  30349,  30368,  30387,  30406,
	 30424,  30443,  30462,  30480,  30498,  30517,  30535,  30553,
	 30571,  30589,  30607,  30625,  30643,  30661,  30679,  30696,
	 30714,  30731,  30749,  30766,  30783,  30800,  30818,  30835,
	 30852,  30868,  30885,  30902,  30919,  30935,  30952,  30968,
	 30985,  31001,  31017,  31033,  31050,  31066,  31082,  31097,
	 31113,  31129,  31145,  31160,  31176,  31191,  31206,  31222,
	 31237,  31252,  31267,  31282,  31297,  31312,  31327,  31341,
	 31356,  31371,  31385,  31400,  31414,  31428,  31442,  31456,
	 31470,  31484,  31498,  31512,  31526,  31539,  31553,  31567,
	 31580,  31593,  31607,  31620,  31633,  31646,  31659,  31672,
	 31685,  31698,  31710,  31723,  31736,  31748,  31760,  31773,
	 31785,  31797,  31809,  31821,  31833,  31845,  31857,  31869,
	 31880,  31892,  31903,  31915,  31926,  31937,  31949,  31960,
	 31971,  31982,  31993,  32004,  32014,  32025,  32036,  32046,
	 32057,  32067,  32077,  32087,  32098,  32108,  32118,  32128,
	 32137,  32147,  32157,  32166,  32176,  32185,  32195,  32204,
	 32213,  32223,  32232,  32241,  32250,  32258,  32267,  32276,
	 32285,  32293,  32302,  32310,  32318,  32327,  32335,  32343,
	 32351,  32359,  32367,  32375,  32382,  32390,  32397,  32405,
	 32412,  32420,  32427,  32434,  32441,  32448,  32455,  32462,
	 32469,  32476,  32482,  32489,  32495,  32502,  32508,  32514,
	 32521,  32527,  32533,  32539,  32545,  32550,  32556,  32562,
	 32567,  32573,  32578,  32584,  32589,  32594,  32599,  32604,
	 32609,  32614,  32619,  32624,  32628,  32633,  32637,  32642,
	 32646,  32650,  32655,  32659,  32663,  32667,  32671,  32674,
	 32678,  32682,  32685,  32689,  32692,  32696,  32699,  32702,
	 32705,  32708,  32711,  32714,  32717,  32720,  32722,  32725,
	 32728,  32730,  32732,  32735,  32737,  32739,  32741,  32743,
	 32745,  32747,  32748,  32750,  32752,  32753,  32755,  32756,
	 32757,  32758,  32759,  32760,  32761,  32762,  32763,  32764,
	 32765,  32765,  32766,  32766,  32766,  32767,  32767,  32767
};

/**
  * 函    数：查表求 sin(Phase)，Q15
  * 参    数：Phase 32 位相位（2^32 = 360°）
  * 返 回 值：-32767..32767
  */
static int16_t Sweep_SineQ15(uint32_t Phase)
{
	uint32_t Quad = Phase >> 30;				//高 2 位象限：0..3
	uint32_t Idx  = (Phase >> 20) & 0x3FF;		//象限内 10 位：1024 点/象限
	int32_t  v;

	switch (Quad)
	{
		case 0:  v =  SweepSinQ15[Idx];			break;	//0..90°
		case 1:  v =  SweepSinQ15[1023 - Idx];	break;	//90..180°
		case 2:  v = -SweepSinQ15[Idx];			break;	//180..270°
		default: v = -SweepSinQ15[1023 - Idx];	break;	//270..360°
	}
	return (int16_t)v;
}

/**
  * 函    数：参数合法性检查
  * 说    明：限制同时是安全边界——角度幅值 AMP_x10 1..100（0.1..10.0°，硬限幅 10°），
  *           采集窗为 20ms 整数倍保证 50Hz 每 20 拍出 1 帧
  */
uint8_t Sweep_ParamOk(int32_t FreqMHz, int32_t AmpX10, int32_t SettleMs, int32_t CapMs)
{
	/* 最低 1 Hz：低于 1 Hz 的长周期摆幅会让车体横移/摆动过大，按用户要求硬拒绝 */
	if (FreqMHz < 1000 || FreqMHz > 20000)		{return 0;}		//1..20Hz
	if (AmpX10 < 1 || AmpX10 > SWEEP_AMP_MAX_X10)	{return 0;}	//0.1..10.0°（角度限幅 10°）
	if (SettleMs < 10 || SettleMs > 30000)		{return 0;}		//10ms..30s
	if (CapMs < 200 || CapMs > 60000)			{return 0;}		//0.2..60s
	if (CapMs % SWEEP_SAMPLE_CNT)				{return 0;}		//必须 20ms 整数倍（50Hz 采样）
	return 1;
}

/**
  * 函    数：启动一轮扫频
  * 说    明：调用前主循环必须先 CurrentLoop_SetEnable(1) 且 K1 已使能控制。
  *           若上一频点结束后的点间载波还在，则保留 NCO 相位和当前幅度，
  *           只换频率/幅值/计时；这样多个频点连续扫频时 θref 不跳变。
  *           空闲状态（载波关闭）才把相位清零，并从 sin(0)=0 全幅起步。
  *           本函数不清角度环/角速度环/转向环积分，连续扫频期间控制不断。
  */
void Sweep_Start(int32_t FreqMHz, int32_t AmpX10, int32_t SettleMs, int32_t CapMs)
{
	SweepFreqMHz  = FreqMHz;
	SweepAmpLSB   = (int16_t)((AmpX10 * SWEEP_AMP_NUM + SWEEP_AMP_DEN / 2) / SWEEP_AMP_DEN);
	SweepSettleMs = SettleMs;
	SweepTotalMs  = SettleMs + CapMs;
	SweepMs       = 0;
	/* PhaseInc = (F_mHz/1000 Hz) / 1000 Hz × 2^32 = F_mHz × 2^32 / 1e6 */
	SweepPhaseInc = (uint32_t)(((uint64_t)(uint32_t)FreqMHz << 32) / 1000000ULL);
	SweepSeq      = 0;
	SweepSumRef   = 0;
	SweepSumAct   = 0;
	SweepSampleCnt = 0;
	SweepBurstCnt = 0;
	SweepFrames   = 0;
	SweepDrops    = 0;
	SweepAbortFlg = 0;
	SweepHoldMs   = 0;
	if (!SweepCarrierOn)
	{
		SweepPhase    = 0;				//空闲→扫频：sin(0)=0，角度指令从 0°连续起步
		SweepAmpNow   = SweepAmpLSB;	//首点直接全幅，SETTLE 不被幅度斜坡占用
		SweepCarrierOn = 1;
	}
	SweepState    = SWEEP_RUN;
}

/**
  * 函    数：推进 NCO，返回本拍目标俯仰角 θref（角度 LSB）
  * 说    明：1ms 一拍，必须在 AngleLoop_Update 之前调用。
  *           本函数只管激励相位，不负责数据计时（计时在 Sweep_Tick1ms）。
  *           状态为 RUN 时按当前频点输出；DONE/IDLE 时若点间载波还在，
  *           继续按最后频率和幅度推进相位，供下一次 Sweep_Start 无缝换频。
  *           长时间没有下一条指令时幅度平滑回 0，之后空闲输出固定 0°。
  */
int16_t Sweep_NextRef(void)
{
	int32_t Ref;

	if (!SweepCarrierOn)							{return 0;}

	/* 幅度按固定斜率跟踪目标：首点已预置为目标值；点间换幅值、
	   回 idle 0°时都走这条斜坡，避免 θref 的幅值阶跃 */
	if (SweepAmpNow < SweepAmpLSB)
	{
		SweepAmpNow = (int16_t)(SweepAmpNow + SWEEP_AMP_SLEW_LSB);
		if (SweepAmpNow > SweepAmpLSB)	{SweepAmpNow = SweepAmpLSB;}
	}
	else if (SweepAmpNow > SweepAmpLSB)
	{
		SweepAmpNow = (int16_t)(SweepAmpNow - SWEEP_AMP_SLEW_LSB);
		if (SweepAmpNow < SweepAmpLSB)	{SweepAmpNow = SweepAmpLSB;}
	}

	Ref = ((int32_t)Sweep_SineQ15(SweepPhase) * (int32_t)SweepAmpNow) >> 15;
	SweepPhase += SweepPhaseInc;

	/* 非 RUN 阶段（DONE/IDLE）只是保持点间载波；超过等待时间后把目标
	   幅度清零，等幅度斜降到 0 再关闭载波并把相位复位 */
	if (SweepState != SWEEP_RUN)
	{
		if (SweepAmpLSB != 0)
		{
			SweepHoldMs ++;
			if (SweepHoldMs >= SWEEP_HOLD_TIMEOUT_MS)	{SweepAmpLSB = 0;}
		}
		if (SweepAmpNow == 0 && SweepAmpLSB == 0)
		{
			SweepCarrierOn = 0;
			SweepPhase     = 0;
			SweepHoldMs    = 0;
		}
	}
	return (int16_t)Ref;
}

/**
  * 函    数：1ms 采集拍：计时 + 50Hz 降采样/组帧/突发发送
  * 参    数：Ref 本拍角速度环参考 ωref（角度环输出，与送进 RateLoop_Update 同值）
  * 参    数：Act 本拍电流指令（BalCurCmd，mA；第二回传通道）
  * 说    明：采集窗内每 20 个 1ms 样本取均值 → 50Hz 一帧（6 字节）；
  *           两个通道用同一个均值，相位/幅值比测量不受它影响；
  *           每 10 帧拼 60 字节突发交给发送环，到 TotalMs 时补发余帧。
  */
void Sweep_Tick1ms(int16_t Ref, int16_t Act)
{
	int16_t AvgRef;
	int16_t AvgAct;
	uint8_t *p;

	if (SweepState != SWEEP_RUN)					{return;}

	if (SweepMs >= SweepSettleMs)
	{
		SweepSumRef += (int32_t)Ref;
		SweepSumAct += (int32_t)Act;
		SweepSampleCnt ++;
		if (SweepSampleCnt >= SWEEP_SAMPLE_CNT)
		{
			SweepSampleCnt = 0;
			AvgRef = (int16_t)(SweepSumRef / SWEEP_SAMPLE_CNT);	//C 除法向零截断
			AvgAct = (int16_t)(SweepSumAct / SWEEP_SAMPLE_CNT);
			SweepSumRef = 0;
			SweepSumAct = 0;

			p = &SweepBurstBuf[SweepBurstCnt * SWEEP_FRAME_LEN];
			p[0] = (uint8_t)(0x80 | (SweepSeq & 0x7F));	//帧头：最高位 1 | 7 位序号
			p[1] = (uint8_t)((uint16_t)AvgRef & 0xFF);		//小端低字节
			p[2] = (uint8_t)((uint16_t)AvgRef >> 8);
			p[3] = (uint8_t)((uint16_t)AvgAct & 0xFF);
			p[4] = (uint8_t)((uint16_t)AvgAct >> 8);
			p[5] = (uint8_t)(p[0] ^ p[1] ^ p[2] ^ p[3] ^ p[4]);
			SweepSeq = (uint8_t)((SweepSeq + 1) & 0x7F);
			SweepBurstCnt ++;

			if (SweepBurstCnt >= SWEEP_BURST_FRAMES)
			{
				if (Serial_SendBinary(SweepBurstBuf, SWEEP_BURST_FRAMES * SWEEP_FRAME_LEN))
					{SweepFrames += SWEEP_BURST_FRAMES;}
				else
					{SweepDrops += SWEEP_BURST_FRAMES;}
				SweepBurstCnt = 0;
			}
		}
	}

	SweepMs ++;
	if (SweepMs >= SweepTotalMs)
	{
		if (SweepBurstCnt)								//不足 10 帧的尾部也补发
		{
			uint8_t Len = (uint8_t)(SweepBurstCnt * SWEEP_FRAME_LEN);
			if (Serial_SendBinary(SweepBurstBuf, Len))	{SweepFrames += SweepBurstCnt;}
			else										{SweepDrops += SweepBurstCnt;}
			SweepBurstCnt = 0;
		}
		SweepState = SWEEP_DONE;
	}
}

void Sweep_Stop(void)
{
	if (SweepState == SWEEP_RUN || SweepState == SWEEP_DONE)
	{
		SweepState = SWEEP_IDLE;
	}
	SweepAmpLSB = 0;						//目标幅度归零，由 Sweep_NextRef 平滑降幅
	SweepHoldMs = 0;
}

void Sweep_Abort(uint8_t Reason)
{
	if (SweepState == SWEEP_RUN)
	{
		SweepAbortFlg = Reason;
		SweepState = SWEEP_ABORT;
	}
}

void Sweep_Release(void)
{
	SweepState = SWEEP_IDLE;
	SweepAbortFlg = 0;
	SweepCarrierOn = 0;						//立即撤掉点间载波（K1 停机/紧急停机用）
	SweepPhase = 0;
	SweepAmpNow = 0;
	SweepAmpLSB = 0;
	SweepHoldMs = 0;
}

/**
  * 函    数：正常频点收尾
  * 说    明：主循环回完 [sweep,done] 后调用。只把 DONE 转回 IDLE；
  *           NCO 载波、相位、幅度保持不动，下一条 [sweep,...] 才能无缝换频。
  */
void Sweep_AckDone(void)
{
	if (SweepState == SWEEP_DONE)					{SweepState = SWEEP_IDLE;}
}

uint8_t Sweep_IsIdle(void)		{return (SweepState == SWEEP_IDLE) ? 1 : 0;}
uint8_t Sweep_IsRunning(void)	{return (SweepState == SWEEP_RUN)  ? 1 : 0;}
uint8_t Sweep_AbortReason(void)	{return SweepAbortFlg;}
int32_t Sweep_GetFreqMHz(void)	{return SweepFreqMHz;}
int32_t Sweep_GetElapsedMs(void){return SweepMs;}
int32_t Sweep_GetTotalMs(void)	{return SweepTotalMs;}
uint32_t Sweep_GetFrames(void)	{return SweepFrames;}
uint32_t Sweep_GetDrops(void)	{return SweepDrops;}
