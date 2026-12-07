#include "HC-SR04.h"
#include "cmtSys_TIM.h"
#include "Delay.h"
#include "stm32f10x.h"                  // Device header

/* Timing and range parameters */
#define SR04_TRIG_PULSE_US        	13U    /* HC-SR04 trigger pulse width */
#define SR04_TRIG_MIN_INTVL_MS 		24U    /* min cycle between triggers  */
#define SR04_NO_ECHO_TIMEOUT_MS   	52U    /* abort if no echo completes  */
#define SR04_DURATION_MIN_US      	116U   /* ~2 cm  (58 us per cm)       */
#define SR04_DURATION_MAX_US      	58000U /* ~10 m                      */

/* Kalman filter tunables (constant-velocity model):
 *  - R: measurement noise (cm^2); HC-SR04 is ~±3 mm but cluttered/noisy
 *       targets need more.  Tune 1.0 .. 4.0.
 *  - Q: process-noise intensity (cm^2/s^3); how much the velocity may
 *       "wander" per second.  Tune 0.01 .. 0.1.
 *  - MAX_DT: gap (s) above which the state is stale -> re-seed. */
#define SR04_KF_R                  	1.7891f
#define SR04_KF_Q                  	3891.0f
#define SR04_KF_MAX_DT_S           	1.0f
#define SR04_KF_INIT_P00            1.14514f * SR04_KF_R
#define SR04_KF_INIT_P11   			(50.0f * 50.0f / 3.0f)  /* ±50 cm/s -> ≈ 833 */

uint16_t tg_distRetVal;

typedef enum
{
	SR04_STATE_IDLE,
	SR04_STATE_WAIT_RISE,
	SR04_STATE_WAIT_FALL,
	SR04_STATE_READY
} SR04_State;

static volatile SR04_State g_SR04State;
static volatile uint32_t g_SR04RiseUs;
static volatile uint32_t g_SR04FallUs;
static uint32_t g_SR04TriggerMs;

/* TIM4 counts 0..999 at 1 MHz. EXTI6 and TIM4 share a preemption
 * priority, so the tick ISR cannot be partway through accounting for UIF
 * here. Retry if the timer wraps while reading CNT. Each capture must
 * be serviced within one counter period to identify its millisecond. */
static uint32_t SR04_CaptureToUs(uint16_t capture)
{
	uint32_t ms = CmtSysTim_GetMs();
	uint16_t pendingUpdate;
	uint16_t cnt;

	do
	{
		pendingUpdate = TIM4->SR & TIM_SR_UIF;
		cnt = TIM4->CNT;
	} while ((TIM4->SR & TIM_SR_UIF) != pendingUpdate);

	if (pendingUpdate != 0U)
		ms++;
	if (capture > cnt)
		ms--;
	return ms * 1000U + capture;
}

void SR04_Init(void)
{
	GPIO_InitTypeDef gpio;
	TIM_ICInitTypeDef ic;
	EXTI_InitTypeDef exti;
	NVIC_InitTypeDef nvic;

	g_SR04State = SR04_STATE_IDLE;
	g_SR04TriggerMs = CmtSysTim_GetMs();
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

	GPIO_ResetBits(GPIOB, GPIO_Pin_5);
	gpio.GPIO_Pin = GPIO_Pin_5;
	gpio.GPIO_Mode = GPIO_Mode_Out_PP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &gpio);

	gpio.GPIO_Pin = GPIO_Pin_6;
	gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(GPIOB, &gpio);

	/* PB6 is TIM4_TI1 on the default mapping. Both channels latch TI1. */
	TIM_ICStructInit(&ic);
	ic.TIM_Channel = TIM_Channel_1;
	ic.TIM_ICPolarity = TIM_ICPolarity_Rising;
	ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
	TIM_ICInit(TIM4, &ic);

	ic.TIM_Channel = TIM_Channel_2;
	ic.TIM_ICPolarity = TIM_ICPolarity_Falling;
	ic.TIM_ICSelection = TIM_ICSelection_IndirectTI;
	TIM_ICInit(TIM4, &ic);

	/* EXTI delivers the edge notification independently of the tick IRQ. */
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource6);
	exti.EXTI_Line = EXTI_Line6;
	exti.EXTI_Mode = EXTI_Mode_Interrupt;
	exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
	exti.EXTI_LineCmd = ENABLE;
	EXTI_Init(&exti);
	EXTI_ClearITPendingBit(EXTI_Line6);

	nvic.NVIC_IRQChannel = EXTI9_5_IRQn;
	nvic.NVIC_IRQChannelPreemptionPriority = 0U;
	nvic.NVIC_IRQChannelSubPriority = 0U;
	nvic.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&nvic);
}

void EXTI9_5_IRQHandler(void)
{
	uint16_t status;

	if (EXTI_GetITStatus(EXTI_Line6) == RESET)
		return;
	EXTI_ClearITPendingBit(EXTI_Line6);
	if (g_SR04State != SR04_STATE_WAIT_RISE && g_SR04State != SR04_STATE_WAIT_FALL)
		return;

	status = TIM4->SR;
	if ((status & (TIM_SR_CC1OF | TIM_SR_CC2OF)) != 0U)
	{
		g_SR04State = SR04_STATE_IDLE;
		return;
	}
	/* Reading CCRx acknowledges that capture. Both flags can be pending
	 * for a short pulse, so handle the rise before the fall. */
	if ((status & TIM_SR_CC1IF) != 0U)
	{
		if (g_SR04State != SR04_STATE_WAIT_RISE)
		{
			g_SR04State = SR04_STATE_IDLE;
			return;
		}
		g_SR04RiseUs = SR04_CaptureToUs(TIM4->CCR1);
		g_SR04State = SR04_STATE_WAIT_FALL;
	}
	if ((status & TIM_SR_CC2IF) != 0U)
	{
		g_SR04FallUs = SR04_CaptureToUs(TIM4->CCR2);
		g_SR04State = (g_SR04State == SR04_STATE_WAIT_FALL) ?
			SR04_STATE_READY : SR04_STATE_IDLE;
	}
}

uint16_t SR04_GetDistance(void)
{
	uint32_t now = CmtSysTim_GetMs();
	uint32_t durationUs;

	switch (g_SR04State)
	{
	case SR04_STATE_IDLE:
		if ((now - g_SR04TriggerMs) >= SR04_TRIG_MIN_INTVL_MS &&
			GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_6) == Bit_RESET)
		{
			TIM_ClearFlag(TIM4, TIM_FLAG_CC1 | TIM_FLAG_CC2 |
								TIM_FLAG_CC1OF | TIM_FLAG_CC2OF);
			EXTI_ClearITPendingBit(EXTI_Line6);
			g_SR04TriggerMs = now;
			g_SR04State = SR04_STATE_WAIT_RISE;
			GPIO_SetBits(GPIOB, GPIO_Pin_5);
			Delay_us(SR04_TRIG_PULSE_US);
			GPIO_ResetBits(GPIOB, GPIO_Pin_5);
		}
		break;

	case SR04_STATE_READY:
		durationUs = g_SR04FallUs - g_SR04RiseUs;
		g_SR04State = SR04_STATE_IDLE;
		/* Check the captured finish time even when foreground polling is late. */
		if ((g_SR04FallUs - g_SR04TriggerMs * 1000U) < (SR04_NO_ECHO_TIMEOUT_MS + 1U) * 1000U &&
			durationUs >= SR04_DURATION_MIN_US && durationUs <= SR04_DURATION_MAX_US)
		{
			tg_distRetVal = (uint16_t)((durationUs * 343U) / 20000U);
			return tg_distRetVal;
		}
		break;

	case SR04_STATE_WAIT_RISE:
	case SR04_STATE_WAIT_FALL:
		if ((now - g_SR04TriggerMs) > SR04_NO_ECHO_TIMEOUT_MS)
			g_SR04State = SR04_STATE_IDLE;
		break;
	}
	return 0U;
}

/**
 * Constant-velocity (CV) Kalman filter for the SR04 distance.
 *
 * State x = [d, v] (cm, cm/s); measurement z = distance in cm.
 *
 *   Predict: x^- = F x,  P^- = F P F^T + Q,  F = [1 dt; 0 1]
 *   Update : y = z - d^-,  S = P00 + R,  K = P^- H^T / S,
 *            x = x^- + K y,  P = (I - K H) P^- ,  H = [1 0]
 *
 * Zero means the poll yielded no sample. Keep the last output and measure
 * dt between valid observations.
 */
uint16_t SR04_KalmanFilter(uint16_t measCm)
{
	/* Kalman filter state (persists across calls, scoped to this function):
	 * distance (cm), velocity (cm/s), covariance P, last-step timestamp. */
	static float g_SR04KFD;
	static float g_SR04KFV;
	static float g_SR04KFP00;
	static float g_SR04KFP01;
	static float g_SR04KFP11;
	static uint32_t g_SR04KFLastMs;
	static uint8_t g_SR04KFInit;
	static uint16_t result;

	uint32_t now;
	float dt;
	float d_pred;
	float p00;
	float p01;
	float p11;
	float y;
	float s;
	float k0;
	float k1;

	if (measCm == 0U)
		return result;

	now = CmtSysTim_GetMs();
	dt = (float)(now - g_SR04KFLastMs) / 1000.0f;
	g_SR04KFLastMs = now;

	/* Seed on first use, or re-seed when the gap is too long for the CV
	   model to still be meaningful. */
	if ((g_SR04KFInit == 0U) || (dt > SR04_KF_MAX_DT_S))
	{
		g_SR04KFD    = (float)measCm;
		g_SR04KFV    = 0.0f;
		g_SR04KFP00  = SR04_KF_INIT_P00;
		g_SR04KFP01  = 0.0f;
		g_SR04KFP11  = SR04_KF_INIT_P11;
		g_SR04KFInit = 1U;
		result = measCm;
		return result;
	}

	/* ---- Predict (constant velocity) ---- */
	d_pred = g_SR04KFD + g_SR04KFV * dt;

	/* P = F P F^T + Q, expanded by hand for the symmetric upper triangle.
	   Q = q * [dt^4/4, dt^3/2; dt^3/2, dt^2]. */
	p00 = g_SR04KFP00 + 2.0f * dt * g_SR04KFP01 +
		  dt * dt * g_SR04KFP11 +
		  SR04_KF_Q * (0.25f * dt * dt * dt * dt);
	p01 = g_SR04KFP01 + dt * g_SR04KFP11 +
		  SR04_KF_Q * (0.5f * dt * dt * dt);
	p11 = g_SR04KFP11 + SR04_KF_Q * (dt * dt);

	/* ---- Update (H = [1 0]) ---- */
	y = (float)measCm - d_pred;
	s = p00 + SR04_KF_R;
	k0 = p00 / s;
	k1 = p01 / s;

	g_SR04KFD = d_pred + k0 * y;
	g_SR04KFV = g_SR04KFV + k1 * y;

	/* P = (I - K H) P^- (upper triangle) */
	g_SR04KFP00 = (1.0f - k0) * p00;
	g_SR04KFP01 = (1.0f - k0) * p01;
	g_SR04KFP11 = p11 - k1 * p01;

	/* Round to nearest cm, clamped to a valid distance. */
	if (g_SR04KFD <= 0.0f)
	{
		result = 0U;
	}
	else if (g_SR04KFD >= 65535.0f)
	{
		result = 65535U;
	}
	else
	{
		result = (uint16_t)(g_SR04KFD + 0.5f);
	}

	return result;
}
