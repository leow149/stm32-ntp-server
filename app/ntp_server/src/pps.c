/* SPDX-License-Identifier: Apache-2.0 */
/* TIM2 input capture of the GPS PPS edge, paired with a snapshot of the ETH PTP time. */
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <stm32_ll_bus.h>
#include <stm32_ll_gpio.h>

#include "pps.h"

/* TIMEPULSE on PA3 (A0) -> TIM2_CH4 capture, 275 MHz timer clock */
K_MSGQ_DEFINE(pps_q, sizeof(struct pps_evt), 4, 4);

static void tim2_isr(const void *arg)
{
	struct pps_evt e;
	uint32_t s2;

	ARG_UNUSED(arg);
	if ((TIM2->SR & TIM_SR_CC4IF) == 0U) {
		TIM2->SR = 0U;
		return;
	}
	e.cap = TIM2->CCR4;
	e.ms = k_uptime_get_32();
	e.c1 = TIM2->CNT;
	e.s = ETH->MACSTSR;
	e.ns = ETH->MACSTNR;
	s2 = ETH->MACSTSR;
	e.c2 = TIM2->CNT;
	if (s2 != e.s) { /* second rolled over between reads */
		e.s = s2;
		e.ns = ETH->MACSTNR;
		e.c2 = TIM2->CNT;
	}
	(void)k_msgq_put(&pps_q, &e, K_NO_WAIT);
}

int pps_init(void)
{
	LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOA);
	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_3, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_3, LL_GPIO_AF_1);
	/* no pull: on the F10T board TIMEPULSE doubles as SAFEBOOT_N */
	LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_3, LL_GPIO_PULL_NO);

	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);
	TIM2->CR1 = 0U;
	TIM2->PSC = 0U;
	TIM2->ARR = 0xFFFFFFFFU;
	TIM2->CCMR2 = (1U << TIM_CCMR2_CC4S_Pos) | (2U << TIM_CCMR2_IC4F_Pos);
	TIM2->CCER = TIM_CCER_CC4E;
	TIM2->EGR = TIM_EGR_UG;
	TIM2->SR = 0U;
	TIM2->DIER = TIM_DIER_CC4IE;
	IRQ_CONNECT(TIM2_IRQn, 0, tim2_isr, NULL, 0);
	irq_enable(TIM2_IRQn);
	TIM2->CR1 = TIM_CR1_CEN;
	return 0;
}

int pps_get(struct pps_evt *e, k_timeout_t t)
{
	return k_msgq_get(&pps_q, e, t);
}
