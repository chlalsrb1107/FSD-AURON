#include "wiper.h"
#include "S32K144.h"
#include <stdbool.h>

#define BIT(n) (1u << (n))
enum {
    WIPER_PWM_PIN = 8, PARK_US = 1100, FAR_US = 1900, PERIOD_MS = 20, PARK_SETTLE_MS = 300,
    LOW_STEP_US = 8, HIGH_STEP_US = 16, US_PER_MS = 1000, FTM_COUNTS_PER_US = 3
};

volatile enum WiperMode wiper_mode = WIPER_OFF;
volatile uint16_t wiper_pulse_us;
static uint32_t last_sweep_ms, last_motion_ms;
static bool outward = true;

void wiper_init(void)
{
    /* Week 6/11: FIRCDIV1 = 48 MHz / 8. Preserve FIRCDIV2 for ADC, UART and LPIT. */
    SCG->FIRCDIV = (SCG->FIRCDIV & ~SCG_FIRCDIV_FIRCDIV1_MASK) |
                   SCG_FIRCDIV_FIRCDIV1(4);
    PCC->PCCn[PCC_PORTB_INDEX] |= PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_FTM3_INDEX] &= ~PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_FTM3_INDEX] = PCC_PCCn_PCS(3) | PCC_PCCn_CGC_MASK;

    /* 6 MHz / 2 = 3 MHz, 60,000 counts in 20 ms (50 Hz). */
    FTM3->SC = FTM_SC_PWMEN0_MASK | FTM_SC_PS(1);
    /* Keep a debugger halt from stretching a servo pulse while it is HIGH. */
    FTM3->CONF = (FTM3->CONF & ~FTM_CONF_BDMMODE_MASK) | FTM_CONF_BDMMODE(3);
    FTM3->CNTIN = 0;
    FTM3->CNT = 0;
    FTM3->MOD = PERIOD_MS * US_PER_MS * FTM_COUNTS_PER_US - 1u;
    FTM3->CONTROLS[0].CnSC = FTM_CnSC_MSB_MASK | FTM_CnSC_ELSB_MASK;
    FTM3->CONTROLS[0].CnV = 0;
    PORTB->PCR[WIPER_PWM_PIN] = PORT_PCR_MUX(2);
    FTM3->SC |= FTM_SC_CLKS(3);
}

void wiper_cycle_mode(void)
{
    wiper_mode = (enum WiperMode)((wiper_mode + 1u) % 3u);
}

void wiper_service(uint32_t now)
{
    if (now - last_sweep_ms < PERIOD_MS) return;
    last_sweep_ms = now;
    const enum WiperMode mode = wiper_mode;
    const unsigned step = mode == WIPER_LOW ? LOW_STEP_US : HIGH_STEP_US;
    unsigned pulse = wiper_pulse_us;
    if (pulse == 0u) {
        if (mode == WIPER_OFF) return;
        pulse = PARK_US;
        outward = true;
    } else if (mode == WIPER_OFF && pulse == PARK_US) {
        if (now - last_motion_ms < PARK_SETTLE_MS) return;
        pulse = 0u;
    } else if (mode == WIPER_OFF || !outward) {
        pulse = pulse > PARK_US + step ? pulse - step : PARK_US;
        if (pulse == PARK_US) outward = true;
    } else {
        pulse = pulse + step < FAR_US ? pulse + step : FAR_US;
        if (pulse == FAR_US) outward = false;
    }
    if (pulse != wiper_pulse_us) {
        last_motion_ms = now;
        wiper_pulse_us = (uint16_t)pulse;
        FTM3->CONTROLS[0].CnV = pulse * FTM_COUNTS_PER_US;
    }
}
