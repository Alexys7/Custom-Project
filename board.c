#include "board.h"
#include "stm32l4a6xx.h"
#include <math.h>

/* Partner wiring: TIM3_CH1/CH2 drive ENA/ENB and PD0..PD3 drive IN1..IN4.
 * TIM1 has no external pin. Its compare pulses start TIM3 one pulse at a time.
 * TIM1 stops after 24 periods. TIM3 then finishes its last pulse and stays low.
 * The 200 Hz control loop renews the burst after each successful update.
 */
enum {
    PWM_HZ = 2000U,
    BURST_PERIODS = 24U,
    LED_PIN = 7U,
    BUTTON_PIN = 13U,
    BUTTON_DEBOUNCE_US = 20000U
};
static uint32_t period_ticks, pulse_ticks;
static bool button_idle, button_raw, button_stable;
static uint32_t button_change_us;

static void pin_mode(GPIO_TypeDef *port, unsigned pin, unsigned mode)
{
    uint32_t shift = pin * 2U;
    port->PUPDR &= ~(3UL << shift);
    port->OTYPER &= ~(1UL << pin);
    port->MODER = (port->MODER & ~(3UL << shift)) | (mode << shift);
}

static uint32_t timer_clock(unsigned ppre_shift)
{
    unsigned ppre = (RCC->CFGR >> ppre_shift) & 7U;
    return ppre < 4U ? SystemCoreClock : SystemCoreClock >> (ppre - 4U);
}

void Board_StopMotors(void)
{
    /* External 10 kOhm pulldowns hold ENA/ENB low while the pins are reset
     * or their output drivers are disabled. This may run before Board_Init.
     */
    if (RCC->APB1ENR1 & RCC_APB1ENR1_TIM3EN) {
        TIM3->CCER = 0U;
        TIM3->SMCR = 0U;
        TIM3->CR1 &= ~TIM_CR1_CEN;
    }
    if (RCC->APB2ENR & RCC_APB2ENR_TIM1EN) {
        TIM1->CR1 &= ~TIM_CR1_CEN;
    }
    if (RCC->AHB2ENR & RCC_AHB2ENR_GPIODEN) {
        GPIOD->BRR = 0x000fU;
    }
}

bool Board_Init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_GPIODEN;
    (void)RCC->AHB2ENR;
    GPIOC->BRR = 1U << LED_PIN;
    pin_mode(GPIOC, LED_PIN, 1U);
    pin_mode(GPIOC, BUTTON_PIN, 0U);

    const uint32_t apb1 = timer_clock(RCC_CFGR_PPRE1_Pos);
    const uint32_t apb2 = timer_clock(RCC_CFGR_PPRE2_Pos);
    const uint32_t master_period = apb2 / PWM_HZ;
    period_ticks = apb1 / PWM_HZ;
    if (apb1 < 1000000U || apb1 % 1000000U != 0U || apb2 % PWM_HZ != 0U ||
        period_ticks < 4U || period_ticks > 65536U ||
        master_period < 4U || master_period > 65536U) {
        return false;
    }
    /* Complete each TIM3 cycle 2 us before the next trigger to allow clock
     * synchronization. Commands through the normal 80% duty limit are exact
     * to one timer tick. Above about 99.5%, the physical duty saturates.
     */
    pulse_ticks = period_ticks - 2U * (apb1 / 1000000U);

    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN | RCC_APB1ENR1_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    RCC->APB1RSTR1 |= RCC_APB1RSTR1_TIM2RST | RCC_APB1RSTR1_TIM3RST;
    RCC->APB1RSTR1 &= ~(RCC_APB1RSTR1_TIM2RST | RCC_APB1RSTR1_TIM3RST);
    RCC->APB2RSTR |= RCC_APB2RSTR_TIM1RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_TIM1RST;

    DBGMCU->APB2FZ &= ~DBGMCU_APB2FZ_DBG_TIM1_STOP;
    DBGMCU->APB1FZR1 &= ~(DBGMCU_APB1FZR1_DBG_TIM2_STOP | DBGMCU_APB1FZR1_DBG_TIM3_STOP);
    TIM2->PSC = apb1 / 1000000U - 1U;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CR1 = TIM_CR1_CEN;
    button_idle = (GPIOC->IDR & (1U << BUTTON_PIN)) != 0U;
    button_raw = button_stable = button_idle;
    button_change_us = Board_Micros();

    /* Compare pulse (MMS=011) on each CC1 match, including matches before
     * the repetition counter expires. No TIM1 pin is enabled.
     */
    TIM1->CR1 = TIM_CR1_OPM | TIM_CR1_ARPE;
    TIM1->ARR = master_period - 1U;
    TIM1->RCR = BURST_PERIODS - 1U;
    TIM1->CCR1 = 1U;
    TIM1->CR2 = 3U << TIM_CR2_MMS_Pos;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0U;

    /* Both outputs use PWM mode 2: with CCR > 0, CNT=0 is always off. */
    TIM3->CR1 = TIM_CR1_OPM | TIM_CR1_ARPE;
    TIM3->ARR = pulse_ticks - 1U;
    TIM3->CCR1 = TIM3->CCR2 = pulse_ticks;
    TIM3->CCMR1 = (7U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                  (7U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0U;

    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((15UL << 24) | (15UL << 28))) |
                    (2UL << 24) | (2UL << 28);
    pin_mode(GPIOA, 6U, 2U);   /* PA6 TIM3_CH1, ENA */
    pin_mode(GPIOA, 7U, 2U);   /* PA7 TIM3_CH2, ENB */
    GPIOD->BRR = 0x000fU;
    for (unsigned i = 0; i < 4U; ++i) pin_mode(GPIOD, i, 1U);
    return true;
}

uint32_t Board_Micros(void)
{
    return TIM2->CNT;
}

bool Board_ButtonPressed(void)
{
    /* Start with B1 released. Require a full press and release, including
     * debounce on both edges. Holding B1 during reset cannot arm on release.
     */
    bool raw = (GPIOC->IDR & (1U << BUTTON_PIN)) != 0U;
    uint32_t now = Board_Micros();
    if (raw != button_raw) {
        button_raw = raw;
        button_change_us = now;
    }
    if (button_stable == raw || now - button_change_us < BUTTON_DEBOUNCE_US) {
        return false;
    }
    button_stable = raw;
    return raw == button_idle;
}

void Board_SetLed(bool on)
{
    GPIOC->BSRR = 1UL << (on ? LED_PIN : LED_PIN + 16U);
}

static uint32_t pwm_compare(float command)
{
    const float magnitude = fminf(fabsf(command), 1.0f);
    uint32_t active = (uint32_t)(magnitude * (float)period_ticks + 0.5f);
    if (active >= pulse_ticks) active = pulse_ticks - 1U;
    return pulse_ticks - active;
}

void Board_SetMotor(float left, float right)
{
    Board_StopMotors();
    if (!isfinite(left) || !isfinite(right) || (left == 0.0f && right == 0.0f)) return;

    uint32_t dirs = (left >= 0.0f ? 1UL : 2UL) | (right >= 0.0f ? 4UL : 8UL);
    GPIOD->BSRR = dirs | ((0x0fUL ^ dirs) << 16);
    TIM3->CCR1 = pwm_compare(left);
    TIM3->CCR2 = pwm_compare(right);
    TIM3->EGR = TIM_EGR_UG; /* Reset both pulse phase and compare values. */
    TIM1->EGR = TIM_EGR_UG; /* Reload the 24-period burst counter. */
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM3->SMCR = 6U << TIM_SMCR_SMS_Pos; /* Trigger mode on ITR0 (TIM1_TRGO). */
    TIM1->CR1 |= TIM_CR1_CEN;
}
