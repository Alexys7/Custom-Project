/* ultrasonic.c — measures the echo pulse width with an interrupt so the
 * 200 Hz balance loop never waits on the sensor. */
#include "main.h"
#include "sensor1.h"

#define TRIG_PIN      14
#define ECHO_PIN      15
#define ECHO_TIMEOUT  30000U          // us: no echo by then = nothing in range

static volatile uint32_t trig_us = 0, rise_us = 0;
static volatile uint8_t  waiting = 0;
static volatile float    dist_cm = -1.0f;

void US_init(void) {
   RCC->AHB2ENR  |= RCC_AHB2ENR_GPIODEN;
   RCC->APB1ENR1 |= RCC_APB1ENR1_TIM5EN;
   RCC->APB2ENR  |= RCC_APB2ENR_SYSCFGEN;

   // PD14 = TRIG output (low), PD15 = ECHO input with pull-down
   GPIOD->MODER &= ~(GPIO_MODER_MODE14 | GPIO_MODER_MODE15);
   GPIOD->MODER |=  (1 << GPIO_MODER_MODE14_Pos);
   GPIOD->BRR    =  (1 << TRIG_PIN);
   GPIOD->PUPDR &= ~GPIO_PUPDR_PUPD15;
   GPIOD->PUPDR |=  (2 << GPIO_PUPDR_PUPD15_Pos);

   // TIM5: 32-bit counter ticking every 1 us (16 MHz / 16)
   TIM5->PSC = 15;
   TIM5->ARR = 0xFFFFFFFF;
   TIM5->EGR = TIM_EGR_UG;
   TIM5->CR1 |= TIM_CR1_CEN;

   // EXTI15 <- PD15, interrupt on both edges of the echo pulse
   SYSCFG->EXTICR[3] &= ~SYSCFG_EXTICR4_EXTI15;
   SYSCFG->EXTICR[3] |=  SYSCFG_EXTICR4_EXTI15_PD;
   EXTI->RTSR1 |= EXTI_RTSR1_RT15;
   EXTI->FTSR1 |= EXTI_FTSR1_FT15;
   EXTI->PR1    = EXTI_PR1_PIF15;
   EXTI->IMR1  |= EXTI_IMR1_IM15;
   NVIC->ISER[EXTI15_10_IRQn >> 5] |= (1 << (EXTI15_10_IRQn & 0x1F));
}

void US_trigger(void) {
   if (waiting) {
      if (TIM5->CNT - trig_us < ECHO_TIMEOUT) return;   // still measuring
      dist_cm = -1.0f;                                  // timed out: nothing there
   }
   GPIOD->BSRR = (1 << TRIG_PIN);                       // 12 us trigger pulse
   uint32_t t0 = TIM5->CNT;
   while (TIM5->CNT - t0 < 12) ;
   GPIOD->BRR = (1 << TRIG_PIN);
   trig_us = TIM5->CNT;
   waiting = 1;
}

void EXTI15_10_IRQHandler(void) {
   if (EXTI->PR1 & EXTI_PR1_PIF15) {
      EXTI->PR1 = EXTI_PR1_PIF15;
      uint32_t now = TIM5->CNT;
      if (GPIOD->IDR & (1 << ECHO_PIN)) {
         rise_us = now;                                 // echo pulse started
      } else if (waiting) {
         float d = (float)(now - rise_us) / 58.0f;      // 58 us per cm, round trip
         dist_cm = (d > 2.0f && d < 400.0f) ? d : -1.0f;
         waiting = 0;
      }
   }
}

float US_distance_cm(void) {
   return dist_cm;
}
