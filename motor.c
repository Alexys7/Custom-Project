/* motor.c — two TT gearmotors through one L298N */
#include "main.h"
#include "motor.h"

void motors_init(void) {
   RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIODEN;
   RCC->APB1ENR1 |= RCC_APB1ENR1_TIM3EN;

   // PA6 = TIM3_CH1 (ENA), PA7 = TIM3_CH2 (ENB), AF2
   GPIOA->MODER  &= ~(GPIO_MODER_MODE6 | GPIO_MODER_MODE7);
   GPIOA->MODER  |=  (2 << GPIO_MODER_MODE6_Pos) | (2 << GPIO_MODER_MODE7_Pos);
   GPIOA->AFR[0] &= ~(GPIO_AFRL_AFSEL6 | GPIO_AFRL_AFSEL7);
   GPIOA->AFR[0] |=  (2 << GPIO_AFRL_AFSEL6_Pos) | (2 << GPIO_AFRL_AFSEL7_Pos);

   // PD0..PD3 = IN1..IN4 outputs, start low
   GPIOD->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE1 | GPIO_MODER_MODE2 | GPIO_MODER_MODE3);
   GPIOD->MODER |=  (1 << GPIO_MODER_MODE0_Pos) | (1 << GPIO_MODER_MODE1_Pos) |
                    (1 << GPIO_MODER_MODE2_Pos) | (1 << GPIO_MODER_MODE3_Pos);
   GPIOD->BSRR = GPIO_BSRR_BR0 | GPIO_BSRR_BR1 | GPIO_BSRR_BR2 | GPIO_BSRR_BR3;

   TIM3->PSC   = 0;
   TIM3->ARR   = PWM_MAX;
   TIM3->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                 (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;   // PWM mode 1
   TIM3->CCR1  = 0;
   TIM3->CCR2  = 0;
   TIM3->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;
   TIM3->EGR   = TIM_EGR_UG;                                     // load preloads
   TIM3->CR1  |= TIM_CR1_ARPE | TIM_CR1_CEN;
}

void motors_set_raw(int32_t cmd) {
   if (cmd >  PWM_MAX) cmd =  PWM_MAX;
   if (cmd < -PWM_MAX) cmd = -PWM_MAX;
   if (cmd >= 0) {     // forward: IN1=1 IN2=0, IN3=1 IN4=0
      GPIOD->BSRR = GPIO_BSRR_BS0 | GPIO_BSRR_BR1 | GPIO_BSRR_BS2 | GPIO_BSRR_BR3;
   } else {            // reverse
      GPIOD->BSRR = GPIO_BSRR_BR0 | GPIO_BSRR_BS1 | GPIO_BSRR_BR2 | GPIO_BSRR_BS3;
      cmd = -cmd;
   }
   TIM3->CCR1 = cmd;
   TIM3->CCR2 = cmd;
}

void motors_set(int32_t cmd) {
   if (cmd > 0)      cmd += DEADBAND;
   else if (cmd < 0) cmd -= DEADBAND;
   motors_set_raw(cmd);
}

void motors_stop(void) {
   TIM3->CCR1 = 0;
   TIM3->CCR2 = 0;
}
