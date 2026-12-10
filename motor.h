/* motor.h — L298N: ENA=PA6 ENB=PA7 (TIM3 PWM), IN1..IN4 = PD0..PD3 */
#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>

#define PWM_MAX   7999      // TIM3 ARR: 16 MHz / 8000 = 2 kHz
#define DEADBAND  2400      // PWM where TT motors start turning: measure with MOTOR_TEST

void motors_init(void);
void motors_set(int32_t cmd);      // +/-PWM_MAX, + = forward, adds DEADBAND
void motors_set_raw(int32_t cmd);  // +/-PWM_MAX, no deadband compensation
void motors_stop(void);            // coast

#endif
