#ifndef ROBOT_BOARD_H
#define ROBOT_BOARD_H

#include <stdbool.h>
#include <stdint.h>

/* Set up L298N outputs with ENA/ENB off, the green LED, blue button and TIM2. */
bool Board_Init(void);
uint32_t Board_Micros(void);
bool Board_ButtonPressed(void);  /* One event per debounced button click. */
void Board_SetLed(bool on);

/* Refresh at 200 Hz. Positive means forward for BOTH wheels.
 * Wire channel A to the left motor and channel B to the right.
 * Swap the two leads of a motor if it turns the wrong way on the stand.
 */
void Board_SetMotor(float left, float right);
void Board_StopMotors(void);

#endif
