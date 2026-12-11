/* ultrasonic.h — RCWL-1601 / HC-SR04 distance sensor, non-blocking
 *   TRIG = PD14 (D10), ECHO = PD15 (D9), power the sensor from 3V3
 *   TIM5 = 1 MHz free-running timestamp, EXTI15 times the echo pulse */
#ifndef ULTRASONIC_H
#define ULTRASONIC_H

void  US_init(void);
void  US_trigger(void);        // start a reading; call every ~60 ms
float US_distance_cm(void);    // latest distance in cm, or -1 if nothing in range

#endif
