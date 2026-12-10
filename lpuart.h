/* uart.h — LPUART1 to the ST-LINK virtual COM port, 115200 8N1, non-blocking TX */
#ifndef UART_H
#define UART_H
#include <stdint.h>

void uart_init(void);
void uart_poll(void);              // call constantly: sends one queued char if ready
void uart_flush(void);             // block until queue empty
void uart_puts(const char *s);     // queue a string (drops if queue full)
void uart_put_int(int32_t v);
void uart_put_f2(float x);         // 2 decimal places, no printf float needed
int  uart_getc(void);              // received char, or -1

#endif
