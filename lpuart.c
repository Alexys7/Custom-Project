/* uart.c — LPUART1 on PG7 (TX) / PG8 (RX), same port as EE 329 A7 */
#include "main.h"
#include "lpuart.h"

#define TXBUF 512
static char txq[TXBUF];
static volatile uint16_t head = 0, tail = 0;

void uart_init(void) {
   RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
   PWR->CR2      |= PWR_CR2_IOSV;                 // power PG[15:2]
   RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOGEN;
   RCC->APB1ENR2 |= RCC_APB1ENR2_LPUART1EN;

   GPIOG->MODER  &= ~(GPIO_MODER_MODE7 | GPIO_MODER_MODE8);
   GPIOG->MODER  |=  (2 << GPIO_MODER_MODE7_Pos) | (2 << GPIO_MODER_MODE8_Pos);
   GPIOG->AFR[0] &= ~GPIO_AFRL_AFSEL7;
   GPIOG->AFR[0] |=  (8 << GPIO_AFRL_AFSEL7_Pos);  // AF8 = LPUART1
   GPIOG->AFR[1] &= ~GPIO_AFRH_AFSEL8;
   GPIOG->AFR[1] |=  (8 << GPIO_AFRH_AFSEL8_Pos);

   LPUART1->CR1 &= ~USART_CR1_UE;
   LPUART1->BRR  = 35556;                          // 256 * 16 MHz / 115200
   LPUART1->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void uart_poll(void) {
   if (head != tail && (LPUART1->ISR & USART_ISR_TXE)) {
      LPUART1->TDR = txq[tail];
      tail = (tail + 1) % TXBUF;
   }
}

void uart_flush(void) {
   while (head != tail) uart_poll();
}

void uart_puts(const char *s) {
   while (*s) {
      uint16_t next = (head + 1) % TXBUF;
      if (next == tail) return;                    // full: drop the rest
      txq[head] = *s++;
      head = next;
   }
}

void uart_put_int(int32_t v) {
   char s[12];
   int i = 11;
   uint32_t u = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
   s[i] = '\0';
   do { s[--i] = '0' + (u % 10); u /= 10; } while (u);
   if (v < 0) s[--i] = '-';
   uart_puts(&s[i]);
}

void uart_put_f2(float x) {
   int32_t v = (int32_t)(x * 100.0f + (x >= 0 ? 0.5f : -0.5f));
   if (v < 0) { uart_puts("-"); v = -v; }
   uart_put_int(v / 100);
   uart_puts((v % 100) < 10 ? ".0" : ".");
   uart_put_int(v % 100);
}

int uart_getc(void) {
   if (LPUART1->ISR & USART_ISR_ORE) LPUART1->ICR = USART_ICR_ORECF;
   if (LPUART1->ISR & USART_ISR_RXNE) return (int)(LPUART1->RDR & 0xFF);
   return -1;
}
