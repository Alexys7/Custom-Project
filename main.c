/* main.c — EE 329-style two-wheel self-balancing robot, Nucleo-L4A6ZG
 *
 *   GY-521 (MPU-6050) : I2C1  PB8 SCL, PB9 SDA
 *   L298N             : PA6 ENA, PA7 ENB (TIM3 PWM), PD0..PD3 IN1..IN4
 *   Serial terminal   : ST-LINK COM port, 115200 8N1 (LPUART1)
 *   Control loop      : TIM2 interrupt, 200 Hz
 *
 * Bring-up: set MOTOR_TEST 1 first (wheels off the ground), then 0 to balance.
 * Live tuning keys in the terminal:  P/p Kp   I/i Ki   D/d Kd   S/s setpoint
 */
#include "main.h"
#include <math.h>
#include "i2c.h"
#include "imu.h"
#include "motor.h"
#include "lpuart.h"

#define MOTOR_TEST   1        // 1 = direction / deadband test (wheels OFF the ground)

#define LOOP_HZ      200
#define DT           (1.0f / LOOP_HZ)
#define ALPHA        0.98f    // complementary filter: weight on gyro
#define TIP_LIMIT    45.0f    // deg past setpoint: fallen, motors off
#define ARM_WINDOW   3.0f     // deg: hold this close to upright...
#define ARM_TICKS    100      // ...for 0.5 s to start balancing
#define I_LIMIT      20.0f    // anti-windup clamp on integral (deg*s)

static float Kp = 300.0f;     // PWM counts per degree
static float Ki = 0.0f;       // PWM counts per degree*second
static float Kd = 0.0f;       // PWM counts per degree/second
static float setpoint = 0.0f; // balance angle, trim with S/s

static volatile uint8_t tick = 0;

void SystemClock_Config(void);
static void loop_timer_init(void);
static void handle_keys(void);
static void motor_test(void);

int main(void) {
   HAL_Init();
   SystemClock_Config();                // 16 MHz MSI
   uart_init();
   motors_init();
   I2C1_init();

   uart_puts("\r\n== EE 329 balance bot ==\r\n");
   uart_flush();

#if MOTOR_TEST
   motor_test();                        // runs without the IMU; never returns
#endif

   if (IMU_init() != 0) {
      uart_puts("MPU-6050 not found: check VCC, GND, SCL=PB8, SDA=PB9\r\n");
      uart_flush();
      while (1) ;
   }
   uart_puts("gyro calibration: keep the robot still...\r\n");
   uart_flush();
   IMU_calibrate();

   float acc, rate, angle, err, u = 0.0f, integral = 0.0f;
   uint8_t  armed = 0;
   uint16_t upright = 0, print_div = 0;

   IMU_read(&acc, &rate);
   angle = acc;                         // seed the filter
   uart_puts("ready. hold upright to arm.  keys: P/p I/i D/d S/s\r\n");
   loop_timer_init();

   while (1) {
      uart_poll();
      handle_keys();
      if (!tick) continue;
      tick = 0;

      if (IMU_read(&acc, &rate) != 0) {             // sensor fault: safe stop
         motors_stop();
         armed = 0; upright = 0;
         uart_puts("IMU read error\r\n");
         continue;
      }
      angle = ALPHA * (angle + rate * DT) + (1.0f - ALPHA) * acc;
      err = angle - setpoint;                        // + = leaning forward

      if (!armed) {
         motors_stop();
         u = 0.0f;
         if (fabsf(err) < ARM_WINDOW) {
            if (++upright >= ARM_TICKS) { armed = 1; integral = 0.0f; }
         } else {
            upright = 0;
         }
      } else if (fabsf(err) > TIP_LIMIT) {           // fell over
         motors_stop();
         u = 0.0f;
         armed = 0; upright = 0;
      } else {
         integral += err * DT;
         if (integral >  I_LIMIT) integral =  I_LIMIT;
         if (integral < -I_LIMIT) integral = -I_LIMIT;
         u = Kp * err + Ki * integral + Kd * rate;   // lean forward -> drive forward
         motors_set((int32_t)u);
      }

      if (++print_div >= LOOP_HZ / 10) {             // 10 Hz status line
         print_div = 0;
         uart_puts("ang ");  uart_put_f2(angle);
         uart_puts(" u ");   uart_put_int((int32_t)u);
         uart_puts(armed ? " ARMED" : " off  ");
         uart_puts(" | Kp "); uart_put_int((int32_t)Kp);
         uart_puts(" Ki ");   uart_put_int((int32_t)Ki);
         uart_puts(" Kd ");   uart_put_f2(Kd);
         uart_puts(" sp ");   uart_put_f2(setpoint);
         uart_puts("\r\n");
      }
   }
}

/* ---------- TIM2: 200 Hz control tick (same pattern as A4) ---------- */
static void loop_timer_init(void) {
   RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
   TIM2->PSC   = 0;
   TIM2->ARR   = (16000000 / LOOP_HZ) - 1;
   TIM2->DIER |= TIM_DIER_UIE;
   TIM2->SR   &= ~TIM_SR_UIF;
   NVIC->ISER[0] |= (1 << (TIM2_IRQn & 0x1F));
   __enable_irq();
   TIM2->CR1  |= TIM_CR1_CEN;
}

void TIM2_IRQHandler(void) {
   if (TIM2->SR & TIM_SR_UIF) {
      TIM2->SR &= ~TIM_SR_UIF;
      tick = 1;                           // work happens in main, ISR stays short
   }
}

/* ---------- live tuning from the serial terminal ---------- */
static void handle_keys(void) {
   switch (uart_getc()) {
      case 'P': Kp += 25.0f;  break;
      case 'p': Kp -= 25.0f;  break;
      case 'I': Ki += 50.0f;  break;
      case 'i': Ki -= 50.0f;  break;
      case 'D': Kd += 0.5f;   break;
      case 'd': Kd -= 0.5f;   break;
      case 'S': setpoint += 0.1f; break;
      case 's': setpoint -= 0.1f; break;
      default:  return;
   }
   if (Kp < 0) Kp = 0;
   if (Ki < 0) Ki = 0;
   if (Kd < 0) Kd = 0;
}

/* ---------- motor test: check direction, find DEADBAND ---------- */
static void motor_test(void) {
   uart_puts("MOTOR TEST: wheels must spin FORWARD on +PWM.\r\n");
   uart_puts("Note the PWM where each wheel starts turning -> DEADBAND.\r\n");
   while (1) {
      for (int32_t dir = 1; dir >= -1; dir -= 2) {
         for (int32_t pwm = 0; pwm <= PWM_MAX / 2; pwm += 400) {
            motors_set_raw(dir * pwm);
            uart_puts("pwm "); uart_put_int(dir * pwm); uart_puts("\r\n");
            uart_flush();
            HAL_Delay(400);
         }
         motors_stop();
         HAL_Delay(1500);
      }
   }
}

/* ---------- 16 MHz from MSI, no PLL (matches A9 I2C timing) ---------- */
void SystemClock_Config(void) {
   RCC_OscInitTypeDef osc = {0};
   RCC_ClkInitTypeDef clk = {0};

   if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
      Error_Handler();

   osc.OscillatorType      = RCC_OSCILLATORTYPE_MSI;
   osc.MSIState            = RCC_MSI_ON;
   osc.MSICalibrationValue = 0;
   osc.MSIClockRange       = RCC_MSIRANGE_8;          // 16 MHz
   osc.PLL.PLLState        = RCC_PLL_NONE;
   if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

   clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                        RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
   clk.SYSCLKSource   = RCC_SYSCLKSOURCE_MSI;
   clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
   clk.APB1CLKDivider = RCC_HCLK_DIV1;
   clk.APB2CLKDivider = RCC_HCLK_DIV1;
   if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK) Error_Handler();
}

void Error_Handler(void) {
   __disable_irq();
   TIM3->CCR1 = 0;                        // motors off
   TIM3->CCR2 = 0;
   while (1) ;
}
