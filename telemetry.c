#include "telemetry.h"
#include "board.h"
#include "stm32l4a6xx.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

enum {
    BAUD = 115200U,
    HSI_HZ = 16000000U,
    FIELD_COUNT = 14U,
    /* "R1", comma + 10-digit timestamp, 14 comma + signed 32-bit fields, CRLF. */
    FRAME_MAX = 2U + 11U + FIELD_COUNT * 12U + 2U
};

static char frame[FRAME_MAX];
static volatile uint32_t tx_length;
static uint32_t tx_offset;  /* owned by ISR while tx_length is nonzero */
static bool port_ready;
static bool csv_output;

bool telemetry_init(void)
{
    NVIC_DisableIRQ(LPUART1_IRQn);
    port_ready = false;
    csv_output = false;
    tx_length = 0U;
    /* PG7's separate I/O bank uses the board's 3.3 V VDDIO2 supply. */
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOGEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    RCC->APB1ENR2 |= RCC_APB1ENR2_LPUART1EN;
    (void)RCC->APB1ENR2;
    PWR->CR2 |= PWR_CR2_IOSV;

    /* The project runs on HSI16. Select it explicitly as the UART kernel
     * clock, independently of APB prescalers. */
    RCC->CR |= RCC_CR_HSION;
    uint32_t start = Board_Micros();
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
        if (Board_Micros() - start >= 2000U) {
            return false;
        }
    }
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_LPUART1SEL) | RCC_CCIPR_LPUART1SEL_1;
    RCC->APB1RSTR2 |= RCC_APB1RSTR2_LPUART1RST;
    RCC->APB1RSTR2 &= ~RCC_APB1RSTR2_LPUART1RST;

    /* ST-LINK virtual COM port, PG7 TX and PG8 RX, AF8. */
    GPIOG->AFR[0] = (GPIOG->AFR[0] & ~(15UL << 28)) | (8UL << 28);
    GPIOG->AFR[1] = (GPIOG->AFR[1] & ~15UL) | 8UL;
    GPIOG->OTYPER &= ~((1UL << 7) | (1UL << 8));
    GPIOG->PUPDR = (GPIOG->PUPDR & ~(15UL << 14)) | (5UL << 14);
    GPIOG->MODER = (GPIOG->MODER & ~(15UL << 14)) | (10UL << 14);
    LPUART1->BRR = (HSI_HZ * 256UL + BAUD / 2U) / BAUD;
    LPUART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    start = Board_Micros();
    const uint32_t ack = USART_ISR_TEACK | USART_ISR_REACK;
    while ((LPUART1->ISR & ack) != ack) {
        if (Board_Micros() - start >= 2000U) {
            LPUART1->CR1 = 0U;
            return false;
        }
    }
    NVIC_ClearPendingIRQ(LPUART1_IRQn);
    NVIC_SetPriority(LPUART1_IRQn, (1U << __NVIC_PRIO_BITS) - 1U);
    NVIC_EnableIRQ(LPUART1_IRQn);
    port_ready = true;
    return true;
}

static char *append_unsigned(char *out, uint32_t value)
{
    char digits[10];
    unsigned count = 0U;
    do {
        digits[count++] = (char)('0' + value % 10U);
        value /= 10U;
    } while (value != 0U);
    while (count != 0U) {
        *out++ = digits[--count];
    }
    return out;
}

static char *append_field(char *out, int32_t value)
{
    *out++ = ',';
    uint32_t magnitude = (uint32_t)value;
    if (value < 0) {
        *out++ = '-';
        magnitude = 0U - magnitude;
    }
    return append_unsigned(out, magnitude);
}

/* Input validation in encode_frame bounds all products well inside int32_t. */
static int32_t scaled(float value, float multiplier)
{
    float product = value * multiplier;
    return (int32_t)(product + (product < 0.0f ? -0.5f : 0.5f));
}

static uint32_t encode_frame(uint32_t ms, const Balance *b,
                             const volatile ImuSample *imu, bool imu_ok,
                             const volatile EncoderSample *enc, bool enc_ok)
{
    imu_ok = imu_ok && fabsf(imu->ax_g) <= 16.0f && fabsf(imu->ay_g) <= 16.0f &&
             fabsf(imu->az_g) <= 16.0f && fabsf(imu->gy_dps) <= 2000.0f;
    bool pitch_ok = imu_ok && b->angle_valid && fabsf(b->angle_deg) <= 180.0f;
    bool angle_ok = enc_ok && enc->angle_valid && enc->angle_deg >= 0.0f &&
                    enc->angle_deg < 360.0f;
    bool drive_on = imu_ok && b->state == BAL_ACTIVE && fabsf(b->command) <= 1.0f;
    const int32_t fields[FIELD_COUNT] = {
        (int32_t)b->state, (int32_t)b->last_fault, imu_ok, enc_ok,
        enc_ok ? enc->status : 0, angle_ok,
        imu_ok ? scaled(imu->ax_g, 1000.0f) : 0,
        imu_ok ? scaled(imu->ay_g, 1000.0f) : 0,
        imu_ok ? scaled(imu->az_g, 1000.0f) : 0,
        imu_ok ? scaled(imu->gy_dps, 100.0f) : 0,
        pitch_ok ? scaled(b->angle_deg, 100.0f) : 0,
        drive_on ? scaled(b->command, 1000.0f) : 0,
        angle_ok ? scaled(enc->angle_deg, 100.0f) : 0,
        pitch_ok
    };
    char *out = frame;
    *out++ = 'R';
    *out++ = '1';
    *out++ = ',';
    out = append_unsigned(out, ms);
    for (unsigned i = 0; i < FIELD_COUNT; ++i) {
        out = append_field(out, fields[i]);
    }
    *out++ = '\r';
    *out++ = '\n';
    return (uint32_t)(out - frame);
}

/* Only the foreground publishes a frame, and only when the ISR has finished
 * reading its predecessor. No foreground code waits for the UART. */
static void start_transmit(uint32_t length)
{
    tx_offset = 0U;
    __DMB();
    tx_length = length;
    LPUART1->CR1 |= USART_CR1_TXEIE;
}

static char *append_string(char *out, const char *s)
{
    size_t count = strlen(s);
    memcpy(out, s, count);
    return out + count;
}

static char *append_decimal(char *out, float value, uint32_t scale)
{
    /* All displayed settings in partner PWM units fit in [-8,+2000]. Handle a bad
     * value left in Live Expressions without converting a NaN to integer. */
    if (!isfinite(value) || fabsf(value) > 2010.0f) {
        return append_string(out, "invalid");
    }
    int32_t n = scaled(value, (float)scale);
    if (n < 0) {
        *out++ = '-';
        n = -n;
    }
    uint32_t v = (uint32_t)n;
    out = append_unsigned(out, v / scale);
    *out++ = '.';
    for (uint32_t place = scale / 10U; place > 0U; place /= 10U) {
        *out++ = (char)('0' + (v / place) % 10U);
    }
    return out;
}

bool telemetry_test_status(bool active, int32_t counts)
{
    if (!port_ready || tx_length != 0U) {
        return false;
    }
    char *end = append_string(frame, active ? "MOTOR TEST running PWM_counts="
                                            : "MOTOR TEST stopped PWM_counts=");
    if (counts < 0) {
        *end++ = '-';
    }
    end = append_unsigned(end, counts < 0 ? 0U - (uint32_t)counts : (uint32_t)counts);
    *end++ = '\r';
    *end++ = '\n';
    start_transmit((uint32_t)(end - frame));
    return true;
}

void telemetry_tune(Balance *b)
{
    enum { NONE, SHOW, LOCKED, RETRY, MODE };
    static unsigned reply;
    if (!port_ready) {
        return;
    }
    uint32_t flags = LPUART1->ISR;
    if (flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        if (flags & USART_ISR_RXNE) {
            (void)LPUART1->RDR;
        }
        LPUART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        reply = RETRY;
    } else if (flags & USART_ISR_RXNE) {
        char key = (char)(LPUART1->RDR & 0xFFU);
        float step = 0.0f, lo = 0.0f, hi = 0.0f;
        volatile float *setting = NULL;
        if (key == 'V' || key == 'v') {
            csv_output = key == 'V';
            reply = MODE;
        } else if (b != NULL) {
            switch (key) {
            case 'P': case 'p': setting = &b->kp; step = 25.0f/8000.0f; hi = 0.20f; break;
            case 'I': case 'i': setting = &b->ki; step = 50.0f/8000.0f; hi = 0.25f; break;
            case 'D': case 'd': setting = &b->kd; step = 0.5f/8000.0f; hi = 0.05f; break;
            case 'S': case 's': setting = &b->target_deg; step = 0.1f; lo = -8.0f; hi = 8.0f; break;
            case '?': reply = SHOW; break;
            default: break;
            }
        }
        if (setting != NULL) {
            if (b->state == BAL_READY) {
                float value = *setting + ((key >= 'a') ? -step : step);
                *setting = fminf(hi, fmaxf(lo, value));
                if (setting == &b->target_deg) {
                    b->ready_time_s = 0.0f;
                }
                reply = SHOW;
            } else {
                reply = LOCKED;
            }
        }
    }
    if (reply == NONE || tx_length != 0U) {
        return;
    }
    char *end = frame;
    if (reply == MODE) {
        end = append_string(end, csv_output ? "DISPLAY R1 CSV" : "DISPLAY readable");
    } else if (reply == RETRY) {
        end = append_string(end, "TUNE serial input dropped; type one key at a time.");
    } else if (reply == LOCKED || b == NULL) {
        end = append_string(end, "TUNE unchanged; edits need BAL_READY.");
    } else {
        end = append_string(end, "TUNE Kp[count/deg]=");
        end = append_decimal(end, b->kp * 8000.0f, 100U);
        end = append_string(end, " Ki[count/(deg*s)]=");
        end = append_decimal(end, b->ki * 8000.0f, 100U);
        end = append_string(end, " Kd[count/(deg/s)]=");
        end = append_decimal(end, b->kd * 8000.0f, 100U);
        end = append_string(end, " trim_deg=");
        end = append_decimal(end, b->target_deg, 10U);
    }
    *end++ = '\r';
    *end++ = '\n';
    reply = NONE;
    start_transmit((uint32_t)(end - frame));
}

/* Fixed labels plus bounded numeric fields fit within 130 bytes including
 * CRLF, smaller than the longest R1 record. Called only at display cadence. */
static uint32_t encode_status(const Balance *b, bool imu_ok,
                              const volatile EncoderSample *enc, bool enc_ok)
{
    const char *state;
    switch (b->state) {
    case BAL_CALIBRATING: state = "CALIBRATING"; break;
    case BAL_READY: state = "READY"; break;
    case BAL_ACTIVE: state = "ACTIVE"; break;
    case BAL_TRIPPED: state = "TRIPPED"; break;
    default: state = "UNKNOWN"; break;
    }
    char *out = append_string(frame, "state=");
    out = append_string(out, state);
    out = append_string(out, imu_ok ? " IMU=OK angle_deg=" : " IMU=OFFLINE angle_deg=");
    bool pitch_ok = imu_ok && b->angle_valid && fabsf(b->angle_deg) <= 180.0f;
    out = pitch_ok ? append_decimal(out, b->angle_deg, 100U) : append_string(out, "--");
    out = append_string(out, " rate_dps=");
    out = imu_ok && b->bias_valid ? append_decimal(out, b->rate_dps, 100U) :
                                   append_string(out, "--");
    out = append_string(out, " PWM_counts=");
    int32_t cmd = imu_ok && b->state == BAL_ACTIVE && fabsf(b->command) <= 1.0f ?
                  scaled(b->command, 8000.0f) : 0;
    if (cmd < 0) *out++ = '-';
    out = append_unsigned(out, cmd < 0 ? (uint32_t)-cmd : (uint32_t)cmd);
    out = append_string(out, " AS5600_deg=");
    float enc_deg = enc->angle_deg;
    out = enc_ok && enc->angle_valid && enc_deg >= 0.0f && enc_deg < 360.0f ?
          append_decimal(out, enc_deg, 100U) : append_string(out, "--");
    *out++ = '\r';
    *out++ = '\n';
    return (uint32_t)(out - frame);
}

bool telemetry_send(uint32_t ms, const Balance *balance,
                    const volatile ImuSample *imu, bool imu_online,
                    const volatile EncoderSample *encoder, bool encoder_online)
{
    if (!port_ready || tx_length != 0U) {
        return false;
    }
    uint32_t length = csv_output ? encode_frame(ms, balance, imu, imu_online, encoder, encoder_online)
                                 : encode_status(balance, imu_online, encoder, encoder_online);
    start_transmit(length);
    return true;
}

void LPUART1_IRQHandler(void)
{
    if ((LPUART1->ISR & USART_ISR_TXE) == 0U) {
        return;
    }
    if (tx_offset < tx_length) {
        LPUART1->TDR = (uint8_t)frame[tx_offset++];
    }
    if (tx_offset >= tx_length) {
        LPUART1->CR1 &= ~USART_CR1_TXEIE;
        __DMB();
        tx_length = 0U;
    }
}
