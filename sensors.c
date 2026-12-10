#include "sensors.h"
#include "board.h"
#include "stm32l4a6xx.h"
#include <stddef.h>

/* The uploaded sensor test's 100 kHz timing at a dedicated 16 MHz clock.
 * Each timeout covers a whole transaction, including clock stretching. */
#define I2C_TIMING_HSI16  0x00503D58u
#define IMU_TIMEOUT_US    2800u
#define ENCODER_TIMEOUT_US 1000u
#define SCL_PIN           (1u << 8)
#define SDA_PIN           (1u << 9)
#define BUS_PINS          (SCL_PIN | SDA_PIN)
#define PIN_MODE_MASK     (15u << 16)
#define PIN_MODE_OUTPUT   (5u << 16)
#define PIN_MODE_AF       (10u << 16)
#define I2C_ERRORS        (I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR | I2C_ISR_TIMEOUT)
#define CLEAR_FLAGS       (I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | \
                           I2C_ICR_ARLOCF | I2C_ICR_OVRCF | I2C_ICR_TIMOUTCF)

#define MPU_ADDR          0x68u
#define MPU_DIVIDER       0x19u
#define MPU_CONFIG        0x1Au
#define MPU_GYRO_CONFIG   0x1Bu
#define MPU_ACCEL_CONFIG  0x1Cu
#define MPU_INT_PIN_CFG   0x37u
#define MPU_INT_ENABLE    0x38u
#define MPU_INT_STATUS    0x3Au
#define MPU_POWER1        0x6Bu
#define MPU_WHO_AM_I      0x75u
#define ENCODER_ADDR      0x36u
#define ENCODER_STATUS    0x0Bu

volatile uint8_t mpu_who_am_i = 0;
volatile SensorError sensor_last_error = SENSOR_NOT_READY;
static bool imu_ready;
static bool bus_ready;

static bool fail(SensorError reason)
{
    sensor_last_error = reason;
    return false;
}

static void delay_us(uint32_t interval)
{
    uint32_t start = Board_Micros();
    while ((uint32_t)(Board_Micros() - start) < interval) {
        /* Used only while setting up the sensors with the bridge disabled. */
    }
}

static bool wait_scl_released(void)
{
    uint32_t start = Board_Micros();
    while ((GPIOB->IDR & SCL_PIN) == 0u) {
        if ((uint32_t)(Board_Micros() - start) >= 1000u)
            return fail(SENSOR_BUS_STUCK);
    }
    return true;
}

/* A reset while a target is sending a byte can leave SDA low. Release
 * its remaining bits, NACK the last byte and generate a STOP. Pins are
 * open drain throughout; a physically stuck line is a startup failure. */
static bool clear_held_bus(void)
{
    if (!wait_scl_released()) return false;
    if ((GPIOB->IDR & SDA_PIN) != 0u) return true;

    for (unsigned i = 0; i < 9u; ++i) {
        GPIOB->BRR = SCL_PIN;
        delay_us(6);
        GPIOB->BSRR = SCL_PIN;
        if (!wait_scl_released()) return false;
        delay_us(6);
        if (GPIOB->IDR & SDA_PIN) break;
    }
    GPIOB->BRR = SCL_PIN;
    delay_us(6);
    GPIOB->BRR = SDA_PIN;
    delay_us(6);
    GPIOB->BSRR = SCL_PIN;
    if (!wait_scl_released()) {
        GPIOB->BSRR = BUS_PINS;
        return false;
    }
    delay_us(6);
    GPIOB->BSRR = SDA_PIN;
    delay_us(6);
    return (GPIOB->IDR & BUS_PINS) == BUS_PINS || fail(SENSOR_BUS_STUCK);
}

static bool bus_init(void)
{
    RCC->CR |= RCC_CR_HSION;
    uint32_t start = Board_Micros();
    while ((RCC->CR & RCC_CR_HSIRDY) == 0u) {
        if ((uint32_t)(Board_Micros() - start) >= 2000u)
            return fail(SENSOR_TIMEOUT);
    }

    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;
    RCC->APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
    (void)RCC->APB1ENR1;
    RCC->APB1RSTR1 |= RCC_APB1RSTR1_I2C1RST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_I2C1RST;
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_I2C1SEL) | RCC_CCIPR_I2C1SEL_1;

    GPIOB->BSRR = BUS_PINS;
    GPIOB->OTYPER |= BUS_PINS;
    GPIOB->PUPDR &= ~PIN_MODE_MASK;
    GPIOB->OSPEEDR |= PIN_MODE_MASK;
    GPIOB->MODER = (GPIOB->MODER & ~PIN_MODE_MASK) | PIN_MODE_OUTPUT;
    if (!clear_held_bus()) return false;

    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~0xFFu) | 0x44u; /* AF4 PB8/PB9 */
    GPIOB->MODER = (GPIOB->MODER & ~PIN_MODE_MASK) | PIN_MODE_AF;
    I2C1->TIMINGR = I2C_TIMING_HSI16;
    I2C1->ICR = CLEAR_FLAGS;
    I2C1->CR1 = I2C_CR1_PE;
    return true;
}

/* Whole-transaction deadline. RXNE may coincide with STOPF on the
 * final byte, so test the requested flag first in that case. */
static bool wait_flag(uint32_t wanted, uint32_t start, uint32_t timeout)
{
    for (;;) {
        uint32_t flags = I2C1->ISR;
        if (flags & I2C_ERRORS) return fail(SENSOR_BUS_ERROR);
        if (flags & I2C_ISR_NACKF) return fail(SENSOR_NACK);
        if ((uint32_t)(Board_Micros() - start) >= timeout) return fail(SENSOR_TIMEOUT);
        if (flags & wanted) return true;
        if (flags & I2C_ISR_STOPF) return fail(SENSOR_BUS_ERROR);
    }
}

static bool abort_transfer(void)
{
    uint32_t flags = I2C1->ISR;
    if ((flags & I2C_ISR_BUSY) && !(flags & (I2C_ISR_STOPF | I2C_ISR_ARLO))) {
        if (!(flags & I2C_ISR_NACKF)) I2C1->CR2 |= I2C_CR2_STOP;
        uint32_t start = Board_Micros();
        while ((I2C1->ISR & I2C_ISR_BUSY) &&
               (uint32_t)(Board_Micros() - start) < 100u) { }
    }
    I2C1->CR1 = 0;
    (void)I2C1->CR1;
    (void)I2C1->CR1;
    (void)I2C1->CR1;
    I2C1->CR2 = 0;
    I2C1->ICR = CLEAR_FLAGS;
    I2C1->CR1 = I2C_CR1_PE;
    return false; /* Preserve the cause set by wait_flag. */
}

static bool start_transfer(uint32_t address, uint8_t reg, uint32_t count_flags,
                           uint32_t start, uint32_t timeout)
{
    while ((I2C1->ISR & I2C_ISR_BUSY) || (GPIOB->IDR & BUS_PINS) != BUS_PINS) {
        if ((uint32_t)(Board_Micros() - start) >= timeout)
            return fail(SENSOR_BUS_STUCK);
    }
    I2C1->ICR = CLEAR_FLAGS;
    I2C1->CR2 = (address << 1) | count_flags | I2C_CR2_START;
    if (!wait_flag(I2C_ISR_TXIS, start, timeout)) return abort_transfer();
    I2C1->TXDR = reg;
    return true;
}

static bool finish_transfer(uint32_t start, uint32_t timeout)
{
    if (!wait_flag(I2C_ISR_STOPF, start, timeout)) return abort_transfer();
    I2C1->ICR = I2C_ICR_STOPCF;
    sensor_last_error = SENSOR_OK;
    return true;
}

static bool read_registers(uint32_t address, uint8_t reg, uint8_t *data,
                           uint32_t count, uint32_t timeout)
{
    uint32_t start = Board_Micros();
    if (!start_transfer(address, reg, 1u << I2C_CR2_NBYTES_Pos, start, timeout))
        return false;
    if (!wait_flag(I2C_ISR_TC, start, timeout)) return abort_transfer();
    I2C1->CR2 = (address << 1) | (count << I2C_CR2_NBYTES_Pos) |
                I2C_CR2_RD_WRN | I2C_CR2_AUTOEND | I2C_CR2_START;
    for (uint32_t i = 0; i < count; ++i) {
        if (!wait_flag(I2C_ISR_RXNE, start, timeout)) return abort_transfer();
        data[i] = (uint8_t)I2C1->RXDR;
    }
    return finish_transfer(start, timeout);
}

static bool write_mpu_register(uint8_t reg, uint8_t value)
{
    uint32_t start = Board_Micros();
    uint32_t count_flags = (2u << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND;
    if (!start_transfer(MPU_ADDR, reg, count_flags, start, IMU_TIMEOUT_US))
        return false;
    if (!wait_flag(I2C_ISR_TXIS, start, IMU_TIMEOUT_US)) return abort_transfer();
    I2C1->TXDR = value;
    return finish_transfer(start, IMU_TIMEOUT_US);
}

bool sensors_init(void)
{
    static const uint8_t settings[][2] = {
        { MPU_POWER1, 0x01u },       /* Wake up; X gyro PLL reference. */
        { MPU_CONFIG, 0x03u },       /* Accelerometer 44 Hz, gyro 42 Hz. */
        { MPU_DIVIDER, 0x00u },      /* 1 kHz internal register updates. */
        { MPU_GYRO_CONFIG, 0x08u },  /* +/-500 deg/s, 65.5 counts/(deg/s). */
        { MPU_ACCEL_CONFIG, 0x00u }, /* +/-2 g, 16384 counts/g. */
        { MPU_INT_PIN_CFG, 0x20u },  /* Latch until INT_STATUS is read. */
        { MPU_INT_ENABLE, 0x01u }    /* Data-ready status; no INT wire needed. */
    };
    uint8_t value;
    imu_ready = false;
    bus_ready = bus_init();
    if (!bus_ready) return false;
    if (!read_registers(MPU_ADDR, MPU_WHO_AM_I, &value, 1, IMU_TIMEOUT_US))
        return false;
    mpu_who_am_i = value;
    if (value != 0x68u && value != 0x70u)
        return fail(SENSOR_WRONG_ID);
    if (!write_mpu_register(MPU_POWER1, 0x80u)) return false;
    delay_us(100000u);
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        if (!write_mpu_register(settings[i][0], settings[i][1])) return false;
        if (!read_registers(MPU_ADDR, settings[i][0], &value, 1, IMU_TIMEOUT_US))
            return false;
        if (value != settings[i][1]) return fail(SENSOR_CONFIG_ERROR);
    }
    delay_us(50000u);
    imu_ready = true;
    return true;
}

static float signed_word(const uint8_t *bytes)
{
    int32_t value = ((int32_t)bytes[0] << 8) | bytes[1];
    return (float)((value & 0x8000) ? value - 65536 : value);
}

bool sensors_read_imu(ImuSample *sample)
{
    uint8_t bytes[15]; /* Status, accel XYZ, temperature, gyro XYZ. */
    if (!imu_ready || sample == NULL) return fail(SENSOR_NOT_READY);
    if (!read_registers(MPU_ADDR, MPU_INT_STATUS, bytes, sizeof(bytes), IMU_TIMEOUT_US))
        return false;
    if (!(bytes[0] & 0x01u)) return fail(SENSOR_NO_NEW_SAMPLE);
    *sample = (ImuSample){
        .ax_g = signed_word(bytes + 1) / 16384.0f,
        .ay_g = signed_word(bytes + 3) / 16384.0f,
        .az_g = signed_word(bytes + 5) / 16384.0f,
        .gx_dps = signed_word(bytes + 9) / 65.5f,
        .gy_dps = signed_word(bytes + 11) / 65.5f,
        .gz_dps = signed_word(bytes + 13) / 65.5f
    };
    return true;
}

bool sensors_read_encoder(EncoderSample *sample)
{
    uint8_t bytes[3];
    if (!bus_ready || sample == NULL) return fail(SENSOR_NOT_READY);
    if (!read_registers(ENCODER_ADDR, ENCODER_STATUS, bytes, sizeof(bytes), ENCODER_TIMEOUT_US))
        return false;
    uint16_t angle = (uint16_t)(((bytes[1] & 0x0Fu) << 8) | bytes[2]);
    *sample = (EncoderSample){
        .status = bytes[0],
        .raw_angle = angle,
        .angle_deg = (float)angle * (360.0f / 4096.0f),
        .angle_valid = (bytes[0] & 0x38u) == 0x20u
    };
    return true;
}
