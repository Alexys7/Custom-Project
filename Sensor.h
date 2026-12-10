#ifndef ROBOT_SENSORS_H
#define ROBOT_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
} ImuSample;

typedef struct {
    uint16_t raw_angle;
    float angle_deg;
    uint8_t status;           /* AS5600 STATUS bits: MD=5, ML=4, MH=3. */
    bool angle_valid;
} EncoderSample;

typedef enum {
    SENSOR_OK = 0,
    SENSOR_TIMEOUT,
    SENSOR_NACK,
    SENSOR_BUS_ERROR,
    SENSOR_BUS_STUCK,
    SENSOR_WRONG_ID,
    SENSOR_CONFIG_ERROR,
    SENSOR_NO_NEW_SAMPLE,
    SENSOR_NOT_READY
} SensorError;

extern volatile SensorError sensor_last_error;

/* Call after Board_Init, with the motor bridge disabled. Resets the IMU.
 * Uses PB8=SCL and PB9=SDA; both signals require pull-ups to 3.3 V. */
bool sensors_init(void);

/* Call at the 200 Hz control rate. Outputs are committed only on success. */
bool sensors_read_imu(ImuSample *sample);

/* Optional single AS5600, read-only. A successful transfer can still
 * report angle_valid=false if the magnet is absent or out of range. */
bool sensors_read_encoder(EncoderSample *sample);

#endif
