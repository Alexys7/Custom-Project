#ifndef ROBOT_TELEMETRY_H
#define ROBOT_TELEMETRY_H

#include "balance.h"
#include "sensors.h"

/* Call once after Board_Init(). ST-LINK VCP, 115200 baud, 8-N-1.
 * Failure disables telemetry; the balancing controller runs independently. */
bool telemetry_init(void);

/* Poll one terminal character. P/p, I/i and D/d raise/lower duty-unit
 * gains, S/s adjusts trim by 0.1 degree, and ? reports current values.
 * V selects R1 CSV, v restores the default readable display, in any state.
 * Edits apply in BAL_READY only. Pass NULL when the IMU is offline.
 * Keystrokes are intended for manual entry, one at a time, without Enter. */
void telemetry_tune(Balance *b);

/* For the separate wheel test. Report signed partner PWM counts without
 * waiting for TX. False means this status was skipped. */
bool telemetry_test_status(bool active, int32_t counts);

/* Called only by main. Returns false if the previous frame is still being
 * sent or the port is unavailable. The caller never waits for transmission.
 * Human-readable by default. In CSV mode, each CRLF-terminated record has
 * signed decimal integers:
 * R1,ms,state,fault,imu_ok,enc_ok,mag_status,angle_valid,ax_mg,ay_mg,
 * az_mg,gy_cdps,pitch_cdeg,duty_permille,enc_cdeg,pitch_valid
 * Invalid measurements have zero payload and a cleared validity flag. */
bool telemetry_send(uint32_t ms, const Balance *balance,
                    const volatile ImuSample *imu, bool imu_online,
                    const volatile EncoderSample *encoder, bool encoder_online);

#endif
