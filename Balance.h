#ifndef BALANCE_H
#define BALANCE_H

#include <stdbool.h>
#include <stdint.h>

/* Gains are starting values; wheel radius, gearing and center of mass affect tuning.
 * Output is signed duty fraction. Angle is in degrees, time is in seconds.
 * Positive pitch means tipping forward, and positive output must drive forward.
 */
/* Enter permanent tuning values here in the same units PuTTY displays.
 * 8000 timer counts per PWM period, with a signed command maximum of 7999. */
#define PARTNER_KP_COUNTS   250.0f   /* counts / degree */
#define PARTNER_KI_COUNTS   144.0f   /* counts / (degree * second) */
#define PARTNER_KD_COUNTS    16.0f   /* counts / (degree / second) */
#define BAL_KP              (PARTNER_KP_COUNTS / 8000.0f)
#define BAL_KI              (PARTNER_KI_COUNTS / 8000.0f)
#define BAL_KD              (PARTNER_KD_COUNTS / 8000.0f)
#define BAL_TRIM_DEG        0.0f    /* upright angle with the robot loaded */
#define BAL_MAX_DUTY        0.80f
#define BAL_BREAKAWAY_DUTY  0.0f    /* optional friction compensation, 0 disables */
#define BAL_MAX_INTEGRAL    0.14f   /* integral contribution in duty units */
#define BAL_TIP_LIMIT_DEG   35.0f

typedef enum {
    BAL_CALIBRATING,
    BAL_READY,
    BAL_ACTIVE,
    BAL_TRIPPED
} BalanceState;

typedef enum {
    BAL_FAULT_NONE,
    BAL_FAULT_INPUT,
    BAL_FAULT_TIMING,
    BAL_FAULT_TILT,
    BAL_FAULT_CONFIG,
    BAL_FAULT_ATTITUDE
} BalanceFault;

typedef struct {
    BalanceState state;
    BalanceFault last_fault;
    float angle_deg;
    float rate_dps;
    float target_deg;
    /* Live Expressions: edit while disarmed. Units match BAL_KP, BAL_KI, BAL_KD.
     * Finite allowed ranges are [0,0.20], [0,0.25], and [0,0.05] respectively.
     */
    volatile float kp;
    volatile float ki;
    volatile float kd;
    volatile float breakaway_duty; /* [0,0.30], takes effect at the next arm */
    float active_breakaway_duty;
    float pid_duty;               /* bounded PID request, before friction compensation */
    float command;                /* final normalized duty requested of the bridge */
    float gyro_bias_dps;
    float integral_duty;
    float ready_time_s;
    float attitude_bad_s;
    float accel_unusable_s;
    float calibration_time_s;
    float calibration_mean_dps;
    float calibration_m2;
    uint32_t calibration_samples;
    bool bias_valid;
    bool angle_valid;
} Balance;

void balance_init(Balance *b);
/* Call on I2C/read failure. Also disable the bridge immediately in the caller. */
void balance_fault(Balance *b);
/* Input axes: sensor X forward, Y left (wheel axle), Z up.
 * button_edge means one debounced press. Call at 200 Hz with measured elapsed time.
 * An active press disarms; a fresh press is required after every trip.
 */
float balance_step(Balance *b, float ax_g, float ay_g, float az_g,
                   float gyro_y_dps, float dt_s, bool button_edge);

#endif
