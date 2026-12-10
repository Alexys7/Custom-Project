#include "balance.h"

#include <math.h>

#define DEG_PER_RAD           57.29577951f
#define CALIBRATION_SECONDS   2.0f
#define READY_SECONDS         0.40f
#define FILTER_SECONDS        0.45f
#define ARM_WINDOW_DEG        4.0f
#define MAX_TARGET_DEG        8.0f
#define ATTITUDE_TRIP_SECONDS 0.040f
#define ACCEL_TIMEOUT_SECONDS 0.40f
#define BREAKAWAY_RAMP_DUTY   0.08f

static float clamp(float value, float lower, float upper)
{
    return fminf(fmaxf(value, lower), upper);
}

/* All inputs to this helper are within one revolution of the returned range. */
static float wrap_degrees(float angle)
{
    if (angle > 180.0f) {
        return angle - 360.0f;
    }
    if (angle < -180.0f) {
        return angle + 360.0f;
    }
    return angle;
}

static void reset_calibration(Balance *b)
{
    b->calibration_time_s = 0.0f;
    b->calibration_samples = 0;
    b->calibration_mean_dps = 0.0f;
    b->calibration_m2 = 0.0f;
}

static void trip(Balance *b, BalanceFault fault)
{
    b->command = 0.0f;
    b->pid_duty = 0.0f;
    b->integral_duty = 0.0f;
    b->ready_time_s = 0.0f;
    b->attitude_bad_s = 0.0f;
    b->accel_unusable_s = 0.0f;
    b->last_fault = fault;
    b->angle_valid = false;
    b->state = b->bias_valid ? BAL_TRIPPED : BAL_CALIBRATING;
    reset_calibration(b);
}

void balance_init(Balance *b)
{
    *b = (Balance){ .state = BAL_CALIBRATING, .target_deg = BAL_TRIM_DEG,
                    .kp = BAL_KP, .ki = BAL_KI, .kd = BAL_KD,
                    .breakaway_duty = BAL_BREAKAWAY_DUTY };
}

void balance_fault(Balance *b)
{
    trip(b, BAL_FAULT_INPUT);
}

static void calibrate(Balance *b, float gyro_dps, float dt_s, bool still)
{
    if (!still) {
        reset_calibration(b);
        return;
    }

    /* Welford's update estimates both the gyro mean and its variation. */
    ++b->calibration_samples;
    float delta = gyro_dps - b->calibration_mean_dps;
    b->calibration_mean_dps += delta / (float)b->calibration_samples;
    b->calibration_m2 += delta * (gyro_dps - b->calibration_mean_dps);
    b->calibration_time_s += dt_s;
    if (b->calibration_time_s < CALIBRATION_SECONDS) {
        return;
    }
    if (b->calibration_m2 > 0.36f * (float)(b->calibration_samples - 1U)) {
        reset_calibration(b);
        return;
    }
    b->gyro_bias_dps = b->calibration_mean_dps;
    b->bias_valid = true;
    b->state = BAL_READY;
}

static float pid(Balance *b, float dt_s, float kp, float ki, float kd)
{
    /* A forward fall needs forward wheel acceleration to catch the body.
     * Gyro derivative avoids differentiating a noisy angle or setpoint step.
     */
    float error_deg = b->angle_deg - b->target_deg;
    float pd_duty = kp * error_deg + kd * b->rate_dps;
    float next_i = clamp(b->integral_duty + ki * error_deg * dt_s,
                         -BAL_MAX_INTEGRAL, BAL_MAX_INTEGRAL);
    float requested = pd_duty + next_i;
    if ((requested <= BAL_MAX_DUTY || next_i < b->integral_duty) &&
        (requested >= -BAL_MAX_DUTY || next_i > b->integral_duty)) {
        b->integral_duty = next_i;
    }
    b->pid_duty = clamp(pd_duty + b->integral_duty, -BAL_MAX_DUTY, BAL_MAX_DUTY);
    /* Ramp friction assistance up from zero over the first 8% requested duty.
     * Scale it by remaining headroom so the PID saturation point stays unchanged.
     */
    float magnitude = fabsf(b->pid_duty);
    float ramp = fminf(magnitude / BREAKAWAY_RAMP_DUTY, 1.0f);
    float boost = b->active_breakaway_duty * ramp * (1.0f - magnitude / BAL_MAX_DUTY);
    b->command = copysignf(fminf(magnitude + boost, BAL_MAX_DUTY), b->pid_duty);
    return b->command;
}

float balance_step(Balance *b, float ax_g, float ay_g, float az_g,
                   float gyro_y_dps, float dt_s, bool button_edge)
{
    /* Snapshot each debugger-editable gain once. Use precisely the values checked. */
    float kp = b->kp, ki = b->ki, kd = b->kd;
    float breakaway = b->breakaway_duty;
    if (!isfinite(kp) || kp < 0.0f || kp > 0.20f ||
        !isfinite(ki) || ki < 0.0f || ki > 0.25f ||
        !isfinite(kd) || kd < 0.0f || kd > 0.05f ||
        !isfinite(breakaway) || breakaway < 0.0f || breakaway > 0.30f ||
        !isfinite(b->target_deg) || fabsf(b->target_deg) > MAX_TARGET_DEG) {
        trip(b, BAL_FAULT_CONFIG);
        return 0.0f;
    }

    if (!isfinite(dt_s) || dt_s < 0.001f || dt_s > 0.015f) {
        trip(b, BAL_FAULT_TIMING);
        return 0.0f;
    }
    if (!isfinite(ax_g) || !isfinite(ay_g) || !isfinite(az_g) ||
        !isfinite(gyro_y_dps) || fabsf(gyro_y_dps) > 2100.0f ||
        fabsf(ax_g) > 20.0f || fabsf(ay_g) > 20.0f || fabsf(az_g) > 20.0f) {
        balance_fault(b);
        return 0.0f;
    }

    float norm_sq = ax_g * ax_g + ay_g * ay_g + az_g * az_g;
    bool near_gravity = norm_sq > 0.85f * 0.85f && norm_sq < 1.15f * 1.15f;
    bool pitch_observable = near_gravity && ax_g * ax_g + az_g * az_g > 0.20f;
    float accel_angle = pitch_observable ? atan2f(-ax_g, az_g) * DEG_PER_RAD : 0.0f;
    bool upright = pitch_observable && fabsf(ay_g) < 0.18f && az_g > 0.80f &&
                   fabsf(accel_angle - b->target_deg) < ARM_WINDOW_DEG;
    if (!b->bias_valid) {
    	bool still = pitch_observable &&
    	             fabsf(ay_g) < 0.18f &&
    	             az_g > 0.80f &&
    	             fabsf(accel_angle - b->target_deg) < 10.0f &&
    	             norm_sq > 0.90f * 0.90f &&
    	             norm_sq < 1.10f * 1.10f &&
    	             fabsf(gyro_y_dps) < 10.0f;
    	calibrate(b, gyro_y_dps, dt_s, still);

        if (still) {
            b->angle_deg = accel_angle;
            b->angle_valid = true;
        }
        return 0.0f;
    }

    b->rate_dps = gyro_y_dps - b->gyro_bias_dps;
    if (!b->angle_valid) {
        if (!pitch_observable) {
            return 0.0f;
        }
        b->angle_deg = accel_angle;
        b->angle_valid = true;
    } else {
        b->angle_deg = wrap_degrees(b->angle_deg + b->rate_dps * dt_s);
        if (pitch_observable) {
            float correction = wrap_degrees(accel_angle - b->angle_deg);
            b->angle_deg = wrap_degrees(b->angle_deg +
                                         dt_s / (FILTER_SECONDS + dt_s) * correction);
        }
    }

    if (b->state != BAL_ACTIVE) {
        bool can_arm = upright && fabsf(b->angle_deg - b->target_deg) < ARM_WINDOW_DEG &&
                       fabsf(b->rate_dps) < 5.0f;
        b->ready_time_s = can_arm ? fminf(READY_SECONDS, b->ready_time_s + dt_s) : 0.0f;
        if (button_edge && b->ready_time_s >= READY_SECONDS) {
            b->state = BAL_ACTIVE;
            b->last_fault = BAL_FAULT_NONE;
            b->active_breakaway_duty = breakaway;
            b->attitude_bad_s = 0.0f;
            b->accel_unusable_s = 0.0f;
        } else {
            return 0.0f;
        }
    } else if (button_edge) {
        b->state = BAL_READY;
        b->integral_duty = 0.0f;
        b->pid_duty = 0.0f;
        b->command = 0.0f;
        b->ready_time_s = 0.0f;
        return 0.0f;
    }

    if (fabsf(b->angle_deg) > BAL_TIP_LIMIT_DEG) {
        trip(b, BAL_FAULT_TILT);
        return 0.0f;
    }

    /* Short shocks can temporarily invalidate gravity as a tilt reference.
     * Time-limit gyro-only operation; cut sooner in free fall or on the side.
     */
    bool falling_or_sideways = norm_sq < 0.35f * 0.35f ||
                               (near_gravity && fabsf(ay_g) > 0.75f && az_g < 0.60f);
    b->attitude_bad_s = falling_or_sideways ? b->attitude_bad_s + dt_s : 0.0f;
    b->accel_unusable_s = pitch_observable ? 0.0f : b->accel_unusable_s + dt_s;
    if (b->attitude_bad_s >= ATTITUDE_TRIP_SECONDS ||
        b->accel_unusable_s >= ACCEL_TIMEOUT_SECONDS) {
        trip(b, BAL_FAULT_ATTITUDE);
        return 0.0f;
    }
    return pid(b, dt_s, kp, ki, kd);
}
