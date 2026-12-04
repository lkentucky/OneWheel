/* Balance gains, cascade periods and incremental PID from carInHITSZ. */
#include "PID.h"
#include "moto_board.h"
#include "moto_params.h"
#include <math.h>
#include <stdint.h>

static float angle_integral, target_rate, yaw_rate_filt;
static float last_rate_error, prev_rate_error, rate_duty;
static uint8_t angle_divider;

static float clamp_symmetric(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

void moto_pid_reset(void)
{
    angle_integral = target_rate = yaw_rate_filt = 0.0f;
    last_rate_error = prev_rate_error = rate_duty = 0.0f;
    angle_divider = 0;
}

static float rate_pid(float requested_rate,float rate_dps)
{
    const float rate_error = requested_rate - rate_dps;
    const float delta = moto_parameter[MP_RATE_KP] * (rate_error - last_rate_error) +
                        moto_parameter[MP_RATE_KI] * rate_error +
                        moto_parameter[MP_RATE_KD] * (rate_error - 2.0f * last_rate_error + prev_rate_error);
    prev_rate_error = last_rate_error;
    last_rate_error = rate_error;
    rate_duty = clamp_symmetric(rate_duty + delta, moto_parameter[MP_PWM_LIMIT]);
    return rate_duty;
}

float moto_pid_balance_2ms(float angle_deg, float rate_dps, float yaw_err_deg, float yaw_rate_dps)
{
    if (angle_divider == 0u)
    {
        /* Positive differential output (left > 0, right < 0) increases Yaw on
         * this vehicle, so positive Yaw gains lean target Roll negative when
         * yaw_rate / yaw_err > 0 to brake and return to yaw_zero. */
        yaw_rate_filt += 0.25f * (yaw_rate_dps - yaw_rate_filt);
        const float yaw_offset = clamp_symmetric(
            -(moto_parameter[MP_YAW_RATE_K] * yaw_rate_filt +
              moto_parameter[MP_YAW_ANG_K] * yaw_err_deg),
            MOTO_YAW_LEAN_LIMIT);
        const float target_angle = moto_angle_delta_deg(
            moto_parameter[moto_active_zero_id()] + yaw_offset, 0.0f);
        const float error = moto_angle_delta_deg(target_angle, angle_deg);
        const float inner = clamp_symmetric(error, moto_parameter[MP_ANGLE_BREAK]);
        angle_integral = clamp_symmetric(angle_integral + error, MOTO_ANGLE_I_LIMIT);
        target_rate = moto_parameter[MP_ANGLE_KP] * inner + moto_parameter[MP_ANGLE_KP_OUTER] * (error-inner) +
                      moto_parameter[MP_ANGLE_KI] * angle_integral + moto_parameter[MP_ANGLE_KD] * rate_dps / 100.0f;
    }
    angle_divider ^= 1u;

    return rate_pid(target_rate, rate_dps);
}

float moto_pid_rate_test_2ms(float rate_dps)
{
    return rate_pid(0.0f, rate_dps);
}

float moto_pid_target_rate(void)
{
    return target_rate;
}
