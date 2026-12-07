#ifndef MOTO_BALANCE_PID_H
#define MOTO_BALANCE_PID_H

/* Return the signed difference between two angles in [-180, 180]. */
static inline float moto_angle_delta_deg(float angle,float reference)
{
    const float delta=angle-reference;
    if (delta>180.0f) return delta-360.0f;
    if (delta< -180.0f) return delta+360.0f;
    return delta;
}

void moto_pid_reset(void);
/* Call every 2 ms with a body angle in degrees, its rate in deg/s, and
 * optional yaw outer-loop error (deg) and rate (deg/s):
 * yaw_mode: 0 = disabled (default), 1 = yaw rate damping only, 2 = yaw rate + angle. */
float moto_pid_balance_2ms(float angle_deg, float rate_dps, float yaw_err_deg, float yaw_rate_dps, unsigned char yaw_mode);
float moto_pid_pitch_2ms(float pitch_deg, float pitch_rate_dps);

float moto_pid_rate_test_2ms(float rate_dps);
float moto_pid_pitch_rate_test_2ms(float pitch_rate_dps);
float moto_pid_target_rate(void);
float moto_pid_pitch_target_rate(void);

#endif
