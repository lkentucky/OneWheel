#ifndef MOTO_BALANCE_PID_H
#define MOTO_BALANCE_PID_H

void moto_pid_reset(void);
/* Call every 2 ms with a body angle in degrees and its rate in deg/s. */
float moto_pid_balance_2ms(float angle_deg, float rate_dps);

float moto_pid_rate_test_2ms(float rate_dps);
float moto_pid_target_rate(void);

#endif
