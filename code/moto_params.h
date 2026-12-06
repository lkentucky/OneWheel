#ifndef MOTO_PARAMS_H
#define MOTO_PARAMS_H
#include "zf_common_typedef.h"

typedef enum {
    MP_AXIS, MP_ROLL_ZERO, MP_ANGLE_KP, MP_ANGLE_KD, MP_ANGLE_KI,
    MP_ANGLE_KP_OUTER, MP_ANGLE_BREAK, MP_RATE_KP, MP_RATE_KI,
    MP_RATE_KD, MP_PWM_LIMIT, MP_PITCH_ZERO,
    MP_YAW_RATE_K, MP_YAW_ANG_K,
    MP_P_RATE_KP, MP_P_RATE_KI, MP_P_RATE_KD, MP_P_PWM_LIMIT,
    MP_P_ANGLE_KP, MP_P_ANGLE_KD, MP_P_ANGLE_KI, MP_P_DIR,
    MP_COUNT
} moto_parameter_id;

typedef struct {
    const char *name, *label, *group;
    float initial, minimum, maximum, step;
    uint8 integer;
} moto_parameter_desc;

extern const moto_parameter_desc moto_parameter_table[MP_COUNT];
extern float moto_parameter[MP_COUNT];

static inline moto_parameter_id moto_active_zero_id(void)
{
    return moto_parameter[MP_AXIS]==1.0f ? MP_PITCH_ZERO : MP_ROLL_ZERO;
}

void moto_params_init(void);
uint8 moto_params_set(unsigned id, float value);
uint8 moto_params_load(void);
uint8 moto_params_save(void);
void moto_params_defaults(void);
const char *moto_params_status(void);
uint32 moto_params_revision(void);
#endif
