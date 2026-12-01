#include "zf_common_headfile.h"
#include "moto_board.h"
#include "gate.h"
#include "bearing_candidate.h"
#include "syh_filter.h"
#include "Vadc/Std/IfxVadc.h"
#include <math.h>

#define GATE_ADC_ALL_CHANNELS 0x0fu
#define GATE_ADC_JOIN_MS 2u
#define GATE_FILTER_GAP_MS 4u
#define GATE_SOLVE_INTERVAL_MS 10u
#define GATE_MAX_AGE_MS 80u

/* P7 has one conditioned channel per coil in solver order. */
static const adc_channel_enum channels[4] = {
    MOTO_GATE_UP_ADC, MOTO_GATE_FRONT_ADC, MOTO_GATE_PLUS_ADC, MOTO_GATE_MINUS_ADC
};

static volatile uint32_t uptime_ms;
static uint32_t adc_ms[4];
static uint16_t adc_raw[4];
static uint8_t adc_seen, adc_pending;
static SyhFilter filter;

typedef struct {
    uint32_t seq, ms;
    uint16_t raw[4];
    float filtered[4];
    uint8_t ready;
} gate_sample_t;

static gate_sample_t latest;
static gate_observation_t frame;
static uint8_t have_frame;

void gate_init(void)
{
    for (unsigned i = 0; i < 4u; ++i) adc_init(channels[i], ADC_12BIT);
    SyhFilter_Reset(&filter);
}

uint32_t gate_uptime_ms(void)
{
    return uptime_ms;
}

void gate_capture_1ms(void)
{
    const uint32_t now = ++uptime_ms;
    for (unsigned i = 0; i < 4u; ++i)
    {
        const uint8_t bit = (uint8_t)(1u << i);
        const Ifx_VADC_RES result = IfxVadc_getResult(&MODULE_VADC.G[0], channels[i]);
        if (now - adc_ms[i] > GATE_ADC_JOIN_MS) adc_pending &= (uint8_t)~bit;
        if (result.B.VF)
        {
            adc_raw[i] = (uint16_t)(result.U & 0xfffu);
            adc_ms[i] = now;
            adc_seen |= bit;
            adc_pending |= bit;
        }
    }
    if (adc_pending == GATE_ADC_ALL_CHANNELS)
    {
        float input[4];
        adc_pending = 0;
        if (now - latest.ms > GATE_FILTER_GAP_MS) SyhFilter_Reset(&filter);
        for (unsigned i = 0; i < 4u; ++i)
        {
            latest.raw[i] = adc_raw[i];
            input[i] = (float)adc_raw[i];
        }
        SyhFilter_Push(&filter, input, latest.filtered);
        latest.ms = now;
        ++latest.seq;
        latest.ready = 1;
    }
}

void gate_poll(void)
{
    if (have_frame && gate_uptime_ms() - frame.sample_ms < GATE_SOLVE_INTERVAL_MS) return;

    const uint32 irq = interrupt_global_disable();
    const gate_sample_t sample = latest;
    interrupt_global_enable(irq);
    if (!sample.ready || (have_frame && sample.seq == frame.sample_seq) ||
        gate_uptime_ms() - sample.ms > GATE_MAX_AGE_MS) return;

    double adc[4];
    BC_Result result;
    for (unsigned i = 0; i < 4u; ++i)
    {
        frame.raw[i] = sample.raw[i];
        frame.filtered[i] = sample.filtered[i];
        adc[i] = sample.filtered[i];
    }
    /* Test fixture is level. No IMU or yaw branch tracking is active. */
    BC_Run(adc, 0.0, 0.0, &result);
    frame.sample_seq = sample.seq;
    frame.sample_ms = sample.ms;
    frame.pitch_deg = frame.roll_deg = frame.yaw_deg = 0.0f;
    frame.bearing_deg = (float)result.bearing_deg;
    frame.field_norm = (float)result.field_norm;
    frame.flags = result.flags;
    frame.available = result.available;
    have_frame = 1;
}

gate_adc_snapshot_t gate_get_adc(void)
{
    gate_adc_snapshot_t snapshot = {{0}, 0};
    const uint32 irq = interrupt_global_disable();
    const uint32_t now = uptime_ms;
    for (unsigned i = 0; i < 4u; ++i)
    {
        const uint8_t bit = (uint8_t)(1u << i);
        if ((adc_seen & bit) && now - adc_ms[i] <= GATE_MAX_AGE_MS)
        {
            snapshot.raw[i] = adc_raw[i];
            snapshot.fresh_mask |= bit;
        }
    }
    interrupt_global_enable(irq);
    return snapshot;
}

int gate_get(gate_observation_t *out)
{
    if (!have_frame || !out) return 0;
    *out = frame;
    out->age_ms = gate_uptime_ms() - frame.sample_ms;
    if (out->age_ms > GATE_MAX_AGE_MS)
    {
        out->flags |= BC_STALE;
        out->available = 0;
        out->bearing_deg = NAN;
    }
    return 1;
}
