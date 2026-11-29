#include "zf_common_headfile.h"
#include "onewheel_platform.h"
#include "gate.h"
#include "bearing_candidate.h"
#include "syh_filter.h"
#include "adc/cy_adc.h"
#include <math.h>

#define GATE_ADC_ALL_CHANNELS 0x0fu
#define GATE_ADC_RETRY_MS 4u
#define GATE_ADC_JOIN_MS 2u
#define GATE_FILTER_GAP_MS 4u
#define GATE_SOLVE_INTERVAL_MS 10u
#define GATE_MAX_AGE_MS 80u

/* Model order from the pin reference's Coil.h. P18.0/P18.1 are ADC
 * inputs throughout the test. The shared gain GPIOs stay unconfigured. */
static const adc_channel_enum channels[4] = {
    GATE_ADC_UP, GATE_ADC_FORWARD, GATE_ADC_PLUS_120, GATE_ADC_MINUS_120
};

static volatile uint32_t uptime_ms;
static uint32_t adc_ms[4], trigger_ms[4];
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
    for (unsigned i = 0; i < 4u; ++i)
        Cy_Adc_Channel_SoftwareTrigger(&PASS0_SAR2->CH[channels[i] % 32u]);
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
        volatile stc_PASS_SAR_CH_t *channel = &PASS0_SAR2->CH[channels[i] % 32u];
        cy_stc_adc_interrupt_source_t status = {0};

        if (now - adc_ms[i] > GATE_ADC_JOIN_MS) adc_pending &= (uint8_t)~bit;
        Cy_Adc_Channel_GetInterruptStatus(channel, &status);
        if (status.grpDone)
        {
            uint16_t raw;
            cy_stc_adc_ch_status_t result;
            Cy_Adc_Channel_GetResult(channel, &raw, &result);
            Cy_Adc_Channel_ClearInterruptStatus(channel, &status);
            if (result.valid)
            {
                adc_raw[i] = raw;
                adc_ms[i] = now;
                adc_seen |= bit;
                adc_pending |= bit;
            }
        }
        if (status.grpDone || now - trigger_ms[i] >= GATE_ADC_RETRY_MS)
        {
            Cy_Adc_Channel_SoftwareTrigger(channel);
            trigger_ms[i] = now;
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
