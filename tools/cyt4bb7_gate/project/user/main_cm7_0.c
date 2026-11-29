#include "zf_common_headfile.h"
#include "onewheel_platform.h"
#include "Estimation/Gate/gate.h"
#include "Estimation/Gate/bearing_candidate.h"
#include <math.h>
#include <stdio.h>

#if BOARD_GATE_LCD_IPS114
#define screen_color ips114_set_color
#define screen_show ips114_show_string
#else
#define screen_color ips200_set_color
#define screen_show ips200_show_string
#endif

static void screen_init(void)
{
#if BOARD_GATE_LCD_IPS114
    ips114_set_dir(IPS114_CROSSWISE);
    ips114_init();
    ips114_set_font(IPS114_8X16_FONT);
    ips114_full(RGB565_BLACK);
#else
    ips200_set_dir(IPS200_CROSSWISE);
    ips200_init(IPS200_TYPE_SPI);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_full(RGB565_BLACK);
#endif
}

static void show_line(uint16_t y, const char *text, uint16_t color)
{
    char line[31];
    (void)snprintf(line, sizeof(line), "%-30.30s", text);
    screen_color(color, RGB565_BLACK);
    screen_show(0, y, line);
}

static const char *gate_state(const gate_observation_t *obs, int seen, uint8_t fresh)
{
    if (fresh != 0x0fu) return "ADC WAIT";
    if (!seen) return "SOLVER WAIT";
    if (obs->flags & BC_STALE) return "STALE";
    if (obs->flags & BC_NO_SIGNAL) return "NO SIGNAL";
    if (obs->flags & BC_INPUT_BAD) return "INPUT BAD";
    if (!obs->available) return "INVALID";
    if (obs->flags & BC_SATURATED) return "SATURATED";
    if (obs->flags & BC_FIELD_INCOHERENT) return "POOR FIT";
    if (obs->flags & BC_SIGN_UNCERTAIN) return "SIGN ?";
    if (obs->flags & BC_WEAK) return "WEAK";
    return "VALID";
}

static void screen_update(void)
{
    static const char *const labels[] = {
        "UP   P18.1", "FWD  P18.0", "+120 P18.3", "-120 P18.2"
    };
    char line[31], raw[6], filt[8];
    gate_observation_t obs = {0};
    const gate_adc_snapshot_t adc = gate_get_adc();
    const int seen = gate_get(&obs);
    const int fresh = seen && !(obs.flags & BC_STALE) && adc.fresh_mask == 0x0fu;

    for (unsigned i = 0; i < 4u; ++i)
    {
        if (adc.fresh_mask & (1u << i))
            (void)snprintf(raw, sizeof(raw), "%4u", (unsigned)adc.raw[i]);
        else
            (void)snprintf(raw, sizeof(raw), "  --");
        if (fresh && isfinite(obs.filtered[i]))
            (void)snprintf(filt, sizeof(filt), "%6.1f", (double)obs.filtered[i]);
        else
            (void)snprintf(filt, sizeof(filt), "    --");
        (void)snprintf(line, sizeof(line), "%s  %s   %s", labels[i], raw, filt);
        show_line((uint16_t)(32u + 16u * i), line, RGB565_WHITE);
    }

    (void)snprintf(line, sizeof(line), "ADC %u%u%u%u  %s",
        (unsigned)(adc.fresh_mask & 1u), (unsigned)((adc.fresh_mask >> 1) & 1u),
        (unsigned)((adc.fresh_mask >> 2) & 1u), (unsigned)((adc.fresh_mask >> 3) & 1u),
        gate_state(&obs, seen, adc.fresh_mask));
    show_line(96, line, fresh && obs.available ? RGB565_GREEN : RGB565_YELLOW);

    if (fresh && obs.available && isfinite(obs.bearing_deg))
        (void)snprintf(line, sizeof(line), "B %+6.1fdeg  F %.3g",
                       (double)obs.bearing_deg, (double)obs.field_norm);
    else
        (void)snprintf(line, sizeof(line), "B --  F --");
    show_line(112, line, RGB565_WHITE);
}

int main(void)
{
    uint32_t last_draw_ms = 0;

    clock_init(SYSTEM_CLOCK_250M);
    SCB_DisableDCache();
    screen_init();
    show_line(0, "GATE TEST / LEVEL", RGB565_CYAN);
    show_line(16, "CH    PIN    RAW     FILT", RGB565_CYAN);
    screen_update();
    gate_init();
    pit_ms_init(PIT_CH0, 1);

    for (;;)
    {
        gate_poll();
        const uint32_t now = gate_uptime_ms();
        if (now - last_draw_ms >= 100u)
        {
            last_draw_ms = now;
            screen_update();
        }
    }
}
