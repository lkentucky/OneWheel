static void draw_gate(void)
{
    static const char *const input[] = {"UP    A0", "FWD   A1", "+120  A2", "-120  A3"};
    const gate_adc_snapshot_t adc = gate_get_adc();
    gate_observation_t obs = {0};
    char line[35], raw[6], filt[10];
    const int saw_frame = gate_get(&obs);
    const int fresh = saw_frame && !(obs.flags & BC_STALE) && adc.fresh_mask == 15u;

    for (unsigned i = 0; i < 4; ++i)
    {
        if (adc.fresh_mask & (1u << i))
            (void)snprintf(raw, sizeof(raw), "%4u", (unsigned)adc.raw[i]);
        else
            (void)snprintf(raw, sizeof(raw), "  --");
        if (fresh)
            (void)snprintf(filt, sizeof(filt), "%6.1f", (double)obs.filtered[i]);
        else
            (void)snprintf(filt, sizeof(filt), "    --");
        (void)snprintf(line, sizeof(line), "%s   %s   %s", input[i], raw, filt);
        show_line((uint16)(40u + i * 19u), line, RGB565_WHITE);
    }

    const char *status = "WAIT";
    if (adc.fresh_mask != 15u) status = "ADC WAIT";
    else if (obs.flags & BC_STALE) status = "STALE";
    else if (obs.flags & BC_NO_SIGNAL) status = "NO SIGNAL";
    else if (fresh && !obs.available) status = "INVALID";
    else if (fresh && (obs.flags & BC_SATURATED)) status = "SATURATED";
    else if (fresh && (obs.flags & BC_FIELD_INCOHERENT)) status = "POOR FIT";
    else if (fresh && (obs.flags & BC_SIGN_UNCERTAIN)) status = "SIGN ?";
    else if (fresh && (obs.flags & BC_WEAK)) status = "WEAK";
    else if (fresh && obs.available) status = "VALID";
    (void)snprintf(line, sizeof(line), "ADC %u%u%u%u  %s", (unsigned)(adc.fresh_mask & 1u),
        (unsigned)(adc.fresh_mask >> 1) & 1u, (unsigned)(adc.fresh_mask >> 2) & 1u,
        (unsigned)(adc.fresh_mask >> 3) & 1u, status);
    show_line(124, line, fresh && obs.available ? RGB565_GREEN : RGB565_YELLOW);

    if (fresh && obs.available)
        (void)snprintf(line, sizeof(line), "B %+6.1f deg  F %.3g",
                       (double)obs.bearing_deg, (double)obs.field_norm);
    else
        (void)snprintf(line, sizeof(line), "B --   F --");
    show_line(148, line, RGB565_WHITE);
}

