#ifndef ONEWHEEL_PLATFORM_H
#define ONEWHEEL_PLATFORM_H

/* Select IPS114 for the pin reference's screen, or IPS200 for OneWheel. */
#define BOARD_GATE_LCD_IPS114 0

/* Model channel order from project-main-51165c7a2c90, Coil.h. */
#define GATE_ADC_UP ADC2_CH01_P18_1
#define GATE_ADC_FORWARD ADC2_CH00_P18_0
#define GATE_ADC_PLUS_120 ADC2_CH03_P18_3
#define GATE_ADC_MINUS_120 ADC2_CH02_P18_2
#endif
