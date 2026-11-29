#include "zf_common_headfile.h"
#include "Estimation/Gate/gate.h"

void pit0_ch0_isr(void)
{
    pit_isr_flag_clear(PIT_CH0);
    gate_capture_1ms();
}

void pit0_ch1_isr(void) {}
void pit0_ch2_isr(void) {}
void pit0_ch10_isr(void) {}
void pit0_ch11_isr(void) {}
void pit0_ch12_isr(void) {}
void pit0_ch13_isr(void) {}
void pit0_ch14_isr(void) {}
void pit0_ch15_isr(void) {}
void pit0_ch16_isr(void) {}
void pit0_ch17_isr(void) {}
void pit0_ch18_isr(void) {}
void pit0_ch19_isr(void) {}
void pit0_ch20_isr(void) {}
void pit0_ch21_isr(void) {}
void uart0_isr(void) {}
void uart1_isr(void) {}
void uart2_isr(void) {}
void uart3_isr(void) {}
void uart4_isr(void) {}
void uart5_isr(void) {}
void uart6_isr(void) {}
void gpio_0_exti_isr(void) {}
void gpio_1_exti_isr(void) {}
void gpio_2_exti_isr(void) {}
void gpio_3_exti_isr(void) {}
void gpio_4_exti_isr(void) {}
void gpio_5_exti_isr(void) {}
void gpio_6_exti_isr(void) {}
void gpio_7_exti_isr(void) {}
void gpio_8_exti_isr(void) {}
void gpio_9_exti_isr(void) {}
void gpio_10_exti_isr(void) {}
void gpio_11_exti_isr(void) {}
void gpio_12_exti_isr(void) {}
void gpio_13_exti_isr(void) {}
void gpio_14_exti_isr(void) {}
void gpio_15_exti_isr(void) {}
void gpio_16_exti_isr(void) {}
void gpio_17_exti_isr(void) {}
void gpio_18_exti_isr(void) {}
void gpio_19_exti_isr(void) {}
void gpio_20_exti_isr(void) {}
void gpio_21_exti_isr(void) {}
void gpio_22_exti_isr(void) {}
void gpio_23_exti_isr(void) {}
