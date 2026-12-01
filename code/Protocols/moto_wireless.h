#ifndef MOTO_WIRELESS_H
#define MOTO_WIRELESS_H
#include "zf_common_typedef.h"
uint8 moto_wifi_connect(void);
void moto_wifi_disconnect(void);
uint8 moto_wifi_connected(void);
void moto_wifi_poll(uint32 now);
#endif
