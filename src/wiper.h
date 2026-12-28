#ifndef AURON_WIPER_H
#define AURON_WIPER_H
#include <stdint.h>

enum WiperMode { WIPER_OFF, WIPER_LOW, WIPER_HIGH };
extern volatile enum WiperMode wiper_mode;
extern volatile uint16_t wiper_pulse_us;
void wiper_init(void);
void wiper_cycle_mode(void);
void wiper_service(uint32_t now);
#endif
