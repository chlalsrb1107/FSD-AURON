#ifndef AURON_KIT_IO_H
#define AURON_KIT_IO_H
#include <stdbool.h>
#include <stdint.h>
void kit_init(void);
void kit_service(uint32_t now, bool automatic, int turn, unsigned manual_wiper);
int kit_lit_indicator(void);
void kit_set_rpm(unsigned rpm);
void kit_step_tick(uint32_t now);
#endif
