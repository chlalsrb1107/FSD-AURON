#ifndef AURON_STAGE_OLED_H
#define AURON_STAGE_OLED_H
#include <stdbool.h>
#include <stdint.h>
extern uint8_t oled_frame[1024];
extern volatile int oled_car_x;
extern volatile uint32_t oled_frames;
extern volatile uint8_t oled_i2c_address;
extern volatile uint32_t oled_i2c_errors;
void oled_render(int32_t lateral_mm, uint32_t distance_mm, unsigned speed_kmh);
void oled_render_cluster(unsigned speed_kmh, int indicator);
void oled_init(void);
void oled_service(uint32_t now);
bool oled_can_render(void);
#endif
