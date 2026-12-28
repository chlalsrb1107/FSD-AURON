#ifndef AURON_TELEMETRY_H
#define AURON_TELEMETRY_H
#include <stdbool.h>
#include <stdint.h>
extern volatile uint32_t telemetry_frames;
void telemetry_init(void);
void drive_control_init(void);
bool drive_control_service(uint32_t now, bool accelerator_released);
bool drive_control_take_restart(void);
void drive_control_set_speed(uint32_t now, unsigned speed, unsigned maximum, bool powered);
bool telemetry_auto_goal(uint32_t now, int16_t *goal);
bool telemetry_auto_drive(uint32_t now, int16_t *goal, int *speed_kmh);
bool telemetry_take_center(void);
bool telemetry_take_right(void);
bool telemetry_take_lcd_init(void);
void telemetry_cabin(int temperature_c, int fan_level, unsigned wiper);
int telemetry_turn_signal(void);
void telemetry_environment(unsigned flags, unsigned humidity, unsigned light, unsigned distance_cm);
void telemetry_kit_environment(unsigned flags, unsigned humidity, unsigned light,
                               unsigned distance_mm, uint32_t near_events, bool rain,
                               int indicator, unsigned humidity_status);
void telemetry_kit_rpm(unsigned rpm, unsigned position_steps, unsigned target_steps);
void telemetry_steering_status(unsigned flags, unsigned position, unsigned center, unsigned model,
                               unsigned id, uint32_t baud, unsigned protocol, unsigned error);
void telemetry_service(uint32_t now, unsigned speed_kmh, int32_t lateral_mm,
                       uint32_t distance_mm, bool brake);
#endif
