/* Windows host test. Run the firmware main loop with private register memory,
   a deterministic steering input and a simulated 1 ms clock. */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include "telemetry.c"

static void observe_drive(uint32_t, unsigned, int32_t, uint32_t, bool);
#define telemetry_service observe_drive
#define main board_main
#include "main.c"
#undef main
#undef telemetry_service

static jmp_buf finished;
MxSteering mx_steering;
void dxl_uart_init(void) {}
void mx_steering_service(uint32_t now, bool automatic, int16_t goal) {}
int16_t mx_steering_input(void) { return tick_ms < 3600 ? 500 : -400; }
bool mx_steering_bus_busy(void) { return true; }
bool mx_steering_center(void) { return false; }
bool mx_steering_right(void) { return false; }
void kit_init(void) {}
void kit_service(uint32_t now, bool automatic, int turn, unsigned wiper) {}
int kit_lit_indicator(void) { return 0; }
void kit_set_rpm(unsigned rpm) {}
void kit_step_tick(uint32_t now) {}

static void observe_drive(uint32_t now, unsigned kmh, int32_t lateral, uint32_t trip, bool brake)
{
    static uint32_t collision_trip;
    if (now == 3600) {
        assert(!drive_permitted && !drive_pwm_duty && score_seconds >= 3 && lateral > 0 && trip > 10000);
        collision_trip = trip;
        printf("Before restart: score=%u s, trip=%u mm, lateral=%d mm\n",
               (unsigned)score_seconds, (unsigned)trip, (int)lateral);
    }
    if (now == 3650) {
        /* RESET with the accelerator held must not start a new trip. */
        assert(!drive_permitted && trip == collision_trip && lateral > 0);
    }
    if (now == 3740 || now == 6330) {
        printf("Restart at %u ms: score=%u s, trip=%u mm, lateral=%d mm\n",
               (unsigned)now, (unsigned)score_seconds, (unsigned)trip, (int)lateral);
        assert(drive_permitted && kmh == 0 && score_seconds == 0 && trip == 0 && lateral == 0);
        assert(score_frame == 0 && mx_steering.centered && mx_steering.oriented);
        if (now == 6330) longjmp(finished, 1);
    }
    if (now == 6200) {
        /* An extra RESET in an active run cannot erase the distance or score. */
        assert(drive_permitted && score_seconds >= 2 && trip > 1000 && lateral < 0);
    }
    const unsigned next = now + 5;
    const bool accel = (next >= 50 && next < 3550) || (next >= 3610 && next < 3660) ||
                       (next >= 3800 && next < 6100);
    *(volatile uint32_t *)&PTC->PDIR = accel ? BIT(ACCEL_PIN) : 0;
    if (next == 3600) rx_pending = COMMAND_CRASH;
    else if (next == 6250) rx_pending = COMMAND_STOP;
    else if (next == 3650 || next == 3700 || next == 6180 || next == 6300) rx_pending = COMMAND_RESET;
    else if (next == 5 || next == 3705 || next == 6305 || next % 100 == 0) rx_pending = COMMAND_RUN;
    for (unsigned i = 0; i < 5; ++i) LPIT0_Ch0_IRQHandler();
}

int main(void)
{
    assert(VirtualAlloc((void *)0x40000000u, 0x200000, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE));
    assert(VirtualAlloc((void *)(uintptr_t)0xe0000000u, 0x10000, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE));
    mx_steering.centered = mx_steering.oriented = true;
    rx_pending = COMMAND_RESET;
    if (setjmp(finished) == 0) board_main();
    puts("PASS: collision restart, reconnect, FND score, trip distance and starting lane");
    return 0;
}
