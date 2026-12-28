#include "S32K144.h"
#include "oled.h"
#include "instruments.h"
#include "telemetry.h"
#include "wiper.h"
#include "dxl_manual.h"
#ifdef AURON_KIT_FULL
#include "kit_io.h"
#endif
#include <stdbool.h>
#include <stdint.h>

/* MDL03 Lab 3-3. The EVB switches are active high. */
#define ACCEL_PIN 12u
#define BRAKE_PIN 13u
#define BIT(n) (1u << (n))
#ifndef AURON_KIT_CDS
#define AURON_KIT_CDS 0
#endif
#ifndef AURON_KIT_SCORE
#define AURON_KIT_SCORE 0
#endif

#if AURON_KIT_SCORE
enum {
    SCORE_SEGMENT_SHIFT = 8, SCORE_DIGIT_COUNT = 6, SCORE_MAX_SECONDS = 999999,
    SCORE_SEGMENTS = 0x7Fu << SCORE_SEGMENT_SHIFT, SCORE_DIGITS = (0x1Fu << 1) | BIT(17)
};
static volatile uint32_t score_seconds;
static volatile uint32_t score_frame;

/* MDL04/10. Pack a new frame in main when the displayed second changes. */
static void score_publish(uint32_t seconds)
{
    if (seconds == score_seconds) return;
    score_seconds = seconds;
    uint32_t digits = 0;
    for (unsigned place = 0; place < SCORE_DIGIT_COUNT; ++place) {
        digits = (digits << 4) | (seconds % 10u);
        seconds /= 10u;
    }
    score_frame = digits;
}

static void score_scan(void)
{
    /* COM header positions 1 through 6 correspond to signals COM6 through COM1. */
    static const uint8_t pins[SCORE_DIGIT_COUNT] = {1, 2, 3, 4, 5, 17};
    static const uint8_t glyph[] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
    static uint32_t digits;
    static unsigned place;
    PTD->PCOR = SCORE_SEGMENTS | SCORE_DIGITS;
    if (place == 0) digits = score_frame;
    PTD->PSOR = ((uint32_t)glyph[digits & 0x0Fu] << SCORE_SEGMENT_SHIFT) | BIT(pins[place]);
    digits >>= 4;
    if (++place == SCORE_DIGIT_COUNT) place = 0;
}
#endif
enum { RED = 15, GREEN = 16, BLUE = 0, UPDATE_MS = 5,
       DEBOUNCE_MS = 12, MAX_SPEED_MM_S = 22222, CENTER_HOLD_MS = 700,
       ROAD_EDGE_MM = 3500, WIPER_SW_PIN = 7, MS_PER_SECOND = 1000,
       LPIT_CLOCK_HZ = 24000000, LPIT_IRQ_PRIORITY = 8 };

typedef struct {
    bool candidate;
    bool down;
    uint32_t changed_ms;
} Button;

volatile struct {
    bool ptc12_raw;
    bool ptc13_raw;
    bool accel;
    bool brake;
    bool wiper_button;
    int32_t speed_mm_s;
    uint16_t steering_model;
    uint16_t steering_position;
    bool steering_valid;
    bool steering_centered;
    bool steering_automatic;
    int32_t steering;
    int32_t lateral_mm;
    uint32_t updates;
} manual;

static volatile uint32_t tick_ms;

void LPIT0_Ch0_IRQHandler(void)
{
    LPIT0->MSR = LPIT_MSR_TIF0_MASK;  /* Write one to clear. */
    ++tick_ms;
#ifdef AURON_KIT_FULL
    kit_step_tick(tick_ms);
#endif
#if AURON_KIT_SCORE
    score_scan();
#endif
}

static void init(void)
{
    PCC->PCCn[PCC_PORTA_INDEX] |= PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_PORTC_INDEX] |= PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_PORTD_INDEX] |= PCC_PCCn_CGC_MASK;
    PORTC->PCR[ACCEL_PIN] = PORT_PCR_MUX(1);
    PORTC->PCR[BRAKE_PIN] = PORT_PCR_MUX(1);
    PTC->PDDR &= ~(BIT(ACCEL_PIN) | BIT(BRAKE_PIN));
    PTA->PDDR &= ~BIT(WIPER_SW_PIN);
    PORTA->PCR[WIPER_SW_PIN] = PORT_PCR_MUX(1) | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK;
    const uint32_t rgb = BIT(RED) | BIT(GREEN) | BIT(BLUE);
    PTD->PSOR = rgb;
    PORTD->PCR[RED] = PORT_PCR_MUX(1);
    PORTD->PCR[GREEN] = PORT_PCR_MUX(1);
    PORTD->PCR[BLUE] = PORT_PCR_MUX(1);
    PTD->PDDR |= rgb;
    PTD->PCOR = BIT(GREEN);
#if AURON_KIT_SCORE
    PTD->PCOR = SCORE_SEGMENTS | SCORE_DIGITS;
    for (unsigned pin = 1; pin <= 17; ++pin) {
        if ((SCORE_SEGMENTS | SCORE_DIGITS) & BIT(pin)) PORTD->PCR[pin] = PORT_PCR_MUX(1);
    }
    PTD->PDDR |= SCORE_SEGMENTS | SCORE_DIGITS;
#endif

    /* MDL08/09 Lab 9-2. FIRCDIV2 clocks LPIT0 CH0 at 24 MHz for a 1 ms tick. */
    SCG->FIRCDIV = (SCG->FIRCDIV & ~SCG_FIRCDIV_FIRCDIV2_MASK) |
                   SCG_FIRCDIV_FIRCDIV2(2);
    PCC->PCCn[PCC_LPIT_INDEX] &= ~PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_LPIT_INDEX] = PCC_PCCn_PCS(3) | PCC_PCCn_CGC_MASK;
    LPIT0->MCR = LPIT_MCR_M_CEN_MASK;
    LPIT0->MSR = LPIT_MSR_TIF0_MASK;
    LPIT0->MIER = LPIT_MIER_TIE0_MASK;
    const unsigned irq = LPIT0_Ch0_IRQn;
    S32_NVIC->ICPR[irq / 32] = BIT(irq % 32);
    S32_NVIC->IP[irq] = LPIT_IRQ_PRIORITY << 4;
    S32_NVIC->ISER[irq / 32] = BIT(irq % 32);
    LPIT0->TMR[0].TVAL = LPIT_CLOCK_HZ / MS_PER_SECOND - 1u;
    LPIT0->TMR[0].TCTRL = LPIT_TMR_TCTRL_T_EN_MASK;
}

static void debounce(Button *button, bool input, uint32_t now)
{
    if (button->candidate != input) {
        button->candidate = input;
        button->changed_ms = now;
    } else if (now - button->changed_ms >= DEBOUNCE_MS) {
        button->down = input;
    }
}

static unsigned speed_kmh(int32_t speed_mm_s)
{
    return ((unsigned)speed_mm_s * 36u + 5000u) / 10000u;
}

int main(void)
{
    Button accel = {0};
    Button brake = {0};
    /* A switch held through reset must be released before the first command. */
    Button wiper = { .candidate = true, .down = true };
    uint32_t last = 0, last_frame = 0;
    uint32_t distance_mm = 0, forward_remainder = 0;
    int32_t lateral_remainder = 0;
    uint32_t center_since = 0;
    bool center_hold = false, center_done = false;
    bool auto_session = false, auto_blocked = false, release_accelerator = false;
#ifdef AURON_KIT_FULL
    unsigned manual_wiper = WIPER_OFF;
#endif
#if AURON_KIT_SCORE
    uint32_t score_start = 0;
    bool score_running = false;
#endif
    init();
    drive_control_init();
#if AURON_KIT_CDS
    PORTC->PCR[16] = PORT_PCR_MUX(0);
    PCC->PCCn[PCC_ADC0_INDEX] &= ~PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_ADC0_INDEX] = PCC_PCCn_PCS(3) | PCC_PCCn_CGC_MASK;
    ADC0->SC1[0] = ADC_SC1_ADCH(63);
    ADC0->CFG1 = ADC_CFG1_MODE(1);
    ADC0->CFG2 = ADC_CFG2_SMPLTS(12);
    ADC0->SC2 = 0;
    ADC0->SC3 = 0;
    ADC0->SC1[0] = ADC_SC1_ADCH(14);
#endif
    oled_init();
    telemetry_init();
    wiper_init();
    dxl_uart_init();
#ifdef AURON_KIT_FULL
    kit_init();
#endif
    for (;;) {
        const uint32_t now = tick_ms;
        const uint32_t input = PTC->PDIR;
        const bool drive_allowed = drive_control_service(now, !accel.down && !(input & BIT(ACCEL_PIN)));
        if (drive_control_take_restart()) {
            /* Lateral zero is the starting lane. Keep the MX wheel calibration. */
            manual.speed_mm_s = manual.lateral_mm = 0;
            distance_mm = forward_remainder = 0;
            lateral_remainder = 0;
#if AURON_KIT_SCORE
            score_publish(0);
            score_running = false;
#endif
        }
        if (!drive_allowed) manual.speed_mm_s = 0;
        if (input & BIT(BRAKE_PIN)) drive_control_set_speed(now, 0u, MAX_SPEED_MM_S, false);
        int16_t auto_goal;
        int auto_kmh;
        const bool auto_request = telemetry_auto_drive(now, &auto_goal, &auto_kmh);
        if (auto_session && (!auto_request || (input & BIT(BRAKE_PIN)) || mx_steering.error)) {
            release_accelerator = true;
            manual.speed_mm_s = 0;
            drive_control_set_speed(now, 0u, MAX_SPEED_MM_S, false);
        }
        if (!accel.down && !(input & BIT(ACCEL_PIN))) release_accelerator = false;
        if (!auto_request) auto_blocked = false;
        else if ((input & BIT(BRAKE_PIN)) || mx_steering.error) auto_blocked = true;
        auto_session = auto_request && !auto_blocked && !(input & BIT(BRAKE_PIN)) &&
                       (auto_session || (manual.speed_mm_s == 0 && !(input & BIT(ACCEL_PIN))));
        mx_steering_service(now, auto_session, auto_goal);
        if (telemetry_take_center() && manual.speed_mm_s == 0 && !auto_session)
            (void)mx_steering_center();
        if (telemetry_take_right() && manual.speed_mm_s == 0 && !auto_session)
            (void)mx_steering_right();
        telemetry_service(now, speed_kmh(manual.speed_mm_s), manual.lateral_mm,
                          distance_mm, manual.brake);
#ifdef AURON_KIT_FULL
        kit_service(now, auto_session, telemetry_turn_signal(), manual_wiper);
#endif
        if (!mx_steering_bus_busy()) oled_service(now);
        if (now - last < UPDATE_MS) continue;
#if AURON_KIT_CDS
        if (ADC0->SC1[0] & ADC_SC1_COCO_MASK) {
            telemetry_environment(2u, 0u, (unsigned)ADC0->R[0], 0u);
            ADC0->SC1[0] = ADC_SC1_ADCH(14);
        }
#endif
        const int32_t dt = (int32_t)(now - last > 50u ? 50u : now - last);
        last = now;
        const bool accel_pressed = (input & BIT(ACCEL_PIN)) != 0;
        const bool brake_pressed = (input & BIT(BRAKE_PIN)) != 0;
        manual.ptc12_raw = accel_pressed;
        manual.ptc13_raw = brake_pressed;
        debounce(&accel, accel_pressed, now);
        debounce(&brake, brake_pressed, now);
        const bool was_down = wiper.down;
        debounce(&wiper, (PTA->PDIR & BIT(WIPER_SW_PIN)) == 0, now);
        manual.wiper_button = wiper.down;
#ifdef AURON_KIT_FULL
        if (!auto_session && wiper.down && !was_down) manual_wiper = (manual_wiper + 1u) % 3u;
#else
        if (wiper.down && !was_down) wiper_cycle_mode();
#endif
        wiper_service(now);
        manual.accel = accel.down && !brake.down;
        manual.brake = brake.down;

        int32_t speed = manual.speed_mm_s;
        const bool cruise = auto_session && auto_kmh >= 0;
        const int32_t cruise_speed = cruise ? (auto_kmh * 10000 + 18) / 36 : 0;
        if (!drive_allowed || release_accelerator ||
            (auto_session && (!mx_steering.automatic || !mx_steering.valid))) speed = 0;
        else if (manual.brake) speed -= 8 * dt;
        else if (cruise) {
            if (speed < cruise_speed) {
                speed += 3 * dt;
                if (speed > cruise_speed) speed = cruise_speed;
            } else if (speed > cruise_speed) {
                speed -= 7 * dt;
                if (speed < cruise_speed) speed = cruise_speed;
            }
        }
        else if (manual.accel) speed += 5 * dt / 2;
        else speed -= dt / 2;
        if (speed < 0) speed = 0;
        if (speed > MAX_SPEED_MM_S) speed = MAX_SPEED_MM_S;
        manual.speed_mm_s = speed;
#if AURON_KIT_SCORE
        if (!drive_allowed) {
            score_running = false;
        } else if (!score_running && speed > 0) {
            score_start = now;
            score_publish(0);
            score_running = true;
        } else if (score_running && score_seconds < SCORE_MAX_SECONDS) {
            const uint32_t seconds = (now - score_start) / MS_PER_SECOND;
            score_publish(seconds < SCORE_MAX_SECONDS ? seconds : SCORE_MAX_SECONDS);
        }
#endif
        /* At a steady low cruise speed the motor still needs its driving duty. */
        const bool powered = cruise ? (cruise_speed > 0 && speed <= cruise_speed) : manual.accel;
        drive_control_set_speed(now, manual.brake || (input & BIT(BRAKE_PIN)) ? 0u : (unsigned)speed,
                                MAX_SPEED_MM_S, powered);
        if (accel.down && brake.down && speed == 0 && mx_steering.torque_off) {
            if (!center_hold) {
                center_hold = true;
                center_since = now;
            }
            if (!center_done && now - center_since >= CENTER_HOLD_MS) {
                center_done = mx_steering_center();
            }
        } else {
            center_hold = false;
            center_done = false;
        }
        manual.steering_model = mx_steering.model;
        manual.steering_position = mx_steering.position;
        manual.steering_valid = mx_steering.valid;
        manual.steering_centered = mx_steering.centered;
        manual.steering_automatic = mx_steering.automatic;
        manual.steering = mx_steering_input();
        const unsigned steering_flags = (mx_steering.valid ? 1u : 0u) |
            (mx_steering.centered ? 2u : 0u) | (mx_steering.automatic ? 4u : 0u) |
            (mx_steering.torque_off ? 8u : 0u) | (mx_steering.oriented ? 16u : 0u);
        telemetry_steering_status(steering_flags, mx_steering.position, mx_steering.center,
                                  mx_steering.model, mx_steering.id, mx_steering.baud,
                                  mx_steering.protocol, mx_steering.error);
        const int32_t lateral_speed = speed * manual.steering / (auto_session ? 10000 : 4000);
        const int32_t displacement = lateral_speed * dt + lateral_remainder;
        const int32_t next = manual.lateral_mm + displacement / 1000;
        if (next < -ROAD_EDGE_MM || next > ROAD_EDGE_MM) {
            manual.lateral_mm = next < 0 ? -ROAD_EDGE_MM : ROAD_EDGE_MM;
            lateral_remainder = 0;
        } else {
            manual.lateral_mm = next;
            lateral_remainder = displacement % 1000;
        }
        const uint32_t forward = (uint32_t)speed * (uint32_t)dt + forward_remainder;
        distance_mm += forward / 1000u;
        forward_remainder = forward % 1000u;
        const unsigned kmh = speed_kmh(speed);
        int indicator = 0;
#ifdef AURON_KIT_FULL
        kit_set_rpm(dash_rpm(kmh));
        indicator = kit_lit_indicator();
#endif
        if (now - last_frame >= 50u && oled_can_render()) {
            last_frame = now;
            oled_render_cluster(kmh, indicator);
        }
        ++manual.updates;

        const unsigned colour = manual.brake ? RED : speed > 0 ? BLUE : GREEN;
        PTD->PSOR = (BIT(RED) | BIT(GREEN) | BIT(BLUE)) & ~BIT(colour);
        PTD->PCOR = BIT(colour);
    }
}
