#include "telemetry.h"
#include "S32K144.h"
#include <stdio.h>
#include <string.h>

enum { MOTOR_FORWARD = 4, MOTOR_REVERSE = 5, BUZZER = 2,
       MOTOR_PWM_TOP = 4095, MOTOR_START_PERCENT = 57, MOTOR_RAMP_MS = 250,
       HEARTBEAT_TIMEOUT_MS = 400, BUZZ_MS = 450 };
enum { COMMAND_RESET = 1u, COMMAND_RUN = 2u, COMMAND_CRASH = 4u, COMMAND_STOP = 8u,
       COMMAND_AUTO = 16u, COMMAND_MANUAL = 32u, COMMAND_CENTER = 64u, COMMAND_RIGHT = 128u,
       COMMAND_TURN_LEFT = 256u, COMMAND_TURN_RIGHT = 512u, COMMAND_LCD_INIT = 1024u };

static bool armed, heartbeat_seen, crash_latched, buzzing, pwm_enabled;
static bool drive_restart_pending;
static uint32_t last_heartbeat, buzz_started, pwm_started;
static const char *control_reply;
static volatile unsigned rx_pending;
static volatile int16_t rx_goal;
static volatile int rx_speed = -1, rx_turn;
static int16_t steering_goal;
static int cruise_kmh = -1, command_turn;
static int turn_signal;
static uint32_t auto_at;
static bool auto_requested, center_requested, right_requested, lcd_init_requested;
static struct {
    unsigned flags, position, center, model, id, protocol, error;
    uint32_t baud;
    bool available;
} steering_status;

volatile uint32_t telemetry_frames;
volatile uint32_t telemetry_rx_bytes, telemetry_rx_errors, telemetry_rx_commands;
volatile uint32_t drive_crash_count;
volatile unsigned drive_pwm_duty;
volatile bool drive_permitted;

void telemetry_init(void)
{
    /* PTB0/1 ALT2, separate from the OLED on PTA2/3. */
    PCC->PCCn[PCC_PORTB_INDEX] |= PCC_PCCn_CGC_MASK;
    PORTB->PCR[0] = PORT_PCR_MUX(2);
    PORTB->PCR[1] = PORT_PCR_MUX(2);
    PCC->PCCn[PCC_LPUART0_INDEX] &= ~PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_LPUART0_INDEX] = PCC_PCCn_PCS(3) | PCC_PCCn_CGC_MASK;
    LPUART0->CTRL = 0;
    /* FIRCDIV2 (24 MHz), 16x oversampling, 9600 baud, 8N1. */
    LPUART0->BAUD = LPUART_BAUD_OSR(15) | LPUART_BAUD_SBR(156);
    const unsigned irq = LPUART0_RxTx_IRQn;
    S32_NVIC->ICPR[irq / 32] = 1u << (irq % 32);
    S32_NVIC->IP[irq] = 6u << 4;
    S32_NVIC->ISER[irq / 32] = 1u << (irq % 32);
    LPUART0->CTRL = LPUART_CTRL_TE_MASK | LPUART_CTRL_RE_MASK |
                    LPUART_CTRL_RIE_MASK | LPUART_CTRL_ORIE_MASK;
}

static void motor_stop(void)
{
    if (pwm_enabled) {
        /* Both driver inputs go low immediately, independent of the PWM reload. */
        PORTB->PCR[MOTOR_FORWARD] = PORT_PCR_MUX(1);
        PORTB->PCR[MOTOR_REVERSE] = PORT_PCR_MUX(1);
        FTM0->CONTROLS[MOTOR_FORWARD].CnV = 0u;
        pwm_enabled = false;
    }
    drive_pwm_duty = 0u;
}

void drive_control_init(void)
{
    PCC->PCCn[PCC_PORTB_INDEX] |= PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_PORTC_INDEX] |= PCC_PCCn_CGC_MASK;
    const uint32_t motor_pins = (1u << MOTOR_FORWARD) | (1u << MOTOR_REVERSE);
    PTB->PCOR = motor_pins;
    PTB->PDDR |= motor_pins;
    PORTB->PCR[MOTOR_FORWARD] = PORT_PCR_MUX(1);
    PORTB->PCR[MOTOR_REVERSE] = PORT_PCR_MUX(1);
    PTC->PCOR = 1u << BUZZER;
    PTC->PDDR |= 1u << BUZZER;
    PORTC->PCR[BUZZER] = PORT_PCR_MUX(1);

    /* Share the 6 MHz FIRCDIV1 setting used by the wiper's FTM3. */
    SCG->FIRCDIV = (SCG->FIRCDIV & ~SCG_FIRCDIV_FIRCDIV1_MASK) |
                  SCG_FIRCDIV_FIRCDIV1(4);
    PCC->PCCn[PCC_FTM0_INDEX] &= ~PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_FTM0_INDEX] = PCC_PCCn_PCS(3) | PCC_PCCn_CGC_MASK;
    FTM0->SC = 0u;
    FTM0->CNTIN = 0u;
    FTM0->CNT = 0u;
    FTM0->MOD = MOTOR_PWM_TOP;
    const uint32_t mode = FTM_CnSC_MSB_MASK | FTM_CnSC_ELSB_MASK;
    FTM0->CONTROLS[MOTOR_FORWARD].CnSC = mode;
    FTM0->CONTROLS[MOTOR_REVERSE].CnSC = mode;
    FTM0->CONTROLS[MOTOR_FORWARD].CnV = 0u;
    FTM0->CONTROLS[MOTOR_REVERSE].CnV = 0u;
    FTM0->SC = FTM_SC_PWMEN4_MASK | FTM_SC_PWMEN5_MASK | FTM_SC_CLKS(3);
    control_reply = "CTRL,LINK_LOST\n";
}

static bool take_number(const char **cursor, int low, int high, int *out)
{
    const char *value = *cursor;
    const bool negative = *value == '-';
    if (negative) ++value;
    if (*value < '0' || *value > '9') return false;
    int number = 0;
    while (*value >= '0' && *value <= '9') {
        number = number * 10 + *value++ - '0';
        if (number > 1000) return false;
    }
    number = negative ? -number : number;
    if (number < low || number > high) return false;
    *out = number;
    *cursor = value;
    return true;
}

static bool parse_auto_goal(const char *p)
{
    int goal, speed = -1, turn = 0;
    if (!take_number(&p, -1000, 1000, &goal)) return false;
    if (*p && (*p++ != ',' || !take_number(&p, 0, 80, &speed) ||
               *p++ != ',' || !take_number(&p, -1, 1, &turn))) return false;
    if (*p) return false;
    rx_goal = (int16_t)goal;
    rx_speed = speed;
    rx_turn = turn;
    return true;
}

static unsigned command_byte(int byte)
{
    static char line[24];
    static unsigned length;
    static bool discard;
    if (byte < 0) {
        discard = true;
    } else if (byte == '\n') {
        line[length] = '\0';
        length = 0u;
        const bool valid = !discard;
        discard = false;
        if (valid) {
            if (strcmp(line, "CRASH") == 0) return COMMAND_CRASH;
            if (strcmp(line, "STOP") == 0) return COMMAND_STOP;
            if (strcmp(line, "RESET") == 0) return COMMAND_RESET;
            if (strcmp(line, "RUN") == 0) return COMMAND_RUN;
            if (strcmp(line, "MANUAL") == 0) return COMMAND_MANUAL;
            if (strcmp(line, "CENTER") == 0) return COMMAND_CENTER;
            if (strcmp(line, "RIGHT") == 0) return COMMAND_RIGHT;
            if (strcmp(line, "LCDINIT") == 0) return COMMAND_LCD_INIT;
            if (strcmp(line, "TL") == 0) return COMMAND_TURN_LEFT;
            if (strcmp(line, "TR") == 0) return COMMAND_TURN_RIGHT;
            if (strncmp(line, "AUTO,", 5) == 0 && parse_auto_goal(line + 5)) return COMMAND_AUTO;
        }
    } else if (!discard) {
        const bool allowed = (byte >= 'A' && byte <= 'Z') || (byte >= '0' && byte <= '9') ||
                             byte == ',' || byte == '-';
        if (allowed && length < sizeof(line) - 1u) line[length++] = (char)byte;
        else discard = true;
    }
    return 0u;
}

void LPUART0_RxTx_IRQHandler(void)
{
    const uint32_t errors = LPUART_STAT_OR_MASK | LPUART_STAT_NF_MASK |
                            LPUART_STAT_FE_MASK | LPUART_STAT_PF_MASK;
    for (unsigned n = 0; n < 32u; ++n) {
        const uint32_t status = LPUART0->STAT;
        if (!(status & (LPUART_STAT_RDRF_MASK | errors))) break;
        int byte = -1;
        if (status & LPUART_STAT_RDRF_MASK) {
            byte = (uint8_t)LPUART0->DATA;
            ++telemetry_rx_bytes;
        }
        if (status & errors) {
            LPUART0->STAT = status & errors;
            byte = -1;
            ++telemetry_rx_errors;
        }
        const unsigned command = command_byte(byte);
        if (command) {
            rx_pending |= command;
            ++telemetry_rx_commands;
        }
    }
}

static bool apply_drive_commands(uint32_t now, bool accelerator_released, unsigned commands)
{
    if (commands & COMMAND_CRASH) {
        armed = false;
        motor_stop();
        if (!crash_latched) {
            crash_latched = true;
            buzz_started = now;
            buzzing = true;
            PTC->PSOR = 1u << BUZZER;
            ++drive_crash_count;
        }
        control_reply = "CTRL,STOPPED\n";
    } else if (commands & COMMAND_STOP) {
        armed = false;
    } else {
        if (armed && now - last_heartbeat >= HEARTBEAT_TIMEOUT_MS) {
            armed = false;
            control_reply = "CTRL,LINK_LOST\n";
        }
        if ((commands & COMMAND_RESET) && accelerator_released && (!armed || !heartbeat_seen)) {
            /* READY may be retried until RUN arrives. Start each trip once. */
            if (!armed) {
                drive_restart_pending = true;
                lcd_init_requested = true;
            }
            armed = true;
            heartbeat_seen = false;
            crash_latched = false;
            last_heartbeat = now;
            control_reply = "CTRL,READY\n";
        } else if ((commands & COMMAND_RUN) && armed) {
            heartbeat_seen = true;
            last_heartbeat = now;
        }
    }
    if (buzzing && now - buzz_started >= BUZZ_MS) {
        PTC->PCOR = 1u << BUZZER;
        buzzing = false;
    }
    drive_permitted = armed && heartbeat_seen;
    if ((commands & COMMAND_LCD_INIT) && armed) lcd_init_requested = true;
    if (!drive_permitted) motor_stop();
    if (!drive_permitted || (commands & (COMMAND_MANUAL | COMMAND_RESET | COMMAND_CRASH | COMMAND_STOP))) {
        auto_requested = false;
        turn_signal = 0;
    } else if (commands & COMMAND_AUTO) {
        auto_requested = true;
        auto_at = now;
        turn_signal = cruise_kmh >= 0 ? command_turn :
                      commands & COMMAND_TURN_LEFT ? -1 : commands & COMMAND_TURN_RIGHT ? 1 : 0;
    }
    if (commands & (COMMAND_CRASH | COMMAND_STOP | COMMAND_RESET)) {
        center_requested = right_requested = false;
    } else {
        if (commands & COMMAND_CENTER) center_requested = true;
        if (commands & COMMAND_RIGHT) right_requested = true;
    }
    return drive_permitted;
}

bool drive_control_service(uint32_t now, bool accelerator_released)
{
    unsigned commands = 0u;
    if (rx_pending) {
        /* OLED transfers can span UART characters; the ISR keeps their bytes intact. */
        const unsigned irq = LPUART0_RxTx_IRQn;
        const uint32_t mask = 1u << (irq % 32);
        S32_NVIC->ICER[irq / 32] = mask;
        __asm volatile ("" ::: "memory");
        commands = rx_pending;
        steering_goal = rx_goal;
        cruise_kmh = rx_speed;
        command_turn = rx_turn;
        rx_pending = 0u;
        S32_NVIC->ISER[irq / 32] = mask;
    }
    return apply_drive_commands(now, accelerator_released, commands);
}

bool telemetry_auto_goal(uint32_t now, int16_t *goal)
{
    *goal = steering_goal;
    return drive_permitted && auto_requested && now - auto_at < HEARTBEAT_TIMEOUT_MS;
}

bool telemetry_auto_drive(uint32_t now, int16_t *goal, int *speed_kmh)
{
    *speed_kmh = cruise_kmh;
    return telemetry_auto_goal(now, goal);
}

bool telemetry_take_center(void)
{
    const bool requested = center_requested;
    center_requested = false;
    return requested;
}

int telemetry_turn_signal(void) { return turn_signal; }

bool telemetry_take_lcd_init(void)
{
    const bool requested = lcd_init_requested;
    lcd_init_requested = false;
    return requested;
}

bool drive_control_take_restart(void)
{
    const bool restarted = drive_restart_pending;
    drive_restart_pending = false;
    return restarted;
}

bool telemetry_take_right(void)
{
    const bool requested = right_requested;
    right_requested = false;
    return requested;
}

void telemetry_steering_status(unsigned flags, unsigned position, unsigned center, unsigned model,
                               unsigned id, uint32_t baud, unsigned protocol, unsigned error)
{
    steering_status.flags = flags;
    steering_status.position = position;
    steering_status.center = center;
    steering_status.model = model;
    steering_status.id = id;
    steering_status.baud = baud;
    steering_status.protocol = protocol;
    steering_status.error = error;
    steering_status.available = true;
}

void drive_control_set_speed(uint32_t now, unsigned speed, unsigned maximum, bool powered)
{
    if (!drive_permitted || !speed || !maximum) {
        motor_stop();
        return;
    }
    const unsigned proportional = (speed > maximum ? maximum : speed) * MOTOR_PWM_TOP / maximum;
    const unsigned minimum = MOTOR_PWM_TOP * MOTOR_START_PERCENT / 100u;
    unsigned duty = powered && proportional < minimum ? minimum : proportional;
    if (!duty) {
        motor_stop();
        return;
    }
    if (!pwm_enabled) pwm_started = now;
    const uint32_t elapsed = now - pwm_started;
    if (elapsed < MOTOR_RAMP_MS) duty = duty * elapsed / MOTOR_RAMP_MS;
    FTM0->CONTROLS[MOTOR_FORWARD].CnV = duty;
    if (!pwm_enabled) {
        PORTB->PCR[MOTOR_FORWARD] = PORT_PCR_MUX(2);
        PORTB->PCR[MOTOR_REVERSE] = PORT_PCR_MUX(2);
        pwm_enabled = true;
    }
    drive_pwm_duty = duty;
}

static unsigned environment_flags, environment_humidity, environment_light, environment_distance;
static unsigned environment_mm;
static uint32_t proximity_events;
static bool has_kit_environment, raining;
static int indicator_phase;
static unsigned rh_status;
static unsigned gauge_rpm, gauge_position, gauge_target;
static int cabin_temperature = -99, cabin_fan = -1;
static unsigned cabin_wiper;

void telemetry_cabin(int temperature_c, int fan_level, unsigned wiper)
{
    cabin_temperature = temperature_c;
    cabin_fan = fan_level;
    cabin_wiper = wiper;
}

void telemetry_kit_rpm(unsigned rpm, unsigned position_steps, unsigned target_steps)
{
    gauge_rpm = rpm;
    gauge_position = position_steps;
    gauge_target = target_steps;
}

void telemetry_environment(unsigned flags, unsigned humidity, unsigned light, unsigned distance_cm)
{
    environment_flags = flags;
    environment_humidity = humidity;
    environment_light = light;
    environment_distance = distance_cm;
}

void telemetry_kit_environment(unsigned flags, unsigned humidity, unsigned light,
                               unsigned distance_mm, uint32_t near_events, bool rain,
                               int indicator, unsigned humidity_status)
{
    telemetry_environment(flags, humidity, light, distance_mm / 10u);
    has_kit_environment = true;
    environment_mm = distance_mm;
    proximity_events = near_events;
    raining = rain;
    indicator_phase = indicator;
    rh_status = humidity_status;
}

void telemetry_service(uint32_t now, unsigned speed_kmh, int32_t lateral_mm,
                       uint32_t distance_mm, bool brake)
{
    static char frame[48];
    static unsigned sent, length;
    static uint32_t last, last_steering, last_environment, last_weather, sent_events;
    static uint32_t last_io;
    static int sent_indicator = 2;
    static unsigned sent_rh_status;
    static uint32_t last_rpm, last_cabin;
    if (sent == length && control_reply != NULL) {
        length = (unsigned)strlen(control_reply);
        memcpy(frame, control_reply, length);
        sent = 0;
        control_reply = NULL;
    } else if (sent == length && has_kit_environment &&
               (indicator_phase != sent_indicator || rh_status != sent_rh_status || now-last_io >= 450u)) {
        /* Report short LED phases before the next periodic drive frame. */
        const int count = snprintf(frame, sizeof(frame), "IO,%d,%u\n", indicator_phase, rh_status);
        if (count <= 0 || (unsigned)count >= sizeof(frame)) return;
        last_io = now;
        sent_indicator = indicator_phase;
        sent_rh_status = rh_status;
        sent = 0;
        length = (unsigned)count;
    } else if (sent == length && now - last >= 100u) {
        last = now;
        const int count = snprintf(frame, sizeof(frame), "DRV,%u,%ld,%lu,%u\n",
                                   speed_kmh, (long)lateral_mm, (unsigned long)distance_mm,
                                   brake ? 1u : 0u);
        if (count <= 0 || (unsigned)count >= sizeof(frame)) return;
        sent = 0;
        length = (unsigned)count;
        ++telemetry_frames;
    } else if (sent == length && steering_status.available && now - last_steering >= 200u) {
        last_steering = now;
        const int count = snprintf(frame, sizeof(frame), "MX,%u,%u,%u,%u,%u,%lu,%u,%u\n",
                                   steering_status.flags, steering_status.position, steering_status.center,
                                   steering_status.model, steering_status.id, (unsigned long)steering_status.baud,
                                   steering_status.protocol, steering_status.error);
        if (count <= 0 || (unsigned)count >= sizeof(frame)) return;
        sent = 0;
        length = (unsigned)count;
    } else if (sent == length && has_kit_environment &&
               (sent_events != proximity_events || now-last_weather >= 200u)) {
        last_weather = now;
        sent_events = proximity_events;
        const int count = snprintf(frame, sizeof(frame), "WX,%u,%u,%u,%u,%lu,%u\n",
                                   environment_flags, environment_humidity, environment_light,
                                   environment_mm, (unsigned long)proximity_events, raining ? 1u : 0u);
        if (count <= 0 || (unsigned)count >= sizeof(frame)) return;
        sent = 0;
        length = (unsigned)count;
    } else if (sent == length && gauge_rpm && now-last_rpm >= 400u) {
        const int count = snprintf(frame, sizeof(frame), "RPM,%u,%u,%u\n", gauge_rpm, gauge_position, gauge_target);
        if (count <= 0 || (unsigned)count >= sizeof(frame)) return;
        last_rpm = now;
        sent = 0;
        length = (unsigned)count;
    } else if (sent == length && has_kit_environment && now-last_cabin >= 500u) {
        unsigned duty_percent = (drive_pwm_duty * 100u + MOTOR_PWM_TOP/2u) / MOTOR_PWM_TOP;
        const int count = snprintf(frame, sizeof(frame), "CAB,%d,%d,%u,%u\n",
                                   cabin_temperature, cabin_fan, cabin_wiper, duty_percent);
        if (count <= 0 || (unsigned)count >= sizeof(frame)) return;
        last_cabin = now;
        sent = 0;
        length = (unsigned)count;
    } else if (sent == length && environment_flags && now - last_environment >= (has_kit_environment ? 500u : 250u)) {
        last_environment = now;
        const int count = snprintf(frame, sizeof(frame), "ENV,%u,%u,%u,%u\n",
                                   environment_flags, environment_humidity, environment_light,
                                   environment_distance);
        if (count <= 0 || (unsigned)count >= sizeof(frame)) return;
        sent = 0;
        length = (unsigned)count;
    }
    if (sent < length && (LPUART0->STAT & LPUART_STAT_TDRE_MASK)) {
        LPUART0->DATA = (uint8_t)frame[sent++];
    }
}
