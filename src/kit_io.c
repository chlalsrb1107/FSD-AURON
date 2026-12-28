#include <string.h>
#include "kit_io.h"
#include "S32K144.h"
#include "instruments.h"
#include "telemetry.h"
#include "wiper.h"

#define BIT(n) (1u << (n))
#define C(n) (64u + (n))
#define B(n) (32u + (n))
#define E(n) (128u + (n))
#define CYCLES (*(volatile uint32_t *)0xE0001004u)
#ifndef KIT_RPM_STEPS
#define KIT_RPM_STEPS 1600u
#endif
#ifndef KIT_LCD_I2C
#define KIT_LCD_I2C 0
#endif
enum { SW_RIGHT=E(7), SW_LEFT=C(17), DHT=E(3), TRIG=12, ECHO=17 };
#if KIT_LCD_I2C
enum { LCD_SDA=BIT(2), LCD_SCL=BIT(6), LCD_BUS=LCD_SDA | LCD_SCL };
#else
enum { LCD_RS=E(2), LCD_EN=E(6) };
static const unsigned lcd_data[] = {E(16), E(15), E(14), E(1)};
#endif
static PORT_Type *const ports[] = {PORTA, PORTB, PORTC, PORTD, PORTE};
static GPIO_Type *const gpio[] = {PTA, PTB, PTC, PTD, PTE};
static const unsigned step_pins[] = {B(9), B(10), B(11), B(12)};
enum { STEP_SHIFT=9, STEP_ALIGN_MS=400, STEP_INTERVAL_MS=10, STEP_PARK_MS=300 };
enum {
    VR_PIN = 15, CDS_PIN = 16, ADC_VR = 13, ADC_CDS = 14,
    ADC_COUNTS = 1u << 12, ADC_SAMPLE_MS = 2
};
/* LED1 through LED8, ordered right to left with the kit labels upright. */
static const unsigned leds[] = {B(2), B(3), B(13), B(14), B(16), B(17), 13, 14};
static unsigned humidity, range_mm, light, vr, adc_channel = ADC_VR;
static int temperature;
static bool climate_valid, range_valid, light_valid, rain;
static int lit_indicator;
enum { RH_WAITING, RH_OK, RH_LINE_LOW, RH_NO_REPLY, RH_TIMING, RH_CHECKSUM };
static unsigned humidity_status = RH_WAITING;

static volatile struct {
    unsigned rpm, target_steps, position_steps, steps_sent;
    uint8_t phase_mask;
} rpm_needle;
static volatile bool step_ready;

static void write_pin(unsigned pin, bool high)
{
    if (high) gpio[pin/32]->PSOR = BIT(pin%32);
    else gpio[pin/32]->PCOR = BIT(pin%32);
}

static bool read_pin(unsigned pin)
{
    return (gpio[pin/32]->PDIR & BIT(pin%32)) != 0;
}

static void pin_mode(unsigned pin, bool output)
{
    GPIO_Type *bank = gpio[pin/32];
    if (output) bank->PDDR |= BIT(pin%32);
    else bank->PDDR &= ~BIT(pin%32);
    ports[pin/32]->PCR[pin%32] = PORT_PCR_MUX(1) |
        (output ? 0u : PORT_PCR_PE_MASK | PORT_PCR_PS_MASK);
}

static void output(unsigned pin)
{
    write_pin(pin, false);
    pin_mode(pin, true);
}

void kit_init(void)
{
    PCC->PCCn[PCC_PORTE_INDEX] |= PCC_PCCn_CGC_MASK;
    (*(volatile uint32_t *)0xE000EDFCu) |= BIT(24);
    (*(volatile uint32_t *)0xE0001000u) |= BIT(0);
    pin_mode(SW_RIGHT, false);
    pin_mode(SW_LEFT, false);
    pin_mode(DHT, false);
    pin_mode(ECHO, false);
    PORTA->PCR[ECHO] = PORT_PCR_MUX(1) | PORT_PCR_IRQC(11);
    PORTA->ISFR = BIT(ECHO);
    PORTE->ISFR = BIT(3);
    const unsigned sensor_irqs[] = {PORTA_IRQn, PORTE_IRQn};
    for (unsigned i=0; i<2; ++i) {
        const unsigned irq = sensor_irqs[i];
        S32_NVIC->ICPR[irq/32] = BIT(irq%32);
        S32_NVIC->IP[irq] = 4u << 4;
        S32_NVIC->ISER[irq/32] = BIT(irq%32);
    }
    output(TRIG);
#if KIT_LCD_I2C
    pin_mode(E(2), false);
    pin_mode(E(6), false);
    PTE->PCOR = LCD_BUS;
#else
    output(LCD_RS);
    output(LCD_EN);
    for (unsigned i=0; i<4; ++i) output(lcd_data[i]);
#endif
    for (unsigned i=0; i<4; ++i) output(step_pins[i]);
    for (unsigned i=0; i<8; ++i) {
        write_pin(leds[i], true);  /* Kit LEDs light when their inputs are LOW. */
        pin_mode(leds[i], true);
    }
    /* MDL05. PTC15/16 use ADC0_SE13/14, software trigger and 12-bit results. */
    PORTC->PCR[VR_PIN] = PORT_PCR_MUX(0);
    PORTC->PCR[CDS_PIN] = PORT_PCR_MUX(0);
    PCC->PCCn[PCC_ADC0_INDEX] &= ~PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_ADC0_INDEX] = PCC_PCCn_PCS(3) | PCC_PCCn_CGC_MASK;
    ADC0->SC1[0] = ADC_SC1_ADCH(63);
    ADC0->CFG1 = ADC_CFG1_MODE(1);
    ADC0->CFG2 = ADC_CFG2_SMPLTS(12);
    ADC0->SC2 = ADC0->SC3 = 0;
    ADC0->SC1[0] = ADC_SC1_ADCH(adc_channel);
    step_ready = true;
}

/* DHT11 uses falling-to-falling intervals: its 50 us LOW plus the data HIGH.
   Capture edges in hardware interrupts so OLED, MX traffic and formatting can run. */
enum { DHT_IDLE, DHT_START, DHT_RESPONSE, DHT_SYNC, DHT_BITS, DHT_DONE, DHT_BAD };
static volatile unsigned dht_state, dht_bits;
static volatile uint8_t dht_bytes[5];
static volatile uint32_t dht_edge;
static volatile struct {
    uint32_t dht_edges, dht_good, dht_bad, dht_idle_high, dht_requests;
    uint32_t triggers, trigger_high, echo_edges, echo_pulses;
} sensor_diag;

static void update_rain(unsigned rh)
{
    if (rh >= 50u) rain = true;
    else if (rh <= 46u) rain = false;
}

void PORTE_IRQHandler(void)
{
    if (!(PORTE->ISFR & BIT(3))) return;
    PORTE->ISFR = BIT(3);
    const uint32_t edge = CYCLES;
    const uint32_t width = edge - dht_edge;
    dht_edge = edge;
    ++sensor_diag.dht_edges;
    if (dht_state == DHT_RESPONSE) {
        /* If the first response edge was missed, the first data LOW is the
           next falling edge, about 170–215 us after the host released DATA. */
        if (width >= 48u*155u && width <= 48u*225u) dht_state = DHT_BITS;
        else if (width <= 48u*65u) dht_state = DHT_SYNC;
        else dht_state = DHT_BAD;
    } else if (dht_state == DHT_SYNC) {
        dht_state = width >= 48u*120u && width <= 48u*210u ? DHT_BITS : DHT_BAD;
    } else if (dht_state == DHT_BITS) {
        if (width < 48u*55u || width > 48u*145u) {
            dht_state = DHT_BAD;
            return;
        }
        const unsigned i = dht_bits / 8u;
        dht_bytes[i] = (uint8_t)((dht_bytes[i] << 1) | (width >= 48u*99u));
        if (++dht_bits == 40u) dht_state = DHT_DONE;
    }
}

static void climate(uint32_t now)
{
    static uint32_t started, released, last_good;
    if (climate_valid && now-last_good >= 6500u) {
        climate_valid = rain = false;
    }
    if (dht_state == DHT_IDLE && now-started >= 2050u) {
        started = now;
        ++sensor_diag.dht_requests;
        if (!read_pin(DHT)) {
            /* A DHT cannot acknowledge a request on a bus already held LOW. */
            humidity_status = RH_LINE_LOW;
            climate_valid = rain = false;
            ++sensor_diag.dht_bad;
            return;
        }
        ++sensor_diag.dht_idle_high;
        output(DHT);
        dht_state = DHT_START;
    } else if (dht_state == DHT_START && now-started >= 20u) {
        dht_bits = 0;
        for (unsigned i=0; i<5; ++i) dht_bytes[i] = 0;
        released = now;
        PORTE->ISFR = BIT(3);
        dht_state = DHT_RESPONSE;
        dht_edge = CYCLES;
        PORTE->PCR[3] = PORT_PCR_MUX(1) | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK | PORT_PCR_IRQC(10);
        PTE->PDDR &= ~BIT(3);
    } else if (dht_state >= DHT_RESPONSE &&
               (dht_state == DHT_DONE || dht_state == DHT_BAD || now-released >= 10u)) {
        PORTE->PCR[3] = PORT_PCR_MUX(1) | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK;
        if (dht_state == DHT_DONE && dht_bytes[0] && dht_bytes[0] <= 100u && dht_bytes[2] <= 60u &&
            (uint8_t)(dht_bytes[0]+dht_bytes[1]+dht_bytes[2]+dht_bytes[3]) == dht_bytes[4]) {
            humidity = dht_bytes[0];
            temperature = (dht_bytes[3] & 0x80u) ? -(int)dht_bytes[2] : (int)dht_bytes[2];
            climate_valid = true;
            humidity_status = RH_OK;
            update_rain(humidity);
            last_good = now;
            ++sensor_diag.dht_good;
        } else {
            if (!read_pin(DHT)) humidity_status = RH_LINE_LOW;
            else if (dht_state == DHT_RESPONSE) humidity_status = RH_NO_REPLY;
            else humidity_status = dht_state == DHT_DONE ? RH_CHECKSUM : RH_TIMING;
            ++sensor_diag.dht_bad;
        }
        dht_state = DHT_IDLE;
    }
}

enum { ECHO_IDLE, ECHO_RISE, ECHO_FALL, ECHO_DONE };
static volatile unsigned echo_state;
static volatile uint32_t echo_start, echo_width;
static uint32_t near_events;
static bool obstacle_near;

void PORTA_IRQHandler(void)
{
    if (!(PORTA->ISFR & BIT(ECHO))) return;
    PORTA->ISFR = BIT(ECHO);
    const uint32_t edge = CYCLES;
    ++sensor_diag.echo_edges;
    if (echo_state == ECHO_RISE && read_pin(ECHO)) {
        echo_start = edge;
        echo_state = ECHO_FALL;
    } else if (echo_state == ECHO_FALL && !read_pin(ECHO)) {
        echo_width = edge - echo_start;
        echo_state = ECHO_DONE;
        ++sensor_diag.echo_pulses;
    }
}

static void ultrasonic(uint32_t now)
{
    static uint32_t started, last_good;
    if (range_valid && now-last_good >= 350u) {
        range_valid = false;
        obstacle_near = false;
    }
    if (echo_state == ECHO_DONE) {
        /* 48 MHz core, nominal 58 us/cm. Floor to mm so 49 mm and 50 mm differ. */
        const unsigned mm = echo_width <= 48u*24000u ? echo_width*10u/2784u : 0u;
        if (mm >= 20u && mm <= 4000u) {
            range_mm = mm;
            range_valid = true;
            last_good = now;
            if (mm < 50u && !obstacle_near) {
                obstacle_near = true;
                ++near_events;
            } else if (mm >= 65u) obstacle_near = false;
        }
        echo_state = ECHO_IDLE;
    } else if (echo_state != ECHO_IDLE && now-started >= 32u) {
        echo_state = ECHO_IDLE;
    }
    if (echo_state == ECHO_IDLE && now-started >= 70u) {
        started = now;
        PORTA->ISFR = BIT(ECHO);
        echo_state = ECHO_RISE;
        write_pin(TRIG, true);
        const uint32_t start = CYCLES;
        while (CYCLES-start < 48u*12u) {}
        if (read_pin(TRIG)) ++sensor_diag.trigger_high;
        write_pin(TRIG, false);
        ++sensor_diag.triggers;
    }
}

volatile uint32_t lcd_nibbles_sent, lcd_gpio_mismatches, lcd_lines_sent;
volatile uint32_t lcd_data_errors[4], lcd_enable_errors, lcd_port_direction, lcd_port_mux[6];

#if KIT_LCD_I2C
volatile uint32_t lcd_i2c_address, lcd_i2c_nacks;

static void lcd_i2c_delay(void)
{
    const uint32_t started = CYCLES;
    while (CYCLES-started < 48u*5u) {}
}

/* The GPIO output latch stays low. Releasing either pin lets the bus pull it high. */
static void lcd_i2c_stop(void)
{
    PTE->PDDR |= LCD_SCL;
    PTE->PDDR |= LCD_SDA;
    lcd_i2c_delay();
    PTE->PDDR &= ~LCD_SCL;
    lcd_i2c_delay();
    PTE->PDDR &= ~LCD_SDA;
    lcd_i2c_delay();
}

static bool lcd_i2c_write(unsigned value)
{
    for (unsigned mask=0x80u; mask; mask >>= 1) {
        if (value & mask) PTE->PDDR &= ~LCD_SDA;
        else PTE->PDDR |= LCD_SDA;
        lcd_i2c_delay();
        PTE->PDDR &= ~LCD_SCL;
        lcd_i2c_delay();
        PTE->PDDR |= LCD_SCL;
    }
    PTE->PDDR &= ~LCD_SDA;
    lcd_i2c_delay();
    PTE->PDDR &= ~LCD_SCL;
    lcd_i2c_delay();
    const bool acknowledged = !(PTE->PDIR & LCD_SDA);
    PTE->PDDR |= LCD_SCL;
    return acknowledged;
}

static bool lcd_i2c_transfer(unsigned address, const uint8_t *bytes, unsigned count)
{
    PTE->PDDR &= ~LCD_BUS;
    lcd_i2c_delay();
    if ((PTE->PDIR & LCD_BUS) != LCD_BUS) {
        ++lcd_gpio_mismatches;
        return false;
    }
    PTE->PDDR |= LCD_SDA;
    lcd_i2c_delay();
    PTE->PDDR |= LCD_SCL;
    bool acknowledged = lcd_i2c_write(address << 1);
    for (unsigned i=0; acknowledged && i<count; ++i)
        acknowledged = lcd_i2c_write(bytes[i]);
    lcd_i2c_stop();
    if (!acknowledged) ++lcd_i2c_nacks;
    return acknowledged;
}

static void lcd_reset_bus(void)
{
    lcd_i2c_address = 0;
    PTE->PDDR &= ~LCD_BUS;
}

static bool lcd_find_backpack(void)
{
    const unsigned pins = PTE->PDIR & LCD_BUS;
    if (pins == LCD_SCL) {
        /* The separately powered backpack may be holding SDA from a partial byte. */
        for (unsigned i=0; i<9u && !(PTE->PDIR & LCD_SDA); ++i) {
            PTE->PDDR |= LCD_SCL;
            lcd_i2c_delay();
            PTE->PDDR &= ~LCD_SCL;
            lcd_i2c_delay();
        }
        lcd_i2c_stop();
    }
    static const uint8_t addresses[] = {0x27, 0x3f};
    for (unsigned i=0; i<sizeof(addresses); ++i) {
        if (lcd_i2c_transfer(addresses[i], 0, 0)) {
            lcd_i2c_address = addresses[i];
            return true;
        }
    }
    return false;
}

static void lcd_expander_levels(uint8_t *levels, unsigned nibble, bool data)
{
    /* P0=RS, P1=RW, P2=EN, P3=backlight, P4–P7=D4–D7. */
    const uint8_t base = (uint8_t)((nibble << 4) | 0x08u | (data ? 1u : 0u));
    levels[0] = base;
    levels[1] = base | 0x04u;
    levels[2] = base;
}

static bool lcd_nibble(bool data, unsigned nibble)
{
    if (!lcd_i2c_address && !lcd_find_backpack()) return false;
    uint8_t levels[3];
    lcd_expander_levels(levels, nibble, data);
    if (!lcd_i2c_transfer(lcd_i2c_address, levels, sizeof(levels))) return false;
    ++lcd_nibbles_sent;
    return true;
}

static bool lcd_byte(bool data, unsigned value)
{
    uint8_t levels[6];
    lcd_expander_levels(levels, value>>4, data);
    lcd_expander_levels(levels+3, value&15u, data);
    if (!lcd_i2c_transfer(lcd_i2c_address, levels, sizeof(levels))) return false;
    lcd_nibbles_sent += 2;
    return true;
}
#else
static void lcd_reset_bus(void)
{
    write_pin(LCD_EN, false);
    write_pin(LCD_RS, false);
}

static void lcd_bus_delay(void)
{
    /* Allow the kit header and LCD inputs to settle between enable edges. */
    for (unsigned i=0; i<192u; ++i) __asm__ volatile("nop");
}

static bool lcd_nibble(bool data, unsigned nibble)
{
    write_pin(LCD_RS, data);
    for (unsigned i=0; i<4; ++i) write_pin(lcd_data[i], (nibble & BIT(i)) != 0);
    lcd_bus_delay();
    write_pin(LCD_EN, true);
    lcd_bus_delay();
    unsigned sampled = 0;
    for (unsigned i=0; i<4; ++i) {
        if (read_pin(lcd_data[i])) sampled |= BIT(i);
        if ((sampled ^ nibble) & BIT(i)) ++lcd_data_errors[i];
    }
    const bool enable_read = read_pin(LCD_EN);
    if (!enable_read) ++lcd_enable_errors;
    if (!enable_read || sampled != nibble) ++lcd_gpio_mismatches;
    lcd_port_direction = PTE->PDDR;
    lcd_port_mux[0] = PORTE->PCR[2];
    lcd_port_mux[1] = PORTE->PCR[6];
    for (unsigned i=0; i<4; ++i) lcd_port_mux[i+2] = PORTE->PCR[lcd_data[i]%32];
    write_pin(LCD_EN, false);
    lcd_bus_delay();
    ++lcd_nibbles_sent;
    return true;
}

static bool lcd_byte(bool data, unsigned value)
{
    lcd_nibble(data, value>>4);
    return lcd_nibble(data, value&15u);
}
#endif

static int fan_level(bool automatic)
{
    if (!automatic) return (int)(vr * 4u / ADC_COUNTS);
    if (!climate_valid) return -1;
    return temperature >= 30 ? 3 : temperature >= 26 ? 2 : temperature >= 23 ? 1 : 0;
}

enum { LCD_COLUMNS=16, LCD_ROW_TRANSFER=LCD_COLUMNS+1, FAN_CELLS=9, FAN_FIRST_COLUMN=4 };

static int lcd_fan_cells(bool automatic, int fan)
{
    if (!automatic) return (int)(vr * (FAN_CELLS+1u) / ADC_COUNTS);
    return fan < 0 ? -1 : fan * (FAN_CELLS/3);
}

static void lcd_fan_rows(uint8_t rows[2][LCD_COLUMNS], bool automatic, int cells)
{
    static const uint8_t outline[FAN_CELLS] = {0,0,0,2,2,4,4,6,6};
    memcpy(rows[0], automatic ? "A/C         AUTO" : "A/C       MANUAL", LCD_COLUMNS);
    memcpy(rows[1], "FAN             ", LCD_COLUMNS);
    for (int i=0; i<FAN_CELLS; ++i)
        rows[1][FAN_FIRST_COLUMN+i] = (uint8_t)(outline[i] + (i < cells));
    if (cells < 0) {
        rows[1][14] = '-';
        rows[1][15] = '-';
    }
}

static void lcd_service(uint32_t now, bool automatic, int fan)
{
    static const uint8_t init[] = {3,3,3,2,0x28,0x08,0x01,0x06,0x0c,0x40};
    /* Each height uses two adjacent character slots, outlined then filled. */
    static const uint8_t glyphs[] = {
        0x00,0x00,0x00,0x00,0x1f,0x11,0x1f,0x00,
        0x00,0x00,0x00,0x00,0x1f,0x1f,0x1f,0x00,
        0x00,0x00,0x00,0x1f,0x11,0x11,0x1f,0x00,
        0x00,0x00,0x00,0x1f,0x1f,0x1f,0x1f,0x00,
        0x00,0x00,0x1f,0x11,0x11,0x11,0x1f,0x00,
        0x00,0x00,0x1f,0x1f,0x1f,0x1f,0x1f,0x00,
        0x1f,0x11,0x11,0x11,0x11,0x11,0x1f,0x00,
        0x1f,0x1f,0x1f,0x1f,0x1f,0x1f,0x1f,0x00,
    };
    static unsigned index, boot;
    static int shown = -2;
    static bool shown_auto;
    static uint32_t last, refresh, interval = 6u;
    static uint8_t rows[2][LCD_COLUMNS];
    if (telemetry_take_lcd_init()) {
        /* The carrier and EVB can be powered independently. Resync even if
           the controller saw only one half of the last character. */
        lcd_reset_bus();
        boot = index = 0;
        shown = -2;
        last = now;
        interval = 6u;
    }
    if (now < 250u || now-last < interval) return;
    last = now;
    if (boot < sizeof(init)+sizeof(glyphs)) {
        const bool custom = boot >= sizeof(init);
        const uint8_t value = custom ? glyphs[boot-sizeof(init)] : init[boot];
        const bool sent = boot < 4 ? lcd_nibble(false, value) : lcd_byte(custom, value);
        if (sent) {
            ++boot;
            interval = 6u;
            return;
        }
    } else {
        if (!index) {
            const int cells = lcd_fan_cells(automatic, fan);
            if (cells == shown && automatic == shown_auto && now-refresh < 1000u) return;
            shown = cells;
            shown_auto = automatic;
            refresh = now;
            lcd_fan_rows(rows, automatic, cells);
        }
        const unsigned row = index/LCD_ROW_TRANSFER;
        const unsigned column = index%LCD_ROW_TRANSFER;
        const bool sent = column ? lcd_byte(true, rows[row][column-1]) :
                                   lcd_byte(false, row ? 0xc0 : 0x80);
        if (sent) {
            if (column == LCD_COLUMNS) ++lcd_lines_sent;
            if (++index == 2u*LCD_ROW_TRANSFER) index = 0;
            return;
        }
    }
    lcd_reset_bus();
    boot = index = 0;
    shown = -2;
    interval = 500u;
}

static void indicators(uint32_t now, bool automatic, int turn)
{
    static uint32_t last, turn_at;
    static int direction, manual_turn;
    static unsigned stable, previous;
    if (now-last < 5u) return;
    last = now;
    const unsigned buttons = (!read_pin(SW_RIGHT) ? 1u : 0u) |
                             (!read_pin(SW_LEFT) ? 2u : 0u);
    if (buttons == previous && stable != buttons) {
        const unsigned pressed = buttons & ~stable;
        stable = buttons;
        if (!automatic && (pressed==1u || pressed==2u)) {
            const int requested = pressed==1u ? 1 : -1;
            manual_turn = manual_turn==requested ? 0 : requested;
        }
    }
    previous = buttons;
    const int next = automatic ? turn : manual_turn;
    if (direction != next) {
        direction = next;
        turn_at = now;
    }
    const unsigned phase = ((now-turn_at)/45u)%12u;
    lit_indicator = phase < 8u ? direction : 0;
    for (unsigned i=0; i<8; ++i) {
        const unsigned order = direction > 0 ? 7u-i : i;
        const bool on = lit_indicator && order <= phase;
        write_pin(leds[i], !on);
    }
}

int kit_lit_indicator(void) { return lit_indicator; }

static void step_phase(uint8_t mask)
{
    /* Each half-step changes one of PTB9–PTB12. Preserve other port B outputs. */
    PTB->PCOR = (uint32_t)(15u & ~mask) << STEP_SHIFT;
    PTB->PSOR = (uint32_t)mask << STEP_SHIFT;
    rpm_needle.phase_mask = mask;
}

void kit_set_rpm(unsigned rpm)
{
    if (rpm < DASH_IDLE_RPM) rpm = DASH_IDLE_RPM;
    if (rpm > DASH_MAX_RPM) rpm = DASH_MAX_RPM;
    const unsigned span = DASH_MAX_RPM-DASH_IDLE_RPM;
    const unsigned target = ((rpm-DASH_IDLE_RPM)*KIT_RPM_STEPS + span/2u)/span;
    rpm_needle.rpm = rpm;
    rpm_needle.target_steps = target;
    telemetry_kit_rpm(rpm, rpm_needle.position_steps, target);
}

void kit_step_tick(uint32_t now)
{
    /* Increasing RPM moves clockwise through J20 inputs 1, 4, 2, 3. */
    static const uint8_t phases[] = {1,9,8,10,2,6,4,5};
    static uint32_t phase_at, wait_ms;
    if (!step_ready) return;
    const unsigned target = rpm_needle.target_steps;
    const unsigned position = rpm_needle.position_steps;
    if (position == target) {
        if (!position && rpm_needle.phase_mask && now-phase_at >= STEP_PARK_MS)
            step_phase(0);
        return;
    }
    if (!rpm_needle.phase_mask) {
        step_phase(phases[position & 7u]);
        phase_at = now;
        wait_ms = STEP_ALIGN_MS;
        return;
    }
    if (now-phase_at < wait_ms) return;
    const unsigned next = position < target ? position+1u : position-1u;
    step_phase(phases[next & 7u]);
    rpm_needle.position_steps = next;
    ++rpm_needle.steps_sent;
    phase_at = now;
    wait_ms = STEP_INTERVAL_MS;
}

static void analog_service(uint32_t now)
{
    static uint32_t last_sample;
    if (now - last_sample < ADC_SAMPLE_MS || !(ADC0->SC1[0] & ADC_SC1_COCO_MASK)) return;

    last_sample = now;
    const unsigned sample = ADC0->R[0];
    if (adc_channel == ADC_VR) {
        vr = sample;
        adc_channel = ADC_CDS;
    } else {
        light = sample;
        light_valid = true;
        adc_channel = ADC_VR;
    }
    ADC0->SC1[0] = ADC_SC1_ADCH(adc_channel);
}

void kit_service(uint32_t now, bool automatic, int turn, unsigned manual_wiper)
{
    climate(now);
    ultrasonic(now);
    analog_service(now);
    if (automatic) wiper_mode = rain ? (humidity>=85u ? WIPER_HIGH : WIPER_LOW) : WIPER_OFF;
    else wiper_mode = (enum WiperMode)manual_wiper;
    indicators(now, automatic, turn);
    telemetry_kit_environment((climate_valid ? 1u : 0u) | (light_valid ? 2u : 0u) |
                              (range_valid ? 4u : 0u), humidity, light,
                              range_valid ? range_mm : 0u, near_events, rain,
                              lit_indicator, humidity_status);
    const int fan = fan_level(automatic);
    telemetry_cabin(climate_valid ? temperature : -99, fan, wiper_mode);
    lcd_service(now, automatic, fan);
}
