#include "oled.h"
#include "instruments.h"
#include <string.h>

uint8_t oled_frame[1024];
volatile int oled_car_x;
volatile uint32_t oled_frames;

static void pixel(int x, int y)
{
    if ((unsigned)x < 128u && (unsigned)y < 64u)
        oled_frame[(unsigned)y / 8u * 128u + (unsigned)x] |= (uint8_t)(1u << ((unsigned)y % 8u));
}

static void line(int x, int y, int end_x, int end_y)
{
    const int dx = x < end_x ? end_x - x : x - end_x;
    const int dy = y < end_y ? y - end_y : end_y - y;
    const int sx = x < end_x ? 1 : -1, sy = y < end_y ? 1 : -1;
    int error = dx + dy;
    for (;;) {
        pixel(x, y);
        if (x == end_x && y == end_y) break;
        const int twice = 2 * error;
        if (twice >= dy) { error += dy; x += sx; }
        if (twice <= dx) { error += dx; y += sy; }
    }
}

static const char glyph_names[] = "0123456789KRPM/H";
static const uint8_t glyphs[][5] = {
    {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},
    {7,4,7,1,7},{7,4,7,5,7},{7,1,1,1,1},{7,5,7,5,7},{7,5,7,1,7},
    {5,5,6,5,5},{6,5,6,5,5},{6,5,6,4,4},{17,27,21,17,17},{1,1,2,4,4},{5,5,7,5,5}
};

static void label(const char *s, int center, int top, int scale)
{
    int width = -1;
    for (const char *p = s; *p; ++p) width += (*p == 'M' ? 5 : 3) + 1;
    int left = center - width * scale / 2;
    for (; *s; ++s) {
        const char *glyph = strchr(glyph_names, *s);
        if (!glyph) continue;
        const uint8_t *rows = glyphs[glyph - glyph_names];
        const int columns = *s == 'M' ? 5 : 3;
        for (int y = 0; y < 5 * scale; ++y) {
            for (int x = 0; x < columns * scale; ++x) {
                if (rows[y / scale] & (1u << (columns - 1 - x / scale))) pixel(left + x, top + y);
            }
        }
        left += (columns + 1) * scale;
    }
}

static void readout(unsigned value, int center)
{
    char buf[5] = {0};  /* The largest reading is 6000. */
    char *p = buf + sizeof(buf) - 1;
    do { *--p = (char)('0' + value % 10u); value /= 10u; } while (value);
    label(p, center, 48, 3);
}

enum { DIAL_Y = 27, RADIUS = 26, DIVISIONS = 24 };
/* Rim coordinates every 11.25 degrees along the 270-degree sweep. */
static const struct { int8_t x, y; } rim[DIVISIONS + 1] = {
    {-18,18},{-22,14},{-24,10},{-26,5},{-26,0},{-26,-5},{-24,-10},
    {-22,-14},{-18,-18},{-14,-22},{-10,-24},{-5,-26},{0,-26},
    {5,-26},{10,-24},{14,-22},{18,-18},{22,-14},{24,-10},{26,-5},
    {26,0},{26,5},{24,10},{22,14},{18,18}
};

static void dial(int center, unsigned value, unsigned maximum, unsigned major_every)
{
    for (unsigned i = 0; i <= DIVISIONS; ++i) {
        const int x = rim[i].x, y = rim[i].y;
        if (i) line(center + rim[i-1].x, DIAL_Y + rim[i-1].y, center + x, DIAL_Y + y);
        const int inner = RADIUS - (i % major_every == 0u ? 5 : 2);
        line(center + inner*x/RADIUS, DIAL_Y + inner*y/RADIUS, center + x, DIAL_Y + y);
    }
    const unsigned scaled = value * DIVISIONS;
    const unsigned i = scaled / maximum, next = i < DIVISIONS ? i + 1 : i;
    const int part = (int)(scaled % maximum);
    const int x = rim[i].x + (rim[next].x - rim[i].x) * part / (int)maximum;
    const int y = rim[i].y + (rim[next].y - rim[i].y) * part / (int)maximum;
    line(center, DIAL_Y, center + 14*x/RADIUS, DIAL_Y + 14*y/RADIUS);
    line(center-1, DIAL_Y, center+1, DIAL_Y);
    line(center, DIAL_Y-1, center, DIAL_Y+1);
}

void oled_render_cluster(unsigned speed_kmh, int indicator)
{
    if (speed_kmh > DASH_MAX_KMH) speed_kmh = DASH_MAX_KMH;
    const unsigned rpm = dash_rpm(speed_kmh);
    memset(oled_frame, 0, sizeof(oled_frame));
    dial(31, rpm, DASH_MAX_RPM, 4);
    dial(96, speed_kmh, DASH_MAX_KMH, 3);
    label("0", 16, 35, 1);   label("3K", 31, 8, 1);   label("6K", 46, 35, 1);
    label("0", 81, 35, 1);   label("40", 96, 8, 1);   label("80", 111, 35, 1);
    label("RPM", 31, 40, 1); label("KM/H", 96, 40, 1);
    readout(rpm, 31);
    readout(speed_kmh, 96);
    if (indicator) {
        const int sign = indicator > 0 ? 1 : -1;
        const int tip = 64 + 5*sign;
        line(64 - 4*sign, 6, tip, 6);
        line(tip - 3*sign, 3, tip, 6);
        line(tip - 3*sign, 9, tip, 6);
    }
    ++oled_frames;
}

/* Earlier lab stages also watch the car coordinate in the debugger. */
void oled_render(int32_t lateral_mm, uint32_t distance_mm, unsigned speed_kmh)
{
    (void)distance_mm;
    int car = 64 + lateral_mm / 120;
    if (car < 35) car = 35;
    if (car > 93) car = 93;
    oled_car_x = car;
    oled_render_cluster(speed_kmh, 0);
}

#ifndef AURON_SSD1306_I2C
#define AURON_SSD1306_I2C 1
#endif

volatile uint8_t oled_i2c_address;
volatile uint32_t oled_i2c_errors;

#if AURON_SSD1306_I2C
#include "S32K144.h"
#define BIT(n) (1u << (n))
enum { SDA = 2, SCL = 3, CHUNK = 16 };
enum OledStatus { OLED_WAITING, OLED_BUS_HELD_LOW, OLED_NO_ADDRESS_ACK,
                  OLED_INIT_FAILED, OLED_READY, OLED_FRAME_FAILED };
static volatile struct {
    enum OledStatus status;
    bool sda_high, scl_high;
    uint8_t responding_address;
    uint32_t frames_sent;
} oled_bus;
static unsigned frame_offset;
static uint32_t retry_at, sent_frame;
static bool frame_active;

static void delay_edge(void)
{
    /* Conservative edge spacing for the lab's 48 MHz core clock. */
    for (unsigned i = 0; i < 96u; ++i) __asm__ volatile ("nop");
}

static void release(unsigned pin) { PTA->PDDR &= ~BIT(pin); }
static void pull_low(unsigned pin) { PTA->PDDR |= BIT(pin); }
static bool high(unsigned pin) { return (PTA->PDIR & BIT(pin)) != 0; }

static bool clock_high(void)
{
    release(SCL);
    for (unsigned i = 0; i < 32u; ++i) {
        if (high(SCL)) {
            delay_edge();
            return true;
        }
        delay_edge();
    }
    return false;
}

static bool stop(void)
{
    pull_low(SCL);
    pull_low(SDA);
    delay_edge();
    const bool scl_high = clock_high();
    release(SDA);
    delay_edge();
    return scl_high && high(SDA);
}

static bool bus_idle(void)
{
    release(SDA);
    if (clock_high() && !high(SDA)) {
        /* An interrupted byte can leave the display driving SDA until its ACK bit. */
        for (unsigned i = 0; i < 9u && !high(SDA); ++i) {
            pull_low(SCL);
            delay_edge();
            if (!clock_high()) break;
        }
        (void)stop();
    }
    oled_bus.sda_high = high(SDA);
    oled_bus.scl_high = high(SCL);
    return oled_bus.sda_high && oled_bus.scl_high;
}

static bool write_byte(uint8_t value)
{
    for (unsigned i = 0; i < 8u; ++i) {
        if (value & 0x80u) release(SDA);
        else pull_low(SDA);
        delay_edge();
        if (!clock_high()) return false;
        pull_low(SCL);
        value <<= 1;
    }
    release(SDA);
    delay_edge();
    if (!clock_high()) return false;
    const bool ack = !high(SDA);
    pull_low(SCL);
    return ack;
}

static bool transfer(uint8_t address, uint8_t control,
                     const uint8_t *data, unsigned count)
{
    release(SDA);
    if (!clock_high() || !high(SDA)) return false;
    pull_low(SDA);
    delay_edge();
    pull_low(SCL);
    bool ok = write_byte((uint8_t)(address << 1));
    if (count && ok) ok = write_byte(control);
    for (unsigned i = 0; i < count && ok; ++i) ok = write_byte(data[i]);
    const bool stopped = stop();
    return ok && stopped;
}

void oled_init(void)
{
    PCC->PCCn[PCC_PORTA_INDEX] |= PCC_PCCn_CGC_MASK;
    release(SDA);
    release(SCL);
    PTA->PCOR = BIT(SDA) | BIT(SCL);
    PORTA->PCR[SDA] = PORT_PCR_MUX(1);
    PORTA->PCR[SCL] = PORT_PCR_MUX(1);
    retry_at = 100;
}

bool oled_can_render(void) { return !frame_active; }

void oled_service(uint32_t now)
{
    static const uint8_t init[] = {0xae,0xd5,0x80,0xa8,63,0xd3,0,0x40,
        0x8d,0x14,0x20,0,0xa1,0xc8,0xda,0x12,0x81,0x7f,0xd9,0xf1,0xdb,0x40,0xa4,0xa6,0xaf};
    static const uint8_t address[] = {0x21,0,127,0x22,0,7};
    if (!oled_i2c_address) {
        if ((int32_t)(now - retry_at) < 0) return;
        retry_at = now + 500u;
        oled_bus.responding_address = 0;
        if (!bus_idle()) {
            oled_bus.status = OLED_BUS_HELD_LOW;
        } else {
            const uint8_t found = transfer(0x3c, 0, 0, 0) ? 0x3c :
                                  transfer(0x3d, 0, 0, 0) ? 0x3d : 0;
            oled_bus.responding_address = found;
            if (!found) {
                oled_bus.status = OLED_NO_ADDRESS_ACK;
            } else if (!transfer(found, 0, init, sizeof(init))) {
                oled_bus.status = OLED_INIT_FAILED;
            } else {
                oled_i2c_address = found;
                oled_bus.status = OLED_READY;
                return;
            }
        }
        ++oled_i2c_errors;
        return;
    }
    if (!frame_active && sent_frame == oled_frames) return;
    if (!frame_active) {
        frame_active = transfer(oled_i2c_address, 0, address, sizeof(address));
        if (frame_active) {
            frame_offset = 0;
            return;
        }
    } else if (transfer(oled_i2c_address, 0x40, oled_frame + frame_offset, CHUNK)) {
        frame_offset += CHUNK;
        if (frame_offset == sizeof(oled_frame)) {
            frame_active = false;
            sent_frame = oled_frames;
            ++oled_bus.frames_sent;
        }
        return;
    }
    ++oled_i2c_errors;
    oled_i2c_address = 0;
    oled_bus.status = OLED_FRAME_FAILED;
    frame_active = false;
    retry_at = now + 500u;
}
#else
void oled_init(void) {}
void oled_service(uint32_t now) { (void)now; }
bool oled_can_render(void) { return true; }
#endif
