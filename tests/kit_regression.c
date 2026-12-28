/* Windows x64 host test. Memory at the S32K peripheral addresses is private
   fixture RAM. No debug probe or serial device is opened. */
#define WIN32_LEAN_AND_MEAN
#define AURON_KIT_SCORE 1
#include <windows.h>
#include <assert.h>
#include <stdio.h>
#include "kit_io.c"
#include "telemetry.c"
#include "wiper.c"
#define main auron_board_main
#include "main.c"
#undef main

static void test_score_scan(void)
{
    static const unsigned pins[] = {1, 2, 3, 4, 5, 17};
    /* 004207. A reset during the scan is shown on the next complete frame. */
    static const unsigned glyphs[] = {0x3F, 0x3F, 0x66, 0x5B, 0x3F, 0x07};
    score_publish(4207u);
    for (unsigned place = 0; place < SCORE_DIGIT_COUNT; ++place) {
        if (place == 3) score_publish(0u);
        LPIT0_Ch0_IRQHandler();
        assert(LPIT0->MSR == LPIT_MSR_TIF0_MASK);
        assert(PTD->PCOR == (SCORE_DIGITS | SCORE_SEGMENTS));
        assert(PTD->PSOR == ((glyphs[place] << SCORE_SEGMENT_SHIFT) | BIT(pins[place])));
    }
    for (unsigned place = 0; place < SCORE_DIGIT_COUNT; ++place) {
        LPIT0_Ch0_IRQHandler();
        assert(PTD->PSOR == ((0x3Fu << SCORE_SEGMENT_SHIFT) | BIT(pins[place])));
    }
    assert(score_seconds == 0);
}

static void test_adc_sequence(void)
{
    ADC0->SC1[0] = ADC_SC1_ADCH(ADC_VR);
    analog_service(2u);
    assert(adc_channel == ADC_VR && !light_valid);

    *(volatile uint32_t *)&ADC0->R[0] = 3210u;
    ADC0->SC1[0] |= ADC_SC1_COCO_MASK;
    analog_service(2u);
    assert(vr == 3210u && adc_channel == ADC_CDS);
    assert(ADC0->SC1[0] == ADC_SC1_ADCH(ADC_CDS));

    *(volatile uint32_t *)&ADC0->R[0] = 890u;
    ADC0->SC1[0] |= ADC_SC1_COCO_MASK;
    analog_service(3u);
    assert(!light_valid && adc_channel == ADC_CDS);
    analog_service(4u);
    assert(light_valid && light == 890u && vr == 3210u);
    assert(ADC0->SC1[0] == ADC_SC1_ADCH(ADC_VR));
}

static void data_line(bool high)
{
    *(volatile uint32_t *)&PTE->PDIR = high ? BIT(3) : 0;
}

static void edge(unsigned us)
{
    CYCLES += 48u * us;
    PORTE->ISFR = BIT(3);
    PORTE_IRQHandler();
}

static void sample(uint32_t now, unsigned rh, unsigned temp, bool miss_first, bool corrupt)
{
    const uint8_t bytes[] = {rh, 0, temp, 0, (uint8_t)(rh+temp+corrupt)};
    data_line(true);
    climate(now);
    assert(dht_state == DHT_START);
    climate(now+20u);
    assert(dht_state == DHT_RESPONSE);
    if (!miss_first) edge(13);
    edge(miss_first ? 183 : 170);
    for (unsigned i=0; i<5; ++i)
        for (unsigned bit=0x80u; bit; bit>>=1)
            edge((bytes[i] & bit) ? 125 : 78);
    climate(now+26u);
    assert(dht_state == DHT_IDLE);
}

static void test_rain_threshold(void)
{
    update_rain(52);
    assert(rain);
    update_rain(38);
    update_rain(44);
    assert(!rain);
    update_rain(49);
    assert(!rain);
    update_rain(50);
    assert(rain);
    update_rain(47);
    assert(rain);
    update_rain(46);
    assert(!rain);
}

static void test_automatic_wiper(void)
{
    wiper_init();
    humidity = 52;
    climate_valid = true;
    update_rain(humidity);
    kit_service(20, true, 0, WIPER_OFF);
    wiper_service(20);
    wiper_service(40);
    assert(wiper_mode == WIPER_LOW && wiper_pulse_us == PARK_US+LOW_STEP_US);

    humidity = 46;
    update_rain(humidity);
    kit_service(60, true, 0, WIPER_OFF);
    wiper_service(60);
    assert(wiper_mode == WIPER_OFF && wiper_pulse_us == PARK_US);
    wiper_service(360);
    assert(wiper_pulse_us == 0 && FTM3->CONTROLS[0].CnV == 0);
}

static void test_climate(void)
{
    data_line(false);
    climate(2050);
    assert(humidity_status == RH_LINE_LOW && !climate_valid && !rain);
    assert(!(PTE->PDDR & BIT(3)) && fan_level(true) == -1);
    sample(4100, 42, 22, false, false);
    assert(climate_valid && humidity == 42 && !rain && fan_level(true) == 0);
    sample(6150, 50, 28, true, false);
    assert(climate_valid && humidity == 50 && rain && fan_level(true) == 2);
    sample(8200, 44, 30, false, false);
    assert(!rain && fan_level(true) == 3);
    sample(10250, 88, 28, false, true);
    assert(humidity_status == RH_CHECKSUM && humidity == 44 && !rain);
    data_line(false);
    climate(12300);
    assert(!climate_valid && !rain && fan_level(true) == -1);
    vr = 4095;
    assert(fan_level(false) == 3);
    sample(14350, 86, 28, true, false);
    assert(climate_valid && rain && fan_level(true) == 2);
}

static void test_lcd(void)
{
    uint8_t rows[2][LCD_COLUMNS];
    static const uint8_t outline[FAN_CELLS] = {0,0,0,2,2,4,4,6,6};
    for (int cells=0; cells<=FAN_CELLS; ++cells) {
        vr = (unsigned)cells * 4096u / (FAN_CELLS+1u) + 1u;
        assert(lcd_fan_cells(false, fan_level(false)) == cells);
        lcd_fan_rows(rows, false, cells);
        assert(memcmp(rows[0], "A/C       MANUAL", LCD_COLUMNS) == 0);
        for (int i=0; i<FAN_CELLS; ++i)
            assert(rows[1][FAN_FIRST_COLUMN+i] == outline[i] + (i < cells));
    }
    assert(lcd_fan_cells(true, -1) == -1);
    for (int fan=0; fan<=3; ++fan) assert(lcd_fan_cells(true, fan) == 3*fan);
    lcd_fan_rows(rows, true, -1);
    assert(memcmp(rows[0], "A/C         AUTO", LCD_COLUMNS) == 0);
    for (int i=0; i<FAN_CELLS; ++i) assert(rows[1][FAN_FIRST_COLUMN+i] == outline[i]);
    assert(rows[1][14] == '-' && rows[1][15] == '-');

    /* Four startup nibbles, six commands and eight eight-row glyphs. */
    const unsigned boot_writes = 74;
    unsigned init_nibbles = 0;
    uint32_t now = 300;
    for (unsigned i=0; i<boot_writes; ++i, now+=6) {
        lcd_service(now, false, 2);
        init_nibbles += i < 4 ? 1 : 2;
        assert(lcd_nibbles_sent == init_nibbles);
    }
    for (unsigned i=0; i<2u*LCD_ROW_TRANSFER; ++i, now+=6) lcd_service(now, false, 2);
    assert(lcd_lines_sent == 2 && lcd_nibbles_sent == init_nibbles+4u*LCD_ROW_TRANSFER);
    assert(!apply_drive_commands(now, true, COMMAND_RESET));
    assert(drive_control_take_restart());
    assert(!drive_control_take_restart());
    lcd_service(now, true, -1);
    assert(!lcd_init_requested);
    unsigned before = lcd_nibbles_sent;
    for (unsigned i=0; i<boot_writes; ++i) {
        now+=6;
        if (i%16u == 0u) assert(apply_drive_commands(now, true, COMMAND_RUN));
        lcd_service(now, true, -1);
    }
    assert(lcd_nibbles_sent == before+init_nibbles);
    const char *p = "LCDINIT\n";
    unsigned cmd = 0;
    while (*p) cmd |= command_byte(*p++);
    assert(cmd == COMMAND_LCD_INIT);
    apply_drive_commands(now, true, cmd);
    assert(!drive_control_take_restart());
    assert(telemetry_take_lcd_init());
    assert(!telemetry_take_lcd_init());
}

static void test_motor_stop(void)
{
    apply_drive_commands(2000, true, COMMAND_RESET);
    assert(drive_control_take_restart());
    assert(apply_drive_commands(2010, true, COMMAND_RUN));
    assert(apply_drive_commands(2010, true, COMMAND_RESET));
    assert(!drive_control_take_restart());
    drive_control_set_speed(2010, 1000, 22222, true);
    assert(drive_pwm_duty == 0);
    drive_control_set_speed(2260, 1000, 22222, true);
    assert(drive_pwm_duty == MOTOR_PWM_TOP*MOTOR_START_PERCENT/100);
    drive_control_set_speed(2261, 0, 22222, false);
    assert(drive_pwm_duty == 0);
    drive_control_set_speed(2262, 1000, 22222, true);
    assert(!apply_drive_commands(2270, true, COMMAND_CRASH));
    assert(!drive_control_take_restart());
    assert(!pwm_enabled && !drive_pwm_duty && buzzing);
    assert(!apply_drive_commands(2721, true, 0) && !buzzing);
    apply_drive_commands(3000, true, COMMAND_RESET);
    assert(drive_control_take_restart());
    assert(apply_drive_commands(3010, true, COMMAND_RUN));
    assert(!apply_drive_commands(3410, true, 0) && !drive_pwm_duty);
}

static void test_indicator_delivery_during_drive_telemetry(void)
{
    const int directions[] = {-1, 1, 0};
    char line[48];
    unsigned length = 0, drive_frames = 0;
    uint32_t now = 16000;
    control_reply = NULL;
    LPUART0->STAT = LPUART_STAT_TDRE_MASK;
    telemetry_steering_status(1, 1874, 1874, 29, 1, 57600, 1, 0);

    for (unsigned i = 0; i < sizeof(directions) / sizeof(directions[0]); ++i) {
        bool delivered = false;
        telemetry_kit_environment(6, 0, 2000, 150, 0, false, directions[i], 2);
        for (unsigned tick = 0; tick < 500; tick += 5, now += 5) {
            LPUART0->DATA = 256;
            telemetry_service(now, 80, -3500, 1234567, false);
            const unsigned byte = LPUART0->DATA;
            if (byte == 256) continue;
            assert(length + 1 < sizeof(line));
            line[length++] = (char)byte;
            if (byte != '\n') continue;
            line[length] = '\0';
            if (strncmp(line, "DRV,", 4) == 0) ++drive_frames;
            int phase;
            unsigned status;
            if (sscanf(line, "IO,%d,%u", &phase, &status) == 2 && phase == directions[i] && status == 2)
                delivered = true;
            length = 0;
        }
        assert(delivered);
    }
    assert(drive_frames > 0);
}

int main(void)
{
    assert(VirtualAlloc((void *)0x40000000u, 0x0200000, MEM_COMMIT|MEM_RESERVE, PAGE_READWRITE));
    assert(VirtualAlloc((void *)(uintptr_t)0xe0000000u, 0x10000, MEM_COMMIT|MEM_RESERVE, PAGE_READWRITE));
    test_score_scan();
    test_adc_sequence();
    test_rain_threshold();
    test_automatic_wiper();
    test_climate();
    test_lcd();
    test_motor_stop();
    test_indicator_delivery_during_drive_telemetry();
    puts("OK: FND, ADC, DHT11, LCD, motor safety and indicator telemetry.");
    return 0;
}
