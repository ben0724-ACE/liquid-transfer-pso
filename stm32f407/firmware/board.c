#include "planner.h"
#include <stdlib.h>

#define INLINE static inline __attribute__((always_inline))
#define REG32(a) (*(volatile uint32_t *)(a))
#define BIT(n) (1u << (n))
#define RCC_AHB1ENR REG32(0x40023830u)
#define RCC_AHB3ENR REG32(0x40023838u)
#define GPIOB 0x40020400u
#define GPIOD 0x40020C00u
#define GPIOE 0x40021000u
#define GPIOF 0x40021400u
#define GPIOG 0x40021800u
#define LCD_COMMAND (*(volatile uint16_t *)0x6C000000u)
#define LCD_DATA (*(volatile uint16_t *)0x6C000080u)
#define US1 0x40011000u
#define TIM2 0x40000000u
#define OPEN_PWM_REGISTER 0x1Fu

enum { BACKGROUND = 0x0863, DEMO_TIME_SCALE = 5, MAX_PWM_PERCENT = 45 };
static const float limits[] = {CUP_LIMIT_MM, 8.0f};

static uint32_t now_us(void) { return REG32(TIM2 + 0x24u); }

INLINE void delay_ms(unsigned milliseconds)
{
    const uint32_t start = now_us();
    while (now_us() - start < milliseconds * 1000u) {}
}

INLINE void set_mode(uint32_t port, unsigned pin, unsigned mode)
{
    const unsigned shift = 2u * pin;
    REG32(port) = (REG32(port) & ~(3u << shift)) | (mode << shift);
}

INLINE void set_output(uint32_t port, unsigned pin, unsigned high)
{
    REG32(port + 0x18u) = BIT(pin + (high ? 0u : 16u));
}

INLINE void lcd_command(uint16_t value) { LCD_COMMAND = value; }
INLINE void lcd_data(uint16_t value) { LCD_DATA = value; }

#include "m144z_lcd_init.h"
#include "m144z_lcd_text.h"
#include "m144z_i2c_probe.h"
#include "m144z_encoder_counts.h"

static void uart_text(const char *s)
{
    for (; *s; ++s) {
        for (unsigned wait = 0; wait < 20000u; ++wait) {
            if (REG32(US1) & BIT(7)) {
                REG32(US1 + 4u) = (unsigned char)*s;
                break;
            }
        }
    }
}

static char *append_uint(char *out, uint32_t value)
{
    uint32_t divisor = 1;
    while (value / divisor >= 10u)
        divisor *= 10u;
    do {
        *out++ = (char)('0' + value / divisor);
        value %= divisor;
        divisor /= 10u;
    } while (divisor);
    *out = '\0';
    return out;
}

static void uart_uint(uint32_t value)
{
    char number[11];
    append_uint(number, value);
    uart_text(number);
}

static void uart_field(uint32_t value)
{
    uart_text(",");
    uart_uint(value);
}

static void row(unsigned y, const char *text, uint16_t color)
{
    encoder_rect(0, y, 240, 22, BACKGROUND);
    for (unsigned i = 0; text[i] && i < 14; ++i)
        encoder_draw_glyph(8u + i * 16u, y, (unsigned char)text[i], color, BACKGROUND);
}

static uint32_t scaled(float value, float factor)
{
    return (uint32_t)(value * factor + 0.5f);
}

static void value_row(unsigned y, const char *label, uint32_t whole, const char *unit)
{
    char text[32];
    char *out = text;
    while (*label)
        *out++ = *label++;
    out = append_uint(out, whole);
    while (*unit)
        *out++ = *unit++;
    *out = '\0';
    row(y, text, COLOR_WHITE);
}

static void mm_row(unsigned y, const char *label, float mm, bool show_thousandths)
{
    const unsigned digits = scaled(mm, show_thousandths ? 1000.0f : 100.0f);
    const unsigned decimal_base = show_thousandths ? 1000u : 100u;
    char text[32];
    char *out = text;
    while (*label)
        *out++ = *label++;
    out = append_uint(out, digits / decimal_base);
    *out++ = '.';
    for (unsigned place = decimal_base / 10u; place; place /= 10u)
        *out++ = (char)('0' + digits / place % 10u);
    *out++ = ' ';
    *out++ = 'M';
    *out++ = 'M';
    *out = '\0';
    row(y, text, COLOR_WHITE);
}

static void configure_lcd_port(uint32_t port, unsigned pins)
{
    for (unsigned pin = 0; pin < 16; ++pin) {
        if (!(pins & BIT(pin)))
            continue;
        const unsigned shift = (pin % 8u) * 4u;
        const uint32_t af = port + 0x20u + (pin / 8u) * 4u;
        REG32(af) = (REG32(af) & ~(15u << shift)) | (12u << shift);
        REG32(port + 8u) |= 3u << (pin * 2u);
        set_mode(port, pin, 2u);
    }
}

static uint16_t read_lcd_id(uint8_t command)
{
    lcd_command(command);
    (void)LCD_DATA;
    (void)LCD_DATA;
    const uint16_t high = LCD_DATA & 255u;
    const uint16_t low = LCD_DATA & 255u;
    return (uint16_t)(high << 8 | low);
}

static bool start_lcd(void)
{
    RCC_AHB1ENR |= BIT(1) | BIT(3) | BIT(4) | BIT(5) | BIT(6);
    RCC_AHB3ENR |= BIT(0);
    (void)RCC_AHB3ENR;
    set_output(GPIOB, 15, 0);
    set_mode(GPIOB, 15, 1);
    configure_lcd_port(GPIOD, BIT(0) | BIT(1) | BIT(4) | BIT(5) |
                      BIT(8) | BIT(9) | BIT(10) | BIT(14) | BIT(15));
    configure_lcd_port(GPIOE, 0xFF80u);
    configure_lcd_port(GPIOF, BIT(12));
    configure_lcd_port(GPIOG, BIT(12));
    REG32(0xA0000018u) = BIT(12) | BIT(4);
    REG32(0xA000001Cu) = 15u | (15u << 4) | (60u << 8);
    REG32(0xA0000018u) |= BIT(0);
    delay_ms(150);
    if (read_lcd_id(0xD3) == 0x9341u) {
        init_ili9341();
    } else {
        const uint16_t id = read_lcd_id(0x04);
        if (id != 0x8552u && id != 0x7789u)
            return false;
        init_st7789();
        lcd_command(0x36);
        lcd_data(0x08);
    }
    encoder_rect(0, 0, 240, 320, BACKGROUND);
    set_output(GPIOB, 15, 1);
    return true;
}

static void start_io(void)
{
    /* The verified UART/SRAM boot path uses the 16 MHz HSI clock. */
    configure_i2c3_pins();
    RCC_APB1ENR |= BIT(0);
    (void)RCC_APB1ENR;
    REG32(TIM2) = 0;
    REG32(TIM2 + 0x28u) = 15u;
    REG32(TIM2 + 0x2Cu) = UINT32_MAX;
    REG32(TIM2 + 0x14u) = 1u;
    REG32(TIM2) = 1u;

    set_mode(GPIOA, 0, 0);
    REG32(GPIOA + 0x0Cu) = (REG32(GPIOA + 0x0Cu) & ~3u) | 2u;
    REG32(0x40023844u) |= BIT(4);
    (void)REG32(0x40023844u);
    REG32(GPIOA + 0x24u) = (REG32(GPIOA + 0x24u) & ~(15u << 4)) | (7u << 4);
    set_mode(GPIOA, 9, 2);
    REG32(US1 + 0x0Cu) = 0;
    REG32(US1 + 0x10u) = 0;
    REG32(US1 + 0x14u) = 0;
    REG32(US1 + 8u) = 278u;
    REG32(US1 + 0x0Cu) = BIT(13) | BIT(12) | BIT(10) | BIT(3);
}

static bool key_pressed(void) { return (REG32(GPIOA + 0x10u) & BIT(0)) != 0; }

static bool hold_key(void)
{
    for (;;) {
        while (!key_pressed()) {}
        const uint32_t start = now_us();
        delay_ms(25);
        if (!key_pressed())
            continue;
        while (key_pressed()) {}
        const bool held = now_us() - start >= 600000u;
        delay_ms(25);
        return held;
    }
}

static void progress(unsigned iteration, const Cycle *best)
{
    if (iteration % 7u == 0 || iteration == PSO_UPDATES) {
        value_row(91, "ITER ", iteration, "");
        if (best)
            mm_row(121, "PRED ", best->peak_mm, true);
        uart_text("ITER");
        uart_field(iteration);
        if (best) {
            uart_field(scaled(best->cycle_s, 1e6f));
            uart_field(scaled(best->peak_mm, 1000.0f));
        }
        uart_text("\r\n");
    }
}

static bool write_motor(unsigned duty)
{
    return transfer_hiwonder(OPEN_PWM_REGISTER, duty << 16, 4) == PROBE_ACK;
}

static bool stop_motor(void)
{
    for (unsigned i = 0; i < 5; ++i) {
        if (write_motor(0))
            return true;
        delay_ms(10);
    }
    return false;
}

typedef struct {
    uint16_t elapsed_ms, target_model_mm_s, duty;
    int16_t rpm;
} Trace;
static Trace trace[96];

static void dump_trace(unsigned count)
{
    uart_text("MOTOR,elapsed_ms,target_model_mm_s,pwm_percent,encoder_rpm\r\n");
    for (unsigned i = 0; i < count; ++i) {
        uart_text("MOTOR");
        uart_field(trace[i].elapsed_ms);
        uart_field(trace[i].target_model_mm_s);
        uart_field(trace[i].duty);
        uart_text(",");
        if (trace[i].rpm < 0)
            uart_text("-");
        uart_uint((uint32_t)(trace[i].rpm < 0 ? -trace[i].rpm : trace[i].rpm));
        uart_text("\r\n");
    }
}

static bool run_motor(Profile profile, const Cycle *plan)
{
    if (!stop_motor() || transfer_hiwonder(0x14, 2, 1) != PROBE_ACK)
        return false;
    uint32_t counters[4];
    if (!read_encoder_counts(counters))
        return false;

    row(61, "RUN 5X SLOW", COLOR_GREEN);
    row(244, "TAP TO STOP", COLOR_CYAN);
    const uint32_t start = now_us();
    uint32_t last_send = start, last_sample = start, previous = counters[2];
    const uint32_t duration_us = scaled(plan->move_s, 1e6f * DEMO_TIME_SCALE);
    unsigned duty = 0, samples = 0;
    int16_t peak_rpm = 0;
    bool ok = true;
    bool cancelled = false;
    while (now_us() - start < duration_us) {
        const uint32_t now = now_us();
        if (key_pressed()) {
            cancelled = true;
            break;
        }
        if (now - last_send >= 10000u) {
            const float time_s = (float)(now - start) / (1e6f * DEMO_TIME_SCALE);
            const Motion motion = profile_motion(profile, time_s);
            /* Fixed mapping preserves profile differences across limit changes. */
            const unsigned command = scaled(motion.speed_m_s, MAX_PWM_PERCENT / 0.40f);
            duty = command > MAX_PWM_PERCENT ? MAX_PWM_PERCENT : command;
            if (!write_motor(duty)) {
                ok = false;
                break;
            }
            last_send = now;
        }
        if (now - last_sample >= 100000u) {
            if (!read_encoder_counts(counters)) {
                ok = false;
                break;
            }
            const uint32_t stamp = now_us();
            const int32_t delta = (int32_t)(previous - counters[2]);
            const float rpm = 60000000.0f * (float)delta /
                (825.4f * (float)(stamp - last_sample));
            if (!(rpm > -200.0f && rpm < 200.0f)) {
                ok = false;
                break;
            }
            const int16_t measured_rpm = (int16_t)rpm;
            if (abs(measured_rpm) > abs(peak_rpm))
                peak_rpm = measured_rpm;
            const bool redraw = samples % 2u == 0;
            if (samples < sizeof trace / sizeof trace[0]) {
                const float time_s = (float)(stamp - start) / (1e6f * DEMO_TIME_SCALE);
                trace[samples++] = (Trace){(uint16_t)((stamp - start) / 1000u),
                    (uint16_t)scaled(profile_motion(profile, time_s).speed_m_s, 1000.0f),
                    (uint16_t)duty, measured_rpm};
            }
            last_sample = stamp;
            previous = counters[2];
            if (redraw) {
                value_row(181, "DUTY ", duty, " %");
                row(211, "RPM", COLOR_WHITE);
                encoder_draw_number(208, 211, (uint32_t)(int32_t)measured_rpm, BACKGROUND);
            }
        }
    }

    const bool stopped = stop_motor();
    dump_trace(samples);
    uart_text(!stopped ? "STOP_WRITE_FAILED\r\n" : !ok ? "MOTOR_FAULT\r\n" :
              cancelled ? "MOTOR_CANCELLED\r\n" : "COMMAND_DONE\r\n");
    if (stopped)
        value_row(181, "DUTY ", 0, " %");
    row(211, samples ? "RPM PEAK" : "NO RPM DATA", COLOR_WHITE);
    if (samples)
        encoder_draw_number(208, 211, (uint32_t)(int32_t)peak_rpm, BACKGROUND);
    if (ok && stopped)
        row(61, cancelled ? "STOP CMD OK" : "CMD DONE", COLOR_GREEN);
    while (key_pressed()) {}
    delay_ms(25);
    return ok && stopped;
}

void board_main(void)
{
    start_io();
    uart_text("\r\nCUP PSO SRAM / STM32F407 / SEED 21\r\n");
    if (!start_lcd()) {
        uart_text("LCD_ID_UNKNOWN\r\n");
        for (;;) {}
    }
    row(8, "CUP LINE PSO", COLOR_CYAN);
    row(275, "KEY UP", COLOR_WHITE);
    unsigned preset = 0;
    Profile profile;
    Cycle result;
    bool ready = false;
    for (;;) {
        const float limit = limits[preset];
        mm_row(34, "LIM ", limit, false);
        row(244, "TAP EDIT LIMIT", COLOR_CYAN);
        row(296, ready ? "HOLD RUN" : "HOLD SEARCH", COLOR_CYAN);
        if (!hold_key()) {
            preset ^= 1u;
            ready = false;
            for (unsigned y = 61; y <= 211; y += 30)
                row(y, "", COLOR_WHITE);
            uart_text("LIMIT_EDIT");
            uart_field(scaled(limits[preset], 1000.0f));
            uart_text("\r\n");
            continue;
        }
        if (ready) {
            if (!run_motor(profile, &result)) {
                row(61, "DRIVE ERROR", COLOR_RED);
                row(244, "POWER OFF", COLOR_RED);
                row(296, "RESET BOARD", COLOR_RED);
                uart_text("DRIVE_LOCKED\r\n");
                for (;;) {
                    (void)stop_motor();
                    delay_ms(100);
                }
            }
            continue;
        }
        row(61, "SEARCH", COLOR_CYAN);
        row(244, "", COLOR_CYAN);
        row(296, "", COLOR_CYAN);
        uart_text("SEARCH_START,limit_um,");
        uart_uint(scaled(limit, 1000.0f));
        uart_text("\r\n");
        const uint32_t start = now_us();
        ready = optimize_profile(limit, 21u, progress, &profile, &result);
        const uint32_t elapsed_ms = (now_us() - start) / 1000u;
        if (ready) {
            row(61, "PLAN READY", COLOR_GREEN);
            mm_row(121, "PRED ", result.peak_mm, true);
            value_row(151, "MOVE ", scaled(result.move_s, 1000.0f), " MS");
            value_row(181, "CALC ", elapsed_ms, " MS");
            uart_text("RESULT,limit_um,rise_us,cruise_us,fall_us,peak_um,settle_us,cycle_us,elapsed_ms\r\n");
            uart_text("RESULT");
            uart_field(scaled(limit, 1000.0f));
            uart_field(scaled(profile.rise_s, 1e6f));
            uart_field(scaled(profile.cruise_s, 1e6f));
            uart_field(scaled(profile.fall_s, 1e6f));
            uart_field(scaled(result.peak_mm, 1000.0f));
            uart_field(scaled(result.settle_s, 1e6f));
            uart_field(scaled(result.cycle_s, 1e6f));
            uart_field(elapsed_ms);
            uart_text("\r\n");
        } else {
            row(61, "NO PLAN FOUND", COLOR_RED);
            value_row(181, "CALC ", elapsed_ms, " MS");
            uart_text("NO_PLAN");
            uart_field(elapsed_ms);
            uart_text("\r\n");
        }
    }
}
