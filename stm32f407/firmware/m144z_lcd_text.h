#define COLOR_WHITE 0xFFFFu
#define COLOR_CYAN 0x07FFu
#define COLOR_RED 0xF800u
#define COLOR_GREEN 0x07E0u

INLINE void encoder_rect(unsigned x, unsigned y, unsigned width, unsigned height, uint16_t color)
{
    const unsigned right = x + width - 1;
    const unsigned bottom = y + height - 1;
    lcd_command(0x2A);
    lcd_data(x >> 8); lcd_data(x & 0xFFu);
    lcd_data(right >> 8); lcd_data(right & 0xFFu);
    lcd_command(0x2B);
    lcd_data(y >> 8); lcd_data(y & 0xFFu);
    lcd_data(bottom >> 8); lcd_data(bottom & 0xFFu);
    lcd_command(0x2C);
    for (unsigned remaining = width * height; remaining != 0; --remaining)
        lcd_data(color);
}

INLINE uint16_t encoder_glyph(unsigned ch)
{
    switch (ch) {
    case '0': return 0x7b6fu;
    case '1': return 0x2c97u;
    case '2': return 0x62a7u;
    case '3': return 0x628eu;
    case '4': return 0x5bc9u;
    case '5': return 0x798eu;
    case '6': return 0x39aau;
    case '7': return 0x7292u;
    case '8': return 0x2aaau;
    case '9': return 0x2aceu;
    case 'A': return 0x2bedu;
    case 'B': return 0x6baeu;
    case 'C': return 0x3923u;
    case 'D': return 0x6b6eu;
    case 'E': return 0x79a7u;
    case 'H': return 0x5bedu;
    case 'I': return 0x7497u;
    case 'K': return 0x5badu;
    case 'L': return 0x4927u;
    case 'M': return 0x5fedu;
    case 'N': return 0x5ffdu;
    case 'O': return 0x2b6au;
    case 'P': return 0x6ba4u;
    case 'R': return 0x6badu;
    case 'S': return 0x798eu;
    case 'T': return 0x7492u;
    case 'U': return 0x5b6fu;
    case 'W': return 0x5bfdu;
    case 'X': return 0x5aadu;
    case 'Y': return 0x5a92u;
    case 'F': return 0x79a4u;
    case 'G': return 0x39ebu;
    case 'V': return 0x5b6au;
    case '%': return 0x52a5u;
    case '.': return 0x0002u;
    case '-': return 0x1c0u;
    default: return 0;
    }
}

INLINE void encoder_draw_glyph(unsigned x, unsigned y, unsigned ch, uint16_t color, uint16_t background)
{
    const uint16_t bitmap = encoder_glyph(ch);
    const unsigned right = x + 15;
    const unsigned bottom = y + 19;
    lcd_command(0x2A);
    lcd_data(x >> 8); lcd_data(x & 255);
    lcd_data(right >> 8); lcd_data(right & 255);
    lcd_command(0x2B);
    lcd_data(y >> 8); lcd_data(y & 255);
    lcd_data(bottom >> 8); lcd_data(bottom & 255);
    lcd_command(0x2C);
    for (unsigned row = 0; row < 5; ++row) {
        const unsigned cells = (bitmap >> (12u - 3u * row)) & 7u;
        for (unsigned repeat = 0; repeat < 4; ++repeat) {
            for (unsigned col = 0; col < 3; ++col) {
                const uint16_t pixel = (cells & BIT(2 - col)) ? color : background;
                lcd_data(pixel); lcd_data(pixel); lcd_data(pixel); lcd_data(pixel);
            }
            lcd_data(background); lcd_data(background);
            lcd_data(background); lcd_data(background);
        }
    }
}

#define PACK2(a, b) ((uint32_t)(a) | ((uint32_t)(b) << 8))
#define PACK3(a, b, c) (PACK2(a, b) | ((uint32_t)(c) << 16))
#define PACK4(a, b, c, d) (PACK3(a, b, c) | ((uint32_t)(d) << 24))

INLINE void encoder_draw_text(unsigned x, unsigned y, uint32_t letters, uint16_t color, uint16_t background)
{
    for (; letters != 0; letters >>= 8, x += 16)
        encoder_draw_glyph(x, y, letters & 255, color, background);
}

INLINE void encoder_draw_number(unsigned right, unsigned y, uint32_t value, uint16_t background)
{
    const unsigned negative = value >> 31;
    uint32_t magnitude = negative ? 0u - value : value;
    do {
        encoder_draw_glyph(right, y, '0' + magnitude % 10u, COLOR_WHITE, background);
        right -= 16;
        magnitude /= 10u;
    } while (magnitude != 0);
    if (negative)
        encoder_draw_glyph(right, y, '-', COLOR_WHITE, background);
}

