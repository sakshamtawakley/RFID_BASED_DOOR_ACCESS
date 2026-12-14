/*
 * ui.c  (Group 3: user interface)
 * SSD1306 (or SH1106) OLED over I2C1, and the Digilent PmodKYPD 4x4 keypad.
 *
 * Pins (STM32F407 Discovery):
 *   PB8   OLED SCL       I2C1 (AF4), open-drain
 *   PB7   OLED SDA       I2C1 (AF4), open-drain
 *   PE7-PE10   keypad COL1-COL4   outputs
 *   PE11-PE14  keypad ROW1-ROW4   inputs (the keypad has 10k pull-ups)
 * OLED and keypad powered from 3V.
 */
#include "project.h"

#define CHARS_PER_LINE 21       // 128 pixels / 6 pixels per character

/* ================= 5x8 font =================
   One row per character from ' ' (0x20) to '~' (0x7E).
   Each byte is one column of 8 pixels, bit 0 = top pixel,
   which is the same way the SSD1306 stores a column. */
static const uint8_t font[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, // space ! "
    {0x14,0x7F,0x14,0x7F,0x14}, {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, // # $ %
    {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00}, {0x00,0x1C,0x22,0x41,0x00}, // & ' (
    {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08}, // ) * +
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, // , - .
    {0x20,0x10,0x08,0x04,0x02}, {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, // / 0 1
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10}, // 2 3 4
    {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, // 5 6 7
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, // 8 9 :
    {0x00,0x56,0x36,0x00,0x00}, {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, // ; < =
    {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06}, {0x32,0x49,0x79,0x41,0x3E}, // > ? @
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22}, // A B C
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, // D E F
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, // G H I
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40}, // J K L
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, // M N O
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, // P Q R
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, // S T U
    {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63}, // V W X
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00}, // Y Z [
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, // \ ] ^
    {0x40,0x40,0x40,0x40,0x40}, {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78}, // _ ` a
    {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F}, // b c d
    {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E}, // e f g
    {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00}, // h i j
    {0x7F,0x10,0x28,0x44,0x00}, {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78}, // k l m
    {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08}, // n o p
    {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20}, // q r s
    {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C}, // t u v
    {0x3C,0x40,0x30,0x40,0x3C}, {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C}, // w x y
    {0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00}, {0x00,0x00,0x7F,0x00,0x00}, // z { |
    {0x00,0x41,0x36,0x08,0x00}, {0x10,0x08,0x08,0x10,0x08}                              // } ~
};

/* Key at [row][column], matching the labels printed on the PmodKYPD. */
static const char keys[4][4] = {
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'0', 'F', 'E', 'D'}
};

/* ================= I2C1 =================
   DEBUG values to put in Keil's Watch window:
     oled_ok    1 = OLED working, 0 = OLED failed (rest of the system keeps running)
     oled_error 0 = no error
                1 = SDA or SCL is held low before anything was sent
                    (short to GND, SDA/SCL swapped, OLED GND/VCC swapped)
                2 = START could not be sent (bus problem, same causes as 1)
                3 = nobody answered at 0x3C or 0x3D
                    (OLED not powered, SDA/SCL swapped, loose wire, broken module)
                4 = timeout in the middle of sending data
     i2c_lines  line levels read at start-up: 3 = both high (correct),
                2 = SDA low, 1 = SCL low, 0 = both low
     oled_addr  0x78 or 0x7A = address where the OLED answered */
uint8_t oled_ok    = 1;
uint8_t oled_error = 0;
uint8_t i2c_lines  = 0;
uint8_t oled_addr  = 0x78;

/* 0 for an SSD1306 (usually 0.96"). 2 for an SH1106 (usually 1.3"),
   whose RAM is 132 columns wide, so the picture is shifted by 2. */
#define OLED_COL_OFFSET  0

/* Remember the first error only, and stop using the OLED. */
static void oled_fail(uint8_t err)
{
    if (oled_error == 0) {
        oled_error = err;
    }
    oled_ok = 0;
}

/* Send STOP and wait (at most ~1 ms) until the hardware has sent it. */
static void i2c_send_stop(void)
{
    uint32_t start = millis();

    I2C1->CR1 |= (1UL << 9);                 // STOP
    while ((I2C1->CR1 & (1UL << 9)) && (millis() - start) < 2);
}

/* Wait until any of the bits in mask is set in I2C1->SR1.
   Returns 1 if it happened, 0 after 5 ms (then STOP and oled_fail(err)). */
static uint8_t i2c_wait(uint32_t mask, uint8_t err)
{
    uint32_t start = millis();

    while (!(I2C1->SR1 & mask)) {
        if ((millis() - start) > 5) {
            i2c_send_stop();
            oled_fail(err);
            return 0;
        }
    }
    return 1;
}

/* If the OLED was reset in the middle of a byte, it can hold SDA low forever.
   Nine clock pulses on SCL make it let go. Done with plain GPIO before I2C starts. */
static void i2c_bus_recover(void)
{
    uint8_t i;
    volatile uint32_t w;

    GPIOB->MODER &= ~((3UL << (7 * 2)) | (3UL << (8 * 2)));   // PB7 input
    GPIOB->MODER |=  (1UL << (8 * 2));                          // PB8 output (open-drain)
    GPIOB->BSRR = (1UL << 8);                                   // SCL released (high)
    for (w = 0; w < 2000; w++);
    for (i = 0; i < 9; i++) {
        GPIOB->BSRR = (1UL << (8 + 16));     // SCL low
        for (w = 0; w < 300; w++);
        GPIOB->BSRR = (1UL << 8);            // SCL high
        for (w = 0; w < 300; w++);
    }
    i2c_lines = (uint8_t)((GPIOB->IDR >> 7) & 3);   // bit 0 = SDA (PB7), bit 1 = SCL (PB8)
}

static void i2c_init(void)
{
    RCC->AHB1ENR |= (1UL << 1);              // GPIOB clock
    RCC->APB1ENR |= (1UL << 21);             // I2C1 clock

    /* PB7 and PB8: open-drain with weak pull-ups as a backup */
    GPIOB->OTYPER |= (1UL << 7) | (1UL << 8);          // open-drain: I2C devices only pull low
    GPIOB->PUPDR &= ~((3UL << (7 * 2)) | (3UL << (8 * 2)));
    GPIOB->PUPDR |=  ((1UL << (7 * 2)) | (1UL << (8 * 2)));

    i2c_bus_recover();

    /* PB7 and PB8 = alternate function AF4 */
    GPIOB->AFR[0] &= ~(0xFUL << (7 * 4));
    GPIOB->AFR[0] |=  (4UL << (7 * 4));      // PB7 = AF4 (I2C1_SDA)
    GPIOB->AFR[1] &= ~(0xFUL << ((8 - 8) * 4));
    GPIOB->AFR[1] |=  (4UL << ((8 - 8) * 4));  // PB8 = AF4 (I2C1_SCL)
    GPIOB->MODER &= ~((3UL << (7 * 2)) | (3UL << (8 * 2)));
    GPIOB->MODER |=  ((2UL << (7 * 2)) | (2UL << (8 * 2)));

    I2C1->CR1 = (1UL << 15);                 // SWRST: reset the I2C peripheral to a clean state
    I2C1->CR1 = 0;                           // peripheral off while configuring
    I2C1->CR2 = 42;                          // FREQ = APB1 clock in MHz
    I2C1->CCR = 210;                         // 100 kHz: 42 MHz / (2 x 100 kHz) = 210
    I2C1->TRISE = 43;                        // max rise time 1000 ns: 42 MHz x 1 us + 1
    I2C1->CR1 |= 1;                          // PE: peripheral on

    if (i2c_lines != 3 || (I2C1->SR2 & (1UL << 1))) {   // a line is low, or BUSY is set
        oled_fail(1);
    }
}

/* START + address. Returns 1 if the device answered (ACK), 0 if not. */
static uint8_t i2c_start(uint8_t addr)
{
    if (!oled_ok) {
        return 0;                            // OLED already failed: don't touch the bus
    }
    I2C1->CR1 |= (1UL << 8);                 // START
    if (!i2c_wait(1UL << 0, 2)) return 0;    // wait for SB (start bit sent)
    I2C1->DR = addr;
    if (!i2c_wait((1UL << 1) | (1UL << 10), 4)) return 0;  // wait for ADDR or AF
    if (I2C1->SR1 & (1UL << 10)) {           // AF: no ACK, nobody at that address
        I2C1->SR1 &= ~(1UL << 10);
        i2c_send_stop();
        oled_fail(3);
        return 0;
    }
    (void)I2C1->SR1;                         // reading SR1 then SR2 clears ADDR
    (void)I2C1->SR2;
    return 1;
}

static void i2c_write(uint8_t b)
{
    if (!oled_ok) return;
    if (!i2c_wait(1UL << 7, 4)) return;      // wait for TXE (data register empty)
    I2C1->DR = b;
}

static void i2c_stop(void)
{
    if (!oled_ok) return;
    if (!i2c_wait(1UL << 2, 4)) return;      // wait for BTF (last byte fully sent)
    i2c_send_stop();
}

/* Is anything answering at this address? Leaves oled_ok/oled_error set as a result. */
static uint8_t oled_probe(uint8_t addr)
{
    oled_ok = 1;
    oled_error = 0;
    if (!i2c_start(addr)) {
        return 0;
    }
    i2c_send_stop();                         // nothing to send: just let go of the bus
    return 1;
}

/* ================= SSD1306 / SH1106 OLED ================= */

/* Send one command byte. Control byte 0x00 = "commands follow". */
static void oled_command(uint8_t c)
{
    if (!i2c_start(oled_addr)) {
        return;                              // OLED not answering: skip
    }
    i2c_write(0x00);
    i2c_write(c);
    i2c_stop();
}

/* Go to the start of one page (an 8-pixel-high row of the screen).
   Page addressing works the same on both the SSD1306 and the SH1106. */
static void oled_select_page(uint8_t page, uint8_t column)
{
    oled_command(0xB0 | page);               // page 0-7
    oled_command(0x00 | (column & 0x0F));    // column, low 4 bits
    oled_command(0x10 | (column >> 4));      // column, high 4 bits
}

/* Draw text across one whole page. Unused space is filled with blanks,
   so whatever was there before is overwritten. */
static void oled_write_line(uint8_t page, const char *text)
{
    uint8_t i;
    uint8_t col;
    char c;
    uint8_t ended = 0;

    if (!oled_ok) return;
    oled_select_page(page, OLED_COL_OFFSET);
    if (!i2c_start(oled_addr)) {
        return;
    }
    i2c_write(0x40);                         // control byte 0x40 = "display data follows"
    for (i = 0; i < CHARS_PER_LINE; i++) {
        c = ended ? ' ' : text[i];
        if (c == '\0') {                     // end of string: blanks from here on
            ended = 1;
            c = ' ';
        }
        if (c < ' ' || c > '~') {
            c = '?';                         // character not in the font
        }
        for (col = 0; col < 5; col++) {
            i2c_write(font[c - ' '][col]);
        }
        i2c_write(0x00);                     // 1 blank column between characters
    }
    i2c_write(0x00);                         // 21 x 6 = 126, so 2 more columns reach 128
    i2c_write(0x00);
    i2c_stop();
}

/* Blank one whole page, all 132 columns (covers the SH1106's extra columns too;
   on an SSD1306 the last 4 simply wrap round and blank columns 0-3 again). */
static void oled_clear_page(uint8_t page)
{
    uint8_t i;

    if (!oled_ok) return;
    oled_select_page(page, 0);
    if (!i2c_start(oled_addr)) {
        return;
    }
    i2c_write(0x40);
    for (i = 0; i < 132; i++) {
        i2c_write(0x00);
    }
    i2c_stop();
}

static void oled_init(void)
{
    /* SSD1306 128x64 start-up sequence (from the datasheet), in page
       addressing mode. An SH1106 ignores the SSD1306-only commands. */
    const uint8_t init_cmds[] = {
        0xAE,        // display off
        0xD5, 0x80,  // clock divide ratio
        0xA8, 0x3F,  // multiplex = 64 rows
        0xD3, 0x00,  // no display offset
        0x40,        // start line 0
        0x8D, 0x14,  // charge pump on (makes the panel voltage from 3V)
        0x20, 0x02,  // page addressing mode
        0xA1,        // mirror columns, so text is not backwards
        0xC8,        // scan rows from bottom, so text is not upside down
        0xDA, 0x12,  // COM pin layout for 128x64
        0x81, 0xCF,  // contrast
        0xD9, 0xF1,  // pre-charge period
        0xDB, 0x40,  // VCOMH level
        0xA4,        // show RAM contents
        0xA6,        // normal (not inverted)
        0xAF         // display on
    };
    uint8_t i;

    delay_ms(100);                           // OLED needs a moment after power-up
    if (!oled_ok) {
        return;                              // bus problem found in i2c_init (oled_error = 1)
    }

    /* Find the OLED: most answer at 0x3C (0x78), some at 0x3D (0x7A). */
    oled_addr = 0x78;
    if (!oled_probe(oled_addr)) {
        oled_addr = 0x7A;
        if (!oled_probe(oled_addr)) {
            oled_addr = 0;                   // nobody answered (oled_error = 3)
            return;
        }
    }

    for (i = 0; i < sizeof(init_cmds); i++) {
        oled_command(init_cmds[i]);
    }
    for (i = 0; i < 8; i++) {
        oled_clear_page(i);                  // clear all 8 pages
    }
}

/* Two lines of text: line 1 on page 2, line 2 on page 5 (centre of the screen). */
void oled_show(const char *line1, const char *line2)
{
    oled_write_line(2, line1);
    oled_write_line(5, line2);
}

/* ================= Keypad ================= */

static void keypad_init(void)
{
    RCC->AHB1ENR |= (1UL << 4);              // GPIOE clock

    /* PE7-PE10 (columns) = outputs, all high (no column selected) */
    GPIOE->MODER &= ~((3UL << (7 * 2)) | (3UL << (8 * 2)) | (3UL << (9 * 2)) | (3UL << (10 * 2)));
    GPIOE->MODER |=  ((1UL << (7 * 2)) | (1UL << (8 * 2)) | (1UL << (9 * 2)) | (1UL << (10 * 2)));
    GPIOE->BSRR = (0xFUL << 7);

    /* PE11-PE14 (rows) = inputs (00) with internal pull-ups as well */
    GPIOE->MODER &= ~((3UL << (11 * 2)) | (3UL << (12 * 2)) | (3UL << (13 * 2)) | (3UL << (14 * 2)));
    GPIOE->PUPDR &= ~((3UL << (11 * 2)) | (3UL << (12 * 2)) | (3UL << (13 * 2)) | (3UL << (14 * 2)));
    GPIOE->PUPDR |=  ((1UL << (11 * 2)) | (1UL << (12 * 2)) | (1UL << (13 * 2)) | (1UL << (14 * 2)));
}

/* Check every key once. Returns the key held down now, or 0 if none.
   One column at a time is driven low; a pressed key in that column
   connects it to its row, so that row reads low. */
static char keypad_scan(void)
{
    uint8_t c;
    uint8_t r;
    uint32_t rows;
    volatile uint32_t wait;

    for (c = 0; c < 4; c++) {
        GPIOE->BSRR = (0xFUL << 7);                    // all columns high
        GPIOE->BSRR = (1UL << (7 + c + 16));           // this column low
        for (wait = 0; wait < 100; wait++);            // a few us for the line to settle
        rows = (GPIOE->IDR >> 11) & 0xF;               // ROW1-ROW4 = bits 11-14
        for (r = 0; r < 4; r++) {
            if (!(rows & (1UL << r))) {
                GPIOE->BSRR = (0xFUL << 7);
                return keys[r][c];
            }
        }
    }
    GPIOE->BSRR = (0xFUL << 7);
    return 0;
}

/* Debounced key: returns a key once, when it has been held steadily for 20 ms.
   Holding it down does not repeat it. Returns 0 the rest of the time. */
char keypad_get_key(void)
{
    static char last_read = 0;               // what the previous scan saw
    static char reported  = 0;               // the key already handed out
    static uint32_t changed_at = 0;          // when last_read last changed
    char now = keypad_scan();

    if (now != last_read) {                  // reading changed: start timing again
        last_read = now;
        changed_at = millis();
        return 0;
    }
    if ((millis() - changed_at) >= 20 && now != reported) {
        reported = now;                      // steady for 20 ms and not yet reported
        return now;                          // (returns 0 when the key is released)
    }
    return 0;
}

/* ================= Public init ================= */

void ui_init(void)
{
    i2c_init();
    keypad_init();
    oled_init();
}

/* ================= Low-power control =================
   OFF: the SSD1306 is put into its own sleep mode (display off 0xAE, charge pump
   off 8D 10: a few uA instead of ~10-20 mA), then the I2C1 clock is gated off.
   The keypad columns are left high, so no current flows through the keypad.
   ON:  I2C1 clock back on, charge pump on (8D 14), display on (0xAF).
   The OLED keeps its picture memory while asleep; the caller redraws anyway. */
void ui_power(uint8_t on)
{
    if (on) {
        RCC->APB1ENR |= (1UL << 21);         // I2C1 clock on (its registers kept their settings)
        oled_command(0x8D);
        oled_command(0x14);                  // charge pump on
        oled_command(0xAF);                  // display on
    } else {
        oled_command(0xAE);                  // display off (SSD1306 sleep mode)
        oled_command(0x8D);
        oled_command(0x10);                  // charge pump off
        RCC->APB1ENR &= ~(1UL << 21);        // I2C1 clock off
        GPIOE->BSRR = (0xFUL << 7);          // keypad columns idle high: no current through the keys
    }
}
