/*
 * rfid.c  (Group 2: RFID)
 * PN532 RFID reader (Elechouse NFC Module V3) over SPI2.
 *
 * Wiring (PN532 long 8-pin header -> STM32F407 Discovery):
 *   SCK  -> PB13   SPI2 (AF5)
 *   MSO  -> PB14   SPI2 MISO (AF5)
 *   MOSI -> PB15   SPI2 (AF5)
 *   SS   -> PB12   plain output (chip select, active low)   [change SS_PIN below to move it]
 *   VCC  -> 5V     (NOT 3V: the radio draws 100-150 mA; the signal pins stay 3.3 V,
 *                   and PB12-PB15 are 5 V tolerant anyway)
 *   GND  -> GND
 *   IRQ, RSTO: not connected.   Nothing on the 4-pin SCL/SDA header.
 *
 * DIP switches = SPI: switch 1 OFF, switch 2 ON (check the table printed on the
 * board). The PN532 reads them only at power-up: unplug the USB after changing them.
 *
 * How talking to the PN532 works:
 *  1. Every SPI transaction starts with one "lead" byte:
 *       0x01 = we write a command, 0x02 = we read the status byte,
 *       0x03 = we read the reply.
 *  2. A command is wrapped in a frame:
 *       00 00 FF  LEN  LCS  D4  CMD  data...  DCS  00
 *     LEN = number of bytes from D4 to the last data byte,
 *     LCS = makes (LEN + LCS) end in 0x00,
 *     DCS = makes (D4 + CMD + data + DCS) end in 0x00.
 *  3. After a command: wait until status = ready, read the 6-byte
 *     ACK frame (00 00 FF 00 FF 00), wait for ready again, then read
 *     the reply frame, which starts 00 00 FF LEN LCS D5 (CMD+1).
 *  4. The PN532 sends least-significant bit first, so SPI is set to LSBFIRST.
 *
 * Robustness:
 *  - Start-up wakes the PN532 (SS low for a few ms) and tries GetFirmwareVersion
 *    up to 4 times, because a freshly powered PN532 often ignores its first command.
 *  - If start-up fails, the raw bytes seen on MISO are printed with an explanation.
 *  - If the PN532 resets later (a supply dip), it forgets SAMConfiguration. After
 *    3 failed polls in a row, or every 3 s while it is missing, it is set up again.
 *  - The reply is checked to be the answer to the command that was sent.
 */
#include "project.h"
#include <stdio.h>      // printf (goes to Keil's Debug (printf) Viewer, see main.c)

#define PN532_GET_FIRMWARE   0x02
#define PN532_SAM_CONFIG     0x14
#define PN532_RF_CONFIG      0x32
#define PN532_LIST_TARGET    0x4A
#define PN532_POWER_DOWN     0x16

/* Chip-select (SS) pin. PB12 as in the wiring guide. To use PD10 instead:
   SS_PORT GPIOD, SS_PIN 10, SS_PORT_CLOCK (1UL << 3). */
#define SS_PORT              GPIOB
#define SS_PIN               12
#define SS_PORT_CLOCK        (1UL << 1)    // RCC->AHB1ENR bit for that port

#define RETRY_PERIOD_MS      3000   // while the PN532 is missing, try to reconnect this often
#define FAILS_BEFORE_RESET   3      // failed polls in a row before the PN532 is set up again

uint8_t rfid_ok = 0;            // 1 if the PN532 is answering (watch this when debugging)
/* DEBUG counters, printed once a second by main.c:
   rfid_no_ack    the PN532 did not acknowledge a command (not listening / wiring / SPI mode)
   rfid_no_reply  it acknowledged, but sent no answer in time
   rfid_bad_reply an answer came, but the frame was wrong
   rfid_no_card   a proper "0 cards found" answer (this is normal with no card)
   rfid_cards     a card was read
   rfid_resets    how many times the PN532 had to be set up again */
uint32_t rfid_no_ack = 0;
uint32_t rfid_no_reply = 0;
uint32_t rfid_bad_reply = 0;
uint32_t rfid_no_card = 0;
uint32_t rfid_cards = 0;
uint32_t rfid_resets = 0;
uint8_t  rfid_last_status = 0;  // DEBUG: last status byte read (bit 0 = ready)
uint8_t  rfid_ack_raw[6];       // DEBUG: raw bytes of the last ACK read (should be 00 00 FF 00 FF 00)

static uint8_t reply[64];       // last reply frame body: reply[0] = D5, reply[1] = CMD+1, ...
static uint8_t fail_streak = 0;
static uint32_t last_retry_ms = 0;

/* ================= SPI2 ================= */

static void spi_init(void)
{
    RCC->AHB1ENR |= (1UL << 1) | SS_PORT_CLOCK;  // GPIOB (+ SS port) clocks
    RCC->APB1ENR |= (1UL << 14);                 // SPI2 clock

    /* PB13, PB14, PB15 = alternate function 5 */
    GPIOB->MODER &= ~((3UL << (13 * 2)) | (3UL << (14 * 2)) | (3UL << (15 * 2)));
    GPIOB->MODER |=  ((2UL << (13 * 2)) | (2UL << (14 * 2)) | (2UL << (15 * 2)));
    GPIOB->AFR[1] &= ~0xFFF00000UL;
    GPIOB->AFR[1] |=  0x55500000UL;              // AF5 for pins 13, 14, 15

    /* PB14 (MISO): weak pull-up. The PN532 lets MISO float while SS is high;
       the pull-up keeps it at a known level, and makes "MISO not connected"
       show up clearly as 0xFF bytes in the diagnostics. */
    GPIOB->PUPDR &= ~(3UL << (14 * 2));
    GPIOB->PUPDR |=  (1UL << (14 * 2));

    /* SS = output, high (PN532 not selected) */
    SS_PORT->BSRR = (1UL << SS_PIN);
    SS_PORT->OTYPER &= ~(1UL << SS_PIN);
    SS_PORT->MODER &= ~(3UL << (SS_PIN * 2));
    SS_PORT->MODER |=  (1UL << (SS_PIN * 2));

    /* CR1 = 0x03AC:
       MSTR (bit 2) master, BR = 101 (bits 5:3) 42 MHz / 64 = 656 kHz,
       LSBFIRST (bit 7), SSI (bit 8) + SSM (bit 9) software chip select,
       CPOL = 0, CPHA = 0 (SPI mode 0). Then SPE (bit 6) enables SPI. */
    SPI2->CR1 = 0;
    SPI2->CR1 = 0x03AC;
    SPI2->CR1 |= 0x0040;
}

/* Send one byte and receive one byte at the same time. */
static uint8_t spi_transfer(uint8_t b)
{
    while (!(SPI2->SR & 0x02));              // TXE: transmit buffer empty
    SPI2->DR = b;
    while (!(SPI2->SR & 0x01));              // RXNE: a byte has arrived
    return (uint8_t)SPI2->DR;
}

static void cs_low(void)  { SS_PORT->BSRR = (1UL << (SS_PIN + 16)); }
static void cs_high(void) { SS_PORT->BSRR = (1UL << SS_PIN); }

/* Short wait (about 50 us) after pulling SS low, before the first byte. */
static void cs_settle(void)
{
    volatile uint32_t w;
    for (w = 0; w < 1500; w++);
}

/* Sending an ACK frame to the PN532 cancels whatever command it is still busy with,
   so the next command starts cleanly instead of reading an old, late answer. */
static void send_abort(void)
{
    cs_low();
    delay_ms(1);
    spi_transfer(0x01);                      // lead byte: data write
    spi_transfer(0x00); spi_transfer(0x00); spi_transfer(0xFF);
    spi_transfer(0x00); spi_transfer(0xFF); spi_transfer(0x00);
    cs_high();
    delay_ms(1);
}

/* ================= PN532 frames ================= */

/* Send a command frame. data may be 0 bytes long. */
static void write_command(uint8_t cmd, const uint8_t *data, uint8_t n)
{
    uint8_t len = n + 2;                     // D4 + CMD + data
    uint8_t sum = 0xD4 + cmd;
    uint8_t i;

    cs_low();
    delay_ms(2);                             // gives the PN532 time to wake up
    spi_transfer(0x01);                      // lead byte: data write
    spi_transfer(0x00);                      // preamble
    spi_transfer(0x00);                      // start code
    spi_transfer(0xFF);
    spi_transfer(len);
    spi_transfer((uint8_t)(0x100 - len));    // LCS
    spi_transfer(0xD4);                      // direction: host to PN532
    spi_transfer(cmd);
    for (i = 0; i < n; i++) {
        spi_transfer(data[i]);
        sum += data[i];
    }
    spi_transfer((uint8_t)(0x100 - sum));    // DCS
    spi_transfer(0x00);                      // postamble
    cs_high();
}

/* Poll the status byte until the PN532 says ready (bit 0 = 1).
   Returns 1 if ready, 0 if it took longer than timeout_ms. */
static uint8_t wait_ready(uint32_t timeout_ms)
{
    uint32_t start = millis();

    while (1) {
        cs_low();
        cs_settle();
        spi_transfer(0x02);                  // lead byte: status read
        rfid_last_status = spi_transfer(0x00);
        cs_high();
        if (rfid_last_status & 0x01) {
            return 1;
        }
        if ((millis() - start) >= timeout_ms) {
            return 0;
        }
        delay_ms(1);
    }
}

/* Read the 6-byte ACK frame. Returns 1 if it is correct. */
static uint8_t read_ack(void)
{
    const uint8_t ack[6] = {0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00};
    uint8_t ok = 1;
    uint8_t i;

    cs_low();
    cs_settle();
    spi_transfer(0x03);                      // lead byte: data read
    for (i = 0; i < 6; i++) {
        rfid_ack_raw[i] = spi_transfer(0x00);
        if (rfid_ack_raw[i] != ack[i]) {
            ok = 0;
        }
    }
    cs_high();
    return ok;
}

/* Read a reply frame into reply[]. Returns the body length, 0 if bad. */
static uint8_t read_reply(void)
{
    uint8_t len;
    uint8_t i;

    cs_low();
    cs_settle();
    spi_transfer(0x03);                      // lead byte: data read
    spi_transfer(0x00);                      // preamble 00
    spi_transfer(0x00);                      // start code 00
    if (spi_transfer(0x00) != 0xFF) {        // start code FF
        cs_high();
        return 0;
    }
    len = spi_transfer(0x00);                // LEN
    spi_transfer(0x00);                      // LCS (not checked, to keep it simple)
    for (i = 0; i < len; i++) {
        uint8_t b = spi_transfer(0x00);      // D5, CMD+1, data...
        if (i < sizeof(reply)) {
            reply[i] = b;                    // keep what fits, but clock out the whole frame
        }
    }
    spi_transfer(0x00);                      // DCS
    spi_transfer(0x00);                      // postamble
    cs_high();

    if (len > sizeof(reply)) {
        len = sizeof(reply);
    }
    if (len < 2 || reply[0] != 0xD5) {       // D5 = direction PN532 to host
        return 0;
    }
    return len;
}

/* Full exchange: command -> ACK -> reply. Returns reply length, 0 on failure. */
static uint8_t pn532_command(uint8_t cmd, const uint8_t *data, uint8_t n, uint32_t timeout_ms)
{
    uint8_t len;

    write_command(cmd, data, n);
    if (!wait_ready(10) || !read_ack()) {
        rfid_no_ack++;
        return 0;
    }
    if (!wait_ready(timeout_ms)) {
        rfid_no_reply++;
        send_abort();                        // cancel it, so the next command is clean
        return 0;
    }
    len = read_reply();
    if (len == 0 || reply[1] != (uint8_t)(cmd + 1)) {   // must be the answer to THIS command
        rfid_bad_reply++;
        return 0;
    }
    return len;
}

/* Explain in words what the MISO line showed, after a failed start-up. */
static void print_link_diagnosis(void)
{
    uint8_t i;
    uint8_t all00 = 1;
    uint8_t allFF = 1;

    printf("RFID: last status byte = 0x%02X, last ACK bytes =", rfid_last_status);
    for (i = 0; i < 6; i++) {
        printf(" %02X", rfid_ack_raw[i]);
        if (rfid_ack_raw[i] != 0x00) all00 = 0;
        if (rfid_ack_raw[i] != 0xFF) allFF = 0;
    }
    printf("  (expected 00 00 FF 00 FF 00)\n");

    if ((rfid_last_status & 0x01) == 0) {
        printf("RFID: the PN532 never said 'ready'. Check: DIP switches = SPI (switch 1 OFF,\n");
        printf("      switch 2 ON, then unplug/replug the USB), VCC on 5V, GND shared, and the\n");
        printf("      8-pin header: SCK->PB13, MSO->PB14, MOSI->PB15, SS->PB12.\n");
    } else if (allFF) {
        printf("RFID: MISO reads all 1s: the PN532 is not driving MISO. Check the MSO->PB14 and\n");
        printf("      SS->PB12 wires, the DIP switches (SPI), and VCC on 5V.\n");
    } else if (all00) {
        printf("RFID: MISO reads all 0s: PN532 not driving MISO (wrong mode or no power).\n");
    } else {
        printf("RFID: bytes arrive but are wrong: check GND, SCK/MOSI not swapped, shorter wires.\n");
    }
}

/* Send the two set-up commands. Returns 1 if both were answered. */
static uint8_t pn532_configure(void)
{
    /* SAMConfiguration: 01 = normal mode, 14 = timeout (unused here), 01 = use IRQ pin.
       This is mandatory after every power-up or reset of the PN532. */
    const uint8_t sam[3] = {0x01, 0x14, 0x01};
    /* RFConfiguration item 05 (retries): FF, 01, then 02 = try to find a card
       only 2 times. Without this, InListPassiveTarget waits forever for a card. */
    const uint8_t retries[4] = {0x05, 0xFF, 0x01, 0x02};

    if (!pn532_command(PN532_SAM_CONFIG, sam, 3, 100)) return 0;
    if (!pn532_command(PN532_RF_CONFIG, retries, 4, 100)) return 0;
    return 1;
}

/* Wake the PN532, check it is there, and set it up. verbose = print the details. */
static uint8_t pn532_connect(uint8_t verbose)
{
    uint8_t len = 0;
    uint8_t attempt;

    /* Wake-up: hold SS low for a few ms. A PN532 that has just powered up
       usually ignores its very first command, so try up to 4 times. */
    cs_low();
    delay_ms(3);
    cs_high();
    delay_ms(5);
    for (attempt = 1; attempt <= 4; attempt++) {
        len = pn532_command(PN532_GET_FIRMWARE, 0, 0, 100);
        if (len >= 6) break;
        send_abort();
        delay_ms(20);
    }

    /* GetFirmwareVersion reply: D5 03 IC Ver Rev Support. IC = 0x32 for a PN532. */
    rfid_ok = (len >= 6 && reply[2] == 0x32) ? 1 : 0;
    if (verbose) {
        if (rfid_ok) {
            printf("RFID: PN532 found over SPI (IC 0x%02X), firmware %d.%d, after %d attempt(s)\n",
                   reply[2], reply[3], reply[4], attempt);
        } else if (len > 0) {
            printf("RFID: got a reply but IC = 0x%02X, not 0x32. Check SPI mode / LSB first\n", reply[2]);
        } else {
            printf("RFID: PN532 NOT answering over SPI after 4 attempts.\n");
            print_link_diagnosis();
        }
    }
    if (!rfid_ok) {
        return 0;
    }

    if (!pn532_configure()) {
        rfid_ok = 0;
        if (verbose) printf("RFID: SAMConfiguration / RFConfiguration FAILED\n");
        return 0;
    }
    if (verbose) printf("RFID: SAMConfiguration + RFConfiguration OK, ready for cards\n");
    return 1;
}

/* ================= Public functions ================= */

void rfid_init(void)
{
    spi_init();
    delay_ms(100);                           // let the PN532 finish powering up
    pn532_connect(1);
    last_retry_ms = millis();
}

/* ================= Low-power control =================
   OFF: the PN532 is sent its PowerDown command (0x16) with WakeUpEnable = 0x20
        ("wake up on SPI"). It switches its radio and oscillator off and draws only
        a few uA. Then the SPI2 clock is gated off.
   ON:  SPI2 clock back on. Pulling SS low wakes the PN532; pn532_connect() then
        checks it and sends SAMConfiguration + RFConfiguration again. */
void rfid_power(uint8_t on)
{
    const uint8_t wake_on_spi[1] = {0x20};

    if (on) {
        RCC->APB1ENR |= (1UL << 14);         // SPI2 clock on (registers kept their settings)
        if (pn532_connect(0)) {
            printf("RFID: PN532 awake and ready\n");
        } else {
            printf("RFID: PN532 did not wake up (it will be retried every 3 s)\n");
        }
        last_retry_ms = millis();
    } else {
        if (rfid_ok) {
            if (pn532_command(PN532_POWER_DOWN, wake_on_spi, 1, 50)) {
                printf("RFID: PN532 in power-down mode\n");
            }
        }
        while (SPI2->SR & (1UL << 7));       // BSY: wait until the last byte has left
        RCC->APB1ENR &= ~(1UL << 14);        // SPI2 clock off
    }
}

/* Look for one card. Reply to InListPassiveTarget:
   reply[0] D5, [1] 4B, [2] number of cards found, [3] card number,
   [4..5] SENS_RES, [6] SEL_RES, [7] UID length, [8...] UID bytes. */
uint8_t rfid_read_uid(uint8_t *uid)
{
    const uint8_t list[2] = {0x01, 0x00};    // at most 1 card, 106 kbps type A (MIFARE)
    uint8_t len;
    uint8_t uid_len;
    uint8_t i;

    /* PN532 missing: try to reconnect now and then, so it can be plugged in
       or repowered without resetting the STM32. */
    if (!rfid_ok) {
        if ((millis() - last_retry_ms) < RETRY_PERIOD_MS) {
            return 0;
        }
        last_retry_ms = millis();
        if (pn532_connect(0)) {
            printf("RFID: PN532 is answering again, set up again\n");
        } else {
            printf("RFID: PN532 still not answering (status 0x%02X, ACK %02X %02X %02X %02X %02X %02X)\n",
                   rfid_last_status, rfid_ack_raw[0], rfid_ack_raw[1], rfid_ack_raw[2],
                   rfid_ack_raw[3], rfid_ack_raw[4], rfid_ack_raw[5]);
            return 0;
        }
    }

    len = pn532_command(PN532_LIST_TARGET, list, 2, 300);   // 300 ms: time for 2 tries
    if (len == 0) {
        /* A few failures in a row usually means the PN532 reset because its supply
           dipped, and forgot its set-up: do it again. */
        fail_streak++;
        if (fail_streak >= FAILS_BEFORE_RESET) {
            fail_streak = 0;
            rfid_resets++;
            printf("RFID: %d failed polls in a row (PN532 reset? weak supply?), setting it up again\n",
                   FAILS_BEFORE_RESET);
            if (!pn532_connect(0)) {
                last_retry_ms = millis();    // rfid_ok is now 0: retry every RETRY_PERIOD_MS
            }
        }
        return 0;
    }
    fail_streak = 0;

    if (len < 8 || reply[2] == 0) {
        rfid_no_card++;
        return 0;                            // proper answer: no card
    }
    rfid_cards++;
    uid_len = reply[7];
    if (uid_len > 7) {
        uid_len = 7;                         // our database stores up to 7 bytes
    }
    if (8 + uid_len > len) {                 // frame shorter than it claims
        rfid_bad_reply++;
        return 0;
    }
    for (i = 0; i < uid_len; i++) {
        uid[i] = reply[8 + i];
    }
    return uid_len;
}
