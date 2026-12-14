/*
 * main.c  (Group 4)
 * Start-up, millisecond timer, status LEDs, low-power control and the main
 * state machine.
 *
 * ================= LOW-POWER FLOW (from the "Low Power Modes" lecture) =================
 *
 *  STAGE 0  Waiting      Only the PIR is active. The OLED, keypad, LDR, RFID and
 *                        ultrasonic are all powered down (their own sleep modes +
 *                        peripheral clocks gated off in RCC). The STM32 itself is
 *                        in STOP mode: SLEEPDEEP = 1 in SCB->SCR, PDDS = 0 and
 *                        LPDS = 1 in PWR->CR, then WFI. All clocks (PLL, HSE, HSI)
 *                        are off, but RAM and registers are kept.
 *                        Wake-up source: the PIR output on PD1 -> EXTI1 interrupt.
 *  STAGE 1  PIR motion   STM32 wakes, restores its 168 MHz clock, and powers on
 *                        only the ultrasonic sensor. While it looks for a person,
 *                        the core uses SLEEP mode (WFI: core stopped, peripherals
 *                        running) between measurements. If nobody comes closer
 *                        than WAKE_DISTANCE_CM within ULTRA_WINDOW_MS of the last
 *                        motion, it powers the ultrasonic down and goes back to STOP.
 *  STAGE 2  Person close Everything else is powered on: OLED, keypad, LDR, RFID.
 *                        Normal card + PIN operation. When the session ends
 *                        (granted, timeout, cancel, lockout over), everything is
 *                        powered down again and it returns to STAGE 0.
 *
 *  Standby mode is not used: it loses RAM and can only be woken by the WKUP pin
 *  (PA0), RTC, reset or IWDG, not by the PIR on PD1.
 *
 * How the program is organised:
 *  - main() initialises everything, powers everything down, then loops forever.
 *  - In the idle state the loop runs the low-power stages above.
 *  - In the active states each pass reads one key, then runs the code for the
 *    current state (a switch statement).
 *
 * Board: STM32F407 Discovery (8 MHz crystal).
 */
#include "project.h"
#include "database.h"
#include "stm32f4xx_hal.h"   // only used by SystemClock_Config(), same as the UART lab
#include <stdio.h>           // sprintf, printf
#include <string.h>          // strcmp, memcmp

/* ================= printf -> Keil "Debug (printf) Viewer" =================
   printf() text is sent through the ITM (stimulus port 0) over the SWO pin,
   which the Discovery board's ST-LINK already connects (PB3). No extra wires.
   Keil setup (once):
     Options for Target > Target : tick "Use MicroLIB"
     Options for Target > Debug  : ST-Link Debugger > Settings
        Debug tab : Port = SW
        Trace tab : Core Clock = 168.000000 MHz, tick "Trace Enable",
                    ITM Stimulus Port 0 ticked
   Then: start a debug session (Ctrl+F5), View > Serial Windows >
   Debug (printf) Viewer, and Run (F5).
   Without a debugger attached the ITM is disabled and fputc() returns at once,
   so the program still runs normally on its own. */
/* MicroLIB is needed: without it printf uses "semihosting", which stops the
   program at the first printf. Keil defines __MICROLIB when the box is ticked. */
#if (defined(__CC_ARM) || defined(__ARMCC_VERSION)) && !defined(__MICROLIB)
#error "Tick Options for Target > Target > Use MicroLIB, then rebuild"
#endif

/* printf() calls fputc() for every character; send each one to ITM stimulus port 0.
   ITM->TCR bit 0 (ITMENA) and ITM->TER bit 0 are set by the debugger when the
   Debug (printf) Viewer is enabled. PORT[0] reads 1 when it can take a byte. */
int fputc(int ch, FILE *f)
{
    (void)f;
    if ((ITM->TCR & ITM_TCR_ITMENA_Msk) && (ITM->TER & 1UL)) {
        while (ITM->PORT[0].u32 == 0UL);       // wait until the stimulus port is free
        ITM->PORT[0].u8 = (uint8_t)ch;         // one character to the Debug (printf) Viewer
    }
    return ch;
}

/* ---------------- Settings ---------------- */
#define MAX_WRONG_TRIES    3       // wrong PINs before lockout
#define UNLOCK_TIME_MS     5000    // lock LED stays on for 5 s
#define LOCKOUT_TIME_MS    30000   // lockout lasts 30 s
#define INPUT_TIMEOUT_MS   15000   // give up waiting for a card or PIN after 15 s
#define MENU_TIMEOUT_MS    30000   // leave the admin menu after 30 s
#define WAKE_DISTANCE_CM   30      // stage 1 -> 2: a person closer than 30 cm on the HC-SR04
#define ULTRA_WINDOW_MS    5000    // stage 1: give up 5 s after the last PIR motion
#define CLOSE_READINGS     2       // this many close readings in a row (ignores one-off echoes)

/* 1 = keep the debug connection alive during STOP mode (DBGMCU_CR DBG_STOP/DBG_SLEEP),
       so Keil's Debug (printf) Viewer keeps working. The internal RC oscillator then
       stays on in STOP mode, so the current is higher than a true STOP.
   0 = true STOP mode (lowest current). Use this when measuring the current or running
       without the debugger; Keil may lose the connection while the chip is in STOP. */
#define LP_DEBUG_KEEP_CLOCKS  1

/* Master card: opens admin mode. UID read from the team's card on the board
   (scan a card: its UID is printed in the Debug (printf) Viewer and on the OLED). */
#define MASTER_UID_LEN 4
const uint8_t MASTER_UID[MASTER_UID_LEN] = {0x73, 0x01, 0x69, 0x14};

/* ---------------- States ---------------- */
#define ST_IDLE            0   // low-power stages 0 and 1 (everything but PIR/ultrasonic off)
#define ST_WAIT_CARD       1   // "Scan your card"
#define ST_ENTER_PIN       2   // card known, typing the PIN
#define ST_GRANTED         3   // door unlocked for 5 s
#define ST_LOCKED          4   // 3 wrong PINs, everything ignored for 30 s
#define ST_ADMIN_MENU      5   // master card scanned
#define ST_ADMIN_ADD_CARD  6   // waiting for the new card
#define ST_ADMIN_ADD_PIN   7   // typing the new card's PIN
#define ST_ADMIN_DEL_CARD  8   // waiting for the card to delete

/* ---------------- Global variables ----------------
   Kept global so each one can be watched in Keil's Watch window while debugging. */
int      state;                        // current state (one of ST_ above)
uint32_t state_start;                  // millis() when the current state began
uint8_t  card_uid[UID_MAX_LEN];        // last card read
uint8_t  card_uid_len;                 // its length (0 = no card)
int      user_index;                   // table index of the user whose card was read
char     pin_buf[PIN_LENGTH + 1];      // digits typed so far + '\0'
int      pin_len;                      // how many digits typed
int      wrong_tries;                  // wrong PINs for the current card
int      last_shown;                   // last countdown second drawn (avoids redrawing every loop)

/* ---- DEBUG: add these to Keil's Watch window ----
   boot_stage   : how far start-up got (7 = all done, main loop running)
   power_stage  : 0 = STOP mode (PIR only), 1 = ultrasonic on, 2 = everything on
   stop_count   : how many times the STM32 has entered STOP mode
   dbg_distance : latest HC-SR04 reading in cm (999 = no echo)
   Also watch rfid_ok (rfid.c), oled_ok (ui.c), ms_ticks and state. */
extern uint8_t rfid_ok;                // defined in rfid.c: 1 if the PN532 is answering
extern uint8_t oled_ok;                // defined in ui.c: 1 if the OLED is answering
extern uint8_t oled_error;             // defined in ui.c: why the OLED failed (see ui.c)
extern uint8_t oled_addr;              // defined in ui.c: 0x78 / 0x7A, 0 = not found
extern uint8_t i2c_lines;              // defined in ui.c: 3 = SDA and SCL both high (correct)
extern uint16_t ldr_level;             // defined in sensors.c: latest raw LDR reading 0-4095
extern uint16_t ldr_brightness;        // defined in sensors.c: corrected, more light = higher
extern uint32_t rfid_no_ack, rfid_no_reply, rfid_bad_reply, rfid_no_card, rfid_cards;  // rfid.c
extern uint32_t rfid_resets;           // rfid.c: times the PN532 had to be set up again
int      boot_stage = 0;
int      power_stage = 2;
uint32_t stop_count = 0;
uint16_t dbg_distance = 0;

/* State names, for the printf messages. Same order as the ST_ numbers. */
const char *state_names[] = {
    "IDLE (low power)", "WAIT_CARD", "ENTER_PIN", "GRANTED", "LOCKED",
    "ADMIN_MENU", "ADMIN_ADD_CARD", "ADMIN_ADD_PIN", "ADMIN_DEL_CARD"
};

/* ================= Millisecond timer (SysTick) ================= */

volatile uint32_t ms_ticks = 0;        // volatile: changed inside an interrupt

/* SysTick interrupt: runs once every 1 ms (set up in main). */
void SysTick_Handler(void)
{
    ms_ticks++;
}

uint32_t millis(void)
{
    return ms_ticks;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = ms_ticks;
    while ((ms_ticks - start) < ms);   // subtraction still works when ms_ticks wraps around
}

/* SysTick = 1 ms interrupt from the 168 MHz core clock, set up register by register:
   LOAD = 168000 - 1 counts, lowest priority (SHPR[11] = SysTick, 0xF0 = priority 15),
   VAL = 0 to restart the count, CTRL = CLKSOURCE (core clock) | TICKINT | ENABLE. */
static void systick_init_1ms(void)
{
    SysTick->LOAD = (168000000UL / 1000UL) - 1UL;
    SCB->SHPR[11] = 0xF0;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

/* ================= Clock (from the UART lab) =================
   Only change from the lab: PLLM = 8, because the Discovery board has an
   8 MHz crystal (the lab board had 25 MHz).
   8 MHz / 8 = 1 MHz -> x336 = 336 MHz -> /2 = 168 MHz system clock.
   APB1 = 168/4 = 42 MHz, APB2 = 168/2 = 84 MHz.
   Also called after every wake-up from STOP mode, because STOP switches the
   PLL and HSE off and the chip restarts on the 16 MHz HSI. */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};   // = {0}: no random leftover values in unused fields
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
                                  RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
}

/* ================= On-board status LEDs =================
   PD12 = green (access granted), PD14 = red (lockout),
   PD13 = orange (heartbeat: blinks while the system is awake),
   PD15 = blue (on during stage 1: ultrasonic looking for a person). */
void status_led_init(void)
{
    RCC->AHB1ENR |= (1UL << 3);                            // enable GPIOD clock
    GPIOD->MODER &= ~((3UL << (12 * 2)) | (3UL << (13 * 2)) | (3UL << (14 * 2)) | (3UL << (15 * 2)));
    GPIOD->MODER |=  ((1UL << (12 * 2)) | (1UL << (13 * 2)) | (1UL << (14 * 2)) | (1UL << (15 * 2)));
}

/* BSRR: writing bit n sets pin n high; writing bit n+16 sets it low. */
void green_led(uint8_t on)
{
    if (on) GPIOD->BSRR = (1UL << 12);
    else    GPIOD->BSRR = (1UL << (12 + 16));
}

void red_led(uint8_t on)
{
    if (on) GPIOD->BSRR = (1UL << 14);
    else    GPIOD->BSRR = (1UL << (14 + 16));
}

void orange_led(uint8_t on)
{
    if (on) GPIOD->BSRR = (1UL << 13);
    else    GPIOD->BSRR = (1UL << (13 + 16));
}

void blue_led(uint8_t on)
{
    if (on) GPIOD->BSRR = (1UL << 15);
    else    GPIOD->BSRR = (1UL << (15 + 16));
}

/* Turn on all four on-board LEDs and the three external LEDs for a moment.
   Proves the program started and that the green (PD8), yellow (PD9) and red (PD11) LEDs are wired. */
void led_self_test(void)
{
    printf("LED test: 4 board LEDs + green lock (PD8) + yellow light (PD9) + red alarm (PD11) ON for 1 s\n");
    GPIOD->BSRR = (1UL << 12) | (1UL << 13) | (1UL << 14) | (1UL << 15);
    lock_led(1);
    light_led(1);
    alarm_led(1);
    delay_ms(1000);
    GPIOD->BSRR = (1UL << (12 + 16)) | (1UL << (13 + 16)) | (1UL << (14 + 16)) | (1UL << (15 + 16));
    lock_led(0);
    light_led(0);
    alarm_led(0);
    printf("LED test: done. If an external LED did not light, check its 330R, polarity and GND\n");
}

/* Print a UID as hex bytes, e.g. "04 A1 B2 C3". */
void print_uid(const uint8_t *uid, uint8_t len)
{
    int i;

    for (i = 0; i < len; i++) {
        printf("%02X ", uid[i]);
    }
}

/* Explain the OLED result from ui.c in words. */
void print_oled_status(void)
{
    printf("OLED: SDA/SCL line levels = %d (3 = both high, correct; 2 = SDA low; 1 = SCL low; 0 = both low)\n",
           i2c_lines);
    if (oled_ok) {
        printf("OLED: OK, answered at 7-bit address 0x%02X\n", oled_addr >> 1);
        return;
    }
    printf("OLED: FAILED, oled_error = %d -> ", oled_error);
    switch (oled_error) {
        case 1:  printf("SDA or SCL held low: short to GND, SDA/SCL swapped, or VCC/GND swapped\n"); break;
        case 2:  printf("START could not be sent: bus problem, check SDA (PB7) and SCL (PB8)\n"); break;
        case 3:  printf("nobody answered at 0x3C or 0x3D: no power to the OLED, loose wire, or SDA/SCL swapped\n"); break;
        case 4:  printf("timeout while sending: loose breadboard contact, try shorter wires\n"); break;
        default: printf("unknown\n"); break;
    }
}

/* Once every 2 s while awake: one line with every sensor's reading. */
void print_sensor_report(void)
{
    static uint32_t last_report = 0;
    uint16_t dist;

    if ((millis() - last_report) < 2000) {
        return;
    }
    last_report = millis();

    dist = distance_cm();
    printf("[%7lu ms] PIR=%s  DIST=", (unsigned long)millis(), presence_detected() ? "motion" : "none");
    if (dist >= 999) printf("no echo");
    else             printf("%u cm", dist);
    printf("  LDR light=%u (%s)  RFID %s  STATE=%s\n", ldr_brightness,
           is_dark() ? "dark" : "light", rfid_ok ? "OK" : "MISSING", state_names[state]);
}

/* Write the card's UID as hex text, e.g. "04A1B2C3", so it can be copied into MASTER_UID. */
void uid_to_text(char *out)
{
    int i;

    for (i = 0; i < card_uid_len; i++) {
        sprintf(out + 2 * i, "%02X", card_uid[i]);
    }
    out[2 * card_uid_len] = '\0';
}

/* ================= Low-power control ================= */

/* Power everything down except the PIR (stage 0). */
static void power_down_all(void)
{
    rfid_power(0);                      // PN532 PowerDown command + SPI2 clock off
    oled_show("", "");                  // blank picture, so it wakes up clean
    ui_power(0);                        // OLED sleep + I2C1 clock off, keypad idle
    ldr_power(0);                       // ADC1 off + clock off
    light_led(0);                       // entrance light off while nobody is there
    ultrasonic_power(0);                // TIM2 off, TRIG low
    lock_led(0);
    alarm_led(0);
    GPIOD->BSRR = (0xFUL << (12 + 16)); // all on-board LEDs off
    power_stage = 0;
    printf("[%7lu ms] POWER: OLED, keypad, LDR, RFID and ultrasonic OFF (only the PIR is active)\n",
           (unsigned long)millis());
}

/* Power on everything for a session (stage 2). The ultrasonic is already on. */
static void power_up_all(void)
{
    ui_power(1);                        // OLED + keypad
    ldr_power(1);                       // LDR
    rfid_power(1);                      // PN532 wake + set-up
    power_stage = 2;
    printf("[%7lu ms] STAGE 2: OLED, keypad, LDR and RFID ON (RFID %s)\n",
           (unsigned long)millis(), rfid_ok ? "ready" : "NOT answering");
}

/* STAGE 0: STOP mode until the PIR sees motion.
   STOP mode = SLEEPDEEP (SCB->SCR bit 2) + PDDS = 0 (stop, not standby) +
   LPDS = 1 (low-power regulator) in PWR->CR, then WFI.
   The PIR's rising edge on PD1 -> EXTI1 interrupt wakes the core. */
static void stop_until_motion(void)
{
    if (presence_detected()) {
        return;                         // PIR already high (someone still moving): no need to sleep
    }
    printf("[%7lu ms] STAGE 0: STM32 entering STOP mode, waiting for the PIR...\n", (unsigned long)millis());
    delay_ms(2);                        // let the last printf characters leave the SWO pin

    while (!presence_detected()) {
        SysTick->CTRL &= ~SysTick_CTRL_TICKINT_Msk;   // SysTick must not wake us
        EXTI->PR = (1UL << 1);                        // clear an old PIR edge
        PWR->CR &= ~PWR_CR_PDDS;                      // deep sleep = STOP (not STANDBY)
        PWR->CR |= PWR_CR_LPDS | PWR_CR_CWUF;         // low-power regulator, clear wake-up flag
        SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;            // WFI now means deep sleep
        stop_count++;
        __DSB();
        __WFI();                                      // ---- STOP mode: zzz ----
        SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;           // later WFIs are plain SLEEP again
        SystemClock_Config();                         // STOP left us on HSI 16 MHz: back to 168 MHz
        systick_init_1ms();                           // 1 ms tick again (also re-enables its interrupt)
        /* A short glitch on the PIR wire can also wake us: if the PIR is low,
           the loop simply goes back to STOP. */
    }
    printf("[%7lu ms] WOKE UP from STOP mode: PIR MOTION DETECTED\n", (unsigned long)millis());
}

/* STAGE 1: only the ultrasonic is powered. Returns 1 if a person comes closer
   than WAKE_DISTANCE_CM, 0 if nobody does within ULTRA_WINDOW_MS of the last motion.
   Between measurements the core uses SLEEP mode (WFI with SLEEPDEEP = 0):
   the core stops, peripherals keep running, the next SysTick wakes it. */
static int ultrasonic_stage(void)
{
    uint32_t last_motion = millis();
    uint32_t last_read = millis() - 100;
    uint16_t d;
    int close = 0;

    ultrasonic_power(1);
    power_stage = 1;
    blue_led(1);
    printf("[%7lu ms] STAGE 1: ultrasonic ON, looking for a person closer than %d cm\n",
           (unsigned long)millis(), WAKE_DISTANCE_CM);

    while ((millis() - last_motion) < ULTRA_WINDOW_MS) {
        if (presence_detected()) {
            last_motion = millis();     // still motion: keep looking
        }
        if ((millis() - last_read) >= 70) {     // one new measurement every 70 ms
            last_read = millis();
            d = distance_cm();
            dbg_distance = d;
            if (d >= 2 && d < WAKE_DISTANCE_CM) close++;
            else                                close = 0;
            if (close >= CLOSE_READINGS) {
                printf("[%7lu ms] PERSON DETECTED at %u cm -> waking everything\n",
                       (unsigned long)millis(), d);
                blue_led(0);
                return 1;
            }
        }
        __WFI();                        // SLEEP mode until the next interrupt (SysTick, 1 ms)
    }
    printf("[%7lu ms] nobody came closer than %d cm -> ultrasonic OFF\n",
           (unsigned long)millis(), WAKE_DISTANCE_CM);
    ultrasonic_power(0);
    blue_led(0);
    return 0;
}

/* ================= State machine helpers ================= */

/* Change state and remember when it happened (for timeouts). */
void go_to(int new_state)
{
    if (new_state != state) {
        printf("[%7lu ms] STATE %s -> %s\n", (unsigned long)millis(),
               state_names[state], state_names[new_state]);
    }
    state = new_state;
    state_start = millis();
}

/* 1 if the current state has lasted at least ms milliseconds. */
int timed_out(uint32_t ms)
{
    return (millis() - state_start) >= ms;
}

/* End of a session: everything off, back to the low-power idle state. */
void go_idle(void)
{
    green_led(0);
    red_led(0);
    power_down_all();
    go_to(ST_IDLE);
}

/* 1 if the card just read is the master card. */
int is_master(void)
{
    return (card_uid_len == MASTER_UID_LEN) &&
           (memcmp(card_uid, MASTER_UID, MASTER_UID_LEN) == 0);
}

/* Show a PIN screen: title on line 1, one '*' per digit typed on line 2. */
void show_pin(const char *title)
{
    char stars[PIN_LENGTH + 1];
    int i;

    for (i = 0; i < pin_len; i++) {
        stars[i] = '*';
    }
    stars[pin_len] = '\0';
    oled_show(title, stars);
}

/* Clear the PIN buffer and show an empty PIN screen. */
void start_pin(const char *title)
{
    pin_len = 0;
    pin_buf[0] = '\0';
    show_pin(title);
}

/* Handle one key on a PIN screen.
   Keys: 0-9 = digit, A = Enter, B = Backspace, C = Clear, D = Cancel.
   Returns 0 = still typing, 1 = PIN submitted, 2 = cancelled. */
int pin_entry(char key, const char *title)
{
    if (key == 0) {
        return 0;                                   // no key this time
    }
    if (key >= '0' && key <= '9' && pin_len < PIN_LENGTH) {
        pin_buf[pin_len] = key;                     // add the digit
        pin_len++;
        pin_buf[pin_len] = '\0';
    } else if (key == 'B' && pin_len > 0) {
        pin_len--;                                  // remove the last digit
        pin_buf[pin_len] = '\0';
    } else if (key == 'C') {
        pin_len = 0;                                // remove all digits
        pin_buf[0] = '\0';
    } else if (key == 'A' && pin_len == PIN_LENGTH) {
        return 1;                                   // Enter only accepted with 4 digits
    } else if (key == 'D') {
        return 2;
    }
    show_pin(title);
    return 0;
}

void show_admin_menu(void)
{
    oled_show("1:Add  2:Delete", "D:Exit");
}

/* ================= main ================= */

int main(void)
{
    char key;
    int r;
    int idx;
    int secs_left;
    char line[24];
    char uid_text[2 * UID_MAX_LEN + 1];

    boot_stage = 1;
    SystemClock_Config();
    boot_stage = 2;
    systick_init_1ms();                 // interrupt every 168000 clock cycles = 1 ms

    printf("\n\n===== RFID access control (low-power version): debug output =====\n");
    printf("Clock: SystemClock_Config done (168 MHz expected)\n");
    delay_ms(10);                       // if the program stops here, SysTick is not running
    printf("SysTick: running, ms_ticks = %lu after a 10 ms wait\n", (unsigned long)ms_ticks);

    if (LP_DEBUG_KEEP_CLOCKS) {
        DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP | DBGMCU_CR_DBG_STOP;   // debugger survives SLEEP/STOP
        printf("Low power: debug kept alive in STOP mode (LP_DEBUG_KEEP_CLOCKS = 1)\n");
    } else {
        DBGMCU->CR &= ~(DBGMCU_CR_DBG_SLEEP | DBGMCU_CR_DBG_STOP); // true lowest-power STOP
        printf("Low power: true STOP mode (LP_DEBUG_KEEP_CLOCKS = 0)\n");
    }

    status_led_init();
    boot_stage = 3;
    printf("Sensors: init...\n");
    sensors_init();                     // Group 1 (PIR on PD1 also gets its EXTI1 wake-up interrupt here)
    printf("Sensors: init done (PIR PD1, TRIG PD2, ECHO PA1, LDR PC1, LEDs PD8/PD9/PD11)\n");
    led_self_test();                    // all LEDs on for 1 s = program is running
    boot_stage = 4;
    printf("OLED + keypad: init...\n");
    ui_init();                          // Group 3
    print_oled_status();
    boot_stage = 5;
    printf("RFID: init...\n");
    rfid_init();                        // Group 2, SPI2 (prints its own result)
    boot_stage = 6;
    printf("Database: loading from flash...\n");
    db_init();                          // load the user table from flash (prints its own result)
    boot_stage = 7;
    printf("Master card UID set in code: ");
    print_uid(MASTER_UID, MASTER_UID_LEN);
    printf("\n");

    /* Start-up report on the OLED for 2 s, then everything goes to sleep */
    oled_show("System ready", rfid_ok ? "RFID: OK" : "RFID: NOT FOUND");
    if (!rfid_ok) red_led(1);           // red LED stays on 2 s if the PN532 did not answer
    if (!oled_ok) blue_led(1);          // blue LED stays on 2 s if the OLED did not answer
    delay_ms(2000);
    red_led(0);
    blue_led(0);
    printf("Start-up complete. Walk up to the PIR to wake the system.\n\n");

    go_idle();                          // power everything down, state = IDLE

    while (1) {

        /* ---------- low-power idle: stage 0 (STOP) and stage 1 (ultrasonic) ---------- */
        if (state == ST_IDLE) {
            stop_until_motion();                    // STAGE 0: sleeps until the PIR fires
            if (!ultrasonic_stage()) {              // STAGE 1: is someone really coming close?
                continue;                           // no: back to STOP mode
            }
            power_up_all();                         // STAGE 2: everything on
            oled_show("Scan your card", "");
            go_to(ST_WAIT_CARD);
            continue;
        }

        /* ---------- awake (stage 2) ---------- */
        orange_led((millis() / 500) % 2);   // heartbeat: orange blinks while awake
        light_led(is_dark());           // entrance light follows the LDR while awake
        key = keypad_get_key();         // read at most one key per pass (0 = none)
        if (key != 0) {
            printf("[%7lu ms] KEY pressed: '%c'\n", (unsigned long)millis(), key);
        }
        print_sensor_report();          // one line of sensor readings every 2 s

        switch (state) {

        case ST_WAIT_CARD:
            card_uid_len = rfid_read_uid(card_uid);
            if (card_uid_len > 0) {
                printf("[%7lu ms] CARD read: UID = ", (unsigned long)millis());
                print_uid(card_uid, card_uid_len);
                printf("(%d bytes)\n", card_uid_len);
                if (is_master()) {
                    printf("            -> MASTER card, opening admin menu\n");
                    show_admin_menu();
                    go_to(ST_ADMIN_MENU);
                } else {
                    user_index = db_find_user(card_uid, card_uid_len);
                    if (user_index < 0) {
                        printf("            -> UNKNOWN card (not in the user table)\n");
                        uid_to_text(uid_text);          // show the UID so it can be written down
                        sprintf(line, "UID %s", uid_text);
                        oled_show("Unknown card", line);
                        delay_ms(4000);
                        oled_show("Scan your card", "");
                        go_to(ST_WAIT_CARD);            // restart the 15 s timeout
                    } else {
                        printf("            -> known card: %s (slot %d)\n",
                               db_get_user(user_index)->name, user_index);
                        wrong_tries = 0;
                        start_pin("Enter PIN");
                        go_to(ST_ENTER_PIN);
                    }
                }
            } else if (timed_out(INPUT_TIMEOUT_MS)) {
                go_idle();                              // nobody scanned a card
            }
            break;

        case ST_ENTER_PIN:
            if (key != 0) {
                state_start = millis();                 // each key press restarts the timeout
            }
            r = pin_entry(key, "Enter PIN");
            if (r == 1) {                               // A pressed with 4 digits
                if (strcmp(pin_buf, db_get_user(user_index)->pin) == 0) {
                    printf("[%7lu ms] PIN correct -> ACCESS GRANTED for %s\n",
                           (unsigned long)millis(), db_get_user(user_index)->name);
                    lock_led(1);
                    green_led(1);
                    oled_show("ACCESS GRANTED", db_get_user(user_index)->name);
                    go_to(ST_GRANTED);
                } else {
                    wrong_tries++;
                    printf("[%7lu ms] PIN wrong (try %d of %d)\n",
                           (unsigned long)millis(), wrong_tries, MAX_WRONG_TRIES);
                    if (wrong_tries >= MAX_WRONG_TRIES) {
                        printf("[%7lu ms] 3 wrong PINs -> LOCKED for 30 s\n", (unsigned long)millis());
                        last_shown = -1;                // force the first countdown draw
                        go_to(ST_LOCKED);
                    } else {
                        oled_show("Wrong PIN", "Try again");
                        delay_ms(1500);
                        start_pin("Enter PIN");
                        state_start = millis();
                    }
                }
            } else if (r == 2 || timed_out(INPUT_TIMEOUT_MS)) {
                go_idle();                              // D pressed, or no key for 15 s
            }
            break;

        case ST_GRANTED:
            if (timed_out(UNLOCK_TIME_MS)) {
                go_idle();                              // relock after 5 s, back to low power
            }
            break;

        case ST_LOCKED:
            /* Keys and cards are not checked here, so all input is ignored. */
            if (timed_out(LOCKOUT_TIME_MS)) {
                go_idle();
                break;
            }
            secs_left = (LOCKOUT_TIME_MS - (millis() - state_start)) / 1000 + 1;
            if (secs_left != last_shown) {              // redraw only when the number changes
                sprintf(line, "Wait %d s", secs_left);
                oled_show("DENIED - LOCKED", line);
                last_shown = secs_left;
            }
            red_led((millis() / 250) % 2);              // on-board red LED flashes: 250 ms on, 250 ms off
            alarm_led((millis() / 250) % 2);            // external red LED (PD11) flashes with it
            break;

        case ST_ADMIN_MENU:
            if (key == '1') {
                oled_show("Scan new card", "D:Cancel");
                go_to(ST_ADMIN_ADD_CARD);
            } else if (key == '2') {
                oled_show("Scan card to", "delete  D:Cancel");
                go_to(ST_ADMIN_DEL_CARD);
            } else if (key == 'D' || timed_out(MENU_TIMEOUT_MS)) {
                go_idle();
            }
            break;

        case ST_ADMIN_ADD_CARD:
            if (key == 'D') {
                show_admin_menu();
                go_to(ST_ADMIN_MENU);
                break;
            }
            card_uid_len = rfid_read_uid(card_uid);
            if (card_uid_len > 0) {
                printf("[%7lu ms] ADMIN add: card UID = ", (unsigned long)millis());
                print_uid(card_uid, card_uid_len);
                printf("\n");
                if (is_master() || db_find_user(card_uid, card_uid_len) >= 0) {
                    printf("            -> already added (or is the master card)\n");
                    oled_show("Already added", "");
                    delay_ms(1500);
                    show_admin_menu();
                    go_to(ST_ADMIN_MENU);
                } else {
                    start_pin("New PIN");               // card_uid keeps the new card
                    go_to(ST_ADMIN_ADD_PIN);
                }
            } else if (timed_out(MENU_TIMEOUT_MS)) {
                show_admin_menu();
                go_to(ST_ADMIN_MENU);
            }
            break;

        case ST_ADMIN_ADD_PIN:
            if (key != 0) {
                state_start = millis();
            }
            r = pin_entry(key, "New PIN");
            if (r == 1) {
                oled_show("Saving...", "");             // erasing the sector takes 1-2 s
                idx = db_add_user(card_uid, card_uid_len, pin_buf);
                if (idx >= 0) printf("[%7lu ms] ADMIN add: saved as %s (slot %d)\n",
                                     (unsigned long)millis(), db_get_user(idx)->name, idx);
                else          printf("[%7lu ms] ADMIN add: table full\n", (unsigned long)millis());
                if (idx >= 0) oled_show("Saved as", db_get_user(idx)->name);
                else          oled_show("Table full", "");
                delay_ms(1500);
                show_admin_menu();
                go_to(ST_ADMIN_MENU);
            } else if (r == 2 || timed_out(MENU_TIMEOUT_MS)) {
                show_admin_menu();
                go_to(ST_ADMIN_MENU);
            }
            break;

        case ST_ADMIN_DEL_CARD:
            if (key == 'D') {
                show_admin_menu();
                go_to(ST_ADMIN_MENU);
                break;
            }
            card_uid_len = rfid_read_uid(card_uid);
            if (card_uid_len > 0) {
                oled_show("Deleting...", "");
                printf("[%7lu ms] ADMIN delete: card UID = ", (unsigned long)millis());
                print_uid(card_uid, card_uid_len);
                if (db_delete_user(card_uid, card_uid_len)) { printf("-> deleted\n");   oled_show("Deleted", ""); }
                else                                        { printf("-> not found\n"); oled_show("Not found", ""); }
                delay_ms(1500);
                show_admin_menu();
                go_to(ST_ADMIN_MENU);
            } else if (timed_out(MENU_TIMEOUT_MS)) {
                show_admin_menu();
                go_to(ST_ADMIN_MENU);
            }
            break;
        }
    }
}
