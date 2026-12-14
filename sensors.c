/*
 * sensors.c  (Group 1: sensing and actuation)
 * PIR, HC-SR04 ultrasonic sensor, LDR, and the two external LEDs.
 *
 * Pins (STM32F407 Discovery):
 *   PD1  PIR output            input
 *   PD2  HC-SR04 TRIG          output
 *   PA1  HC-SR04 ECHO          TIM2 channel 2 input capture (AF1), via level converter
 *   PC1  LDR divider midpoint  ADC1 channel 11
 *   PD8  lock LED (green)      output
 *   PD9  light LED (yellow)    output
 *   PD11 alarm LED (red)       output, blinks during the 30 s lockout
 *
 * Clocks: APB1 = 42 MHz, so TIM2 runs at 84 MHz. APB2 = 84 MHz (ADC1).
 *
 * PIR (HC-SR501) checklist, if pir_edges never goes up:
 *  - It needs a real 5 V (4.5-20 V). Power it from the board's 5V pin.
 *  - Pin order under the white dome is usually VCC - OUT - GND (check the silkscreen).
 *  - After power-up it needs 30-60 s to settle; its output is meaningless until then.
 *  - Jumper on H (repeat trigger). Time pot fully anticlockwise (shortest, ~3 s),
 *    sensitivity pot in the middle. After each pulse it ignores motion for ~3 s.
 *  - Its output is 3.3 V and connects straight to PD1 (no level converter).
 */
#include "project.h"

/* LDR_INVERT: 0 if the LDR is on the 3V side of PC1 (more light = higher reading),
               1 if the LDR and the 10k are the other way round (more light = lower reading).
   On this board the yellow LED came on in light with 0, so the LDR is on the GND
   side: 1. (Swapping the LDR and the 10k on the breadboard and setting 0 also works.)
   After inverting, "brightness" = 4095 - raw: more light = higher number.
   Room light measured on the board: raw ~3550-3600 -> brightness ~500. A covered LDR
   reads much less, a phone torch much more. */
#define LDR_INVERT       1
#define DARK_ON_LEVEL    250    // brightness below this = dark -> yellow LED on
#define DARK_OFF_LEVEL   350    // brightness above this = light again -> yellow LED off
#define ECHO_TIMEOUT_US  30000  // no echo within 30 ms = nothing in range
#define NO_ECHO_CM       999    // value returned when nothing is in range

/* How PD8 (lock) and PD9 (light) switch their load:
   0 = push-pull, HIGH = ON.  Use for the two LEDs, or for a relay board driven
       through an NPN transistor per channel (see the bring-up guide).
   1 = open-drain, LOW = ON.  Use for a relay board whose IN pins are
       "low-level trigger" AND whose logic VCC is 5 V (JD-VCC jumper removed,
       JD-VCC = 12 V, VCC = 5 V). PD8/PD9 are 5 V tolerant, so the module's own
       pull-up to 5 V is safe. NEVER connect IN pins that are pulled up to 12 V. */
#define OUTPUT_ACTIVE_LOW  0

static uint16_t last_distance = NO_ECHO_CM;  // most recent measurement
static uint32_t last_measure_ms = 0;          // when it was taken
static uint8_t  dark = 0;                     // current light/dark decision
static uint8_t  ultra_on = 1;                 // 1 while the ultrasonic stage is powered (TIM2 running)
static uint8_t  ldr_on = 1;                   // 1 while the LDR/ADC is powered
uint16_t ldr_level = 0;                       // latest raw LDR reading (printed in main.c for calibration)
uint16_t ldr_brightness = 0;                  // the same, corrected so that more light = higher number

/* PIR edge counter (EXTI1), debug only. It also counts short electrical
   glitches on the PD1 wire, so it runs higher than the real number of detections. */
volatile uint32_t pir_edges = 0;              // rising edges seen on PD1 since start-up

/* Switch an output pin (8 or 9 on port D) on or off, following OUTPUT_ACTIVE_LOW. */
static void output_set(uint32_t pin, uint8_t on)
{
    if ((on ? 1 : 0) != OUTPUT_ACTIVE_LOW) GPIOD->BSRR = (1UL << pin);          // drive / release high
    else                         GPIOD->BSRR = (1UL << (pin + 16));   // drive low
}

/* PD1 rising edge: the PIR just saw motion. */
void EXTI1_IRQHandler(void)
{
    EXTI->PR = (1UL << 1);                   // clear the pending flag (write 1)
    pir_edges++;
}

void sensors_init(void)
{
    /* Port clocks: A (bit 0), C (bit 2), D (bit 3) */
    RCC->AHB1ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3);

    /* PD8 and PD9: set the output type and the OFF level BEFORE making them
       outputs, so a relay never clicks on for a moment at start-up. */
    if (OUTPUT_ACTIVE_LOW) GPIOD->OTYPER |=  ((1UL << 8) | (1UL << 9));   // open-drain
    else                   GPIOD->OTYPER &= ~((1UL << 8) | (1UL << 9));   // push-pull
    output_set(8, 0);
    output_set(9, 0);
    GPIOD->BSRR = (1UL << (2 + 16));         // TRIG low

    /* PD11 = external red alarm LED (push-pull, high = on), off to start */
    GPIOD->OTYPER &= ~(1UL << 11);
    GPIOD->BSRR = (1UL << (11 + 16));

    /* PD2 (TRIG), PD8, PD9, PD11 = outputs (MODER 01). PD1 (PIR) stays input (00). */
    GPIOD->MODER &= ~((3UL << (1 * 2)) | (3UL << (2 * 2)) | (3UL << (8 * 2)) | (3UL << (9 * 2)) |
                      (3UL << (11 * 2)));
    GPIOD->MODER |=  ((1UL << (2 * 2)) | (1UL << (8 * 2)) | (1UL << (9 * 2)) | (1UL << (11 * 2)));

    /* PD1 (PIR) pull-down (PUPDR = 10): if the PIR wire is loose, the pin reads 0
       instead of floating and giving random 1s. */
    GPIOD->PUPDR &= ~(3UL << (1 * 2));
    GPIOD->PUPDR |=  (2UL << (1 * 2));

    /* PD1 -> EXTI1, rising edge interrupt (as in the wiring guide). */
    RCC->APB2ENR |= (1UL << 14);                                       // SYSCFG clock
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~(0xFUL << 4)) | (3UL << 4);  // EXTI1 source = port D
    EXTI->RTSR |=  (1UL << 1);                                         // rising edge
    EXTI->FTSR &= ~(1UL << 1);
    EXTI->PR    =  (1UL << 1);                                         // clear anything old
    EXTI->IMR  |=  (1UL << 1);                                         // unmask
    NVIC->ISER[0] = (1UL << EXTI1_IRQn);                               // enable IRQ 7 (EXTI1) in the NVIC

    /* ---- TIM2 input capture on PA1 for the echo pulse ---- */
    GPIOA->MODER &= ~(3UL << (1 * 2));
    GPIOA->MODER |=  (2UL << (1 * 2));       // PA1 = alternate function (10)
    GPIOA->AFR[0] &= ~(0xFUL << (1 * 4));
    GPIOA->AFR[0] |=  (1UL << (1 * 4));      // AF1 = TIM2_CH2

    RCC->APB1ENR |= (1UL << 0);              // TIM2 clock
    TIM2->PSC = 83;                          // 84 MHz / (83+1) = 1 MHz -> 1 count = 1 us
    TIM2->ARR = 0xFFFFFFFF;                  // TIM2 is 32-bit: count all the way up
    TIM2->CCMR1 &= ~(3UL << 8);
    TIM2->CCMR1 |=  (1UL << 8);              // CC2S = 01: channel 2 is an input from pin TI2
    TIM2->CCER  |= (1UL << 4) | (1UL << 5) | (1UL << 7);  // CC2E on, CC2P + CC2NP = capture both edges
    TIM2->EGR = 1;                           // UG: load PSC now
    TIM2->CR1 |= 1;                          // CEN: start counting

    /* ---- ADC1 channel 11 on PC1 for the LDR ---- */
    GPIOC->MODER |= (3UL << (1 * 2));        // PC1 = analog (11)
    RCC->APB2ENR |= (1UL << 8);              // ADC1 clock
    ADC->CCR &= ~(3UL << 16);
    ADC->CCR |=  (1UL << 16);                // ADCPRE = 01: 84 MHz / 4 = 21 MHz (ADC max is 36 MHz)
    ADC1->SMPR1 &= ~(7UL << 3);
    ADC1->SMPR1 |=  (4UL << 3);              // channel 11 sample time = 84 cycles (100)
    ADC1->SQR3 = 11;                         // first (only) conversion = channel 11
    ADC1->CR2 |= 1;                          // ADON: switch the ADC on
}

/* PIR: 1 while the output pin is high. A real HC-SR501 detection keeps the pin
   high for at least ~2.5 s, so reading the pin in the main loop never misses it.
   The EXTI edge latch is NOT used here: measured on the board, the PD1 wire picks
   up short electrical glitches (126 interrupt edges vs 5 real detections), and
   each glitch would have counted as "presence". pir_edges is kept only as a
   debug counter. */
uint8_t presence_detected(void)
{
    return (GPIOD->IDR & (1UL << 1)) ? 1 : 0;
}

/* HC-SR04: send a 10 us pulse on TRIG, then time the echo pulse on PA1.
   The sensor needs about 60 ms between measurements, so if asked sooner
   the previous result is returned. */
uint16_t distance_cm(void)
{
    uint32_t t0;
    uint32_t rise;
    uint32_t fall;

    if (!ultra_on) {
        return NO_ECHO_CM;                   // ultrasonic powered down: TIM2 is not counting
    }
    if ((millis() - last_measure_ms) < 60) {
        return last_distance;
    }
    last_measure_ms = millis();

    (void)TIM2->CCR2;                        // reading CCR2 clears any old capture flag
    TIM2->SR &= ~((1UL << 2) | (1UL << 10)); // clear CC2IF and CC2OF (overcapture)

    /* 10 us trigger pulse, timed with the 1 us timer itself */
    GPIOD->BSRR = (1UL << 2);
    t0 = TIM2->CNT;
    while ((TIM2->CNT - t0) < 10);
    GPIOD->BSRR = (1UL << (2 + 16));

    /* First capture = rising edge of ECHO */
    t0 = TIM2->CNT;
    while (!(TIM2->SR & (1UL << 2))) {       // wait for CC2IF
        if ((TIM2->CNT - t0) > ECHO_TIMEOUT_US) {
            last_distance = NO_ECHO_CM;
            return last_distance;
        }
    }
    rise = TIM2->CCR2;                       // reading also clears CC2IF

    /* Second capture = falling edge of ECHO */
    while (!(TIM2->SR & (1UL << 2))) {
        if ((TIM2->CNT - t0) > ECHO_TIMEOUT_US) {
            last_distance = NO_ECHO_CM;
            return last_distance;
        }
    }
    fall = TIM2->CCR2;

    /* Sound travels about 0.0343 cm/us there and back, so cm = us / 58 */
    last_distance = (uint16_t)((fall - rise) / 58);
    return last_distance;
}

/* One ADC conversion: 0 (0 V) to 4095 (3 V). */
static uint16_t read_ldr(void)
{
    ADC1->CR2 |= (1UL << 30);                // SWSTART: start a conversion
    while (!(ADC1->SR & (1UL << 1)));        // wait for EOC (end of conversion)
    return (uint16_t)ADC1->DR;               // reading DR also clears EOC
}

/* Two thresholds (hysteresis) so the light does not flicker
   when the reading sits right at one value. */
uint8_t is_dark(void)
{
    uint16_t level;

    if (!ldr_on) {
        return 0;                            // LDR/ADC powered down: report "light" (LED off)
    }
    level = read_ldr();

    ldr_level = level;
    if (LDR_INVERT) {
        level = 4095 - level;                // make "more light = higher number"
    }
    ldr_brightness = level;

    if (!dark && level < DARK_ON_LEVEL) {
        dark = 1;
    } else if (dark && level > DARK_OFF_LEVEL) {
        dark = 0;
    }
    return dark;
}

/* ================= Low-power control =================
   "Gating the clocks to the APBx and AHBx peripherals when they are unused"
   (low-power lecture): a peripheral whose clock is switched off in RCC uses no
   dynamic power. Its registers keep their settings, so switching the clock back
   on is enough to use it again. */

/* Ultrasonic stage: TIM2 (echo timing) on or off. TRIG is held low when off,
   so the HC-SR04 is never triggered and stays in its idle state. */
void ultrasonic_power(uint8_t on)
{
    if (on) {
        RCC->APB1ENR |= (1UL << 0);          // TIM2 clock on
        TIM2->CR1 |= 1;                      // CEN: count again
        last_distance = NO_ECHO_CM;          // forget any old reading
        last_measure_ms = millis() - 100;    // so the next call measures straight away
        ultra_on = 1;
    } else {
        ultra_on = 0;
        GPIOD->BSRR = (1UL << (2 + 16));     // TRIG low
        TIM2->CR1 &= ~1UL;                   // stop the counter
        RCC->APB1ENR &= ~(1UL << 0);         // TIM2 clock off
    }
}

/* LDR stage: ADC1 on or off (ADON + its APB2 clock). */
void ldr_power(uint8_t on)
{
    volatile uint32_t w;

    if (on) {
        RCC->APB2ENR |= (1UL << 8);          // ADC1 clock on
        ADC1->CR2 |= 1;                      // ADON
        for (w = 0; w < 1000; w++);          // ADC needs a few us to stabilise after ADON
        ldr_on = 1;
    } else {
        ldr_on = 0;
        ADC1->CR2 &= ~1UL;                   // ADON off: the ADC draws almost nothing
        RCC->APB2ENR &= ~(1UL << 8);         // ADC1 clock off
        dark = 0;
    }
}

/* Lock output (green LED or relay channel 1). */
void lock_led(uint8_t on)
{
    output_set(8, on);
}

/* Entrance light output (yellow LED or relay channel 2). */
void light_led(uint8_t on)
{
    output_set(9, on);
}

/* External red alarm LED on PD11 (blinks during the 30 s lockout). */
void alarm_led(uint8_t on)
{
    if (on) GPIOD->BSRR = (1UL << 11);
    else    GPIOD->BSRR = (1UL << (11 + 16));
}
