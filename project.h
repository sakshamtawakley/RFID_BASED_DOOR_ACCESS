/*
 * project.h
 * The "contract" between the four groups.
 * Every group's .c file includes this, so everyone agrees on
 * function names, argument types and return types.
 *
 * Types: uint8_t is used for yes/no values (0 = no, 1 = yes)
 * instead of bool, because Keil's ARM Compiler 5 defaults to C90,
 * which has no built-in bool type.
 */
#ifndef PROJECT_H
#define PROJECT_H

#include "stm32f4xx.h"    // register definitions: RCC, GPIOD, FLASH, ...
#include <stdint.h>       // uint8_t, uint16_t, uint32_t

/* ---------- Group 1: sensing and actuation (sensors.c) ---------- */
void     sensors_init(void);
uint8_t  presence_detected(void);   // 1 if the PIR sees someone
uint16_t distance_cm(void);         // latest HC-SR04 distance in cm
uint8_t  is_dark(void);             // 1 if the LDR says it is dark
void     lock_led(uint8_t on);      // green "door unlocked" LED
void     light_led(uint8_t on);     // yellow entrance light LED
void     alarm_led(uint8_t on);     // red alarm LED on PD11 (lockout)
void     ultrasonic_power(uint8_t on);  // low power: TIM2 clock on/off, TRIG held low when off
void     ldr_power(uint8_t on);         // low power: ADC1 on/off

/* ---------- Group 2: RFID (rfid.c), PN532 over SPI2 ---------- */
void     rfid_init(void);
uint8_t  rfid_read_uid(uint8_t *uid);  // fills uid[], returns its length, 0 = no card
void     rfid_power(uint8_t on);       // low power: PN532 PowerDown/wake + SPI2 clock gating

/* ---------- Group 3: user interface (ui.c) ---------- */
void     ui_init(void);
char     keypad_get_key(void);         // '0'-'9' or 'A'-'F', 0 = no new key
void     oled_show(const char *line1, const char *line2);
void     ui_power(uint8_t on);         // low power: OLED sleep/wake + I2C1 clock gating

/* ---------- Group 4: timing (main.c) ---------- */
uint32_t millis(void);                 // milliseconds since power-on
void     delay_ms(uint32_t ms);        // busy wait

#endif
