/*
 * database.c
 * Stores the user table in the STM32F407's internal flash.
 *
 * Key facts about flash (the reason for every design choice below):
 *  1. Erasing sets every bit to 1, so an erased word reads 0xFFFFFFFF.
 *  2. Programming can only change bits from 1 to 0. To change a 0 back
 *     to 1 you must erase, and erasing works on a whole sector at once.
 *  3. Flash is locked after reset. It must be unlocked by writing two
 *     key values to FLASH->KEYR before it can be erased or programmed.
 *
 * Layout used (the STM32F407VG has 1 MB of flash in 12 sectors):
 *  - Sector 11 (0x080E0000, 128 KB): user table. It changes rarely
 *    (only in admin mode), so erasing the sector and rewriting the whole
 *    table each time is fine.
 *  Our program is small and sits at the start of flash (sector 0 onwards),
 *  so it never reaches this sector.
 *
 * (The entry log was removed from the project.)
 *
 * A RAM copy of the user table is used for all lookups, because reading
 * RAM is simpler and faster, and flash only needs to be touched on a change.
 */
#include "project.h"
#include "database.h"
#include <string.h>   // memcpy, memcmp, memset, strcpy, strcmp
#include <stdio.h>    // sprintf, printf

#define USER_SECTOR  11
#define USER_ADDR    0x080E0000UL   // start address of sector 11
#define DB_MAGIC     0x52464944UL   // "RFID" in ASCII: marks a valid table

/* What is stored in sector 11. Size = 4 + 10*24 = 244 bytes. */
typedef struct {
    uint32_t magic;                // equals DB_MAGIC once the table has been set up
    User     users[MAX_USERS];
} UserTable;

static UserTable table;            // RAM copy of the user table

/* ================= Low-level flash functions ================= */

/* Wait until the flash finishes its current erase or write (BSY = bit 16). */
static void flash_wait(void)
{
    while (FLASH->SR & FLASH_SR_BSY);
}

/* Unlock flash for writing: two fixed keys, in this order (from the reference manual). */
static void flash_unlock(void)
{
    if (FLASH->CR & FLASH_CR_LOCK) {      // LOCK = bit 31, set after reset
        FLASH->KEYR = 0x45670123;
        FLASH->KEYR = 0xCDEF89AB;
    }
    FLASH->SR = 0xF3;                     // clear old error flags (bits 0,1,4-7; write 1 to clear)
}

/* Lock flash again so a bug elsewhere cannot overwrite it. */
static void flash_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

/* Erase one whole sector (every byte becomes 0xFF). Takes about 1-2 s for 128 KB. */
static void flash_erase_sector(uint32_t sector)
{
    flash_wait();
    FLASH->CR &= ~(FLASH_CR_PSIZE | FLASH_CR_SNB);  // clear size and sector-number fields
    FLASH->CR |= FLASH_CR_PSIZE_1;                  // PSIZE = 10: 32-bit operations (valid at 2.7-3.6 V)
    FLASH->CR |= FLASH_CR_SER | (sector << 3);      // SER = sector erase, SNB (bits 6:3) = which sector
    FLASH->CR |= FLASH_CR_STRT;                     // start the erase
    flash_wait();
    FLASH->CR &= ~(FLASH_CR_SER | FLASH_CR_SNB);    // clear the erase settings again
}

/* Program one 32-bit word. The address must already be erased (0xFFFFFFFF). */
static void flash_write_word(uint32_t addr, uint32_t data)
{
    flash_wait();
    FLASH->CR &= ~FLASH_CR_PSIZE;
    FLASH->CR |= FLASH_CR_PSIZE_1 | FLASH_CR_PG;    // 32-bit size, PG = programming mode
    *(volatile uint32_t *)addr = data;              // a normal write now programs flash
    flash_wait();
    FLASH->CR &= ~FLASH_CR_PG;                      // leave programming mode
}

/* Program a block of bytes, one word at a time. bytes must be a multiple of 4. */
static void flash_write_block(uint32_t addr, const void *data, uint32_t bytes)
{
    const uint32_t *words = (const uint32_t *)data;
    uint32_t i;

    for (i = 0; i < bytes / 4; i++) {
        flash_write_word(addr + 4 * i, words[i]);
    }
}

/* ================= Helpers ================= */

/* Two UIDs are equal if they have the same length and the same bytes. */
static int uid_equal(const uint8_t *a, uint8_t a_len, const uint8_t *b, uint8_t b_len)
{
    return (a_len == b_len) && (memcmp(a, b, a_len) == 0);
}

/* Copy the RAM table into sector 11: erase, then rewrite all of it. */
static void save_table(void)
{
    flash_unlock();
    flash_erase_sector(USER_SECTOR);
    flash_write_block(USER_ADDR, &table, sizeof(table));
    flash_lock();
}

/* ================= Public functions ================= */

void db_init(void)
{
    int i;
    int j;
    int users = 0;

    /* Flash is memory-mapped, so it can be read like any array. */
    memcpy(&table, (const void *)USER_ADDR, sizeof(table));

    /* First time ever (or after a full chip erase) the sector is all 0xFF,
       so the magic number is missing: start an empty table and save it. */
    if (table.magic != DB_MAGIC) {
        printf("Database: no table in flash yet, creating an empty one (erase takes 1-2 s)...\n");
        memset(&table, 0, sizeof(table));
        table.magic = DB_MAGIC;
        save_table();
        printf("Database: empty table saved, %s\n",
               (*(volatile uint32_t *)USER_ADDR == DB_MAGIC) ? "read-back OK" : "READ-BACK FAILED (flash write problem)");
    }

    /* DEBUG: what was found */
    for (i = 0; i < MAX_USERS; i++) {
        if (table.users[i].used) {
            users++;
            printf("Database: slot %d = %s, UID ", i, table.users[i].name);
            for (j = 0; j < table.users[i].uid_len; j++) printf("%02X ", table.users[i].uid[j]);
            printf("\n");
        }
    }
    printf("Database: %d of %d users stored\n", users, MAX_USERS);
}

int db_find_user(const uint8_t *uid, uint8_t uid_len)
{
    int i;

    for (i = 0; i < MAX_USERS; i++) {
        if (table.users[i].used &&
            uid_equal(table.users[i].uid, table.users[i].uid_len, uid, uid_len)) {
            return i;
        }
    }
    return -1;   // not in the table
}

User *db_get_user(int index)
{
    return &table.users[index];
}

int db_add_user(const uint8_t *uid, uint8_t uid_len, const char *pin)
{
    int i;

    for (i = 0; i < MAX_USERS; i++) {
        if (!table.users[i].used) {                 // first empty slot
            table.users[i].used = 1;
            table.users[i].uid_len = uid_len;
            memcpy(table.users[i].uid, uid, uid_len);
            strcpy(table.users[i].pin, pin);
            sprintf(table.users[i].name, "USER%d", i + 1);
            save_table();
            printf("Database: user %s saved to flash\n", table.users[i].name);
            return i;
        }
    }
    return -1;   // table full
}

int db_delete_user(const uint8_t *uid, uint8_t uid_len)
{
    int i = db_find_user(uid, uid_len);

    if (i < 0) {
        return 0;                                   // nothing to delete
    }
    memset(&table.users[i], 0, sizeof(User));       // used = 0 marks the slot empty
    save_table();
    return 1;
}

int db_count_users(void)
{
    int i;
    int n = 0;

    for (i = 0; i < MAX_USERS; i++) {
        if (table.users[i].used) n++;
    }
    return n;
}
