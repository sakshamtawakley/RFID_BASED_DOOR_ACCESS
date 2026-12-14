/*
 * database.h
 * The user table (who may enter: card UID + PIN).
 * It is kept in the STM32's internal flash, so it survives a power cycle.
 */
#ifndef DATABASE_H
#define DATABASE_H

#include <stdint.h>

#define MAX_USERS    10   // size of the user table
#define UID_MAX_LEN  7    // MIFARE cards have 4- or 7-byte UIDs
#define PIN_LENGTH   4    // every PIN is exactly 4 digits

/* One user. Size = 1+1+7+5+10 = 24 bytes.
   Flash is written 4 bytes at a time, so every struct stored in
   flash is kept to a multiple of 4 bytes. */
typedef struct {
    uint8_t used;                  // 1 = slot holds a user, 0 = empty slot
    uint8_t uid_len;               // how many bytes of uid[] are valid
    uint8_t uid[UID_MAX_LEN];      // card UID read by the PN532
    char    pin[PIN_LENGTH + 1];   // 4 digits + '\0'
    char    name[10];              // "USER1", "USER2", ...
} User;

void  db_init(void);                                                   // call once at start-up
int   db_find_user(const uint8_t *uid, uint8_t uid_len);               // index, or -1 if not found
User *db_get_user(int index);                                          // pointer to that user
int   db_add_user(const uint8_t *uid, uint8_t uid_len, const char *pin); // index, or -1 if table full
int   db_delete_user(const uint8_t *uid, uint8_t uid_len);             // 1 = deleted, 0 = not found
int   db_count_users(void);                                            // how many slots are in use

#endif
