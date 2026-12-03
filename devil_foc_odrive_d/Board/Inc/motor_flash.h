#ifndef MOTOR_FLASH_H
#define MOTOR_FLASH_H
#include "motor_config_store.h"

/* Board task must establish exclusive, stopped-output Flash maintenance before
 * invoking mutation callbacks. The backend does not mask interrupts or control
 * outputs. All offsets are relative to 0x080C0000, sectors 10 and 11 only. */
motor_config_store_backend_t motor_flash_backend(void);

/* Call once after the system clock is configured, before accepting new jobs.
 * Returns a fresh nonzero hardware RNG nonce, or zero on bounded failure. */
uint32_t motor_flash_boot_id(void);
#endif
