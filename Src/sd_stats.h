/* How the SD card behaves, for $I. Filled in by diskio.c. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t khz;       // SPI clock in use, 0: no card mounted yet
    uint32_t errors;    // failed transfers since power on, each one also lowers the clock one step until the next mount
    uint32_t wait_ms;   // longest wait for the card since it was mounted
    bool crc;           // transfers are checked
} sd_stats_t;

extern sd_stats_t sd_stats;
