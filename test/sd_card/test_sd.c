/* Host test for Src/diskio.c against a simulated SD card in SPI mode: a transfer that reports success must
   have the right data, whatever the wires do; a fast clock that gives errors must be left; a card that stops
   answering must not hang the controller. usage: test [rounds] [old: only what the previous driver can run] */
#include <stdio.h>
#include <stdlib.h>
#include "stubs.h"
#include "ff.h"
#include "diskio.h"
#ifndef OLD
#include "sd_stats.h"
#else
static struct { unsigned khz, errors, wait_ms; bool crc; } sd_stats;
#endif

#define SECTORS 64
static unsigned checks, fails;
#define CHECK(c) do { checks++; if(!(c)) { if(++fails < 15) printf("FAIL line %d: %s\n", __LINE__, #c); } } while(0)

static struct { uint32_t CYCCNT; } dwt;                          // time in cycles of 72 MHz
system_t sys; SPI_TypeDef spi1 = { 0x38 };
static uint64_t now;                                              // the same, does not wrap
static uint32_t msec (void) { return now / 72000; }
hal_t hal = { .get_elapsed_ticks = msec };
#define br (spi1.CR1 & SPI_CR1_BR)
void disk_timerproc (void);

/* ---- motion ---- */
static uint32_t last_feed, feed_gap; static bool moving;
int state_get (void) { return moving ? STATE_CYCLE : 0; }
void st_prep_buffer (void) { uint32_t g = dwt.CYCCNT - last_feed; if(g > feed_gap) feed_gap = g; last_feed = dwt.CYCCNT; }

/* ---- the card ---- */
static uint8_t disk[SECTORS][512];
static struct {
    bool cs, idle, app, crc, no_crc_support; int dead;          // dead: 1 answers FF, 2 answers 00
    uint8_t cmd[6]; int ncmd;
    uint8_t out[600]; int nout, iout;
    enum { None, Read, WriteWait, WriteData } mode; bool multi;
    uint32_t sector; uint8_t rx[514]; int nrx;
    uint32_t busy_until, ready_at; bool busy, pending_read;
    uint32_t max_busy_us, max_read_us; int acmd41;
} c;
static double noise[8];                                           // chance of a flipped bit per byte, by clock step
static unsigned flips;

static uint8_t ref_crc7 (const uint8_t *d, int n)
{
    unsigned r = 0;
    for(int i = 0; i < n * 8; i++) { r = (r << 1) | ((d[i / 8] >> (7 - i % 8)) & 1); if(r & 0x80) r ^= 0x89; }
    for(int i = 0; i < 7; i++) { r <<= 1; if(r & 0x80) r ^= 0x89; }
    return (r << 1) | 1;
}
static uint16_t ref_crc16 (const uint8_t *d, int n)
{
    unsigned r = 0;
    while(n--) { r ^= *d++ << 8; for(int i = 0; i < 8; i++) r = r & 0x8000 ? (r << 1) ^ 0x1021 : r << 1; r &= 0xFFFF; }
    return r;
}
static uint32_t us (uint32_t n) { return n * 72; }
static uint32_t rnd (uint32_t n) { return n ? (uint32_t)rand() % n : 0; }
static void put (uint8_t b) { c.out[c.nout++] = b; }
static void put_block (const uint8_t *d, int n)
{
    put(0xFE); memcpy(&c.out[c.nout], d, n); c.nout += n;
    uint16_t crc = ref_crc16(d, n); put(crc >> 8); put(crc);
}
static void start_read (void) { c.pending_read = true; c.ready_at = dwt.CYCCNT + us(rnd(c.max_read_us)); }

static void command (void)
{
    uint8_t n = c.cmd[0] & 0x3F; bool app = c.app;
    uint32_t arg = (uint32_t)c.cmd[1] << 24 | c.cmd[2] << 16 | c.cmd[3] << 8 | c.cmd[4];
    c.app = false; c.nout = c.iout = 0; c.pending_read = false;
    if(n == 12) put(rand());                                      // stuff byte
    put(0xFF);
    if((c.crc || n == 0 || n == 8) && ref_crc7(c.cmd, 5) != c.cmd[5]) {
        put(0x08 | c.idle);
        if(c.mode == Read) c.pending_read = true;                 // a rejected CMD12 doesn't stop the data
        return;
    }
    if(n != 12 && n != 13) c.mode = None;
    switch(n) {
        case 0: CHECK(72000 / (2 << (br / 8)) <= 400);             // kHz, the most allowed until the card is ready
            c.idle = true; c.crc = false; c.acmd41 = 3; put(1); break;
        case 8: put(1); put(0); put(0); put(1); put(0xAA); break;
        case 55: c.app = true; put(c.idle); break;
        case 41: if(app && !--c.acmd41) c.idle = false; put(app ? c.idle : 4); break;
        case 58: put(0); put(0xC0); put(0xFF); put(0x80); put(0); break;
        case 59: if(c.no_crc_support) put(4); else { c.crc = arg & 1; put(0); } break;
        case 23: put(app ? 0 : 4); break;
        case 12: put(0); c.mode = None; break;
        case 17: case 18: if(arg >= SECTORS) { put(0x40); break; }
            put(0); c.mode = Read; c.multi = n == 18; c.sector = arg; start_read(); break;
        case 24: case 25: if(arg >= SECTORS) { put(0x40); break; }
            put(0); c.mode = WriteWait; c.multi = n == 25; c.sector = arg; break;
        default: put(4);
    }
}

static uint8_t card (uint8_t in)
{
    uint8_t out = 0xFF;
    if(c.dead) return c.dead == 1 ? 0xFF : 0x00;
    if(!c.cs) return 0xFF;
    if(c.busy) { if((int32_t)(dwt.CYCCNT - c.busy_until) < 0) out = 0; else c.busy = false; }
    if(c.iout < c.nout) out = c.out[c.iout++];
    else if(c.pending_read && (int32_t)(dwt.CYCCNT - c.ready_at) >= 0) {
        c.nout = c.iout = 0; c.pending_read = false;
        put_block(disk[c.sector++ % SECTORS], 512);
        if(c.multi) start_read(); else c.mode = None;
    }
    if(c.mode == WriteData) {
        c.rx[c.nrx++] = in;
        if(c.nrx == 514) {
            bool ok = !c.crc || ref_crc16(c.rx, 512) == (c.rx[512] << 8 | c.rx[513]);
            c.nout = c.iout = 0; put(ok ? 0xE5 : 0xEB);
            if(ok) memcpy(disk[c.sector++ % SECTORS], c.rx, 512);
            c.busy = true; c.busy_until = dwt.CYCCNT + us(rnd(c.max_busy_us));
            c.mode = c.multi ? WriteWait : None;
        }
    } else if(c.mode == WriteWait && c.ncmd == 0 && !c.busy && in == (c.multi ? 0xFC : 0xFE)) {
        c.mode = WriteData; c.nrx = 0;
    } else if(c.mode == WriteWait && c.multi && c.ncmd == 0 && !c.busy && in == 0xFD) {
        c.mode = None; c.nout = c.iout = 0; put(0xFF); c.busy = true; c.busy_until = dwt.CYCCNT + us(rnd(c.max_busy_us));
    } else if(c.ncmd || (in & 0xC0) == 0x40) {
        c.cmd[c.ncmd++] = in;
        if(c.ncmd == 6) { c.ncmd = 0; command(); }
    }
    return out;
}

/* ---- the bus ---- */
static uint8_t flip (uint8_t b)
{
    if(noise[br / 8] > 0 && rand() < noise[br / 8] * RAND_MAX) { b ^= 1 << rnd(8); flips++; }
    return b;
}
static uint8_t xchg (uint8_t b) { return flip(card(flip(b))); }

/* SPI1 of the STM32F103: one byte waits in the data register while another is shifted out; a byte that arrives while
   the one before it has not been read is lost. Interrupts (steps, serial port) hold the driver up at any point. */
static bool tx_full, shifting, rx_full, ovr; static uint8_t tx, sh, rxd; static uint32_t sh_end, last_ms;
static unsigned isr_chance = 200, lost;                           // one in so many accesses
static uint32_t byte_time (void) { return 8 * (2 << (br >> SPI_CR1_BR_Pos)); }
static void advance (uint32_t cycles)
{
    uint32_t end = dwt.CYCCNT + cycles; now += cycles;
    while(shifting && (int32_t)(end - sh_end) >= 0) {
        dwt.CYCCNT = sh_end;
        uint8_t in = xchg(sh);
        if(rx_full) { ovr = true; lost++; } else { rxd = in; rx_full = true; }
        if((shifting = tx_full)) { sh = tx; tx_full = false; sh_end += byte_time(); }
    }
    dwt.CYCCNT = end;
    while(msec() - last_ms >= 10) { last_ms += 10; disk_timerproc(); }
}
static void access (void) { advance(6); if(isr_chance && rnd(isr_chance) == 0) advance(us(3 + rnd(13))); }
bool spi_flag (int flag) { access(); return flag == SPI_FLAG_TXE ? !tx_full : rx_full; }
void spi_dr_write (uint8_t b) { access(); if(shifting) { tx = b; tx_full = true; } else { sh = b; shifting = true; sh_end = dwt.CYCCNT + byte_time(); } }
uint8_t spi_dr_read (void) { access(); rx_full = false; return rxd; }
void spi_clear_ovr (void) { access(); rx_full = false; access(); ovr = false; }
void cs_pin (bool high)
{
    access();
    if(high && c.cs) { c.ncmd = 0; c.mode = None; c.nout = c.iout = 0; c.pending_read = false; }
    c.cs = !high;
}

/* ---- tests ---- */
static uint8_t shadow[SECTORS][512], before[SECTORS][512];
static void mount (void)
{
    double keep[8]; memcpy(keep, noise, sizeof(keep)); memset(noise, 0, sizeof(noise));
    c.dead = 0; c.busy = false; c.mode = None; c.cs = false; c.ncmd = 0;
    disk_initialize(0); CHECK(!(disk_status(0) & STA_NOINIT));
    memcpy(noise, keep, sizeof(keep));
}

static unsigned wrong, errors;                                    // success with wrong data; reported failures
static void traffic (int rounds)
{
    static uint8_t buf[8 * 512];
    while(rounds--) {
        unsigned n = 1 + rnd(8), s = rnd(SECTORS - n + 1);
        if(rand() & 1) {
            for(unsigned i = 0; i < n * 512; i++) buf[i] = rnd(4) ? rand() : 0xFE;
            memcpy(before, disk, sizeof(disk));
            if(disk_write(0, buf, s, n) == RES_OK) memcpy(shadow[s], buf, n * 512);
            else { errors++;                                      // each sector either old or new
                for(unsigned i = 0; i < n; i++)
                    if(memcmp(disk[s + i], before[s + i], 512) && memcmp(disk[s + i], &buf[i * 512], 512)) wrong++;
                memcpy(shadow[s], disk[s], n * 512);
            }
            if(memcmp(disk, shadow, sizeof(disk))) { wrong++; memcpy(shadow, disk, sizeof(disk)); }
        } else if(disk_read(0, buf, s, n) == RES_OK) { if(memcmp(buf, shadow[s], n * 512)) wrong++; }
        else errors++;
    }
}
static void fresh (double fast, double all)
{
    memset(&c, 0, sizeof(c)); c.max_busy_us = 300; c.max_read_us = 200;
    for(int i = 0; i < 8; i++) noise[i] = i <= 3 ? fast : all;      // 9 and 4.5 MHz
    for(int i = 0; i < SECTORS * 512; i++) disk[i / 512][i % 512] = shadow[i / 512][i % 512] = rand();
    wrong = errors = flips = 0; mount();
}

int main (int argc, char **argv)
{
    int rounds = argc > 1 ? atoi(argv[1]) : 20000;
    setvbuf(stdout, NULL, _IOLBF, 0); srand(1);

    fresh(0, 0); traffic(rounds);
    printf("clean: %u kHz wrong %u failed %u\n", sd_stats.khz, wrong, errors);
    CHECK(wrong == 0 && errors == 0);
#ifndef OLD
    CHECK(sd_stats.khz == 9000 && sd_stats.errors == 0 && sd_stats.crc);
#endif
    fresh(1e-4, 0);
#ifdef OLD
    noise[5] = 1e-4;                                              // the old driver only knows this clock
#endif
    traffic(rounds);
    printf("noise at the fast clocks: %u kHz wrong %u failed %u, %u bits flipped\n", sd_stats.khz, wrong, errors, flips);
    CHECK(wrong == 0 && errors == 0 && flips);
#ifndef OLD
    CHECK(sd_stats.khz < 9000 && sd_stats.errors > 0);
    mount(); CHECK(sd_stats.khz == 9000);
    for(int i = 0; i < 40; i++) { srand(i); fresh(1e-3, 1e-4); traffic(rounds / 20); CHECK(wrong == 0);
        if(i == 0) printf("noise at every clock: wrong %u failed %u of %d, %u bits flipped\n", wrong, errors, rounds / 20, flips); }

    fresh(0, 0); c.no_crc_support = true; mount(); traffic(1000);
    CHECK(sd_stats.khz == 1125 && !sd_stats.crc && wrong == 0 && errors == 0);
#endif
    fresh(0, 0); c.max_busy_us = 250000; moving = true; last_feed = dwt.CYCCNT; feed_gap = 0; traffic(300); moving = false;
    printf("slow card: %u ms longest without feeding the motion, busy %u ms\n", feed_gap / 72000, sd_stats.wait_ms);
    CHECK(feed_gap < us(20000) && wrong == 0 && errors == 0);

    for(int how = 1; how <= 2; how++) {
        static uint8_t b[1024];
        fresh(0, 0); c.dead = how;
        uint32_t t = dwt.CYCCNT; CHECK(disk_read(0, b, 0, 1) == RES_ERROR);
        t = (dwt.CYCCNT - t) / 72000; printf("dead card %d: read given up after %u ms", how, t); CHECK(t < 2000);
        t = dwt.CYCCNT; CHECK(disk_write(0, b, 0, 2) == RES_ERROR);
        t = (dwt.CYCCNT - t) / 72000; printf(", write after %u ms\n", t); CHECK(t < 1100);
        disk_initialize(0); CHECK(disk_status(0) & STA_NOINIT); mount(); traffic(50); CHECK(wrong == 0 && errors == 0);
    }
    printf("%u checks, %u failed\n", checks, fails);
    return fails != 0;
}
