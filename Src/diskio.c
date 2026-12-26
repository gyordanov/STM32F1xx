/*-----------------------------------------------------------------------*/
/* MMC/SDC (in SPI mode) control module  (C)ChaN, 2007                   */
/*-----------------------------------------------------------------------*/
/* Only rcvr_spi(), xmit_spi(), disk_timerproc() and some macros         */
/* are platform dependent.                                               */
/*-----------------------------------------------------------------------*/

/*
 * This file was modified from a sample available from the FatFs
 * web site. It was modified to work with a STM32F103 (Bluepill) board.
 * For FatFs R0.13c
 */


#include "driver.h"

#if SDCARD_ENABLE

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "main.h"
#include "ff.h"
#include "diskio.h"
#include "sd_stats.h"
#include "grbl/stepper.h"
#include "grbl/state_machine.h"

#ifndef D1S_SD_READ_VERIFY
#define D1S_SD_READ_VERIFY 0
#endif

#ifndef D1S_DISKIO_DIAG_ENABLE
#define D1S_DISKIO_DIAG_ENABLE 0
#endif

#ifndef D1S_SD_READ_VERIFY_DETAIL
#define D1S_SD_READ_VERIFY_DETAIL 0
#endif

/* Definitions for MMC/SDC command */
#define CMD0    (0x40+0)    /* GO_IDLE_STATE */
#define CMD1    (0x40+1)    /* SEND_OP_COND */
#define CMD8    (0x40+8)    /* SEND_IF_COND */
#define CMD9    (0x40+9)    /* SEND_CSD */
#define CMD10    (0x40+10)    /* SEND_CID */
#define CMD12    (0x40+12)    /* STOP_TRANSMISSION */
#define CMD16    (0x40+16)    /* SET_BLOCKLEN */
#define CMD17    (0x40+17)    /* READ_SINGLE_BLOCK */
#define CMD18    (0x40+18)    /* READ_MULTIPLE_BLOCK */
#define CMD23    (0x40+23)    /* SET_BLOCK_COUNT */
#define CMD24    (0x40+24)    /* WRITE_BLOCK */
#define CMD25    (0x40+25)    /* WRITE_MULTIPLE_BLOCK */
#define CMD41    (0x40+41)    /* SEND_OP_COND (ACMD) */
#define CMD55    (0x40+55)    /* APP_CMD */
#define CMD58    (0x40+58)    /* READ_OCR */
#define CMD59    (0x40+59)    /* CRC_ON_OFF */

#define BOOL bool
#define TRUE true
#define FALSE false

/* SPI1 runs from 72 MHz: 9 MHz */
#ifndef FATFS_SPI_PRESCALER
#define FATFS_SPI_PRESCALER SPI_BAUDRATEPRESCALER_8
#endif

/* 1.1 MHz: used when the card does not check transfers, and the slowest step after errors */
#define SAFE_SPI_PRESCALER SPI_BAUDRATEPRESCALER_64

#define TRANSFER_ATTEMPTS 5

/* The host test replaces these with a model of the hardware */
#ifndef SPI_DR_WRITE
#define SPI_DR_WRITE(b) hspi1.Instance->DR = (b)
#define SPI_DR_READ() (BYTE)hspi1.Instance->DR
#define SD_CS_WRITE(high) BITBAND_PERI(SD_CS_PORT->ODR, SD_CS_PIN) = (high)
#endif

static SPI_HandleTypeDef hspi1 = {
    .Instance = SPI1,
    .Init.Mode = SPI_MODE_MASTER,
    .Init.Direction = SPI_DIRECTION_2LINES,
    .Init.DataSize = SPI_DATASIZE_8BIT,
    .Init.CLKPolarity = SPI_POLARITY_LOW,
    .Init.CLKPhase = SPI_PHASE_1EDGE,
    .Init.NSS = SPI_NSS_SOFT,
    .Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256,
    .Init.FirstBit = SPI_FIRSTBIT_MSB,
    .Init.TIMode = SPI_TIMODE_DISABLE,
    .Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE,
    .Init.CRCPolynomial = 10
};

/* asserts the CS pin to the card */
static inline
void SELECT (void)
{
    SD_CS_WRITE(0);
}

/* de-asserts the CS pin to the card */
static inline
void DESELECT (void)
{
    SD_CS_WRITE(1);
}

/*--------------------------------------------------------------------------

   Module Private Functions

---------------------------------------------------------------------------*/

static volatile
DSTATUS Stat = STA_NOINIT;    /* Disk status */

static volatile
BYTE Timer1, Timer2;    /* 100Hz decrement timer */

static
BYTE CardType;            /* b0:MMC, b1:SDC, b2:Block addressing */

static
BYTE PowerFlag = 0;     /* indicates if "power" is on */

static
BOOL CrcOn = FALSE;     /* the card checks what it receives, and we check what it sends */

static
BOOL TimedOut;          /* the last transfer failed because the card did not answer: do not repeat it */

sd_stats_t sd_stats = {0};

#if defined(BOARD_HIMILL_D1S)
#define D1S_GPIO_PIN(pin) ((uint16_t)(1U << (pin)))
static bool d1s_spi_released = false;
static void d1s_sd_restore_spi_pins (void);
#endif

#if defined(BOARD_HIMILL_D1S) && D1S_DISKIO_DIAG_ENABLE
static volatile uint32_t diskio_diag = 0;

static inline void diskio_clear_diag (void)
{
    diskio_diag = 0;
}

static inline void diskio_set_diag (BYTE op, BYTE detail)
{
    diskio_diag = ((uint32_t)op << 24) | ((uint32_t)detail << 16) | ((uint32_t)Stat << 8) | CardType;
}

uint32_t diskio_d1s_diagnostics (void)
{
    return diskio_diag;
}
#else
#define diskio_clear_diag() do { } while(0)
#define diskio_set_diag(op, detail) do { } while(0)
#endif

#if defined(BOARD_HIMILL_D1S) && D1S_SD_READ_VERIFY
static BYTE d1s_verify_buf[512];
static uint32_t d1s_verify_mismatches = 0;
static uint32_t d1s_verify_recovered = 0;
static uint32_t d1s_verify_failed = 0;
static uint32_t d1s_verify_last_sector = 0;
static uint16_t d1s_verify_last_offset = 0;
static BYTE d1s_verify_last_first = 0;
static BYTE d1s_verify_last_second = 0;
static uint8_t d1s_verify_last_attempt = 0;
#if D1S_SD_READ_VERIFY_DETAIL
static BYTE d1s_verify_ctx_first[32];
static BYTE d1s_verify_ctx_second[32];
static uint16_t d1s_verify_ctx_offset = 0;
static uint8_t d1s_verify_ctx_len = 0;
#endif
#endif

#if defined(BOARD_HIMILL_D1S)
static void d1s_sd_release_spi_pins (void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitStruct.Pin = D1S_GPIO_PIN(SD_CS_PIN) | D1S_GPIO_PIN(SD_SCK_PIN) |
                          D1S_GPIO_PIN(SD_MISO_PIN) | D1S_GPIO_PIN(SD_MOSI_PIN);
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

static void d1s_sd_restore_spi_pins (void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitStruct.Pin = D1S_GPIO_PIN(SD_CS_PIN);
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SD_CS_PORT, &GPIO_InitStruct);
    DESELECT();

    GPIO_InitStruct.Pin = D1S_GPIO_PIN(SD_SCK_PIN) | D1S_GPIO_PIN(SD_MOSI_PIN);
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = D1S_GPIO_PIN(SD_MISO_PIN);
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}
#endif

#if defined(BOARD_HIMILL_D1S) && D1S_SD_READ_VERIFY
void diskio_d1s_verify_reset (void)
{
    d1s_verify_mismatches = 0;
    d1s_verify_recovered = 0;
    d1s_verify_failed = 0;
    d1s_verify_last_sector = 0;
    d1s_verify_last_offset = 0;
    d1s_verify_last_first = 0;
    d1s_verify_last_second = 0;
    d1s_verify_last_attempt = 0;
#if D1S_SD_READ_VERIFY_DETAIL
    d1s_verify_ctx_offset = 0;
    d1s_verify_ctx_len = 0;
    memset(d1s_verify_ctx_first, 0, sizeof(d1s_verify_ctx_first));
    memset(d1s_verify_ctx_second, 0, sizeof(d1s_verify_ctx_second));
#endif
}

void diskio_d1s_verify_stats (uint32_t *mismatches, uint32_t *recovered, uint32_t *failed, uint32_t *last_sector, uint8_t *last_attempt)
{
    if(mismatches)
        *mismatches = d1s_verify_mismatches;
    if(recovered)
        *recovered = d1s_verify_recovered;
    if(failed)
        *failed = d1s_verify_failed;
    if(last_sector)
        *last_sector = d1s_verify_last_sector;
    if(last_attempt)
        *last_attempt = d1s_verify_last_attempt;
}

void diskio_d1s_verify_detail (uint16_t *last_offset, uint8_t *last_first, uint8_t *last_second)
{
    if(last_offset)
        *last_offset = d1s_verify_last_offset;
    if(last_first)
        *last_first = d1s_verify_last_first;
    if(last_second)
        *last_second = d1s_verify_last_second;
}

uint8_t diskio_d1s_verify_context (uint16_t *start_offset, uint8_t *first, uint8_t *second, uint8_t max_len)
{
#if D1S_SD_READ_VERIFY_DETAIL
    uint8_t len = d1s_verify_ctx_len;

    if(start_offset)
        *start_offset = d1s_verify_ctx_offset;

    if(len > max_len)
        len = max_len;

    if(first && len)
        memcpy(first, d1s_verify_ctx_first, len);
    if(second && len)
        memcpy(second, d1s_verify_ctx_second, len);

    return len;
#else
    if(start_offset)
        *start_offset = 0;

    return 0;
#endif
}
#endif

/*-----------------------------------------------------------------------*/
/* Checksums                                                             */
/*-----------------------------------------------------------------------*/

static
BYTE crc7 (const BYTE *data, UINT len)    /* with the end bit */
{
    BYTE crc = 0;

    while (len--) {
        BYTE d = *data++;
        for (UINT i = 8; i; i--) {
            crc <<= 1;
            if ((d ^ crc) & 0x80) crc ^= 0x09;
            d <<= 1;
        }
    }

    return (crc << 1) | 1;
}

static
WORD crc16 (const BYTE *data, UINT len)    /* CCITT, start value 0 */
{
    WORD crc = 0;

    while (len--) {
        crc = (WORD)((crc >> 8) | (crc << 8));
        crc ^= *data++;
        crc ^= (crc & 0xFF) >> 4;
        crc ^= (WORD)(crc << 12);
        crc ^= (WORD)((crc & 0xFF) << 5);
    }

    return crc;
}

/*-----------------------------------------------------------------------*/
/* Exchange a byte with the MMC via SPI  (Platform dependent)            */
/*                                                                       */
/* Always wait for the byte that comes back before the next one is sent. */
/* The code before this sent the next byte after TXE, so two were on the */
/* way: an interrupt longer than a byte then lost one (overrun) and the  */
/* rest of the sector was off by one (seen in test/sd_card; probably the */
/* corruption of June 2026). Now an interrupt only causes a pause.       */
/*-----------------------------------------------------------------------*/

static
BYTE spi_xchg (BYTE dat)
{
    SPI_DR_WRITE(dat);

    while(!__HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_RXNE));

    return SPI_DR_READ();
}

#define xmit_spi(dat) spi_xchg(dat)
#define rcvr_spi() spi_xchg(0xFF)

/*-----------------------------------------------------------------------*/
/* Keep the step buffer filled while waiting for the card: it lasts 80 to  */
/* 100 ms, a slow card can take longer                                   */
/*-----------------------------------------------------------------------*/

static
void feed_motion (void)
{
    if(!sys.abort && (state_get() & (STATE_CYCLE|STATE_HOLD|STATE_SAFETY_DOOR|STATE_HOMING|STATE_SLEEP|STATE_JOG)))
        st_prep_buffer();
}

/*-----------------------------------------------------------------------*/
/* Wait for card ready                                                   */
/*-----------------------------------------------------------------------*/

static
BYTE wait_ready (void)
{
    BYTE res;
    uint32_t ms = hal.get_elapsed_ticks();

    Timer2 = 50;    /* Wait for ready in timeout of 500ms */
    rcvr_spi();
    do {
        feed_motion();
        res = rcvr_spi();
    } while ((res != 0xFF) && Timer2);

    if ((ms = hal.get_elapsed_ticks() - ms) > sd_stats.wait_ms) sd_stats.wait_ms = ms;
    if (res != 0xFF) TimedOut = TRUE;

    return res;
}

/*-----------------------------------------------------------------------*/
/* Send 80 or so clock transitions with CS and DI held high. This is     */
/* required after card power up to get it into SPI mode                  */
/*-----------------------------------------------------------------------*/
//static
void send_initial_clock_train(void)
{
    unsigned int i = 10;

    hspi1.Instance->CR1 |= SPI_BAUDRATEPRESCALER_256;

    /* Ensure CS is held high. */
    DESELECT();

    while(i--)
        xmit_spi(0xFF);
}

/*-----------------------------------------------------------------------*/
/* Power Control  (Platform dependent)                                   */
/*-----------------------------------------------------------------------*/
/* When the target system does not support socket power control, there   */
/* is nothing to do in these functions and chk_power always returns 1.   */

//static
void power_on (void)
{
    static bool init = false;

#if defined(BOARD_HIMILL_D1S)
    if(d1s_spi_released) {
        d1s_sd_restore_spi_pins();
        d1s_spi_released = false;
    }
#endif

    /*
     * This doesn't really turn the power on, but initializes the
     * SSI port and pins needed to talk to the card.
     */

    if(!init) {

#ifdef SPI1_REMAP
        // Disable JTAG. NOTE: a power cycle is required after programming
        __HAL_AFIO_REMAP_SWJ_DISABLE();

        hal.delay_ms(10, NULL);
#endif

        HAL_SPI_Init(&hspi1);
    }

    __HAL_SPI_ENABLE(&hspi1);

    if(__HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_RXNE))
        SPI_DR_READ(); /* nothing may be left from before, see spi_xchg() */

    init = true;
    PowerFlag = 1;
}

static
void set_clock (uint32_t prescaler)
{
    hspi1.Instance->CR1 = (hspi1.Instance->CR1 & ~SPI_CR1_BR) | prescaler;
    sd_stats.khz = 72000 / (2 << (prescaler >> SPI_CR1_BR_Pos));
}

// set the SSI speed to the max setting
static
void set_max_speed(void)
{
    set_clock(CrcOn ? FATFS_SPI_PRESCALER : SAFE_SPI_PRESCALER);
}

/*-----------------------------------------------------------------------*/
/* After a failed transfer: count it, one step slower from here on.      */
/* The full speed is back when the card is mounted again.                */
/* Returns TRUE if the transfer is worth repeating.                      */
/*-----------------------------------------------------------------------*/

static
BOOL transfer_failed (void)
{
    uint32_t clock = hspi1.Instance->CR1 & SPI_CR1_BR;

    sd_stats.errors++;

    if (clock < SAFE_SPI_PRESCALER)
        set_clock(clock + (1U << SPI_CR1_BR_Pos));

    return !TimedOut;
}

static
void power_off (void)
{
    PowerFlag = 0;
    CrcOn = FALSE;
    CardType = 0;
    Stat |= STA_NOINIT;
    __HAL_SPI_DISABLE(&hspi1);
}

#if defined(BOARD_HIMILL_D1S)
void diskio_d1s_release_to_external (void)
{
    if(!d1s_spi_released) {
        DESELECT();
        power_off();
        d1s_sd_release_spi_pins();
        d1s_spi_released = true;
    }
}

void diskio_d1s_prepare_reclaim (void)
{
    if(d1s_spi_released) {
        d1s_sd_restore_spi_pins();
        d1s_spi_released = false;
    }
}
#endif

static
int chk_power(void)        /* Socket power state: 0=off, 1=on */
{
    return PowerFlag;
}

/*-----------------------------------------------------------------------*/
/* Receive a data packet from MMC                                        */
/*-----------------------------------------------------------------------*/

static
BOOL rcvr_datablock (
    BYTE *buff,            /* Data buffer to store received data */
    UINT btr            /* Byte count (must be even number) */
)
{
    BYTE token;
    BYTE *data = buff;
    UINT len = btr;
    WORD crc;
    uint32_t ms = hal.get_elapsed_ticks();

    Timer1 = 100;
    do {                            /* Wait for data packet in timeout of 1000ms */
        feed_motion();
        token = rcvr_spi();
    } while ((token == 0xFF) && Timer1);
    if((ms = hal.get_elapsed_ticks() - ms) > sd_stats.wait_ms) sd_stats.wait_ms = ms;
    if(token == 0xFF) TimedOut = TRUE;
    if(token != 0xFE) return FALSE;    /* If not valid data token, retutn with error */

    do {                            /* Receive the data block into buffer */
        *buff++ = rcvr_spi();
        *buff++ = rcvr_spi();
    } while (btr -= 2);
    crc = (WORD)rcvr_spi() << 8;
    crc |= rcvr_spi();

    return !CrcOn || crc == crc16(data, len);
}



/*-----------------------------------------------------------------------*/
/* Send a data packet to MMC                                             */
/*-----------------------------------------------------------------------*/

#if FF_FS_READONLY == 0
static
BOOL xmit_datablock (
    const BYTE *buff,    /* 512 byte data block to be transmitted */
    BYTE token            /* Data/Stop token */
)
{
    BYTE resp, wc, ready;
    WORD crc = token != 0xFD && CrcOn ? crc16(buff, 512) : 0xFFFF;


    if ((ready = wait_ready()) != 0xFF) {
        diskio_set_diag(0xA0, ready);
        return FALSE;
    }

    xmit_spi(token);                    /* Xmit data token */
    if (token != 0xFD) {    /* Is data token */
        wc = 0;
        do {                            /* Xmit the 512 byte data block to MMC */
            xmit_spi(*buff++);
            xmit_spi(*buff++);
        } while (--wc);
        xmit_spi((BYTE)(crc >> 8));        /* CRC, ignored by the card if not turned on */
        xmit_spi((BYTE)crc);
        BYTE n = 10;
        do
            resp = rcvr_spi();            /* Receive data response */
        while (resp == 0xFF && --n);

        if ((resp & 0x1F) != 0x05) {      /* If not accepted, return with error */
            diskio_set_diag(0xA1, resp);
            return FALSE;
        }
    }

    return TRUE;
}
#endif /* _READONLY */



/*-----------------------------------------------------------------------*/
/* Send a command packet to MMC                                          */
/*-----------------------------------------------------------------------*/

static
BYTE send_cmd (
    BYTE cmd,        /* Command byte */
    DWORD arg        /* Argument */
)
{
    BYTE n, res;
    BYTE packet[5] = { cmd, (BYTE)(arg >> 24), (BYTE)(arg >> 16), (BYTE)(arg >> 8), (BYTE)arg };

    if (TimedOut || wait_ready() != 0xFF) return 0xFF;    /* one timeout is enough for a whole transfer */

    /* Send command packet */
    for (n = 0; n < sizeof(packet); n++)
        xmit_spi(packet[n]);
    xmit_spi(crc7(packet, sizeof(packet)));

    /* Receive command response */
    if (cmd == CMD12) rcvr_spi();        /* Skip a stuff byte when stop reading */
    n = 10;                                /* Wait for a valid response in timeout of 10 attempts */
    do
        res = rcvr_spi();
    while ((res & 0x80) && --n);

    return res;            /* Return with the response value */
}

/*-----------------------------------------------------------------------*
 * Send the special command used to terminate a multi-sector read.
 *
 * This is the only command which can be sent while the SDCard is sending
 * data. The SDCard spec indicates that the data transfer will stop 2 bytes
 * after the 6 byte CMD12 command is sent and that the card will then send
 * 0xFF for between 2 and 6 more bytes before the R1 response byte.  This
 * response will be followed by another 0xFF byte.  In testing, however, it
 * seems that some cards don't send the 2 to 6 0xFF bytes between the end of
 * data transmission and the response code.  This function, therefore, merely
 * reads 10 bytes and, if the last one read is 0xFF, returns the value of the
 * latest non-0xFF byte as the response code.
 *
 *-----------------------------------------------------------------------*/

static
BYTE send_cmd12 (void)
{
    BYTE n, res = 0xFF, val;

    /* For CMD12, we don't wait for the card to be idle before we send
     * the new command.
     */

    /* Send command packet - the argument for CMD12 is ignored. */
    xmit_spi(CMD12);
    xmit_spi(0);
    xmit_spi(0);
    xmit_spi(0);
    xmit_spi(0);
    xmit_spi(0x61);        /* CRC of CMD12, argument 0 */

    /* Read up to 10 bytes from the card, remembering the value read if it's
       not 0xFF */
    for(n = 0; n < 10; n++)
    {
        val = rcvr_spi();
        if(val != 0xFF)
        {
            res = val;
        }
    }

    return res;            /* Return with the response value */
}

/*--------------------------------------------------------------------------

   Public Functions

---------------------------------------------------------------------------*/


/*-----------------------------------------------------------------------*/
/* Initialize Disk Drive                                                 */
/*-----------------------------------------------------------------------*/

DSTATUS disk_initialize (
    BYTE drv        /* Physical drive nmuber (0) */
)
{
    BYTE n, ty, ocr[4];


//  pinOut(7, 1);
    if (drv) return STA_NOINIT;            /* Supports only single drive */
    if (Stat & STA_NODISK) return Stat;    /* No card in the socket */

    power_on();                            /* Force socket power on */

    send_initial_clock_train();            /* Ensure the card is in SPI mode */

    SELECT();                /* CS = L */

    ty = 0;
    CrcOn = TimedOut = FALSE;
    if (send_cmd(CMD0, 0) == 1) {            /* Enter Idle state */
        Timer1 = 100;                        /* Initialization timeout of 1000 msec */
        if (send_cmd(CMD8, 0x1AA) == 1) {    /* SDC Ver2+ */
            for (n = 0; n < 4; n++) ocr[n] = rcvr_spi();
            if (ocr[2] == 0x01 && ocr[3] == 0xAA) {    /* The card can work at vdd range of 2.7-3.6V */
                do {
                    if (send_cmd(CMD55, 0) <= 1 && send_cmd(CMD41, 1UL << 30) == 0)    break;    /* ACMD41 with HCS bit */
                } while (Timer1);
                if (Timer1 && send_cmd(CMD58, 0) == 0) {    /* Check CCS bit */
                    for (n = 0; n < 4; n++) ocr[n] = rcvr_spi();
                    ty = (ocr[0] & 0x40) ? 6 : 2;
                }
            }
        } else {                            /* SDC Ver1 or MMC */
            ty = (send_cmd(CMD55, 0) <= 1 && send_cmd(CMD41, 0) <= 1) ? 2 : 1;    /* SDC : MMC */
            do {
                if (ty == 2) {
                    if (send_cmd(CMD55, 0) <= 1 && send_cmd(CMD41, 0) == 0) break;    /* ACMD41 */
                } else {
                    if (send_cmd(CMD1, 0) == 0) break;                                /* CMD1 */
                }
            } while (Timer1);
            if (!Timer1 || send_cmd(CMD16, 512) != 0)    /* Select R/W block length */
                ty = 0;
        }
    }

    if (ty)
        CrcOn = send_cmd(CMD59, 1) == 0;    /* CRC_ON: errors are noticed in both directions. ESP3D does the same. */

    CardType = ty;
    DESELECT();            /* CS = H */
    rcvr_spi();            /* Idle (Release DO) */

    if (ty) {            /* Initialization succeded */
        Stat &= ~STA_NOINIT;        /* Clear STA_NOINIT */
        sd_stats.wait_ms = 0;
        sd_stats.crc = CrcOn;
        set_max_speed();
    } else {            /* Initialization failed */
        power_off();
    }

    return Stat;
}



/*-----------------------------------------------------------------------*/
/* Get Disk Status                                                       */
/*-----------------------------------------------------------------------*/

DSTATUS disk_status (
    BYTE drv        /* Physical drive nmuber (0) */
)
{
    if (drv) return STA_NOINIT;        /* Supports only single drive */
    return Stat;
}



/*-----------------------------------------------------------------------*/
/* Read Sector(s)                                                        */
/*-----------------------------------------------------------------------*/

#if defined(BOARD_HIMILL_D1S) && D1S_SD_READ_VERIFY
static BOOL read_single_block (DWORD sector, BYTE *buff)
{
    BYTE cmdres = send_cmd(CMD17, sector);

    if(cmdres != 0) {
        diskio_set_diag(CMD17, cmdres);
        return FALSE;
    }

    if(!rcvr_datablock(buff, 512)) {
        diskio_set_diag(CMD17, 0xFE);
        return FALSE;
    }

    return TRUE;
}

static void d1s_verify_next_transaction (void)
{
    DESELECT();
    rcvr_spi();            /* Idle (Release DO), matching normal disk_read end. */
    SELECT();
}

static BOOL read_single_block_verified (DWORD sector, BYTE *buff)
{
    for(uint_fast8_t attempt = 0; attempt < 3; attempt++) {

        if(!read_single_block(sector, buff))
            return FALSE;

        d1s_verify_next_transaction();

        if(!read_single_block(sector, d1s_verify_buf))
            return FALSE;

        if(!memcmp(buff, d1s_verify_buf, sizeof(d1s_verify_buf))) {
            if(attempt) {
                d1s_verify_recovered++;
                d1s_verify_last_sector = sector;
                d1s_verify_last_attempt = attempt;
                diskio_set_diag(0xD1, attempt);
            }
            return TRUE;
        }

        for(uint16_t i = 0; i < sizeof(d1s_verify_buf); i++) {
            if(buff[i] != d1s_verify_buf[i]) {
                d1s_verify_last_offset = i;
                d1s_verify_last_first = buff[i];
                d1s_verify_last_second = d1s_verify_buf[i];
#if D1S_SD_READ_VERIFY_DETAIL
                d1s_verify_ctx_offset = i > 16U ? i - 16U : 0;
                d1s_verify_ctx_len = sizeof(d1s_verify_ctx_first);
                if(d1s_verify_ctx_offset + d1s_verify_ctx_len > sizeof(d1s_verify_buf))
                    d1s_verify_ctx_len = sizeof(d1s_verify_buf) - d1s_verify_ctx_offset;
                memcpy(d1s_verify_ctx_first, buff + d1s_verify_ctx_offset, d1s_verify_ctx_len);
                memcpy(d1s_verify_ctx_second, d1s_verify_buf + d1s_verify_ctx_offset, d1s_verify_ctx_len);
#endif
                break;
            }
        }

        d1s_verify_mismatches++;
        d1s_verify_last_sector = sector;
        d1s_verify_last_attempt = attempt;
        diskio_set_diag(0xD0, attempt);

        d1s_verify_next_transaction();
    }

    d1s_verify_failed++;
    return FALSE;
}
#endif

static
BOOL read_sectors (BYTE *buff, DWORD sector, UINT count)
{
    TimedOut = FALSE;

    SELECT();            /* CS = L */

    if (count == 1) {    /* Single block read */
#if defined(BOARD_HIMILL_D1S) && D1S_SD_READ_VERIFY
        if (read_single_block_verified(sector, buff))
#else
        if ((send_cmd(CMD17, sector) == 0)    /* READ_SINGLE_BLOCK */
            && rcvr_datablock(buff, 512))
#endif
            count = 0;
    }
    else {                /* Multiple block read */
        if (send_cmd(CMD18, sector) == 0) {    /* READ_MULTIPLE_BLOCK */
            do {
                if (!rcvr_datablock(buff, 512)) break;
                buff += 512;
            } while (--count);
            send_cmd12();                /* STOP_TRANSMISSION */
        }
    }

    DESELECT();            /* CS = H */
    rcvr_spi();            /* Idle (Release DO) */

    return count == 0;
}

DRESULT disk_read (
    BYTE drv,            /* Physical drive nmuber (0) */
    BYTE *buff,            /* Pointer to the data buffer to store read data */
    DWORD sector,        /* Start sector number (LBA) */
    UINT count            /* Sector count (1..255) */
)
{
    UINT attempts = TRANSFER_ATTEMPTS;

    if (drv || !count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;

    if (!(CardType & 4)) sector *= 512;    /* Convert to byte address if needed */

    do {
        if (read_sectors(buff, sector, count)) return RES_OK;
    } while (transfer_failed() && --attempts);

    return RES_ERROR;
}



/*-----------------------------------------------------------------------*/
/* Write Sector(s)                                                       */
/*-----------------------------------------------------------------------*/

#if FF_FS_READONLY == 0
static
BOOL write_sectors (const BYTE *buff, DWORD sector, UINT count)
{
    TimedOut = FALSE;

    SELECT();            /* CS = L */

    if (count == 1) {    /* Single block write */
        BYTE cmdres = send_cmd(CMD24, sector);
        if ((cmdres == 0)    /* WRITE_BLOCK */
            && xmit_datablock(buff, 0xFE))
            count = 0;
        else if(cmdres != 0)
            diskio_set_diag(CMD24, cmdres);
    }
    else {                /* Multiple block write */
        if (CardType & 2) {
            send_cmd(CMD55, 0); send_cmd(CMD23, count);    /* ACMD23 */
        }
        BYTE cmdres = send_cmd(CMD25, sector);
        if (cmdres == 0) {    /* WRITE_MULTIPLE_BLOCK */
            do {
                if (!xmit_datablock(buff, 0xFC)) break;
                buff += 512;
            } while (--count);
            if (!xmit_datablock(0, 0xFD))    /* STOP_TRAN token */
                count = 1;
        } else
            diskio_set_diag(CMD25, cmdres);
    }

    DESELECT();            /* CS = H */
    rcvr_spi();            /* Idle (Release DO) */

    return count == 0;
}

DRESULT disk_write (
    BYTE drv,            /* Physical drive nmuber (0) */
    const BYTE *buff,    /* Pointer to the data to be written */
    DWORD sector,        /* Start sector number (LBA) */
    UINT count           /* Sector count (1..255) */
)
{
    UINT attempts = TRANSFER_ATTEMPTS;

    if (drv || !count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (Stat & STA_PROTECT) return RES_WRPRT;

    diskio_clear_diag();

    if (!(CardType & 4)) sector *= 512;    /* Convert to byte address if needed */

    do {
        if (write_sectors(buff, sector, count)) return RES_OK;
    } while (transfer_failed() && --attempts);

    return RES_ERROR;
}
#endif /* _READONLY */



/*-----------------------------------------------------------------------*/
/* Miscellaneous Functions                                               */
/*-----------------------------------------------------------------------*/

DRESULT disk_ioctl (
    BYTE drv,        /* Physical drive nmuber (0) */
    BYTE ctrl,        /* Control code */
    void *buff        /* Buffer to send/receive control data */
)
{
    DRESULT res;
    BYTE n, csd[16], *ptr = buff;
    WORD csize;


    if (drv) return RES_PARERR;

    res = RES_ERROR;

    if (ctrl == CTRL_POWER) {
        switch (*ptr) {
        case 0:        /* Sub control code == 0 (POWER_OFF) */
            if (chk_power())
                power_off();        /* Power off */
            res = RES_OK;
            break;
        case 1:        /* Sub control code == 1 (POWER_ON) */
            power_on();                /* Power on */
            res = RES_OK;
            break;
        case 2:        /* Sub control code == 2 (POWER_GET) */
            *(ptr+1) = (BYTE)chk_power();
            res = RES_OK;
            break;
        default :
            res = RES_PARERR;
        }
    }
    else {
        if (Stat & STA_NOINIT) return RES_NOTRDY;

        TimedOut = FALSE;

        SELECT();        /* CS = L */
//      __HAL_SPI_ENABLE(&hspi1);

        switch (ctrl) {
        case GET_SECTOR_COUNT :    /* Get number of sectors on the disk (DWORD) */
            if ((send_cmd(CMD9, 0) == 0) && rcvr_datablock(csd, 16)) {
                if ((csd[0] >> 6) == 1) {    /* SDC ver 2.00 */
                    csize = csd[9] + ((WORD)csd[8] << 8) + 1;
                    *(DWORD*)buff = (DWORD)csize << 10;
                } else {                    /* MMC or SDC ver 1.XX */
                    n = (csd[5] & 15) + ((csd[10] & 128) >> 7) + ((csd[9] & 3) << 1) + 2;
                    csize = (csd[8] >> 6) + ((WORD)csd[7] << 2) + ((WORD)(csd[6] & 3) << 10) + 1;
                    *(DWORD*)buff = (DWORD)csize << (n - 9);
                }
                res = RES_OK;
            }
            break;

        case GET_SECTOR_SIZE :    /* Get sectors on the disk (WORD) */
            *(WORD*)buff = 512;
            res = RES_OK;
            break;

        case CTRL_SYNC :    /* Make sure that data has been written */
            if (wait_ready() == 0xFF)
                res = RES_OK;
            break;

        case MMC_GET_CSD :    /* Receive CSD as a data block (16 bytes) */
            if (send_cmd(CMD9, 0) == 0        /* READ_CSD */
                && rcvr_datablock(ptr, 16))
                res = RES_OK;
            break;

        case MMC_GET_CID :    /* Receive CID as a data block (16 bytes) */
            if (send_cmd(CMD10, 0) == 0        /* READ_CID */
                && rcvr_datablock(ptr, 16))
                res = RES_OK;
            break;

        case MMC_GET_OCR :    /* Receive OCR as an R3 resp (4 bytes) */
            if (send_cmd(CMD58, 0) == 0) {    /* READ_OCR */
                for (n = 0; n < 4; n++)
                    *ptr++ = rcvr_spi();
                res = RES_OK;
            }

//        case MMC_GET_TYPE :    /* Get card type flags (1 byte) */
//            *ptr = CardType;
//            res = RES_OK;
//            break;

        default:
            res = RES_PARERR;
        }

        DESELECT();            /* CS = H */
        rcvr_spi();            /* Idle (Release DO) */
//      __HAL_SPI_DISABLE(&hspi1);

    }

    return res;
}



/*-----------------------------------------------------------------------*/
/* Device Timer Interrupt Procedure  (Platform dependent)                */
/*-----------------------------------------------------------------------*/
/* This function must be called in period of 10ms                        */

void disk_timerproc (void)
{
//    BYTE n, s;
    BYTE n;


    n = Timer1;                        /* 100Hz decrement timer */
    if (n) Timer1 = --n;
    n = Timer2;
    if (n) Timer2 = --n;

}

/*---------------------------------------------------------*/
/* User Provided Timer Function for FatFs module           */
/*---------------------------------------------------------*/
/* This is a real time clock service to be called from     */
/* FatFs module. Any valid time must be returned even if   */
/* the system does not support a real time clock.          */

DWORD get_fattime (void)
{

    return    ((2007UL-1980) << 25)    // Year = 2007
            | (6UL << 21)            // Month = June
            | (5UL << 16)            // Day = 5
            | (11U << 11)            // Hour = 11
            | (38U << 5)            // Min = 38
            | (0U >> 1)                // Sec = 0
            ;

}

#endif
