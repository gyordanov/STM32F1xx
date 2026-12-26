// Just enough of the driver's headers for Src/diskio.c on the host. SPI1 is modelled in test_sd.c.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#define SDCARD_ENABLE 1
#define BOARD_HIMILL_D1S
#define SD_CS_PORT GPIOA
#define SD_CS_PIN 4
#define SD_SCK_PIN 5
#define SD_MISO_PIN 6
#define SD_MOSI_PIN 7
#define SPI_CR1_BR_Pos 3
#define SPI_CR1_BR 0x38u
#define SPI_BAUDRATEPRESCALER_8 0x10u
#define SPI_BAUDRATEPRESCALER_64 0x28u
#define SPI_BAUDRATEPRESCALER_256 0x38u
enum { SPI_MODE_MASTER, SPI_DIRECTION_2LINES, SPI_DATASIZE_8BIT, SPI_POLARITY_LOW, SPI_PHASE_1EDGE, SPI_NSS_SOFT, SPI_FIRSTBIT_MSB, SPI_TIMODE_DISABLE, SPI_CRCCALCULATION_DISABLE };
typedef struct { uint32_t CR1; } SPI_TypeDef;
typedef struct { SPI_TypeDef *Instance; struct { uint32_t Mode, Direction, DataSize, CLKPolarity, CLKPhase, NSS, BaudRatePrescaler, FirstBit, TIMode, CRCCalculation, CRCPolynomial; } Init; } SPI_HandleTypeDef;
extern SPI_TypeDef spi1;
#define SPI1 &spi1
static inline void HAL_SPI_Init (SPI_HandleTypeDef *h) { h->Instance->CR1 = h->Init.BaudRatePrescaler; }
#define __HAL_SPI_ENABLE(h)
#define __HAL_SPI_DISABLE(h)
enum { SPI_FLAG_TXE, SPI_FLAG_RXNE };
bool spi_flag (int flag);
void spi_dr_write (uint8_t b);
uint8_t spi_dr_read (void);
#define __HAL_SPI_GET_FLAG(h, f) spi_flag(f)
#define __HAL_SPI_CLEAR_OVRFLAG(h) spi_clear_ovr()
void spi_clear_ovr (void);
#define SPI_DR_WRITE(b) spi_dr_write(b)
#define SPI_DR_READ() spi_dr_read()
typedef struct { uint32_t ODR; } GPIO_TypeDef;
#define GPIOA 0
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
enum { GPIO_MODE_INPUT, GPIO_MODE_OUTPUT_PP, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH };
static inline void HAL_GPIO_Init (void *p, GPIO_InitTypeDef *i) { (void)p; (void)i; }
#define __HAL_RCC_GPIOA_CLK_ENABLE()
void cs_pin (bool high);
#define SD_CS_WRITE(high) cs_pin(high)
enum { STATE_CYCLE = 1, STATE_HOLD = 2, STATE_SAFETY_DOOR = 4, STATE_HOMING = 8, STATE_SLEEP = 16, STATE_JOG = 32 };
typedef struct { bool abort; } system_t;
extern system_t sys;
int state_get (void);
void st_prep_buffer (void);
typedef struct { uint32_t (*get_elapsed_ticks)(void); struct { bool (*get_datetime)(struct tm *); } rtc; } hal_t;
extern hal_t hal;
