#ifndef __MY_SPI_H_
#define __MY_SPI_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Blocking SPI1 helpers for the read-only MT6701 SSI encoder.
 * CS (PA15) is a software-controlled GPIO and is not touched here.
 */

void my_spi_init(void);
bool my_spi_transfer_byte(uint8_t tx, uint8_t *rx, uint32_t timeout_loops);
bool my_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_loops);
bool my_spi_wait_idle(uint32_t timeout_loops);

#endif /* __MY_SPI_H_ */
