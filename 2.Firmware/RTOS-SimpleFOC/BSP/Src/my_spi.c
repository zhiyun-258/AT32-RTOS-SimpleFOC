#include "my_spi.h"
#include "wk_spi.h"

void my_spi_init(void)
{
    wk_spi1_init();
}

bool my_spi_transfer_byte(uint8_t tx, uint8_t *rx, uint32_t timeout_loops)
{
    uint32_t guard = timeout_loops;

    while (spi_i2s_flag_get(SPI1, SPI_I2S_TDBE_FLAG) == RESET)
    {
        if (guard == 0U)
        {
            return false;
        }
        --guard;
    }

    spi_i2s_data_transmit(SPI1, tx);

    guard = timeout_loops;
    while (spi_i2s_flag_get(SPI1, SPI_I2S_RDBF_FLAG) == RESET)
    {
        if (guard == 0U)
        {
            return false;
        }
        --guard;
    }

    uint16_t value = spi_i2s_data_receive(SPI1);
    if (rx != NULL)
    {
        *rx = (uint8_t)value;
    }
    return true;
}

bool my_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_loops)
{
    if ((tx == NULL && rx == NULL) || (len == 0U))
    {
        return false;
    }

    for (uint16_t i = 0U; i < len; ++i)
    {
        uint8_t tx_byte = (tx != NULL) ? tx[i] : 0xFFU;
        uint8_t rx_byte = 0U;

        if (!my_spi_transfer_byte(tx_byte, &rx_byte, timeout_loops))
        {
            return false;
        }
        if (rx != NULL)
        {
            rx[i] = rx_byte;
        }
    }
    return true;
}

bool my_spi_wait_idle(uint32_t timeout_loops)
{
    uint32_t guard = timeout_loops;

    while (spi_i2s_flag_get(SPI1, SPI_I2S_BF_FLAG) != RESET)
    {
        if (guard == 0U)
        {
            return false;
        }
        --guard;
    }
    return true;
}
