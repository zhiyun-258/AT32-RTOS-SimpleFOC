#include "at32f422_426_wk_config.h"
#include "my_mt6701.h"
#include "my_spi.h"
#include "wk_system.h"
#include "filer.h"
#include <string.h>

#ifndef PI
#define PI 3.14159265358979f
#endif

/*
 * MT6701CT-STD-R hardware strapping on this board:
 *   MODE -> 3.3 V, Z/CSN -> PA15, B/CLK -> PB3, A/DO -> PB4.
 * The encoder therefore runs in SSI (SPI-compatible, read-only) mode,
 * not in ABZ incremental mode. PB4/PB5 must not be used by TMR3.
 *
 * SSI frame (24 bits, MSB first):
 *   [23:10] D[13:0]  14-bit angle
 *   [9:6]   Mg[3:0]  magnetic-field / push / loss-of-track status
 *   [5:0]   CRC[5:0] CRC-6 over the upper 18 bits, polynomial x^6 + x + 1
 */
#define ENCODER_CPR 16384.0f
#define SPEED_TS 0.001f /* 1 kHz when called from the speed/telemetry cadence */

static mt6701_diagnostics_t mt6701_diag;

/* Zero offset in raw MT6701 counts. */
static uint16_t encoder_offest = 0U;

static uint8_t mt6701_crc6(uint32_t data18)
{
    uint8_t crc = 0U;

    /* MSB first over D[13:0] followed by Mg[3:0], initial remainder 0. */
    for (int i = 17; i >= 0; --i)
    {
        uint8_t in_bit = (uint8_t)((data18 >> i) & 1U);
        uint8_t feedback = (uint8_t)(((crc >> 5) & 1U) ^ in_bit);

        crc = (uint8_t)((crc << 1) & 0x3FU);
        if (feedback != 0U)
        {
            crc ^= 0x03U; /* x^6 + x + 1, x^6 is implicit */
        }
    }
    return crc;
}

static bool mt6701_read_frame(uint8_t frame[3])
{
    uint8_t tx[3] = {0xFFU, 0xFFU, 0xFFU};
    bool ok;

    /* CSN is active low; the sensor needs t_H >= 100 ns before CLK rises. */
    gpio_bits_reset(GPIOA, GPIO_PINS_15);
    wk_delay_us(1);

    ok = my_spi_transfer(tx, frame, 3U, MT6701_SPI_TIMEOUT_LOOPS);
    if (ok)
    {
        ok = my_spi_wait_idle(MT6701_SPI_TIMEOUT_LOOPS);
    }

    /* t_L after the last clock edge is already covered by wait_idle(). */
    gpio_bits_set(GPIOA, GPIO_PINS_15);
    return ok;
}

bool mt6701_init(void)
{
    memset(&mt6701_diag, 0, sizeof(mt6701_diag));
    gpio_bits_set(GPIOA, GPIO_PINS_15); /* CSN idle high */

    /* Require a CRC-valid frame before allowing the motor control path to start. */
    for (uint32_t attempt = 0U; attempt < 5U; ++attempt)
    {
        if (mt6701_update())
        {
            return true;
        }
        wk_delay_us(100);
    }
    return false;
}

/*
 * Called from the 20 kHz ADC ISR and the 1 kHz TMR4 ISR. Both IRQs use the
 * same NVIC preemption priority (5) on this project, so their SPI transactions
 * cannot nest. If those priorities are changed, protect this function with a
 * critical section or move sampling into one owner context.
 */
bool mt6701_update(void)
{
    uint8_t frame[3];
    uint32_t raw_frame;
    uint16_t raw_angle;
    uint8_t status;
    uint8_t rx_crc;
    uint8_t calc_crc;

    if (!mt6701_read_frame(frame))
    {
        ++mt6701_diag.transfer_errors;
        mt6701_diag.last_frame_valid = 0U;
        return false;
    }

    raw_frame = ((uint32_t)frame[0] << 16) |
                ((uint32_t)frame[1] << 8) |
                (uint32_t)frame[2];

    raw_angle = (uint16_t)(raw_frame >> 10);          /* 14 bits */
    status = (uint8_t)((raw_frame >> 6) & 0x0FU);      /* Mg[3:0] */
    rx_crc = (uint8_t)(raw_frame & 0x3FU);             /* CRC[5:0] */
    calc_crc = mt6701_crc6(raw_frame >> 6);            /* D[13:0] + Mg[3:0] */

    if (calc_crc != rx_crc)
    {
        ++mt6701_diag.crc_errors;
        mt6701_diag.last_frame_valid = 0U;
        return false;
    }

    mt6701_diag.raw_angle = raw_angle;
    mt6701_diag.status = status;
    mt6701_diag.last_frame_valid = 1U;
    ++mt6701_diag.valid_frames;
    return true;
}

uint16_t mt6701_get_raw_angle(void)
{
    return mt6701_diag.raw_angle;
}

uint8_t mt6701_get_status(void)
{
    return mt6701_diag.status;
}

void mt6701_get_diagnostics(mt6701_diagnostics_t *out)
{
    if (out != NULL)
    {
        *out = mt6701_diag;
    }
}

/* Save the raw count at the aligned rotor position. */
void get_encoder_offest(void)
{
    (void)mt6701_update();
    encoder_offest = mt6701_diag.raw_angle;
}

/* Electrical-control code calls this from the ADC ISR; keep it bounded. */
float get_encoder_angle(void)
{
    (void)mt6701_update();
    return 2.0f * PI * ((float)((int32_t)mt6701_diag.raw_angle - (int32_t)encoder_offest) /
                        ENCODER_CPR);
}

/*
 * Legacy differential-speed helper, retained for compatibility. The active
 * speed observer is ServoPLL; this function is not on the FOC hot path.
 */
float encoder_get_speed_rpm(void)
{
    static uint16_t last_cnt = 0U;
    uint16_t now_cnt;

    (void)mt6701_update();
    now_cnt = mt6701_diag.raw_angle;

    int32_t delta = (int32_t)now_cnt - (int32_t)last_cnt;
    last_cnt = now_cnt;

    delta = (int32_t)cycle_diff((float)delta, ENCODER_CPR);
    return speed_filter((float)delta * 60.0f / (ENCODER_CPR * SPEED_TS));
}
