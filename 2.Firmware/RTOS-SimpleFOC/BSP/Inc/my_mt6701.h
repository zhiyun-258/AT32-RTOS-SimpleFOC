#ifndef _MY_MY6701_
#define _MY_MY6701_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MT6701_RAW_COUNTS        16384U
#define MT6701_STATUS_FIELD_MASK 0x03U
#define MT6701_STATUS_FIELD_NORM 0x00U
#define MT6701_STATUS_FIELD_HIGH 0x01U
#define MT6701_STATUS_FIELD_LOW  0x02U
#define MT6701_STATUS_PUSH       0x04U
#define MT6701_STATUS_LOST_TRACK 0x08U
#define MT6701_SPI_TIMEOUT_LOOPS 4096U

typedef struct
{
    uint16_t raw_angle;        /* latest CRC-valid 14-bit raw angle */
    uint8_t status;            /* Mg[3:0]: status[3]=loss of track, [2]=push, [1:0]=field */
    uint8_t last_frame_valid;  /* 1 when the latest SPI frame passed CRC */
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t transfer_errors;
} mt6701_diagnostics_t;

bool mt6701_init(void);
bool mt6701_update(void);
uint16_t mt6701_get_raw_angle(void);
uint8_t mt6701_get_status(void);
void mt6701_get_diagnostics(mt6701_diagnostics_t *out);

float get_encoder_angle(void);
void get_encoder_offest(void);
float encoder_get_speed_rpm(void);

#ifdef __cplusplus
}
#endif

#endif /* _MY_MY6701_ */
