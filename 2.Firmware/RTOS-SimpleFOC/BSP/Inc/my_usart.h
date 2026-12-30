#ifndef __MY_USART_H_
#define __MY_USART_H_

#include <stdint.h>

#define USART1_RX_BUF_SIZE 64
#define USART1_RX_QUEUE_LEN 5
#define USART1_TX_BUF_SIZE 128
typedef struct
{
    uint16_t len;
    uint8_t data[USART1_RX_BUF_SIZE];
} usart1_rx_frame_t;

#define MAX_PAYLOAD_LEN 32U

/* 协议解析状态 */
typedef enum
{
    WAIT_HEAD1,
    WAIT_HEAD2,
    WAIT_LEN,
    WAIT_CMD,
    WAIT_DATA
} parse_state_t;

int usart1_send_data(uint8_t *buf, uint16_t len);

void usart1_copy_buffer(void);
void usart1_start_dma(void);
void usart1_test(void);
void usart1_dma_reset(void);
void tx_dma_irq(void);
void usart_queue_semaphero_init(void);

#endif // !__MY_USART_H_
