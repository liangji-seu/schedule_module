#ifndef UART_TRANSPORT_H
#define UART_TRANSPORT_H

#include "driver/uart.h"
#include "transportcrc.h"

#define UART_TRANS_SIZE_MAX     256
#define UART_TRANS_HEADER_SIZE  6

/* uart command types */
#define CMD_TYPE_TRANS_BELL     0x7C
#define CMD_TYPE_SET            0x62
#define CMD_TYPE_GET            0x60
#define CMD_TYPE_INFO           0x04
#define CMD_TYPE_TEST           0x30
                               
/* uart commands */            
#define CMD_INFO_CHANNEL        0x20
#define CMD_INFO_SW_VER         0x23

/* transport commands */
#define CMD_TRANS_QUREY         0x20
#define CMD_TRANS_REPLY         0x21

void uart_trans_init(uart_port_t uart_num);
void uart_get_bell_data(char *in, uint16_t inlen, uint16_t *start, uint16_t *len);

typedef struct {
    uart_port_t uart_num;
    uint16_t recv_cnt; // reserved
    uint16_t send_cnt; 
}uart_trans_handle_t;

typedef struct {
    uint8_t seq;
    uint8_t cmd_type;
    uint8_t cmd;
    uint8_t status;
    uint16_t length;
    uint8_t data[UART_TRANS_SIZE_MAX];
} __attribute__((packed)) uart_trans_pkt_t;

extern transport_t g_uart_trans;
extern uart_trans_handle_t g_uart_handle;
extern uart_trans_pkt_t g_uart_trans_pkt;

#endif // UART_TRANSPORT_H
