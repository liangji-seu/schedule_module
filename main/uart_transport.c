#include <string.h>
#include "esp_log.h"
#include "uart_transport.h"
#include "transportcrc.h"

transport_t g_uart_trans;
uart_trans_handle_t g_uart_handle;
uart_trans_pkt_t g_uart_trans_pkt;

static int32_t uart_trans_send(intptr_t handle, uint8_t* data, int32_t length)
{
    uart_trans_handle_t* uart_handle;
    uart_handle = ( uart_trans_handle_t* )handle;
    uart_handle->send_cnt++;

    uart_write_bytes(uart_handle->uart_num, data, length);
    uart_wait_tx_done(uart_handle->uart_num, 5 / portTICK_RATE_MS);
    return 0;
}

void uart_trans_init(uart_port_t uart_num)
{
    /* init uart_handle */
    g_uart_handle.uart_num = uart_num;
    g_uart_handle.recv_cnt = 0;
    g_uart_handle.send_cnt = 0;

    /* init uart transport packet */
    memset(&g_uart_trans_pkt, 0, sizeof(g_uart_trans_pkt));

    /* init uart transport */
    ESP_LOGI("UART_TRANS_INIT", "initTransportCRC for uart");
    g_uart_trans.uplayer = &g_uart_trans;
    g_uart_trans.send = uart_trans_send;
    g_uart_trans.handle = ( intptr_t )&g_uart_handle;
    initTransportCRC(&g_uart_trans);
}

void uart_get_bell_data(char *in, uint16_t inlen, uint16_t *start, uint16_t *len)
{
    uint16_t i = 0, num_tail = 0;
    uint16_t start_tmp = 0;

    *start = 0;
    *len = 0;

    while(i < inlen) {
        num_tail = (in[i] == P_TAIL) ? (num_tail + 1) : 0;

        if (num_tail == 2) {
            /* bell data: AA AA 00 7C 20 ... 55 55 */
            if (in[start_tmp + 3] == CMD_TYPE_TRANS_BELL) {
                *start = start_tmp;
                *len = i - start_tmp + 1;
                break;
            }
            else
                start_tmp = i + 1;
        }
        i++;
    }
}
