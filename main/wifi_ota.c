#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_now.h"
#include "esp_crc.h"
#include "driver/uart.h"
#include "esp_ota_ops.h"
#include "wifi_ota.h"

static uint8_t uart_ota_data[UART_BUF_SIZE] = {0};
static uint8_t uart_ota_data_old[UART_BUF_SIZE] = {0};

void doorbell_wifi_ota_task(void *pvParameter)
{
    wifi_ota_config_t *cfg = (wifi_ota_config_t *)pvParameter;
    cfg->wifi_ota_data = &g_wifi_ota_data;
    cfg->wifi_ota_cmd = &g_wifi_ota_cmd;

    ESP_LOGI("doorbell_wifi_ota_task", "send mac:"MACSTR, MAC2STR(cfg->send_mac));
    ESP_LOGI("doorbell_wifi_ota_task", "bell mac:"MACSTR, MAC2STR(cfg->bell_mac));

    wifi_ota_data_init(cfg);
    wifi_ota_cmd_init(cfg);
    ESP_LOGI("doorbell_wifi_ota_task", "send notify to bell.");
    wifi_ota_send_cmd(cfg, WIFI_OTA_CMD_NOTIFY, 0); /* notify bell enter ota mode */

    /* waiting for bell ota begin */
    vTaskDelay(3000 / portTICK_RATE_MS);

    uint32_t bin_file_len = 0;
    uint16_t timeout = 300; /* first uart pkt need more time to wait */
    uint16_t timeout_rs = 0; /* timeout restart */
    int buf_len = 0;
    g_wifi_ota_status.pkt_cnt = 0;
    while (true) {
        memcpy((uint8_t*)uart_ota_data_old, (uint8_t*)uart_ota_data, UART_BUF_SIZE);
        buf_len = uart_read_bytes(UART_NUM_0, (uint8_t*)uart_ota_data, UART_BUF_SIZE, timeout/portTICK_RATE_MS);
        if (buf_len < 0) {
            ESP_LOGE("doorbell_wifi_ota_task", "Error: receive data error! errno=%d", errno);
            esp_restart();
        }
        else if (buf_len > 0 && memcmp(uart_ota_data, "end", 3)) {
            bin_file_len += buf_len;
            timeout_rs = 0;

            if (bin_file_len > UART_BUF_SIZE)
                timeout = 100;

            ESP_LOGI("doorbell_wifi_ota_task", "OTA recv %d, once len: %d", bin_file_len, buf_len);
            wifi_ota_send_data(cfg, uart_ota_data_old, uart_ota_data, (uint16_t)buf_len);
            g_wifi_ota_status.pkt_cnt += buf_len / WIFI_OTA_DATA_FRAME_LEN;
        }
        else if (buf_len == 3 && !memcmp(uart_ota_data, "end", 3)) {
            wifi_ota_send_cmd(cfg, WIFI_OTA_CMD_FINISH, 0);
            vTaskDelay(100 / portTICK_RATE_MS);
            break;
        }
        else {
            timeout_rs += timeout;
            if (timeout_rs >= 5000) {
                ESP_LOGE("doorbell_wifi_ota_task", "wifi ota timeout, restart system.");
                esp_restart();
            }
        }
    }
    vTaskDelay(100 / portTICK_RATE_MS);
    free (cfg);
    esp_restart();
}
