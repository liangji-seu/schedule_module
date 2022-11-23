#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_now.h"
#include "esp_log.h"
#include "esp_crc.h"
#include "espnow_doorbell.h"
#include "esp_ota_ops.h"
#include "wifi_ota.h"

wifi_ota_data_t g_wifi_ota_data;
wifi_ota_cmd_t g_wifi_ota_cmd;
wifi_ota_status_t g_wifi_ota_status = { .id_nack = 0 };
static const esp_partition_t *ota_partition = NULL;

bool wifi_ota_valid_check(uint8_t *data, uint8_t len)
{
    uint16_t crc = 0, crc_cal = 0;
    if (len != WIFI_OTA_DATA_SIZE && len != WIFI_OTA_CMD_SIZE)
        return false;

    if (len == WIFI_OTA_DATA_SIZE) {
        wifi_ota_data_t *ota_data = (wifi_ota_data_t *)data;
        crc = ota_data->crc;
        ota_data->crc = 0;
    }
    else if (len == WIFI_OTA_CMD_SIZE) {
        wifi_ota_cmd_t *ota_data = (wifi_ota_cmd_t *)data;
        crc = ota_data->crc;
        ota_data->crc = 0;
    }

    crc_cal = esp_crc16_le(UINT16_MAX, (uint8_t const *)data, len);
    return (crc_cal == crc);
}

void wifi_ota_data_init(wifi_ota_config_t *cfg)
{
    memset(&g_wifi_ota_data, 0, sizeof(wifi_ota_data_t));

    g_wifi_ota_data.head = WIFI_OTA_DATA_HEAD; 
    g_wifi_ota_data.cmd  = WIFI_OTA_CMD_DATA; 
    memcpy(&g_wifi_ota_data.mac, cfg->bell_mac, ESP_NOW_ETH_ALEN);
    g_wifi_ota_data.tail = WIFI_OTA_DATA_TAIL;
}

void wifi_ota_cmd_init(wifi_ota_config_t *cfg)
{
    memset(&g_wifi_ota_cmd, 0, sizeof(wifi_ota_cmd_t));

    g_wifi_ota_cmd.head = WIFI_OTA_DATA_HEAD; 
    g_wifi_ota_cmd.cmd  = WIFI_OTA_CMD_NOTIFY; 
    memcpy(&g_wifi_ota_cmd.mac, cfg->bell_mac, ESP_NOW_ETH_ALEN);
    g_wifi_ota_cmd.tail = WIFI_OTA_DATA_TAIL;
}

static void wifi_ota_data_prepare(uint8_t *data, uint8_t len, uint16_t id)
{
    g_wifi_ota_data.id = id;
    g_wifi_ota_data.len = len;
    memcpy(&g_wifi_ota_data.data, data, len);
    g_wifi_ota_data.crc = 0;
    g_wifi_ota_data.crc = esp_crc16_le(UINT16_MAX, (uint8_t const *)&g_wifi_ota_data, WIFI_OTA_DATA_SIZE);
}

static void wifi_ota_cmd_prepare(uint8_t cmd, uint16_t id)
{
    g_wifi_ota_cmd.cmd = cmd;
    g_wifi_ota_cmd.id = id;
    g_wifi_ota_cmd.crc = 0;
    g_wifi_ota_cmd.crc = esp_crc16_le(UINT16_MAX, (uint8_t const *)&g_wifi_ota_cmd, WIFI_OTA_CMD_SIZE);
}

void wifi_ota_send_frame(wifi_ota_config_t *cfg, uint8_t *data, uint8_t len)
{
    esp_err_t err;
    uint8_t retry = 1;
    do {
        err = esp_now_send(cfg->bell_mac, data, len);
        if (err == ESP_OK)
            break;
        ESP_LOGE("wifi_ota_send_frame", "Send error %d times.", retry);
    }while(++retry <= 5);

    if (err != ESP_OK) {
        ESP_LOGE("wifi_ota_send_frame", "wifi ota failed, restart system.");
        esp_restart();
    }
}

void wifi_ota_send_data(wifi_ota_config_t *cfg, uint8_t *old_data, uint8_t *data, uint16_t datalen)
{
    static uint16_t id = 1;

    uint8_t pkt_len;
    uint16_t offset = 0;
    uint16_t len = datalen;
    uint8_t *buf = data;
    while(true) {
        /* get nack from bell, resend the pkt */
        if (g_wifi_ota_status.id_nack != 0) {
            id = g_wifi_ota_status.id_nack;

            /* deal with boundary problem */
            if (id <= g_wifi_ota_status.pkt_cnt) {
                buf = old_data;
                len = UART_BUF_SIZE;
                ESP_LOGE("wifi_ota_send_data", "error with id %d:%d, please hold on.", id, g_wifi_ota_status.pkt_cnt);
            }

            g_wifi_ota_status.id_nack = 0;
            g_wifi_ota_status.resend_times++;
            //g_wifi_ota_data.cmd  = WIFI_OTA_CMD_RESEND; 
            offset = ((id % 20) - 1) * WIFI_OTA_DATA_FRAME_LEN;
        }

        if ((len - offset) > WIFI_OTA_DATA_FRAME_LEN) {
            pkt_len = WIFI_OTA_DATA_FRAME_LEN;
        }
        else if (len > offset) {
            pkt_len = len - offset;
        }
        else if (buf == old_data){
            offset = 0;
            buf = data;
            len = datalen;
            continue;
        }
        else {
            break;
        }

        wifi_ota_data_prepare(buf + offset, pkt_len, id);
        wifi_ota_send_frame(cfg, (uint8_t *)&g_wifi_ota_data, WIFI_OTA_DATA_SIZE);
        offset += pkt_len;
        ESP_LOGD("wifi_ota_send_data", "send pkt id %d in len %d [%d/%d]", id, pkt_len, offset, len);
        id++;
        vTaskDelay(WIFI_OTA_SEND_INTERVAL_MS / portTICK_RATE_MS);
    }
}

void wifi_ota_send_cmd(wifi_ota_config_t *cfg, uint8_t cmd, uint16_t id)
{
    wifi_ota_cmd_prepare(cmd, id);
    wifi_ota_send_frame(cfg, (uint8_t *)&g_wifi_ota_cmd, WIFI_OTA_CMD_SIZE);
}

void wifi_ota_start(esp_ota_handle_t *ota_handle)
{
    esp_err_t err;
    const esp_partition_t *configured = esp_ota_get_boot_partition();
    const esp_partition_t *running = esp_ota_get_running_partition();

    if (configured != running) {
        ESP_LOGW("wifi_ota_start", "Configured OTA boot partition at offset 0x%08x, but running from offset 0x%08x",
                 configured->address, running->address);
        ESP_LOGW("wifi_ota_start", "(This can happen if either the OTA boot data or preferred boot image become corrupted somehow.)");
    }
    ESP_LOGI("wifi_ota_start", "Running partition type %d subtype %d (offset 0x%08x)", running->type, running->subtype, running->address);
    ota_partition = esp_ota_get_next_update_partition(NULL);
    ESP_LOGI("wifi_ota_start", "Writing to partition subtype %d at offset 0x%x", ota_partition->subtype, ota_partition->address);
    assert(ota_partition != NULL);

    ESP_LOGI("wifi_ota_start", "esp_ota_begin start");
    err = esp_ota_begin(ota_partition, OTA_SIZE_UNKNOWN, ota_handle);
    ESP_LOGI("wifi_ota_start", "esp_ota_begin end");

    if (err != ESP_OK) {
        ESP_LOGE("wifi_ota_start", "esp_ota_begin failed, error=%d", err);
        esp_restart();
    }
}

void wifi_ota_end(esp_ota_handle_t ota_handle, wifi_ota_config_t *cfg)
{
    esp_err_t err;
    uint8_t retry = 0;
    uint8_t sha_256[32] = { 0 };
    if (esp_partition_get_sha256(ota_partition, sha_256) == ESP_OK)
        wifi_ota_send_cmd(cfg, WIFI_OTA_CMD_SUCCESS, 0);
    else
        wifi_ota_send_cmd(cfg, WIFI_OTA_CMD_FAIL, 0);

    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE("wifi_ota_end", "[%d]esp_ota_end failed!", retry);
        esp_restart();
    }

    err = esp_ota_set_boot_partition(ota_partition);
    if (err != ESP_OK) {
        ESP_LOGE("wifi_ota_end", "esp_ota_set_boot_partition failed! err=0x%x", err);
        esp_restart();
    }

    ESP_LOGI("wifi_ota_end", "Prepare to restart system!");
    esp_restart();
}

