/* ESPNOW doorbell */

#include <stdlib.h>
#include <time.h>
#include <string.h>
#include <assert.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_now.h"
#include "esp_crc.h"
#include "espnow_doorbell.h"
#include "driver/uart.h"
#include "esp_ota_ops.h"
#include "version.h"
#include "uart_transport.h"
#include "command.h"
#include "wifi_ota.h"
#include "callbell.h"

#define ESPNOW_MAXDELAY 512
#define ESPNOW_ROBOT_BUF_HEAD 10

#if CONFIG_ESPNOW_ENABLE_SLEEP_MODE
#define ESPNOW_WAKEUP_CMD (0xE2)
#define ESPNOW_WAKEUP_INTERVEL_MS (4)
#define ESPNOW_WAKEUP_TIME_MAX_MS (1500)
#define ESPNOW_WAKEUP_SEND_CNT_MAX (ESPNOW_WAKEUP_TIME_MAX_MS / ESPNOW_WAKEUP_INTERVEL_MS)

#define ESPNOW_WAKEUP_STRESS_TEST 0
#if ESPNOW_WAKEUP_STRESS_TEST 
#define ESPNOW_WAKEUP_STRESS_TEST_INTERVAL 7000 // unit: ms
#endif
#endif

/* channel sync time */
#define CHANNEL_SYNC_MS                 (1000)
#define CHANNEL_SYNC_INTERVAL_MS        (100)

static uint8_t resetFlashChannel = CONFIG_ESPNOW_DEFAULT_CHANNEL;
nvs_handle_t my_handle;
esp_now_peer_info_t *espnow_peer;
static bool toggle_forward = 0;
static bool flag_ota_start = 0;
bool flag_wifi_ota  = 0;
static char ota_write_data[OTA_BUF_SIZE + 1] = { 0 };

static const char *TAG = CONFIG_ESPNOW_TAG;

xQueueHandle s_doorbell_espnow_queue;
static TimerHandle_t Swtmr1_Handle = NULL;
#if CONFIG_ESPNOW_ENABLE_SLEEP_MODE
static TaskHandle_t wakeup_task_handle = NULL;
static bool flag_wakeup_success = false;
#endif
#if CONFIG_ESPNOW_ENABLE_POWER_TEST
static TaskHandle_t test_task_handle = NULL;
static uint8_t test_send_interval = 50; // unit: ms
#endif

static const uint8_t COMMAND[][2] = {
    /* BY8301 CONTROL */
    {0xA1, 0xA1}, // 0. play
    {0xA2, 0xA2}, // 1. pause
    {0xA3, 0xA3}, // 2. next song
    {0xA4, 0xA4}, // 3. prev song
    {0xA5, 0xA5}, // 4. volume up
    {0xA6, 0xA6}, // 5. volume down
    {0xA7, 0xA7}, // 6. standby or work normal
    {0xA8, 0xA8}, // 7. reset to factory
    {0xAE, 0xAE}, // 8. stop
    {0xB1, 0x10}, // 9. set volume(0-30)
    {0xB2, 0x00}, // 10. set eq(0-5:no/pop/rock/jazz/classic/bass)
    {0xB3, 0x02}, // 11. set loop mode(0-4:disk/folder/single/random/no)
    {0xC1, 0x01}, // 12. set id of song(1-255)
    {0xC2, 0x01}, // 13. check status of by8301.
    /* LED CONTOL */
    {0xD1, 0x00}, // 14. set led status(0:off, 1:on)
    {0xD2, 0x00}, // 15. set led effect(0:breathe, 1:rainbow)
    /* RECV BELL ID */
    {0xE1, 0xE1}, // 16. send bell id from bell to robot
    /* SYNC BELL CHANNEL */
    {0xE3, 0xE3}, // 17. sync wifi channel between robot and bell
#if CONFIG_ESPNOW_ENABLE_POWER_TEST
    /* For Test */
    {0xF1, 0x01}, // 18. set pwr_ctrl(0:off, 1:on)
    {0xF2, 0x01}, // 19. enter deep sleep
    {0xF3, 0x01}, // 20. test send (1~255) unit: 1ms.
    {0xF4, 0x01}, // 21. test recv (1~255) unit: 1ms.
#endif
};

static uint8_t s_doorbell_broadcast_mac[ESP_NOW_ETH_ALEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static doorbell_espnow_send_param_t * send_param_init(void);
static void doorbell_espnow_deinit(doorbell_espnow_send_param_t *send_param);
static void doorbell_espnow_bell_data_prepare(doorbell_espnow_send_param_t *send_param, uint8_t *cmd);

void heartBeat_Callback(void* parameter)
{
    uint8_t hearCmdBuf[] = {0xaa,0xaa,0x00, 0xf1, 0xe2, 0x00, 0x00, 0x00,0x4b,0xb6,0x55,0x55};
    uart_write_bytes(UART_NUM_0, (const char *)(hearCmdBuf), sizeof(hearCmdBuf));
    uart_wait_tx_done(UART_NUM_0,  50 / portTICK_RATE_MS);
}

#if CONFIG_ESPNOW_ENABLE_POWER_TEST
static void doorbell_test_send_task(void* pvParameter)
{
    doorbell_espnow_send_param_t *send_param = (doorbell_espnow_send_param_t *)pvParameter;
    while (true) {
        ESP_LOGI("test_send_callback", "Send Test Command.");
        if (esp_now_send(s_doorbell_broadcast_mac, send_param->buf_bell, send_param->len_bell) != ESP_OK) {
            ESP_LOGE(TAG, "Send error");
            //doorbell_espnow_deinit(send_param);
            //vTaskDelete(NULL);
        }
        vTaskDelay(test_send_interval / portTICK_RATE_MS);
    }
}
#endif

#if CONFIG_ESPNOW_ENABLE_SLEEP_MODE
static void doorbell_wakeup_task(void* pvParameter)
{
    uint8_t wakeup_cmd[2] = {ESPNOW_WAKEUP_CMD, ESPNOW_WAKEUP_CMD};
    uint16_t send_cnt = 0;
    doorbell_espnow_send_param_t *send_param = send_param_init();
    if (pvParameter != NULL) {
        // wakeup only one doorbell with mac addr
        memcpy(send_param->dest_mac, (uint8_t *)pvParameter, ESP_NOW_ETH_ALEN);
    }
    doorbell_espnow_bell_data_prepare(send_param, (uint8_t *)wakeup_cmd);

    while (true) {
        ESP_LOGI("doorbell_wakeup_task", "Send wakeup cmd.");
        if (esp_now_send(s_doorbell_broadcast_mac, send_param->buf_bell, send_param->len_bell) != ESP_OK) {
            ESP_LOGE("doorbell_wakeup_task", "Send wakeup cmd error");
            //doorbell_espnow_deinit(send_param);
            //vTaskDelete(NULL);
        }
        vTaskDelay(ESPNOW_WAKEUP_INTERVEL_MS / portTICK_RATE_MS);

        send_cnt++;
        if (flag_wakeup_success || send_cnt == ESPNOW_WAKEUP_SEND_CNT_MAX) {
            ESP_LOGI("doorbell_wakeup_task", "wakeup %s by send %d pkts",
                    flag_wakeup_success?"success":"fail", send_cnt);
#if ESPNOW_WAKEUP_STRESS_TEST 
            vTaskDelay(ESPNOW_WAKEUP_STRESS_TEST_INTERVAL / portTICK_RATE_MS);
            flag_wakeup_success = false;
            send_cnt = 0;
#else
            flag_wakeup_success = false;
            doorbell_espnow_deinit(send_param);
            wakeup_task_handle = NULL;
            vTaskDelete(NULL);
#endif
        }
    }
}
#endif

/* ota upgrade firmware of current esp32 module */
static void doorbell_uart_ota_task(void *pvParameter)
{
    esp_err_t err;
    esp_ota_handle_t update_handle = 0;
    const esp_partition_t *update_partition = NULL;

    ESP_LOGI(TAG, "Starting OTA example...");

    const esp_partition_t *configured = esp_ota_get_boot_partition();
    const esp_partition_t *running = esp_ota_get_running_partition();

    if (configured != running) {
        ESP_LOGW(TAG, "Configured OTA boot partition at offset 0x%08x, but running from offset 0x%08x",
                 configured->address, running->address);
        ESP_LOGW(TAG, "(This can happen if either the OTA boot data or preferred boot image become corrupted somehow.)");
    }
    ESP_LOGI(TAG, "Running partition type %d subtype %d (offset 0x%08x)", running->type, running->subtype, running->address);
    update_partition = esp_ota_get_next_update_partition(NULL);
    ESP_LOGI(TAG, "Writing to partition subtype %d at offset 0x%x", update_partition->subtype, update_partition->address);
    assert(update_partition != NULL);

    ESP_LOGI(TAG, "esp_ota_begin start");
    err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &update_handle);
    ESP_LOGI(TAG, "esp_ota_begin end");

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed, error=%d", err);
        esp_restart();
    }

    uint32_t binary_file_length = 0;
    while (true) {
        int buff_len = uart_read_bytes(UART_NUM_0, (uint8_t*)ota_write_data, OTA_BUF_SIZE, 5/portTICK_RATE_MS);

        if (buff_len < 0) {
            ESP_LOGE(TAG, "Error: receive data error! errno=%d", errno);
            esp_restart();
        }
        else if ( buff_len > 0 && memcmp(ota_write_data, "end", 3) ) {
            err = esp_ota_write(update_handle, (const void *)ota_write_data, buff_len);
            vTaskDelay(1 / portTICK_RATE_MS);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Error: esp_ota_write failed! err=0x%x", err);
                esp_restart();
            }
            binary_file_length += buff_len;
  
            ESP_LOGE(TAG, "OTA Writed %d, once length: %d", binary_file_length,buff_len);

        }
        else if (buff_len == 3 && !memcmp(ota_write_data, "end", 3)) {
            printf("ota get data end, device will restart\n");
            break;
        }
    }

    ESP_LOGI(TAG, "Total Write binary data length : %d", binary_file_length);
    if (esp_ota_end(update_handle) != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end failed!");
        esp_restart();
    }

    err = esp_ota_set_boot_partition(update_partition);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed! err=0x%x", err);
        esp_restart();
    }

    ESP_LOGI(TAG, "Prepare to restart system!");
    esp_restart();
    return;
}

/* WiFi should start before using ESPNOW */
static void doorbell_wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK( esp_wifi_init(&cfg) );
    ESP_ERROR_CHECK( esp_wifi_set_storage(WIFI_STORAGE_RAM) );
    ESP_ERROR_CHECK( esp_wifi_set_mode(ESPNOW_WIFI_MODE) );
    ESP_ERROR_CHECK( esp_wifi_start());
    if(resetFlashChannel == 0)
        resetFlashChannel = CONFIG_ESPNOW_DEFAULT_CHANNEL;
    else
        resetFlashChannel = (resetFlashChannel>13)?13:resetFlashChannel; 
    esp_wifi_set_channel(resetFlashChannel, WIFI_SECOND_CHAN_NONE);

#if CONFIG_ESPNOW_ENABLE_LONG_RANGE
    ESP_ERROR_CHECK( esp_wifi_set_protocol(ESPNOW_WIFI_IF, WIFI_PROTOCOL_11B|WIFI_PROTOCOL_11G|WIFI_PROTOCOL_11N|WIFI_PROTOCOL_LR) );
#endif
}

/* ESPNOW sending or receiving callback function is called in WiFi task.
 * Users should not do lengthy operations from this task. Instead, post
 * necessary data to a queue and handle it from a lower priority task. */
static void doorbell_espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    doorbell_espnow_event_t evt;
    doorbell_espnow_event_send_cb_t *send_cb = &evt.info.send_cb;

    if (mac_addr == NULL) {
        ESP_LOGE(TAG, "Send cb arg error");
        return;
    }

    if (flag_wifi_ota)
        return;

    evt.id = DOORBELL_ESPNOW_SEND_CB;
    memcpy(send_cb->mac_addr, mac_addr, ESP_NOW_ETH_ALEN);
    send_cb->status = status;
    if (xQueueSend(s_doorbell_espnow_queue, &evt, ESPNOW_MAXDELAY) != pdTRUE) {
        ESP_LOGW(TAG, "Send send queue fail");
    }
}

static void doorbell_espnow_recv_cb(const uint8_t *mac_addr, const uint8_t *data, int len)
{
    doorbell_espnow_event_t evt;
    doorbell_espnow_event_recv_cb_t *recv_cb = &evt.info.recv_cb;

    if (mac_addr == NULL || data == NULL || len <= 0) {
        ESP_LOGE(TAG, "Receive cb arg error");
        return;
    }

    evt.id = DOORBELL_ESPNOW_RECV_CB;
    memcpy(recv_cb->mac_addr, mac_addr, ESP_NOW_ETH_ALEN);
    recv_cb->data = malloc(len);
    if (recv_cb->data == NULL) {
        ESP_LOGE(TAG, "Malloc receive data fail");
        return;
    }

    if(data[0]==0xaa && data[1]==0xaa)
        recv_cb->from = ESPNOW_RECV_FROM_DOORBELL;
    else
        recv_cb->from = ESPNOW_RECV_FROM_ROBOT;

    memcpy(recv_cb->data, data, len);
    recv_cb->data_len = len;
    if (xQueueSend(s_doorbell_espnow_queue, &evt, ESPNOW_MAXDELAY) != pdTRUE) {
        ESP_LOGW(TAG, "Send receive queue fail");
        free(recv_cb->data);
    }
}

/* Parse received ESPNOW data from robot. */
int doorbell_espnow_robot_data_parse(uint8_t *data, uint16_t data_len, uint8_t *state)
{
    doorbell_espnow_robot_data_t *buf = (doorbell_espnow_robot_data_t *)data;
    uint16_t crc, crc_cal = 0;

    if (data_len < sizeof(doorbell_espnow_robot_data_t)) {
        // ESP_LOGE(TAG, "Receive ESPNOW data too short, len:%d", data_len);
        return -1;
    }

    *state = buf->state;
    crc = buf->crc;
    buf->crc = 0;
    crc_cal = esp_crc16_le(UINT16_MAX, (uint8_t const *)buf, data_len);

    if (crc_cal == crc) {
        return buf->type;
    }

    return -1;
}

/* Parse received ESPNOW data. */
doorbell_espnow_recv_code_t doorbell_espnow_bell_data_parse(uint8_t *data, uint16_t data_len, uint8_t *magic)
{
    doorbell_espnow_bell_data_t *buf = (doorbell_espnow_bell_data_t *)data;
    uint16_t crc, crc_cal = 0;

    if (data_len < sizeof(doorbell_espnow_bell_data_t)) {
        ESP_LOGE(TAG, "Receive ESPNOW data too short, len:%d", data_len);
        return -1;
    }
    else if ((data[2] & 0xF0) == WIFI_OTA_CMD_DATA)
        return DOORBELL_ESPNOW_RECV_BELL_OTA_DATA;
    else if (data_len > 20) {
        /* transport crc data */
        return DOORBELL_ESPNOW_RECV_TRANS_DATA;
    }

    printf("recv:");
    for (int i=0;i<data_len;i++)
        printf("%02x ",data[i]);
    printf("\n");

    *magic = buf->magic;
    crc = buf->crc;
    buf->crc = 0;
    crc_cal = esp_crc16_le(UINT16_MAX, (uint8_t const *)buf, data_len);

    if (crc_cal != crc) 
        return DOORBELL_ESPNOW_RECV_BAD_CRC;

    if (buf->cmd[0] == 0x00) { // Recv ACK packet
#if CONFIG_ESPNOW_ENABLE_SLEEP_MODE
        if (buf->cmd[1] == ESPNOW_WAKEUP_CMD && wakeup_task_handle)
            flag_wakeup_success = true;
#endif
        return DOORBELL_ESPNOW_RECV_ACK;
    }
    else if (!memcmp(buf->cmd, COMMAND[CMD_BELL_ID], 2))
        return DOORBELL_ESPNOW_RECV_BELL_ID;
    else if (!memcmp(buf->cmd, COMMAND[CMD_BELL_CHANNEL], 2))
        return DOORBELL_ESPNOW_RECV_BELL_CHANNEL;
    return DOORBELL_ESPNOW_RECV_DATA;
}

/* Prepare ESPNOW robot data to be send. */
void doorbell_espnow_robot_data_prepare(doorbell_espnow_send_param_t *send_param)
{
    doorbell_espnow_robot_data_t *buf = (doorbell_espnow_robot_data_t *)send_param->buf_robot;

    assert(send_param->len_robot >= sizeof(doorbell_espnow_robot_data_t));

    buf->type = DOORBELL_ESPNOW_DATA_BROADCAST;
    buf->state = send_param->state;
    buf->crc = 0;
    buf->crc = esp_crc16_le(UINT16_MAX, (uint8_t const *)buf, send_param->len_robot);
}

/* Prepare ESPNOW bell data to be send. */
static void doorbell_espnow_bell_data_prepare(doorbell_espnow_send_param_t *send_param, uint8_t *cmd)
{
    doorbell_espnow_bell_data_t *buf = (doorbell_espnow_bell_data_t *)send_param->buf_bell;

    assert(send_param->len_bell >= sizeof(doorbell_espnow_bell_data_t));

    buf->head = 0xAAAA;
    buf->cmd[0] = cmd[0];
    buf->cmd[1] = cmd[1];
    memcpy(buf->mac, send_param->dest_mac, ESP_NOW_ETH_ALEN);
    buf->magic = send_param->magic;
    buf->crc = 0;
    buf->tail = 0x5555;
    buf->crc = esp_crc16_le(UINT16_MAX, (uint8_t const *)buf, send_param->len_bell);
}

esp_err_t doorbell_espnow_bell_send_ack(doorbell_espnow_send_param_t *send_param, doorbell_espnow_event_recv_cb_t *recv_cb, espnow_ack_type_t ack_type)
{
    doorbell_espnow_bell_data_t *buf = (doorbell_espnow_bell_data_t *)recv_cb->data;
    uint8_t cmd[2] = {0};

    assert(send_param->len_bell >= sizeof(doorbell_espnow_bell_data_t));

    switch (ack_type) {
        case ESPNOW_ACK_CHANNEL:
            cmd[0] = CMD_REPLY_CHANNEL;
            cmd[1] = resetFlashChannel;
            break;
        case ESPNOW_ACK_DEFAULT:
        default:
            cmd[1] = buf->cmd[1];
            break;
    }
    memcpy(send_param->dest_mac, recv_cb->mac_addr, ESP_NOW_ETH_ALEN);
    doorbell_espnow_bell_data_prepare(send_param, cmd);

    ESP_LOGI(TAG, "Send ACK to device: "MACSTR, MAC2STR(send_param->dest_mac));
    if (esp_now_send(s_doorbell_broadcast_mac, send_param->buf_bell, send_param->len_bell) != ESP_OK) {
        ESP_LOGE(TAG, "Send error");
        doorbell_espnow_deinit(send_param);
        return ESP_FAIL;
    }

    return ESP_OK;
}

static void doorbell_wifi_ota_data_parse(uint8_t *data, uint8_t len)
{
    //print_bytes("[wifi ota]: ", data, len);
    if (!wifi_ota_valid_check(data, len)) {
        ESP_LOGE("wifi ota", "wifi_ota_valid_check fail.");
        return;
    }

    wifi_ota_cmd_t *ota_data = (wifi_ota_cmd_t *)data;
    if (ota_data->cmd == WIFI_OTA_CMD_READY)
        printf("[wifi ota]: bell esp_ota_begin end\n");
    else if (ota_data->cmd == WIFI_OTA_CMD_ACK)
        printf("[wifi ota]: bell ota ack_id:%d\n", ota_data->id);
    else if (ota_data->cmd == WIFI_OTA_CMD_NACK) {
        ESP_LOGE("wifi ota", "bell get ota data fail of id: %d", ota_data->id);
        g_wifi_ota_status.id_nack = ota_data->id;
    }
    else if (ota_data->cmd == WIFI_OTA_CMD_FINISH)
        printf("[wifi ota]: bell get ota data end.\n");
    else if (ota_data->cmd == WIFI_OTA_CMD_SUCCESS)
        printf("[wifi ota]: bell ota success.\n");
    else if (ota_data->cmd == WIFI_OTA_CMD_FAIL)
        printf("[wifi ota]: bell ota failed.\n");
}

static void doorbell_espnow_task(void *pvParameter)
{
    doorbell_espnow_event_t evt;
    uint8_t recv_magic = 0;
    uint8_t recv_state = 0;
    doorbell_espnow_recv_code_t ret;

    /* Start sending broadcast ESPNOW data. */
    doorbell_espnow_send_param_t *send_param = (doorbell_espnow_send_param_t *)pvParameter;
    ESP_LOGI(TAG, "Start sending broadcast data with magic number:%02x", send_param->magic);

    /*
    doorbell_espnow_bell_data_prepare(send_param, (uint8_t *)COMMAND[CMD_PLAY]);
    if (esp_now_send(s_doorbell_broadcast_mac, send_param->buf_bell, send_param->len_bell) != ESP_OK) {
        ESP_LOGE(TAG, "Send error");
        doorbell_espnow_deinit(send_param);
        vTaskDelete(NULL);
    }
    */

    while (xQueueReceive(s_doorbell_espnow_queue, &evt, portMAX_DELAY) == pdTRUE) {
        switch (evt.id) {
            case DOORBELL_ESPNOW_SEND_CB: 
            {
                break;
            }
            case DOORBELL_ESPNOW_RECV_CB:
            {
                doorbell_espnow_event_recv_cb_t *recv_cb = &evt.info.recv_cb;
                if (recv_cb->from == ESPNOW_RECV_FROM_ROBOT && !toggle_forward) {
                    if(doorbell_espnow_robot_data_parse(recv_cb->data, recv_cb->data_len, &recv_state) == DOORBELL_ESPNOW_DATA_BROADCAST) {
                        if ((recv_cb->data_len >= 11) && (recv_state == 1)) {
                            uart_write_bytes(UART_NUM_0, (const char *)(recv_cb->data + ESPNOW_ROBOT_BUF_HEAD), recv_cb->data_len - ESPNOW_ROBOT_BUF_HEAD);
                            uart_wait_tx_done(UART_NUM_0, 5 / portTICK_RATE_MS);
                        }
                    }
                }
                else if (recv_cb->from == ESPNOW_RECV_FROM_DOORBELL) {
                    ret = doorbell_espnow_bell_data_parse(recv_cb->data, recv_cb->data_len, &recv_magic);
                    switch(ret) {
                        case DOORBELL_ESPNOW_RECV_ACK:
                            ESP_LOGI(TAG, "Receive ACK from: "MACSTR", len: %d", MAC2STR(recv_cb->mac_addr), recv_cb->data_len);
                            break;
                        case DOORBELL_ESPNOW_RECV_DATA:
                            ESP_LOGI(TAG, "Receive DATA from: "MACSTR", len: %d", MAC2STR(recv_cb->mac_addr), recv_cb->data_len);
                            doorbell_espnow_bell_send_ack(send_param, recv_cb, ESPNOW_ACK_DEFAULT);
                            break;
                        case DOORBELL_ESPNOW_RECV_BELL_CHANNEL:
                            ESP_LOGI(TAG, "Reply channel info to device: "MACSTR, MAC2STR(send_param->dest_mac));
                            doorbell_espnow_bell_send_ack(send_param, recv_cb, ESPNOW_ACK_CHANNEL);
                            break;
                        case DOORBELL_ESPNOW_RECV_BELL_ID:
                        {
                            char buf[32] = {0};
                            snprintf(buf, sizeof(buf), "recv bell id: "MACSTR, MAC2STR(recv_cb->mac_addr));
                            uart_write_bytes(UART_NUM_0, buf, strlen(buf));
                            uart_wait_tx_done(UART_NUM_0, 5 / portTICK_RATE_MS);
                        }
                            break;
                        case DOORBELL_ESPNOW_RECV_BELL_OTA_DATA:
                            if (flag_wifi_ota)
                                doorbell_wifi_ota_data_parse(recv_cb->data, recv_cb->data_len);
                            break;
                        default:
                            callbell_espnow_data_parse(recv_cb->data, recv_cb->data_len);
                            uart_write_bytes(UART_NUM_0, recv_cb->data, recv_cb->data_len);
                            uart_wait_tx_done(UART_NUM_0, 5 / portTICK_RATE_MS);
                            break;
                    }
                }
                free(recv_cb->data);
                break;
            }
            default:
                break;
        }

        if (flag_ota_start)
            break;
    }
    doorbell_espnow_deinit(send_param);
    vTaskDelete(NULL);
}

static esp_err_t doorbell_espnow_init(doorbell_espnow_send_param_t *send_param)
{
    s_doorbell_espnow_queue = xQueueCreate(ESPNOW_QUEUE_SIZE, sizeof(doorbell_espnow_event_t));
    if (s_doorbell_espnow_queue == NULL) {
        ESP_LOGE(TAG, "Create mutex fail");
        return ESP_FAIL;
    }

    /* Initialize ESPNOW and register sending and receiving callback function. */
    ESP_ERROR_CHECK( esp_now_init() );
    ESP_ERROR_CHECK( esp_now_register_send_cb(doorbell_espnow_send_cb) );
    ESP_ERROR_CHECK( esp_now_register_recv_cb(doorbell_espnow_recv_cb) );

    /* Set primary master key. */
    ESP_ERROR_CHECK( esp_now_set_pmk((uint8_t *)CONFIG_ESPNOW_PMK) );

    /* Add broadcast peer information to peer list. */
    espnow_peer = malloc(sizeof(esp_now_peer_info_t));
    if (espnow_peer == NULL) {
        ESP_LOGE(TAG, "Malloc peer information fail");
        vSemaphoreDelete(s_doorbell_espnow_queue);
        esp_now_deinit();
        return ESP_FAIL;
    }
    memset(espnow_peer, 0, sizeof(esp_now_peer_info_t));
    espnow_peer->channel = resetFlashChannel;
    espnow_peer->ifidx = ESPNOW_WIFI_IF;
    espnow_peer->encrypt = false;
    memcpy(espnow_peer->peer_addr, s_doorbell_broadcast_mac, ESP_NOW_ETH_ALEN);
    ESP_ERROR_CHECK( esp_now_add_peer(espnow_peer) );
    //free(espnow_peer);

    //vTaskDelay(5000 / portTICK_RATE_MS);
    xTaskCreate(doorbell_espnow_task, "doorbell_espnow_task", 4096, send_param, 4, NULL);

    return ESP_OK;
}

static void doorbell_espnow_deinit(doorbell_espnow_send_param_t *send_param)
{
    free(espnow_peer);
    free(send_param->buf_robot);
    free(send_param->buf_bell);
    free(send_param->buf_callbell);
    free(send_param);
    //vSemaphoreDelete(s_doorbell_espnow_queue);
    //esp_now_deinit();
}

void print_bytes(char *prefix, uint8_t *data, uint8_t len)
{
    printf(prefix);
    for (int i = 0; i < len; i++)
        printf("%02x ", data[i]);
    printf("\n");
}

static void doorbell_espnow_forward(doorbell_espnow_send_param_t *send_param, send_type_t type) {
    esp_err_t ret;
    uint8_t sendErrNs = 0;
    esp_now_peer_num_t peer_num;
    esp_now_get_peer_num(&peer_num);
    if(type == TYPE_MULTICAST && peer_num.total_num <= 1){
        //no callbell or netgate found, not send this callbell bag, no need to forward
        return;
    }

    do {
        print_bytes("espnow send: ", send_param->buf_robot, send_param->len_robot);
        ret = esp_now_send((type==TYPE_BROADCAST)?s_doorbell_broadcast_mac:NULL,
                send_param->buf_robot, send_param->len_robot);
        if (ret == ESP_OK)
            break;
        else {
            printf("send data in xQueue fail times: %d", sendErrNs);
            vTaskDelay(send_param->delay / portTICK_RATE_MS);
        }
    } while (++sendErrNs < 5);

    if(sendErrNs == 5) {
        ESP_LOGE(TAG, "send espnow data error");
        doorbell_espnow_deinit(send_param);
        esp_restart();
    }
}

/*
 * Description: initial wifi ota
 * mac: mac addr of bell, get from uart command
 */
static void wifi_ota_init(uint8_t *mac)
{
    wifi_ota_config_t *cfg = malloc(sizeof(wifi_ota_config_t));
    if (cfg == NULL) {
        ESP_LOGE(TAG, "Malloc wifi ota config fail");
        esp_restart();
    }

    flag_wifi_ota = 1;
    toggle_forward = 1;
    memcpy(cfg->send_mac, s_doorbell_broadcast_mac, ESP_NOW_ETH_ALEN);
    memcpy(cfg->bell_mac, mac, ESP_NOW_ETH_ALEN);

    if (!esp_now_is_peer_exist(mac)) {
        memcpy(espnow_peer->peer_addr, mac, ESP_NOW_ETH_ALEN);
        ESP_ERROR_CHECK( esp_now_add_peer(espnow_peer) );
    }

    xTaskCreate(doorbell_wifi_ota_task, "doorbell_wifi_ota_task", 8192, cfg, 5, NULL);
}

int8_t doorbell_uart_robot_data_parse(doorbell_espnow_send_param_t *send_param, char *buf, uint16_t uartlen)
{
    int8_t cmd_id = -1; // just flag of commands, value is not important

    if (!memcmp(buf, "get version", 11)) {
        cmd_id = CMD_GET_VERSION;

        uart_write_bytes(UART_NUM_0, (const char *)(VERSION), strlen(VERSION));
        uart_wait_tx_done(UART_NUM_0,  50 / portTICK_RATE_MS);

        /* send version with transportcrc protocol */
        g_uart_trans_pkt.cmd_type = CMD_TYPE_INFO;
        g_uart_trans_pkt.cmd = CMD_INFO_SW_VER;
        g_uart_trans_pkt.length = strlen(VERSION);
        memcpy(g_uart_trans_pkt.data, (const char *)(VERSION),
               g_uart_trans_pkt.length);
        g_uart_trans.sendFrame(&g_uart_trans, (uint8_t *)&g_uart_trans_pkt,
                               g_uart_trans_pkt.length+UART_TRANS_HEADER_SIZE);
    }
    else if (!memcmp(buf, "get channel", 11)) {
        cmd_id = CMD_GET_CHANNEL;

        char channel[3] = {0};
        itoa(resetFlashChannel, channel, 10);

        uart_write_bytes(UART_NUM_0, (const char *)(channel), strlen(channel));
        uart_wait_tx_done(UART_NUM_0,  50 / portTICK_RATE_MS);

        /* send channel with transportcrc protocol */
        g_uart_trans_pkt.cmd_type = CMD_TYPE_INFO;
        g_uart_trans_pkt.cmd = CMD_INFO_CHANNEL;
        g_uart_trans_pkt.length = strlen(channel);
        memcpy(g_uart_trans_pkt.data, (const char *)(channel),
               g_uart_trans_pkt.length);
        g_uart_trans.sendFrame(&g_uart_trans, (uint8_t *)&g_uart_trans_pkt,
                               g_uart_trans_pkt.length+UART_TRANS_HEADER_SIZE);
    }
    else if (!memcmp(buf, "get heart", 9)) {
        cmd_id = CMD_GET_HEART;

        if (Swtmr1_Handle)
            return cmd_id;

        Swtmr1_Handle = xTimerCreate(
            (const char *)"AutoReloadTimer",
            pdMS_TO_TICKS(1000),
            (UBaseType_t)pdTRUE,
            (void *)1,
            heartBeat_Callback);

        if (Swtmr1_Handle == NULL) {
            printf("xTimerCreate() is NULL\n");
            esp_restart();
        }
        xTimerStart(Swtmr1_Handle, 10);
    }
    else if (!memcmp(buf, "channel ", 8)) {
        cmd_id = CMD_SET_CHANNEL;
        
        int channel = atoi((char *)(buf+8));
        if (channel == resetFlashChannel) {
            ESP_LOGI(TAG, "current already in channel %d", channel);
            return cmd_id;
        }

        resetFlashChannel = (channel > 13)?13:channel;
        
        ESP_LOGI(TAG, "send cmd to bell to sync wifi channel %d", resetFlashChannel);
        uint8_t cmd[2] = {COMMAND[CMD_BELL_CHANNEL][0], resetFlashChannel};

        memcpy(send_param->dest_mac, s_doorbell_broadcast_mac, ESP_NOW_ETH_ALEN);
        doorbell_espnow_bell_data_prepare(send_param, cmd);
        if (esp_now_send(s_doorbell_broadcast_mac, send_param->buf_bell, send_param->len_bell) != ESP_OK) {
            ESP_LOGE(TAG, "Send error");
        }
        /* sync channel with callbell related devices */
        for (int i = 0; i < (CHANNEL_SYNC_MS / CHANNEL_SYNC_INTERVAL_MS) ;i++) {
            ESP_LOGI(TAG, "sync wifi channel %d in %d times", resetFlashChannel, i);
            if (esp_now_send(NULL, send_param->buf_bell, send_param->len_bell) != ESP_OK) {
                ESP_LOGE(TAG, "Send error");
            }
            vTaskDelay(CHANNEL_SYNC_INTERVAL_MS / portTICK_RATE_MS);
        }

        nvs_set_u8(my_handle, "reset_nvs", resetFlashChannel);
        vTaskDelay(50 / portTICK_RATE_MS);
        esp_restart(); // change channel need restart
    }
    else if (!memcmp(buf, "reboot", 6)) {
        cmd_id = CMD_REBOOT;
        esp_restart();
    }
    else if (!memcmp(buf, "toggle forward", 15)) {
        cmd_id = CMD_TOGGLE_FORWARD;
        toggle_forward = !toggle_forward;
    }
    else if (!memcmp(buf, "ota start", 9)) {
        cmd_id = CMD_OTA_START;
        flag_ota_start = 1;

        ESP_ERROR_CHECK( esp_now_unregister_send_cb() );
        ESP_ERROR_CHECK( esp_now_unregister_recv_cb() );

        xTaskCreate(doorbell_uart_ota_task, "doorbell_uart_ota_task", 8192, NULL, 5, NULL);
    }
    else if (!memcmp(buf, "wifi ota ", 9)) {
        cmd_id = CMD_WIFI_OTA;

        if (uartlen < 26) {
            ESP_LOGE("doorbell_uart_robot_data_parse", "mac of wifi ota incorrect!");
            return cmd_id;
        }

        /* get mac addr from strings: wifi ota ff:ff:ff:ff:ff:ff */
        uint8_t mac[ESP_NOW_ETH_ALEN] = {0};
        sscanf(buf + 9, "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx", mac, &mac[1], &mac[2], &mac[3], &mac[4], &mac[5]);
        wifi_ota_init(mac);
    }
    else if (!memcmp(buf, "clear maclist", 13)) {
        nvs_clear_mac_list();
    }
    else if (!memcmp(buf, "print maclist", 13)) {
        nvs_print_mac_list();
    }
    else {
        cmd_id = CMD_FORWARD;

        /* forwarding data from uart to wifi with espnow */
        if (uartlen > (CONFIG_ESPNOW_SEND_ROBOT_LEN - ESPNOW_ROBOT_BUF_HEAD))
            uartlen = CONFIG_ESPNOW_SEND_ROBOT_LEN - ESPNOW_ROBOT_BUF_HEAD;
        send_param->len_robot = ESPNOW_ROBOT_BUF_HEAD + uartlen;
        send_param->state = 1;

        memset(send_param->buf_robot, 0, send_param->len_robot);
        memcpy(send_param->buf_robot + ESPNOW_ROBOT_BUF_HEAD, buf, uartlen);
        doorbell_espnow_robot_data_prepare(send_param);

        uint16_t start, buf_len;
        uart_get_bell_data(buf, uartlen, &start, &buf_len);
        if (!buf_len) {
            /* forwading schedule data */
            doorbell_espnow_forward(send_param, TYPE_BROADCAST);
            return cmd_id;
        }

        /* parse doorbell data or callbell data */
        if (buf[start + CALLBELL_DEV_ID_INDEX] == CALLBELL_DEV_ID) {
            if (buf[start + CALLBELL_TOPIC_INDEX] == CALLBELL_TOPIC_REGISTER) {
                /* forwarding callbell register data */
                callbell_register(send_param, TYPE_MULTICAST);
            }
            else {
                /* forwarding callbell data */
                send_param->len_robot = buf_len;
                memcpy(send_param->buf_robot, buf + start, buf_len);
                doorbell_espnow_forward(send_param, TYPE_MULTICAST);
            }
        }
        else {
            /* forwarding doorbell data */
            send_param->len_robot = buf_len;
            memcpy(send_param->buf_robot, buf + start, buf_len);
            doorbell_espnow_forward(send_param, TYPE_BROADCAST);
        }
    }

    return cmd_id;
}

int8_t doorbell_uart_bell_data_parse(doorbell_espnow_send_param_t *send_param, char *buf)
{
    int8_t cmd_id = -1;
    uint8_t cmd[2] = {0};

    if (!memcmp(buf, "play", 4))
        cmd_id = CMD_PLAY;
    else if (!memcmp(buf, "pause", 5))
        cmd_id = CMD_PAUSE;
    else if (!memcmp(buf, "next song", 9))
        cmd_id = CMD_NEXT_SONG;
    else if (!memcmp(buf, "prev song", 9))
        cmd_id = CMD_PREV_SONG;
    else if (!memcmp(buf, "volume up", 9))
        cmd_id = CMD_VOLUME_UP;
    else if (!memcmp(buf, "volume down", 11))
        cmd_id = CMD_VOLUME_DOWN;
    else if (!memcmp(buf, "standby", 7) || !memcmp(buf, "wake up", 7))
        cmd_id = CMD_STANDBY;
    else if (!memcmp(buf, "reset", 5))
        cmd_id = CMD_RESET;
    else if (!memcmp(buf, "stop", 4))
        cmd_id = CMD_STOP;
    else if (!memcmp(buf, "set volume ", 11)) {
        cmd_id = CMD_SET_VOLUME;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+11));
        if (cmd[1]>30)
            cmd[1] = 30;
    }
    else if (!memcmp(buf, "set eq ", 7)) {
        cmd_id = CMD_SET_EQ;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+7));
        if (cmd[1]>5)
            cmd[1] = 5;
    }
    else if (!memcmp(buf, "set loop ", 9)) {
        cmd_id = CMD_SET_LOOP;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+9));
        if (cmd[1]>4)
            cmd[1] = 4;
    }
    else if (!memcmp(buf, "set songid ", 11)) {
        cmd_id = CMD_SET_SONGID;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+11));
    }
    else if (!memcmp(buf, "check ", 6)) {
        unsigned int tmp = 0;
        cmd_id = CMD_CHECK_STATUS;
        cmd[0] = COMMAND[cmd_id][0];
        sscanf((char *)(buf+6), "%x", &tmp);
        cmd[1] = tmp;
    }
    else if (!memcmp(buf, "led status ", 11)) {
        cmd_id = CMD_SET_LED_STATUS;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+11));
    }
    else if (!memcmp(buf, "led effect ", 11)) {
        cmd_id = CMD_SET_LED_EFFECT;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+11));
    }
#if CONFIG_ESPNOW_ENABLE_POWER_TEST
    else if (!memcmp(buf, "set pwr_ctrl ", 13)) {
        cmd_id = CMD_SET_PWR_CTRL;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+13));
    }
    else if (!memcmp(buf, "enter sleep ", 12)) {
        cmd_id = CMD_ENTER_SLEEP;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+12));
    }
    else if (!memcmp(buf, "test send ", 10)) {
        cmd_id = CMD_TEST_SEND;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+10));
        cmd[1] = (cmd[1]==0)?1:cmd[1];
    }
    else if (!memcmp(buf, "test recv ", 10)) {
        cmd_id = CMD_TEST_RECV;
        cmd[0] = COMMAND[cmd_id][0];
        cmd[1] = atoi((char *)(buf+10));
        cmd[1] = (cmd[1]==0)?1:cmd[1];
    }
    else if (!memcmp(buf, "test stop", 9)) {
        cmd_id = CMD_TEST_STOP;
        if (test_task_handle)
            vTaskDelete(test_task_handle);
        test_task_handle = NULL;
        return cmd_id;
    }
#endif
#if CONFIG_ESPNOW_ENABLE_SLEEP_MODE
    else if (!memcmp(buf, "wakeup bell", 11))
        cmd_id = CMD_WAKEUP_BELL;
#endif

    if (cmd_id == -1)
        return cmd_id;

    memcpy(send_param->dest_mac, s_doorbell_broadcast_mac, ESP_NOW_ETH_ALEN);

    if (cmd_id <= CMD_STOP)
        doorbell_espnow_bell_data_prepare(send_param, (uint8_t *)COMMAND[cmd_id]);
#if CONFIG_ESPNOW_ENABLE_POWER_TEST
    else if(cmd_id == CMD_TEST_SEND) {
        if (test_task_handle)
            return cmd_id;
        doorbell_espnow_bell_data_prepare(send_param, (uint8_t *)cmd);
        test_send_interval = cmd[1];
        xTaskCreate(doorbell_test_send_task, "doorbell_test_send_task", 2048, send_param, 3, &test_task_handle);
    }
#endif
#if CONFIG_ESPNOW_ENABLE_SLEEP_MODE
    else if (cmd_id == CMD_WAKEUP_BELL) {
        if (wakeup_task_handle)
            return cmd_id;
        xTaskCreate(doorbell_wakeup_task, "doorbell_wakeup_task", 2048, NULL, 3, &wakeup_task_handle);
    }
#endif
    else
        doorbell_espnow_bell_data_prepare(send_param, (uint8_t *)cmd);

    ESP_LOGI(TAG, "Send command: %s", buf);
    if (esp_now_send(s_doorbell_broadcast_mac, send_param->buf_bell, send_param->len_bell) != ESP_OK) {
        ESP_LOGE(TAG, "Send error");
        doorbell_espnow_deinit(send_param);
        vTaskDelete(NULL);
    }

    return cmd_id;
}

void doorbell_uart_task(void *pvParameter)
{
    doorbell_espnow_send_param_t *send_param = (doorbell_espnow_send_param_t *)pvParameter;
    char buf[BUF_SIZE] = {0};
    uint16_t uartlen = 0;
    int8_t cmd_id = -1;

    while(true) {
        memset(buf, 0, sizeof(buf));
        uartlen = uart_read_bytes(UART_NUM_0, buf, BUF_SIZE, 5 / portTICK_RATE_MS); 
        if(uartlen) {
            ESP_LOGI(TAG, "recv(%d): %s", uartlen, buf);

            cmd_id = doorbell_uart_bell_data_parse(send_param, buf);
            if(cmd_id != -1)
                continue;

            doorbell_uart_robot_data_parse(send_param, buf, uartlen);
        }
        else
            vTaskDelay(50 / portTICK_RATE_MS);

        if (flag_ota_start || flag_wifi_ota)
           break;
    }
    ESP_LOGW("doorbell_uart_task", "End of uart task.");
    vTaskDelete(NULL);
}

void doorbell_uart_init(doorbell_espnow_send_param_t *send_param) {
    ESP_LOGI(TAG, "enable uart %d for robot", UART_NUM_0);
    uart_config_t uart_config = {
        .baud_rate = 115200*8,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uart_config));
    ESP_ERROR_CHECK( uart_set_pin( UART_NUM_0, UART_PIN_NO_CHANGE,
                UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, BUF_SIZE, 0, 0, NULL, 0));

    /* init uart transport */
    uart_trans_init(UART_NUM_0);

    xTaskCreate(doorbell_uart_task, "doorbell_uart_task", 4096, send_param, 4, NULL);
}

static doorbell_espnow_send_param_t * send_param_init(void)
{
    doorbell_espnow_send_param_t *send_param = NULL;

    /* Initialize sending parameters. */
    send_param = malloc(sizeof(doorbell_espnow_send_param_t));
    memset(send_param, 0, sizeof(doorbell_espnow_send_param_t));
    if (send_param == NULL) {
        ESP_LOGE(TAG, "Malloc send parameter fail");
        esp_restart();
    }
    send_param->magic = CONFIG_ESPNOW_MAGIC_NUMBER;
    send_param->delay = CONFIG_ESPNOW_SEND_DELAY;
    send_param->len_robot = CONFIG_ESPNOW_SEND_ROBOT_LEN;
    send_param->buf_robot = malloc(CONFIG_ESPNOW_SEND_ROBOT_LEN);
    if (send_param->buf_robot == NULL) {
        ESP_LOGE(TAG, "Malloc send buffer for robot fail");
        free(send_param);
        esp_restart();
    }
    send_param->len_bell = CONFIG_ESPNOW_SEND_BELL_LEN;
    send_param->buf_bell = malloc(CONFIG_ESPNOW_SEND_BELL_LEN);
    if (send_param->buf_bell == NULL) {
        ESP_LOGE(TAG, "Malloc send buffer for bell fail");
        free(send_param);
        esp_restart();
    }
    send_param->len_callbell = CONFIG_ESPNOW_SEND_ROBOT_LEN;
    send_param->buf_callbell = malloc(CONFIG_ESPNOW_SEND_ROBOT_LEN);
    if (send_param->buf_callbell == NULL) {
        ESP_LOGE(TAG, "Malloc send buffer for robot fail");
        free(send_param);
        esp_restart();
    }
    memcpy(send_param->dest_mac, s_doorbell_broadcast_mac, ESP_NOW_ETH_ALEN);

    ESP_ERROR_CHECK(esp_read_mac(send_param->src_mac, ESP_MAC_WIFI_STA));
    ESP_LOGI(TAG, "MAC ADDR of current device: "MACSTR, MAC2STR(send_param->src_mac));

    return send_param;
}

static void doorbell_nvs_init(void)
{
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK( nvs_flash_erase() );
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK( ret );
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
    if (err != ESP_OK) {
        printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
        esp_restart();
    } else {
        err = nvs_get_u8(my_handle, "reset_nvs", &resetFlashChannel);
    }
}

void app_main(void)
{
    doorbell_nvs_init();
    doorbell_wifi_init();

    doorbell_espnow_send_param_t *send_param = send_param_init();
    doorbell_uart_init(send_param);
    doorbell_espnow_init(send_param);
    callbell_init(send_param);
}
